"""One persistent HTTP entry point for running and historical evaluation batches."""
from __future__ import annotations

import html
import json
import mimetypes
import re
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit

from .artifacts import read_json
from .dashboard import handler as batch_handler, read_status
from .result_store import INDEX_SCHEMA


def stream_file(request, path):
    size = path.stat().st_size
    start, end = 0, size - 1
    value = request.headers.get("Range")
    if value:
        match = re.fullmatch(r"bytes=(\d+)-(\d*)", value)
        if not match:
            request.send_error(416)
            return
        start = int(match[1]); end = min(int(match[2]) if match[2] else end, end)
        if start > end or start >= size:
            request.send_error(416)
            return
    request.send_response(206 if value else 200)
    request.send_header("Content-Type", mimetypes.guess_type(str(path))[0] or "application/octet-stream")
    request.send_header("Accept-Ranges", "bytes")
    request.send_header("Content-Length", str(end-start+1))
    if value:
        request.send_header("Content-Range", f"bytes {start}-{end}/{size}")
    request.end_headers()
    with path.open("rb") as source:
        source.seek(start); remaining = end-start+1
        while remaining:
            data = source.read(min(1024**2, remaining))
            if not data:
                break
            request.wfile.write(data); remaining -= len(data)


def handler(results_root):
    root = Path(results_root).resolve()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send_document(self, value, mime="application/json; charset=utf-8"):
            data = json.dumps(value, ensure_ascii=False).encode() if not isinstance(value, bytes) else value
            self.send_response(200); self.send_header("Content-Type", mime)
            self.send_header("Cache-Control", "no-store"); self.send_header("Content-Length", str(len(data)))
            self.end_headers(); self.wfile.write(data)

        def do_GET(self):
            route = urlsplit(self.path).path
            index = read_json(root / "result-index.json", dict(schema=INDEX_SCHEMA, batches={}))
            for item in index["batches"].values():
                folder = (root / item["directory"]).resolve()
                if folder.is_relative_to(root):
                    item["status"] = read_json(folder / "runner-status.json", {}).get("status", item["status"])
            if route == "/health":
                return self.send_document(dict(service="fastsim.evaluation-results/1", batches=len(index["batches"])))
            if route == "/api/v1/batches":
                return self.send_document(index)
            if route == "/":
                rows = []
                for item in sorted(index["batches"].values(), key=lambda x:x["updated_wall_s"], reverse=True):
                    rate = "—" if item["success_rate"] is None else f'{item["success_rate"]*100:.1f}%'
                    score = "—" if item["mean_score"] is None else f'{item["mean_score"]:.2f}'
                    rows.append(f'<tr><td><a href="batches/{item["id"]}/">{html.escape(item["title"])}</a></td>'
                                f'<td>{html.escape(item["status"])}</td><td>{item["completed_count"]}/{item["planned_count"]}</td>'
                                f'<td>{rate}</td><td>{score}</td></tr>')
                page = ('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta http-equiv="refresh" content="5">'
                        '<meta name="viewport" content="width=device-width,initial-scale=1"><title>模型评测结果</title>'
                        '<style>body{background:#101826;color:#e4efff;font:18px sans-serif;padding:30px}a{color:#8ed9ff}'
                        'table{width:100%;border-collapse:collapse}td,th{padding:18px;text-align:left;border-bottom:1px solid #334155}</style>'
                        '<h1>模型在线评测</h1><p>当前运行与历史结果</p><table><tr><th>评测批次</th><th>状态</th>'
                        '<th>已结算／计划</th><th>成功率</th><th>平均分</th></tr>'+''.join(rows)+'</table></html>')
                return self.send_document(page.encode(), "text/html; charset=utf-8")
            match = re.fullmatch(r"/(?:api/v1/)?batches/([a-zA-Z0-9_-]+)/(.*)", route)
            if not match or match[1] not in index["batches"]:
                return self.send_error(404)
            folder = (root / index["batches"][match[1]]["directory"]).resolve()
            if not folder.is_relative_to(root):
                return self.send_error(400)
            relative = match[2]
            if route.startswith("/api/"):
                if relative != "status":
                    return self.send_error(404)
                return self.send_document(read_status(folder))
            if relative.startswith("artifacts/"):
                path = (folder / unquote(relative.removeprefix("artifacts/"))).resolve()
                if not path.is_relative_to(folder) or not path.is_file():
                    return self.send_error(404)
                return stream_file(self, path)
            original = self.path
            self.path = "/" + relative + ("?"+urlsplit(original).query if urlsplit(original).query else "")
            try:
                return batch_handler(folder).do_GET(self)
            finally:
                self.path = original

    return Handler


def serve(root, *, host="127.0.0.1", port=8767):
    ThreadingHTTPServer((host, port), handler(root)).serve_forever()
