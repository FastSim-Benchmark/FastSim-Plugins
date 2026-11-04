"""Playback links must remain valid on destination-owned batch directories."""
import json,threading,urllib.request
from http.server import ThreadingHTTPServer
from fastsim_plugin_mission.evaluation import native_dashboard as ui


def test_player_and_partial_video_are_case_bound(tmp_path,monkeypatch):
 monkeypatch.setattr(ui,'F',tmp_path)
 case='cosmetics-001';(tmp_path/'exports'/case).mkdir(parents=True);(tmp_path/'exports'/case/'evaluation.mp4').write_bytes(b'0123456789')
 (tmp_path/'exports'/case/'export.json').write_text('{}');(tmp_path/'state.json').write_text(json.dumps(dict(status='terminal',active_case=None,cases=[dict(id=case,task='cosmetics',status='model_failed',physical_task_score=0,physical_task_success=False)])))
 server=ThreadingHTTPServer(('127.0.0.1',0),ui.Handler);thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start();base=f'http://127.0.0.1:{server.server_port}'
 opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
 try:
  page=opener.open(base+'/replay/'+case).read();assert b'<video controls' in page and b'/video/cosmetics-001/evaluation.mp4' in page
  response=opener.open(urllib.request.Request(base+'/video/'+case+'/evaluation.mp4',headers={'Range':'bytes=3-5'}));assert response.status==206 and response.read()==b'345'
  response=opener.open(urllib.request.Request(base+'/video/'+case+'/evaluation.mp4',method='HEAD'));assert response.headers['Content-Length']=='10' and response.read()==b''
 finally:server.shutdown();server.server_close();thread.join(timeout=2)
