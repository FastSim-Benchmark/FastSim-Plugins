import { test, expect } from '@playwright/test';
import type { Page } from '@playwright/test';
import { spawn } from 'node:child_process';
import type { ChildProcess } from 'node:child_process';
import { mkdtemp, readFile, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { resolve, join } from 'node:path';

// Real scheduler export and metric engine, using fixed atomic facts. No simulator
// or physical driver is started; this verifies the historical file/worker path.
const fixture = `
import asyncio, hashlib, json, sys
from contextlib import suppress
from pathlib import Path
from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.control import ControlIdentity
from fastsim_plugin_mission.blueprint.editor_server import EditorServer
from fastsim_plugin_mission.blueprint.runtime import BlueprintRuntime
from fastsim_plugin_mission.blueprint.model import thaw_value
from fastsim_plugin_mission.evaluation import EvaluationProgram, EvaluationSnapshot, EvidenceStamp, PoseFact
from fastsim_plugin_mission.evaluation.service import EvaluationService

class NoLeaves:
    def resources(self, node, config):
        raise AssertionError("history fixture has no physical nodes")
    async def execute(self, node, config, invocation_id):
        raise AssertionError("history fixture has no physical nodes")

class Facts:
    async def snapshot(self):
        return EvaluationSnapshot(
            EvidenceStamp("history-run", 1, 10, 0.1, 10, 1, 1, "a" * 64, 1, 100),
            ("cup",), (), (PoseFact("cup", None, "world", (0.3, 0.4, 0.0), (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0)),), (), ())

async def main():
    root = Path(sys.argv[1])
    workspace, runs = root / "workspace", root / "runs"
    workspace.mkdir()
    runs.mkdir()
    metrics = EvaluationProgram.from_document({"schema": "mission-evaluation/1", "metrics": {
        "distance": {"kind": "position_error", "entity_id": "cup", "target": [0.0, 0.0, 0.0],
            "tolerance": 0.5, "score": {"kind": "linear", "full_at": 0.0, "zero_at": 2.0}}},
        "aggregate": {"weights": {"distance": 1.0}, "require_pass": ["distance"], "missing": "error"}})
    children = [f"work_{index}" for index in range(129)] + ["measure"]
    definition = {"schema": "mission-blueprint/3", "name": "history-acceptance", "entry": "main",
        "inputs": {"note": {"type": "string", "default": "机器人调试" * 600},
                   "numeric": {"type": "number", "default": -0.0}},
        "main": {"kind": "sequence", "children": children},
            **{node: {"kind": "success"} for node in children[:-1]}, "measure": {"kind": "evaluation", "mode": "measure", "metric_id": "distance"}}
    graph = compile_blueprint(definition, metric_descriptors={"distance": {
        "value_type": "number", "has_score": True, "has_pass": True}})
    identity = ControlIdentity("history-run", "mission", "a" * 64, graph.digest, "history-execution")
    runtime = BlueprintRuntime(graph, NoLeaves(), identity, evaluation=EvaluationService(metrics, Facts()),
        require_evaluation_pass=True, event_capacity=8)
    outcome = await runtime.run()
    assert outcome.status == "succeeded"
    artifact = runtime.export_execution()
    artifact.update(blueprint_definition=thaw_value(graph.document), evaluation_definition=metrics.to_document(),
        authored_inputs={}, mission_outcome="succeeded", terminal_error=None)
    raw = json.dumps(artifact, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
    path = root / "execution.json"
    path.write_bytes(raw)
    report = {"identity": identity.to_dict(), "path": str(path), "sha256": hashlib.sha256(raw).hexdigest(),
        "byte_size": len(raw), "execution_status": "succeeded", "mission_outcome": "succeeded",
        "evaluation": {"score": runtime.evaluation_report.score, "passed": runtime.evaluation_report.passed,
            "validity": runtime.evaluation_report.validity}}
    cancelled = BlueprintRuntime(graph, NoLeaves(),
        ControlIdentity("history-run", "mission", "a" * 64, graph.digest, "history-cancelled"),
        evaluation=EvaluationService(metrics, Facts()), require_evaluation_pass=True)
    await cancelled.command("cancel-before-dispatch", 0, "cancel_scope", {})
    assert (await cancelled.run()).status == "cancelled"
    cancelled_artifact = cancelled.export_execution()
    assert cancelled_artifact["evaluation"] is None
    cancelled_artifact.update(blueprint_definition=thaw_value(graph.document),
        evaluation_definition=metrics.to_document(), authored_inputs={}, mission_outcome="cancelled", terminal_error=None)
    (root / "cancelled.json").write_bytes(json.dumps(cancelled_artifact, ensure_ascii=False,
        allow_nan=False, separators=(",", ":")).encode("utf-8"))
    bridge = EditorServer(workspace, runs, assets=Path(sys.argv[2]))
    try:
        url = await bridge.start()
        print(json.dumps({"url": url, "report": report}), flush=True)
        await asyncio.Event().wait()
    finally:
        await bridge.close()

with suppress(KeyboardInterrupt):
    asyncio.run(main())
`;

interface Bootstrap { url: string; report: Record<string, unknown> }
let directory: string;
let child: ChildProcess | undefined;
let bootstrap: Bootstrap;
let raw: Buffer;

async function visitEditor(page: Page): Promise<void> {
  const url = new URL(bootstrap.url);
  const token = new URLSearchParams(url.hash.slice(1)).get('token');
  if (!token) throw new Error('History fixture did not issue an editor session');
  await page.addInitScript(value => sessionStorage.setItem('mission.editor.token', value), token);
  await page.goto(url.origin);
}

test.use({ trace: 'off', video: 'off', screenshot: 'off' });
test.beforeAll(async () => {
  directory = await mkdtemp(join(tmpdir(), 'mission-history-'));
  child = spawn('conda', ['run', '--no-capture-output', '-n', 'isaac6', 'python', '-c', fixture, directory, resolve('dist')],
    { stdio: ['ignore', 'pipe', 'pipe'], detached: true });
  const process = child;
  bootstrap = await new Promise<Bootstrap>((done, reject) => {
    let output = '';
    const timer = setTimeout(() => reject(new Error('History bridge startup timed out')), 15_000);
    process.stdout!.on('data', (chunk: Buffer) => {
      output += chunk.toString();
      const end = output.indexOf('\n');
      if (end < 0) return;
      clearTimeout(timer);
      try { done(JSON.parse(output.slice(0, end))); }
      catch { reject(new Error('History bridge bootstrap was invalid')); }
    });
    process.stderr!.resume();
    process.once('error', () => { clearTimeout(timer); reject(new Error('History bridge startup failed')); });
    process.once('exit', () => { clearTimeout(timer); reject(new Error('History bridge exited during startup')); });
  });
  raw = await readFile(join(directory, 'execution.json'));
});

test.afterAll(async () => {
  try {
    if (child?.pid && child.exitCode === null) {
      const running = child;
      await new Promise<void>((done, reject) => {
        const timer = setTimeout(() => {
          try { process.kill(-running.pid!, 'SIGKILL'); } catch { /* Already closed. */ }
          reject(new Error('History bridge did not drain'));
        }, 5_000);
        running.once('exit', () => { clearTimeout(timer); done(); });
        try { process.kill(-running.pid!, 'SIGINT'); }
        catch { clearTimeout(timer); done(); }
      });
    }
  } finally { if (directory) await rm(directory, { recursive: true, force: true }); }
});

test('local Python execution export loads in a Worker, pages all nodes and exposes actual metrics without API requests', async ({ page }) => {
  const requests: string[] = [];
  const workers: string[] = [];
  page.on('request', request => { if (new URL(request.url()).pathname.startsWith('/api/')) requests.push(request.url()); });
  page.on('worker', worker => workers.push(worker.url()));
  await visitEditor(page);
  await page.getByRole('button', { name: '历史报告', exact: true }).click();
  const panel = page.getByRole('region', { name: 'Mission 历史报告' });
  await panel.getByLabel('选择 execution.json', { exact: true }).setInputFiles({ name: 'execution.json', mimeType: 'application/json', buffer: raw });
  await expect(panel.locator('.report-verification')).toContainText('本地文件身份声明');
  await expect(panel.locator('.report-facts')).toContainText('history-execution');
  await expect(panel.locator('.report-activations')).toContainText('1–100 / 131');
  await expect(panel.locator('.runtime-activation')).toHaveCount(100);
  const evaluation = panel.locator('.runtime-value').filter({ has: page.getByRole('heading', { name: '最终评测', exact: true }) });
  await expect(evaluation.locator('.runtime-assessment')).toContainText('0.75');
  await expect(evaluation.getByRole('cell', { name: '0.5', exact: true })).toBeVisible();
  await expect(evaluation.getByRole('cell', { name: '通过', exact: true })).toBeVisible();
  await panel.getByRole('button', { name: '下一页节点', exact: true }).click();
  await expect(panel.locator('.report-activations')).toContainText('101–131 / 131');
  await expect(panel.locator('.runtime-activation')).toHaveCount(31);
  await panel.getByRole('button', { name: /measure.*node-00000131/ }).click();
  await expect(panel.locator('.runtime-node-detail')).toContainText('原始值');
  await expect(panel.locator('.report-timeline')).toContainText('不是完整执行时间线');
  const definition = panel.locator('.runtime-value').filter({ has: page.getByRole('heading', { name: '冻结 Blueprint 定义', exact: true }) });
  await definition.getByRole('button', { name: '读取完整值', exact: true }).click();
  await definition.getByText('查看完整 JSON', { exact: true }).click();
  await expect(definition.locator('pre')).toContainText('-0.0');
  await expect(panel.getByRole('button', { name: /暂停派发|继续派发|单步|取消作用域/ })).toHaveCount(0);
  expect(workers.length).toBeGreaterThan(0);
  expect(requests).toEqual([]);
  await panel.getByRole('heading', { name: '历史报告，只读', exact: true }).scrollIntoViewIfNeeded();
  await page.screenshot({ path: 'test-results/history-report.png' });
});

test('publication matching and tamper rejection stay local and replacement files cannot retain old results', async ({ page }) => {
  const requests: string[] = [];
  page.on('request', request => { if (new URL(request.url()).pathname.startsWith('/api/')) requests.push(request.url()); });
  await visitEditor(page);
  await page.getByRole('button', { name: '历史报告', exact: true }).click();
  const panel = page.getByRole('region', { name: 'Mission 历史报告' });
  await panel.getByLabel('Mission 发布事件 JSON（可选）', { exact: true }).fill(JSON.stringify(bootstrap.report));
  await panel.getByLabel('选择 execution.json', { exact: true }).setInputFiles({ name: 'execution.json', mimeType: 'application/json', buffer: raw });
  await expect(panel.locator('.report-verification')).toContainText('与提供的发布事件一致');
  const corrupt = Buffer.from(raw.toString('utf8').replace('history-run', 'history-bad'));
  await panel.getByLabel('选择 execution.json', { exact: true }).setInputFiles({ name: 'changed.json', mimeType: 'application/json', buffer: corrupt });
  await expect(panel.getByRole('alert')).toContainText(/ARTIFACT_|摘要|身份/);
  await expect(panel.locator('.report-facts')).toHaveCount(0);
  await expect(panel.locator('.runtime-activation')).toHaveCount(0);
  await panel.getByRole('button', { name: '关闭历史报告', exact: true }).click();
  await expect(panel.getByRole('alert')).toHaveCount(0);
  expect(requests).toEqual([]);
});

test('oversized unknown node metadata is refused before crossing the worker page boundary', async ({ page }) => {
  const requests: string[] = [];
  page.on('request', request => { if (new URL(request.url()).pathname.startsWith('/api/')) requests.push(request.url()); });
  await visitEditor(page);
  await page.getByRole('button', { name: '历史报告', exact: true }).click();
  const panel = page.getByRole('region', { name: 'Mission 历史报告' });
  // Preserve all original numeric spellings and digest-covered value bytes.
  const oversized = Buffer.from(raw.toString('utf8').replace('"node_id":"main"',
    '"node_id":"main","inspector_oversize":"' + 'x'.repeat(1024 * 1024) + '"'));
  expect(oversized.length).toBeGreaterThan(raw.length + 1024 * 1024);
  await panel.getByLabel('选择 execution.json', { exact: true }).setInputFiles({ name: 'oversized-page.json', mimeType: 'application/json', buffer: oversized });
  await expect(panel.getByRole('alert')).toContainText('ARTIFACT_METADATA_LIMIT');
  await expect(panel.locator('.runtime-activation')).toHaveCount(0);
  await expect(panel.getByRole('button', { name: '关闭历史报告', exact: true })).toBeEnabled();
  expect(requests).toEqual([]);
});

test('a cancelled real execution without final assessment shows no score and retains its cancellation reason', async ({ page }) => {
  const requests: string[] = [];
  page.on('request', request => { if (new URL(request.url()).pathname.startsWith('/api/')) requests.push(request.url()); });
  await visitEditor(page);
  await page.getByRole('button', { name: '历史报告', exact: true }).click();
  const panel = page.getByRole('region', { name: 'Mission 历史报告' });
  await panel.getByLabel('选择 execution.json', { exact: true }).setInputFiles({
    name: 'cancelled.json', mimeType: 'application/json', buffer: await readFile(join(directory, 'cancelled.json')),
  });
  await expect(panel.locator('.report-facts')).toContainText('已取消');
  const evaluation = panel.locator('.runtime-value').filter({ has: page.getByRole('heading', { name: '最终评测', exact: true }) });
  await expect(evaluation).toContainText('未生成最终评测；这不表示零分或未达标');
  await expect(evaluation.locator('.runtime-assessment')).toHaveCount(0);
  const result = panel.locator('.runtime-value').filter({ has: page.getByRole('heading', { name: '执行结果', exact: true }) });
  await result.getByText('查看完整 JSON', { exact: true }).click();
  await expect(result.locator('pre')).toContainText('CANCELLED');
  await expect(result.locator('pre')).toContainText('before dispatch');
  await expect(panel.locator('.runtime-activation')).toHaveCount(0);
  expect(requests).toEqual([]);
});
