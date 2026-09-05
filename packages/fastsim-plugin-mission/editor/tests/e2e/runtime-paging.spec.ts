import { test, expect } from '@playwright/test';
import { spawn } from 'node:child_process';
import type { ChildProcess } from 'node:child_process';
import { mkdtemp, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { resolve, join } from 'node:path';

// Real BlueprintRuntime + Unix control + HTTP bridge. No physical leaves run.
const fixture = `
import asyncio, json, sys
from contextlib import suppress
from pathlib import Path
from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.control import ControlIdentity, MissionControlServer
from fastsim_plugin_mission.blueprint.editor_server import EditorServer
from fastsim_plugin_mission.blueprint.runtime import BlueprintRuntime

class NoLeaves:
    def resources(self, node, config):
        raise AssertionError("No physical leaves in paging acceptance")
    async def execute(self, node, config, invocation_id):
        raise AssertionError("No physical leaves in paging acceptance")

async def main():
    root = Path(sys.argv[1])
    workspace, runs = root / "workspace", root / "runs"
    workspace.mkdir()
    runs.mkdir()
    children = [f"work_{index}" for index in range(130)]
    definition = {"schema": "mission-blueprint/1", "name": "paging-acceptance", "entry": "main",
        "nodes": {"main": {"kind": "sequence", "children": children},
            **{node: {"kind": "success"} for node in children}}}
    graph = compile_blueprint(definition)
    identity = ControlIdentity("paging-run", "mission", "a" * 64, graph.digest, "paging-execution")
    ready = asyncio.Event()
    runtime = BlueprintRuntime(graph, NoLeaves(), identity, event_capacity=8,
        on_event=lambda event: ready.set() if event["kind"] == "node.created" else None)
    await runtime.command("fixture-pause", runtime.revision, "pause_dispatch", {})
    control = MissionControlServer(runtime, runs / "paging-execution" / "control.sock")
    bridge = EditorServer(workspace, runs, assets=Path(sys.argv[2]))
    task = None
    try:
        await control.start()
        task = asyncio.create_task(runtime.run())
        await ready.wait()
        url = await bridge.start()
        print(json.dumps({"url": url, "definition": definition, "control": {
            "identity": identity.to_dict(), "socket_path": "paging-execution/control.sock"}}), flush=True)
        await asyncio.Event().wait()
    finally:
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        await control.close()
        await bridge.close()

with suppress(KeyboardInterrupt):
    asyncio.run(main())
`;

test.use({ trace: 'off', video: 'off', screenshot: 'off' });

test('complete 131-node snapshots drive the canvas and cursor eviction clears the discontinuous timeline', async ({ page }) => {
  test.setTimeout(45_000);
  const directory = await mkdtemp(join(tmpdir(), 'mission-runtime-paging-'));
  let child: ChildProcess | undefined;
  try {
    child = spawn('conda', ['run', '--no-capture-output', '-n', 'isaac6', 'python', '-c', fixture, directory, resolve('dist')],
      { stdio: ['ignore', 'pipe', 'pipe'], detached: true });
    const process = child;
    const bootstrap = await new Promise<{ url: string; definition: unknown; control: { identity: Record<string, string>; socket_path: string } }>((done, reject) => {
      let output = '';
      const timer = setTimeout(() => reject(new Error('Paging bridge startup timed out')), 15_000);
      process.stdout!.on('data', (chunk: Buffer) => {
        output += chunk.toString();
        const end = output.indexOf('\n');
        if (end < 0) return;
        clearTimeout(timer);
        try { done(JSON.parse(output.slice(0, end))); }
        catch { reject(new Error('Paging bridge bootstrap was invalid')); }
      });
      // Bootstrap and backend output are never copied into test reports.
      process.stderr!.resume();
      process.once('error', () => { clearTimeout(timer); reject(new Error('Paging bridge startup failed')); });
      process.once('exit', () => { clearTimeout(timer); reject(new Error('Paging bridge exited during startup')); });
    });
    const url = new URL(bootstrap.url);
    const token = new URLSearchParams(url.hash.slice(1)).get('token');
    if (!token) throw new Error('No editor session was issued');
    await page.addInitScript(value => sessionStorage.setItem('mission.editor.token', value), token);
    const snapshots: { offset: number; expected_revision?: number }[] = [];
    let commandCount = 0;
    page.on('request', request => {
      if (!request.url().endsWith('/api/control') || !request.postData()) return;
      const body = JSON.parse(request.postData()!);
      if (body.method === 'snapshot') snapshots.push(body.params);
      if (body.method === 'command') commandCount += 1;
    });
    await page.goto(url.origin);
    await page.getByRole('button', { name: 'YAML', exact: true }).click();
    await page.getByLabel('完整 YAML').fill(JSON.stringify(bootstrap.definition));
    await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
    await expect(page.getByRole('status')).toContainText('离线校验通过');
    await page.getByRole('button', { name: '画布', exact: true }).click();
    await page.getByRole('button', { name: '◎ 运行调试', exact: true }).click();
    const panel = page.getByRole('region', { name: 'Mission 运行与调试', exact: true });
    await panel.getByLabel('Mission 控制事件 JSON').fill(JSON.stringify(bootstrap.control));
    await panel.getByLabel('相对于 runs 根目录的 socket 路径').fill(bootstrap.control.socket_path);
    await panel.getByRole('checkbox', { name: '我已确认该相对路径对应事件中的 socket。', exact: true }).check();
    await panel.getByRole('button', { name: '连接已有运行', exact: true }).click();
    await expect(panel.locator('.runtime-badge')).toHaveText('已连接');
    await expect(panel.locator('.runtime-event').first()).toBeVisible();
    await panel.getByRole('button', { name: '继续派发', exact: true }).click();
    await expect(panel.locator('.runtime-timeline')).toContainText('清除不连续的旧时间线');
    await expect(panel.locator('.runtime-event')).toHaveCount(0);
    await expect(panel.locator('.runtime-activations')).toContainText('1–100 / 131');
    await expect(panel.locator('.runtime-activation')).toHaveCount(100);
    await expect(page.locator('.node-runtime[data-state="succeeded"]')).toHaveCount(131);
    await panel.getByRole('button', { name: '下一页', exact: true }).click();
    await expect(panel.locator('.runtime-activations')).toContainText('101–131 / 131');
    await expect(panel.locator('.runtime-activation')).toHaveCount(31);
    await expect(page.locator('.node-runtime[data-state="succeeded"]')).toHaveCount(131);
    await panel.getByRole('button', { name: '断开连接', exact: true }).click();
    await panel.getByRole('button', { name: '上一页', exact: true }).click();
    await expect(panel.locator('.runtime-activation')).toHaveCount(100);
    await expect(page.locator('.node-runtime.stale')).toHaveCount(131);
    assertPages(snapshots);
    expect(commandCount).toBe(1);
  } finally {
    if (child?.pid && child.exitCode === null) {
      const processToClose = child;
      await new Promise<void>((done, reject) => {
        const timer = setTimeout(() => {
          try { process.kill(-processToClose.pid!, 'SIGKILL'); } catch { /* Already closed. */ }
          reject(new Error('Paging bridge did not drain'));
        }, 5_000);
        processToClose.once('exit', () => { clearTimeout(timer); done(); });
        try { process.kill(-processToClose.pid!, 'SIGINT'); }
        catch { clearTimeout(timer); done(); }
      });
    }
    await rm(directory, { recursive: true, force: true });
  }
});

function assertPages(pages: { offset: number; expected_revision?: number }[]) {
  const following = pages.filter(page => page.offset > 0);
  expect(following.length).toBeGreaterThan(0);
  expect(following.every(page => Number.isSafeInteger(page.expected_revision))).toBe(true);
}
