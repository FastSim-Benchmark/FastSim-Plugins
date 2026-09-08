import { test, expect } from '@playwright/test';
import type { Locator, Page } from '@playwright/test';
import { spawn } from 'node:child_process';
import type { ChildProcess } from 'node:child_process';
import { mkdtemp, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

// The fixture uses the actual HTTP bridge, Unix socket and BlueprintRuntime.
// Its only nodes are Sequence/Success; this is not physical-simulator acceptance.
test.use({ trace: 'off', video: 'off', screenshot: 'off' });

interface Bootstrap {
  url: string;
  control: { identity: Record<string, string>; socket_path: string };
}

let bridge: ChildProcess | undefined;
let root: string | undefined;
let bootstrap: Bootstrap;

test.beforeEach(async () => {
  root = await mkdtemp(join(tmpdir(), 'mission-runtime-browser-'));
  bridge = spawn('conda', [
    'run', '--no-capture-output', '-n', 'isaac6', 'python', 'tests/e2e/bridge_fixture.py', root,
  ], { stdio: ['ignore', 'pipe', 'pipe'], detached: true });
  const child = bridge;
  bootstrap = await new Promise<Bootstrap>((resolve, reject) => {
    let output = '';
    const timer = setTimeout(() => reject(new Error('Runtime bridge startup timed out')), 15_000);
    child.stdout!.on('data', (data: Buffer) => {
      output += data.toString();
      const end = output.indexOf('\n');
      if (end < 0) return;
      clearTimeout(timer);
      try {
        const parsed = JSON.parse(output.slice(0, end)) as Bootstrap;
        if (!parsed.url || !parsed.control?.identity || !parsed.control.socket_path) throw new Error('invalid');
        resolve(parsed);
      } catch {
        // Never print bootstrap stdout: it contains the bridge bearer token.
        reject(new Error('Runtime bridge bootstrap was invalid'));
      }
    });
    // Drain the pipe without copying credentials or backend output into reports.
    child.stderr!.resume();
    child.once('error', () => { clearTimeout(timer); reject(new Error('Runtime bridge failed to start')); });
    child.once('exit', code => { clearTimeout(timer); reject(new Error(`Runtime bridge exited with code ${code}`)); });
  });
});

test.afterEach(async () => {
  const child = bridge;
  bridge = undefined;
  if (child?.pid && child.exitCode === null) {
    await new Promise<void>((resolve, reject) => {
      const timer = setTimeout(() => {
        try { process.kill(-child.pid!, 'SIGKILL'); } catch { /* Already exited. */ }
        reject(new Error('Runtime bridge did not close within five seconds'));
      }, 5_000);
      child.once('exit', () => { clearTimeout(timer); resolve(); });
      try { process.kill(-child.pid!, 'SIGINT'); }
      catch { clearTimeout(timer); resolve(); }
    });
  }
  if (root) { await rm(root, { recursive: true, force: true }); root = undefined; }
});

async function openEditor(page: Page): Promise<void> {
  const url = new URL(bootstrap.url);
  const token = new URLSearchParams(url.hash.slice(1)).get('token');
  if (!token) throw new Error('Runtime bridge did not issue an editor session');
  // Use the app's existing session-storage bootstrap path. A failed page.goto
  // must never put the secret-bearing launch URL in a Playwright call log.
  await page.addInitScript(value => { sessionStorage.setItem('mission.editor.token', value); }, token);
  await page.goto(url.origin);
  await expect(page.locator('.mission-node')).toHaveCount(5);
  await expect(page).not.toHaveURL(/token=/);
}

async function connect(page: Page): Promise<Locator> {
  await page.getByRole('button', { name: '◎ 运行调试', exact: true }).click();
  const panel = page.getByRole('region', { name: 'Mission 运行与调试', exact: true });
  await panel.getByLabel('Mission 控制事件 JSON', { exact: true }).fill(JSON.stringify(bootstrap.control));
  await panel.getByLabel('相对于 runs 根目录的 socket 路径', { exact: true }).fill(bootstrap.control.socket_path);
  await expect(panel.getByRole('button', { name: '连接已有运行', exact: true })).toBeDisabled();
  await panel.getByRole('checkbox', { name: '我已确认该相对路径对应事件中的 socket。', exact: true }).check();
  await panel.getByRole('button', { name: '连接已有运行', exact: true }).click();
  await expect(panel.locator('.runtime-badge')).toHaveText('已连接');
  await expect(runtimeState(panel)).toHaveText('已暂停派发');
  await expect(panel.locator('.runtime-identity')).toContainText('browser-execution');
  await expect(panel.locator('.runtime-facts').getByText('尚未建立', { exact: true })).toBeVisible();
  return panel;
}

function runtimeState(panel: Locator): Locator {
  return panel.locator('.runtime-facts > div').filter({ has: panel.page().getByText('运行状态', { exact: true }) }).locator('dd');
}

function activation(panel: Locator, nodeId: string): Locator {
  return panel.locator('.runtime-activation').filter({ has: panel.page().locator('strong', { hasText: new RegExp(`^${nodeId}$`) }) });
}

function canvasState(page: Page, nodeId: string): Locator {
  return page.locator('.react-flow__node').filter({ has: page.locator('code', { hasText: new RegExp(`^${nodeId}$`) }) }).locator('.node-runtime');
}

test('real paused dispatch can refresh, step ready nodes, query receipts and cancel the run', async ({ page }) => {
  await openEditor(page);
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  await page.getByLabel('完整 YAML').fill(`schema: mission-blueprint/3
name: browser-dispatch
entry: main
main:
  kind: sequence
  children:
  - first
  - last
first:
  kind: success
last:
  kind: success
`);
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
  await page.getByRole('button', { name: '画布', exact: true }).click();
  await expect(page.locator('.mission-node')).toHaveCount(3);
  const panel = await connect(page);
  await expect(panel.locator('.runtime-identity')).toContainText('草稿与运行的 Blueprint 摘要一致。');
  await panel.getByRole('button', { name: '刷新状态', exact: true }).click();
  await expect(activation(panel, 'main')).toHaveAttribute('data-state', 'ready');
  await expect(panel.locator('.runtime-activation')).toHaveCount(1);
  await expect(canvasState(page, 'main')).toHaveAttribute('data-state', 'ready');
  await expect(canvasState(page, 'main')).toHaveText('就绪');
  await expect(canvasState(page, 'main')).not.toHaveClass(/stale/);

  await activation(panel, 'main').click();
  await expect(panel.getByRole('button', { name: '单步此节点', exact: true })).toBeEnabled();
  await panel.getByRole('button', { name: '单步此节点', exact: true }).click();
  await expect(activation(panel, 'main')).toHaveAttribute('data-state', 'running');
  await expect(activation(panel, 'first')).toHaveAttribute('data-state', 'ready');
  await expect(panel.locator('.runtime-activation')).toHaveCount(2);
  await expect(runtimeState(panel)).toHaveText('已暂停派发');
  await expect(canvasState(page, 'main')).toHaveAttribute('data-state', 'running');
  await expect(page.getByRole('button', { name: '定位执行节点', exact: true })).toBeEnabled();
  await page.getByRole('button', { name: '定位执行节点', exact: true }).click();
  await expect(page.locator('.mission-node[data-runtime-state="running"]')).toBeVisible();
  await expect(canvasState(page, 'first')).toHaveAttribute('data-state', 'ready');

  await activation(panel, 'first').click();
  await panel.getByRole('button', { name: '单步此节点', exact: true }).click();
  await expect(activation(panel, 'first')).toHaveAttribute('data-state', 'succeeded');
  await expect(activation(panel, 'last')).toHaveAttribute('data-state', 'ready');
  await expect(canvasState(page, 'first')).toHaveAttribute('data-state', 'succeeded');
  await expect(canvasState(page, 'last')).toHaveAttribute('data-state', 'ready');
  await expect(panel.locator('.runtime-receipt')).toHaveCount(2);
  await expect(panel.locator('.runtime-receipt').first()).toContainText('单步节点 · 已受理');
  await panel.locator('.runtime-receipt').first().getByRole('button', { name: '查询原始收据', exact: true }).click();
  await expect(panel.locator('.runtime-receipt').first()).toContainText('已找到原始受理收据');

  await panel.getByRole('button', { name: '取消整个运行', exact: true }).click();
  await expect(runtimeState(panel)).toHaveText('已取消');
  await expect(activation(panel, 'main')).toHaveAttribute('data-state', 'cancelled');
  await expect(activation(panel, 'last')).toHaveAttribute('data-state', 'cancelled');
  await expect(activation(panel, 'first')).toHaveAttribute('data-state', 'succeeded');
  await expect(canvasState(page, 'main')).toHaveAttribute('data-state', 'cancelled');
  await expect(canvasState(page, 'main')).toHaveText('已取消');
  await expect(canvasState(page, 'last')).toHaveAttribute('data-state', 'cancelled');
  await expect(canvasState(page, 'first')).toHaveAttribute('data-state', 'succeeded');
  await expect(panel.locator('.runtime-receipt')).toHaveCount(3);
  await expect(panel.locator('.runtime-receipt').first()).toContainText('取消作用域 · 已受理');
  await expect(panel.getByRole('button', { name: '取消整个运行', exact: true })).toBeDisabled();
  await expect(panel.locator('.runtime-timeline')).toContainText('执行结束');
  await panel.getByRole('button', { name: '断开连接', exact: true }).click();
  await expect(page.locator('.node-runtime.stale')).toHaveCount(3);
  await expect(canvasState(page, 'main')).toHaveAttribute('data-state', 'cancelled');
  await expect(page.locator('.canvas-info')).toContainText('最后快照');
  await expect(panel.getByRole('alert')).toHaveCount(0);
});

test('resume completes the real graph, mismatched draft breakpoints stay disabled, and disconnect retains facts', async ({ page }) => {
  await openEditor(page);
  await page.locator('.react-flow__node').filter({ has: page.locator('code', { hasText: /^start$/ }) }).click();
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
  const panel = await connect(page);
  await expect(panel.locator('.runtime-breakpoints')).toContainText('画布所选节点：start');
  await expect(panel.locator('.runtime-identity')).toContainText('草稿与冻结 Blueprint 摘要不同');
  await expect(panel.getByRole('button', { name: '添加所选节点断点', exact: true })).toBeDisabled();
  await expect(panel.getByRole('button', { name: '移除所选节点断点', exact: true })).toBeDisabled();
  await expect(page.locator('.node-runtime')).toHaveCount(0);

  await panel.getByRole('button', { name: '继续派发', exact: true }).click();
  await expect(runtimeState(panel)).toHaveText('成功');
  await expect(panel.locator('.runtime-activation')).toHaveCount(3);
  for (const id of ['main', 'first', 'last']) await expect(activation(panel, id)).toHaveAttribute('data-state', 'succeeded');
  await expect(page.locator('.node-runtime')).toHaveCount(0);
  const receipt = panel.locator('.runtime-receipt').first();
  await expect(receipt).toContainText('继续派发 · 已受理');
  await receipt.getByRole('button', { name: '查询原始收据', exact: true }).click();
  await expect(receipt).toContainText('已找到原始受理收据');
  const facts = await panel.locator('.runtime-facts').innerText();
  await panel.getByRole('button', { name: '断开连接', exact: true }).click();
  await expect(panel.locator('.runtime-badge')).toHaveText('未连接');
  await expect(panel).toContainText('以下是最后收到的快照，当前不再更新。');
  await expect(panel.locator('.runtime-facts')).toHaveText(facts, { useInnerText: true });
  await expect(panel.locator('.runtime-activation')).toHaveCount(3);
  await expect(panel.getByRole('button', { name: '刷新状态', exact: true })).toBeDisabled();
  await expect(receipt.getByRole('button', { name: '查询原始收据', exact: true })).toBeDisabled();
  await expect(page.locator('.node-runtime')).toHaveCount(0);
  await expect(panel.getByRole('alert')).toHaveCount(0);
});

test('switching to historical reports disconnects live polling without issuing a command', async ({ page }) => {
  await openEditor(page);
  const commands: string[] = [];
  page.on('request', request => {
    if (new URL(request.url()).pathname !== '/api/control' || request.method() !== 'POST') return;
    const body = request.postDataJSON();
    if (body.method === 'command') commands.push(body.params.kind);
  });
  const panel = await connect(page);
  await page.getByRole('button', { name: '历史报告', exact: true }).click();
  await expect(panel).not.toBeVisible();
  await page.getByRole('button', { name: '画布', exact: true }).click();
  await expect(panel.locator('.runtime-badge')).toHaveText('未连接');
  await expect(panel.getByRole('button', { name: '继续派发', exact: true })).toBeDisabled();
  await expect(runtimeState(panel)).toHaveText('已暂停派发');
  expect(commands).toEqual([]);
});
