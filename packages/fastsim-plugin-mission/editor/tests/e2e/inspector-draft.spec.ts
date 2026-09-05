import { test, expect } from '@playwright/test';
import type { Page } from '@playwright/test';
import { spawn } from 'node:child_process';
import type { ChildProcess } from 'node:child_process';
import { mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { parse } from 'yaml';

let bridge: ChildProcess;
let directory: string;
let origin: string;
let token: string;
const definition = `# inspector draft acceptance
schema: mission-blueprint/1
name: inspector-drafts
entry: main
nodes:
  main: {kind: sequence, children: [work, call]}
  work: {kind: success}
  call: {kind: subgraph, graph: helper}
subgraphs:
  helper:
    entry: work
    nodes:
      work: {kind: success}
`;

test.use({ trace: 'off', video: 'off', screenshot: 'off' });
test.beforeAll(async () => {
  directory = await mkdtemp(join(tmpdir(), 'mission-inspector-draft-'));
  bridge = spawn('conda', ['run', '--no-capture-output', '-n', 'isaac6', 'python', 'tests/e2e/bridge_fixture.py', directory],
    { stdio: ['ignore', 'pipe', 'pipe'], detached: true });
  const bootstrap = await new Promise<{ url: string }>((done, reject) => {
    let output = '';
    const timer = setTimeout(() => reject(new Error('Inspector bridge startup timed out')), 15_000);
    bridge.stdout!.on('data', (data: Buffer) => {
      output += data.toString();
      const end = output.indexOf('\n');
      if (end < 0) return;
      clearTimeout(timer);
      try { done(JSON.parse(output.slice(0, end))); } catch { reject(new Error('Invalid inspector bootstrap')); }
    });
    bridge.stderr!.resume();
    bridge.once('error', () => { clearTimeout(timer); reject(new Error('Inspector bridge startup failed')); });
    bridge.once('exit', () => { clearTimeout(timer); reject(new Error('Inspector bridge exited during startup')); });
  });
  const url = new URL(bootstrap.url);
  origin = url.origin; token = new URLSearchParams(url.hash.slice(1)).get('token') ?? '';
  if (!token) throw new Error('Inspector bridge did not issue a session');
});
test.afterAll(async () => {
  try {
    if (bridge?.pid && bridge.exitCode === null) await new Promise<void>((done, reject) => {
      const timer = setTimeout(() => {
        try { process.kill(-bridge.pid!, 'SIGKILL'); } catch { /* Already closed. */ }
        reject(new Error('Inspector bridge did not drain'));
      }, 5000);
      bridge.once('exit', () => { clearTimeout(timer); done(); });
      try { process.kill(-bridge.pid!, 'SIGINT'); } catch { clearTimeout(timer); done(); }
    });
  } finally { if (directory) await rm(directory, { recursive: true, force: true }); }
});

async function openDocument(page: Page, name: string) {
  await writeFile(join(directory, 'workspace', name), definition);
  await page.addInitScript(value => sessionStorage.setItem('mission.editor.token', value), token);
  await page.goto(origin);
  await page.getByLabel('工作区相对路径', { exact: true }).fill(name);
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(page.getByRole('status')).toContainText(`已打开 ${name}`);
}
async function selectNode(page: Page, id: string) {
  await page.locator('.react-flow__node').filter({ has: page.locator('code', { hasText: new RegExp(`^${id}$`) }) }).click();
}

test('node YAML drafts survive node and scope switches and prevent saving or validation until applied', async ({ page }) => {
  await openDocument(page, 'retained.yaml');
  await selectNode(page, 'work');
  const draft = 'kind: success\ntitle: 保留的参数\n# node input must survive\n';
  await page.getByLabel('节点 YAML', { exact: true }).fill(draft);
  await selectNode(page, 'main');
  await page.getByLabel('节点显示名称', { exact: true }).fill('另一个节点的标题');
  await selectNode(page, 'work');
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveValue(draft);
  await expect(page.getByLabel('节点显示名称', { exact: true })).toBeDisabled();
  await page.getByRole('button', { name: 'helper', exact: true }).click();
  await selectNode(page, 'work');
  await expect(page.getByLabel('节点 YAML', { exact: true })).not.toHaveValue(draft);
  await page.getByRole('button', { name: '主蓝图', exact: true }).click();
  await selectNode(page, 'work');
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveValue(draft);
  const mutations: string[] = [];
  page.on('request', request => {
    if (request.method() === 'PUT' || new URL(request.url()).pathname === '/api/validate') mutations.push(request.method());
  });
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('未应用的节点参数');
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('未应用的节点参数');
  expect(mutations).toEqual([]);
  await page.getByText('未应用的节点参数（1）', { exact: true }).click();
  await page.screenshot({ path: 'test-results/node-drafts.png' });
  await page.getByRole('button', { name: '应用节点参数', exact: true }).click();
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('YAML 已保存');
  const stored = parse(await readFile(join(directory, 'workspace', 'retained.yaml'), 'utf8'));
  expect(stored.nodes.work.title).toBe('保留的参数');
  expect(stored.nodes.main.title).toBe('另一个节点的标题');
});

test('canonical node changes and invalid parameters preserve drafts and require an explicit resolution', async ({ page }) => {
  await openDocument(page, 'conflicting-node.yaml');
  await selectNode(page, 'work');
  const draft = 'kind: success\ntitle: 尚未应用\n';
  await page.getByLabel('节点 YAML', { exact: true }).fill(draft);
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  const source = await page.getByLabel('完整 YAML', { exact: true }).inputValue();
  await page.getByLabel('完整 YAML', { exact: true }).fill(source.replace('work: {kind: success}', 'work: {kind: success, title: 文档已修改}'));
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveValue(draft);
  await expect(page.getByRole('button', { name: '应用节点参数', exact: true })).toBeDisabled();
  await expect(page.locator('.inspector')).toContainText('当前输入已保留');
  await page.getByRole('button', { name: '放弃未应用参数并重新载入', exact: true }).click();
  await expect(page.getByLabel('节点 YAML', { exact: true })).toContainText('文档已修改');
  const invalid = 'kind: success\nvalue: 010\n';
  await page.getByLabel('节点 YAML', { exact: true }).fill(invalid);
  await page.getByRole('button', { name: '应用节点参数', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('010');
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveValue(invalid);
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('未应用的节点参数');
  await page.getByTitle('撤销', { exact: true }).click();
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveValue(invalid);
  await page.getByTitle('重做', { exact: true }).click();
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveValue(invalid);
});

test('pending-only edits guard leaving and opening a document, including source deletion', async ({ page }) => {
  await openDocument(page, 'leaving.yaml');
  await selectNode(page, 'work');
  const draft = 'kind: success\ntitle: 不能静默丢弃\n';
  await page.getByLabel('节点 YAML', { exact: true }).fill(draft);
  const beforeUnload = await page.evaluate(() => {
    const event = new Event('beforeunload', { cancelable: true }); window.dispatchEvent(event); return event.defaultPrevented;
  });
  expect(beforeUnload).toBe(true);
  await writeFile(join(directory, 'workspace', 'replacement.yaml'), definition.replace('name: inspector-drafts', 'name: replacement'));
  await page.getByLabel('工作区相对路径', { exact: true }).fill('replacement.yaml');
  page.once('dialog', dialog => dialog.dismiss());
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveValue(draft);
  await page.getByLabel('工作区相对路径', { exact: true }).fill('does-not-exist.yaml');
  page.once('dialog', dialog => dialog.accept());
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('requested path does not exist');
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveValue(draft);
  await page.getByLabel('工作区相对路径', { exact: true }).fill('replacement.yaml');
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  await page.getByLabel('完整 YAML', { exact: true }).fill('schema: mission-blueprint/1\nname: removed\nentry: done\nnodes: {done: {kind: success}}\n');
  await expect(page.getByLabel('保留的未应用节点参数 root/work', { exact: true })).toHaveValue(draft);
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('未应用的节点参数');
  await page.getByTitle('撤销', { exact: true }).click();
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveValue(draft);
  await page.getByRole('button', { name: 'helper', exact: true }).click();
  await selectNode(page, 'work');
  const nested = 'kind: success\ntitle: 子图中尚未应用的参数\n';
  await page.getByLabel('节点 YAML', { exact: true }).fill(nested);
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  await page.getByLabel('完整 YAML', { exact: true }).fill(definition.slice(0, definition.indexOf('subgraphs:')));
  await page.getByRole('button', { name: '画布', exact: true }).click();
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveCount(0);
  await expect(page.locator('.react-flow__node.selected')).toHaveCount(0);
  await expect(page.getByLabel('保留的未应用节点参数 helper/work', { exact: true })).toHaveValue(nested);
  await page.getByTitle('撤销', { exact: true }).click();
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveValue(nested);
  page.once('dialog', dialog => dialog.accept());
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('已打开 replacement.yaml');
  await selectNode(page, 'work');
  await expect(page.getByLabel('节点 YAML', { exact: true })).not.toHaveValue(draft);
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
});

test('all retained node draft text shares an eight MiB budget without evicting earlier input', async ({ page }) => {
  await openDocument(page, 'bounded-node-drafts.yaml');
  await selectNode(page, 'work');
  const first = 'kind: success\n#' + 'a'.repeat(4 * 1024 * 1024);
  await page.getByLabel('节点 YAML', { exact: true }).fill(first);
  await expect(page.locator('.file-state')).toContainText('1 个节点参数未应用');
  await selectNode(page, 'main');
  const before = await page.getByLabel('节点 YAML', { exact: true }).inputValue();
  await page.getByLabel('节点 YAML', { exact: true }).fill(before + '#' + 'b'.repeat(4 * 1024 * 1024));
  await expect(page.getByRole('status')).toContainText('草稿总量超过 8 MiB');
  await expect(page.getByLabel('节点 YAML', { exact: true })).toHaveValue(before);
  await expect(page.locator('.file-state')).toContainText('1 个节点参数未应用');
  await selectNode(page, 'work');
  expect((await page.getByLabel('节点 YAML', { exact: true }).inputValue()).length).toBe(first.length);
  await page.getByRole('button', { name: '放弃未应用参数并重新载入', exact: true }).click();
  await expect(page.locator('.file-state')).not.toContainText('节点参数未应用');
  const beforeUnload = await page.evaluate(() => {
    const event = new Event('beforeunload', { cancelable: true }); window.dispatchEvent(event); return event.defaultPrevented;
  });
  expect(beforeUnload).toBe(false);
});
