import { test, expect } from '@playwright/test';
import { spawn } from 'node:child_process';
import type { ChildProcess } from 'node:child_process';
import { mkdtemp, readFile, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

test.use({ trace: 'off', video: 'off', screenshot: 'off' });
let child: ChildProcess;
let directory: string;
let bootstrap: { url: string; control: { identity: Record<string, string>; socket_path: string } };

test.beforeAll(async () => {
  directory = await mkdtemp(join(tmpdir(), 'mission-unified-runtime-'));
  child = spawn('conda', ['run', '--no-capture-output', '-n', 'isaac6', 'python', 'tests/e2e/unified_runtime_fixture.py', directory], { stdio: ['ignore', 'pipe', 'pipe'], detached: true });
  bootstrap = await new Promise((resolve, reject) => {
    let output = '', errors = '';
    const timer = setTimeout(() => reject(new Error(`Unified fixture timed out: ${errors}`)), 15_000);
    child.stdout!.on('data', (data: Buffer) => { output += data.toString(); if (output.includes('\n')) { clearTimeout(timer); try { resolve(JSON.parse(output.trim())); } catch { reject(new Error('Invalid bootstrap')); } } });
    child.stderr!.on('data', (data: Buffer) => { errors += data.toString(); });
    child.on('exit', code => { clearTimeout(timer); reject(new Error(`Unified fixture exited ${code}: ${errors}`)); });
  });
});

test.afterAll(async () => {
  if (child?.pid && child.exitCode === null) await new Promise<void>((resolve, reject) => {
    const timer = setTimeout(() => { process.kill(-child.pid!, 'SIGKILL'); reject(new Error('Unified fixture did not drain')); }, 5_000);
    child.once('exit', () => { clearTimeout(timer); resolve(); });
    process.kill(-child.pid!, 'SIGINT');
  });
  if (directory) await rm(directory, { recursive: true, force: true });
});

test.beforeEach(async ({ page }) => {
  const url = new URL(bootstrap.url);
  await page.addInitScript(token => sessionStorage.setItem('mission.editor.token', token), new URLSearchParams(url.hash.slice(1)).get('token')!);
  await page.goto(url.origin);
});

test('flat graph real runtime OR cancels its pending evaluator and maps settled results to the matching canvas', async ({ page }) => {
  await page.getByLabel('工作区相对路径').fill('v2.yaml');
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('已打开 v2.yaml');
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
  await page.getByRole('button', { name: '◎ 运行调试', exact: true }).click();
  const panel = page.getByRole('region', { name: 'Mission 运行与调试', exact: true });
  await panel.getByLabel('Mission 控制事件 JSON', { exact: true }).fill(JSON.stringify(bootstrap.control));
  await panel.getByLabel('相对于 runs 根目录的 socket 路径', { exact: true }).fill(bootstrap.control.socket_path);
  await panel.getByRole('checkbox', { name: '我已确认该相对路径对应事件中的 socket。', exact: true }).check();
  await panel.getByRole('button', { name: '连接已有运行', exact: true }).click();
  await expect(panel.locator('.runtime-badge')).toHaveText('已连接');
  await expect(panel.locator('.runtime-identity')).toContainText('草稿与运行的 Blueprint 摘要一致');
  await panel.getByRole('button', { name: '继续派发', exact: true }).click();
  await expect(panel.locator('.runtime-activation')).toHaveCount(5);
  await expect(panel.getByRole('button', { name: /pending.*node-/ })).toHaveAttribute('data-state', 'cancelled');
  await expect(panel.getByRole('button', { name: /join.*node-/ })).toHaveAttribute('data-state', 'succeeded');
  await expect(panel.getByRole('button', { name: /done.*node-/ })).toHaveAttribute('data-state', 'succeeded');
  const pendingCanvas = page.locator('.react-flow__node').filter({ has: page.locator('code', { hasText: /^pending$/ }) });
  await expect(pendingCanvas.locator('.node-runtime')).toHaveAttribute('data-state', 'cancelled');
  await expect(pendingCanvas.locator('.mission-node')).toHaveAttribute('data-runtime-state', 'cancelled');
  await expect(page.locator('.mission-node[data-runtime-state="succeeded"]')).toHaveCount(4);
  await panel.getByRole('button', { name: /join.*node-/ }).click();
  const outputs = panel.locator('.runtime-value').filter({ has: page.getByRole('heading', { name: '节点输出', exact: true }) });
  await outputs.getByText('查看完整 JSON', { exact: true }).click();
  await expect(outputs.locator('pre')).toContainText(/"winner"\s*:\s*"winner"/);
  await panel.getByRole('button', { name: '断开连接', exact: true }).click();
  await expect(page.locator('.mission-node[data-runtime-state]')).toHaveCount(0);
});

test('flat graph exported pure-evaluation OR history retains frozen routes, winner and cancelled branch with no implicit score', async ({ page }) => {
  const requests: string[] = [];
  page.on('request', request => { if (new URL(request.url()).pathname.startsWith('/api/')) requests.push(request.url()); });
  await page.getByRole('button', { name: '历史报告', exact: true }).click();
  const panel = page.getByRole('region', { name: 'Mission 历史报告' });
  await panel.getByLabel('选择 execution.json', { exact: true }).setInputFiles({ name: 'execution.json', mimeType: 'application/json', buffer: await readFile(join(directory, 'execution.json')) });
  await expect(panel.locator('.report-facts')).toContainText('unified-history');
  await expect(panel.locator('.runtime-activation')).toHaveCount(5);
  await expect(panel.getByRole('button', { name: /pending.*node-/ })).toHaveAttribute('data-state', 'cancelled');
  await expect(panel.getByRole('button', { name: /join.*node-/ })).toHaveAttribute('data-state', 'succeeded');
  const definition = panel.locator('.runtime-value').filter({ has: page.getByRole('heading', { name: '冻结 Blueprint 定义', exact: true }) });
  await definition.getByRole('button', { name: '读取完整值', exact: true }).click();
  await definition.getByText('查看完整 JSON', { exact: true }).click();
  await expect(definition.locator('pre')).toContainText('mission-blueprint/3');
  await expect(definition.locator('pre')).toContainText('"next"');
  await expect(definition.locator('pre')).not.toContainText('"edges"');
  await expect(definition.locator('pre')).not.toContainText('"nodes"');
  const evaluation = panel.locator('.runtime-value').filter({ has: page.getByRole('heading', { name: '最终评测', exact: true }) });
  await expect(evaluation).toContainText('未生成最终评测');
  await expect(evaluation.locator('.runtime-assessment')).toHaveCount(0);
  await panel.getByRole('button', { name: /join.*node-/ }).click();
  const outputs = panel.locator('.runtime-value').filter({ has: page.getByRole('heading', { name: '节点输出', exact: true }) });
  await outputs.getByText('查看完整 JSON', { exact: true }).click();
  await expect(outputs.locator('pre')).toContainText(/"winner"\s*:\s*"winner"/);
  expect(requests).toEqual([]);
});
