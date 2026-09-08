import { test, expect } from '@playwright/test';
import { spawn } from 'node:child_process';
import type { ChildProcess } from 'node:child_process';
import { mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { parse } from 'yaml';

let bridge: ChildProcess;
let root: string;
let bootstrap: { url: string };

test.beforeAll(async () => {
  root = await mkdtemp(join(tmpdir(), 'mission-v2-browser-'));
  bridge = spawn('conda', ['run', '--no-capture-output', '-n', 'isaac6', 'python', 'tests/e2e/bridge_fixture.py', root], { stdio: ['ignore', 'pipe', 'pipe'], detached: true });
  bootstrap = await new Promise((resolve, reject) => {
    let output = '', errors = '';
    const timer = setTimeout(() => reject(new Error(`Bridge startup timed out: ${errors}`)), 15_000);
    bridge.stdout!.on('data', (data: Buffer) => { output += data.toString(); if (output.includes('\n')) { clearTimeout(timer); try { resolve(JSON.parse(output.trim())); } catch { reject(new Error('Invalid bootstrap')); } } });
    bridge.stderr!.on('data', (data: Buffer) => { errors += data.toString(); });
    bridge.on('exit', code => { clearTimeout(timer); reject(new Error(`Bridge exited ${code}: ${errors}`)); });
  });
});

test.afterAll(async () => {
  if (bridge?.pid && bridge.exitCode === null) {
    process.kill(-bridge.pid, 'SIGINT');
    await new Promise<void>(resolve => bridge.once('exit', () => resolve()));
  }
  if (root) await rm(root, { recursive: true, force: true });
});

test.beforeEach(async ({ page }) => {
  const url = new URL(bootstrap.url);
  await page.addInitScript(token => sessionStorage.setItem('mission.editor.token', token), new URLSearchParams(url.hash.slice(1)).get('token')!);
  await page.goto(url.origin);
});

const node = (page: import('@playwright/test').Page, id: string) => page.locator('.react-flow__node').filter({ has: page.locator('code', { hasText: new RegExp(`^${id}$`) }) });

test('flat graph multi-edge editing creates parallel branches and named join slots through the real compiler', async ({ page }) => {
  await page.getByRole('button', { name: '新建蓝图', exact: true }).click();
  await page.getByLabel('工作区相对路径').fill('unified.yaml');
  await expect(page.locator('.mission-node')).toHaveCount(5);
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
  await expect(page.getByLabel('start success', { exact: true })).toBeVisible();
  await expect(page.getByLabel('join 输入 left', { exact: true })).toBeVisible();
  await page.getByRole('button', { name: /成功.*success/ }).click();
  await node(page, 'start').click();
  await page.getByLabel('连接目标').selectOption('success');
  await page.getByRole('button', { name: '添加连线', exact: true }).click();
  await node(page, 'join').click();
  await page.getByLabel('新输入槽').fill('success');
  await page.getByRole('button', { name: '添加输入槽', exact: true }).click();
  await page.getByLabel('汇合规则').selectOption('or');
  await node(page, 'success').click();
  await page.getByLabel('连接目标').selectOption('join');
  await page.getByLabel('连接输入槽').selectOption('success');
  await page.getByRole('button', { name: '添加连线', exact: true }).click();
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  const source = await page.getByLabel('完整 YAML').inputValue(), authored = parse(source);
  expect(authored.schema).toBe('mission-blueprint/3');
  expect(authored.start.next.success).toHaveLength(3);
  expect(authored.join.inputs).toEqual(['left', 'right', 'success']);
  expect(authored.join.mode).toBe('or');
  expect(source).toContain('统一执行图');
  await page.getByRole('button', { name: '画布', exact: true }).click();
  await page.getByRole('button', { name: '整理布局', exact: true }).click();
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('YAML 已保存');
  expect(await readFile(join(root, 'workspace', 'unified.yaml'), 'utf8')).toBe(source);
  await page.reload();
  await page.getByLabel('工作区相对路径').fill('unified.yaml');
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('已打开 unified.yaml');
  await expect(page.locator('.mission-node')).toHaveCount(6);
  await page.screenshot({ path: 'test-results/unified-canvas.png', fullPage: true });
});

const pure = `scenario:
  evaluation:
    schema: mission-evaluation/2
    metrics:
      position:
        kind: joint_error
        entity_id: robots.arm
        joint_id: joint.0
        target: 0.1
        unit: rad
        tolerance: 0.02
      speed:
        kind: linear_speed
        entity_id: robots.arm
        tolerance: 0.05
  behavior:
    task:
      schema: mission-blueprint/3
      name: pure-evaluation
      entry: a
      a:
        kind: evaluation
        metric_id: position
        mode: check
        next:
          success:
          - b
          - c
      b: # keep branch B
        kind: evaluation
        metric_id: position
        mode: check
      c: # keep branch C
        kind: evaluation
        metric_id: speed
        mode: check
`;

test('independent Evaluation/2 catalog, check/await modes, automatic join and lifecycle edits persist together', async ({ page }) => {
  await writeFile(join(root, 'workspace', 'pure.yaml'), pure);
  await page.getByLabel('工作区相对路径').fill('pure.yaml');
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('已打开 pure.yaml');
  await node(page, 'a').click();
  await page.getByRole('button', { name: '添加 AND 汇合', exact: true }).click();
  await node(page, 'b').click();
  await page.getByLabel('检测模式').selectOption('await');
  await page.getByText('启动与截止关系', { exact: true }).click();
  await page.getByLabel('截止节点').selectOption('c');
  await node(page, 'c').click();
  await page.getByLabel('等待就绪 b').check();
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
  await page.getByRole('button', { name: '评测配置', exact: true }).click();
  const evaluation = parse(await page.getByLabel('评测配置 YAML').inputValue());
  expect(evaluation.schema).toBe('mission-evaluation/2');
  expect(evaluation.report).toBeUndefined();
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  const source = await page.getByLabel('完整 YAML').inputValue();
  const authored = parse(source).scenario;
  expect(authored.behavior.task.b).toMatchObject({ kind: 'evaluation', mode: 'await', timeout_s: 5, stop_when: { node: 'c', event: 'settled', boundary: 'logical_completion' } });
  expect(authored.behavior.task.c.ready_after).toEqual(['b']);
  expect(authored.behavior.task.join.fork).toEqual({ node: 'a', port: 'success' });
  expect(source).toContain('# keep branch B');
  expect(source).toContain('# keep branch C');
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('YAML 已保存');
});

test('flat graph rejected ownership and physical cutoff remain editable drafts with diagnostics', async ({ page }) => {
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  await page.getByLabel('完整 YAML').fill(pure.replace('mode: check', 'mode: maintain\n        stop_when: {node: c, event: settled, boundary: physical_tick}'));
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.locator('.diagnostics')).toContainText('physical');
  expect(await page.getByLabel('完整 YAML').inputValue()).toContain('physical_tick');
  await page.getByLabel('完整 YAML').fill(pure);
  await page.getByRole('button', { name: '画布', exact: true }).click();
  await node(page, 'b').click();
  await page.getByLabel('连接目标').selectOption('a');
  await page.getByRole('button', { name: '添加连线', exact: true }).click();
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.locator('.diagnostics')).toContainText('CYCLE_SCOPE_INVALID');
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  const draft = await page.getByLabel('完整 YAML').inputValue();
  expect(parse(draft).scenario.behavior.task.b.next).toEqual({ success: ['a'] });
  expect(draft).toContain('# keep branch B');
});
