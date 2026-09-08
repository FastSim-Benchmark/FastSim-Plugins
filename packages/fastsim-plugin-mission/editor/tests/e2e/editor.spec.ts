import { test, expect } from '@playwright/test';
import { spawn } from 'node:child_process';
import type { ChildProcess } from 'node:child_process';
import { mkdtemp, readFile, writeFile, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { parse } from 'yaml';

let bridge: ChildProcess;
let root: string;
let bootstrap: { url: string; control: Record<string, unknown> };

test.beforeAll(async () => {
  root = await mkdtemp(join(tmpdir(), 'mission-editor-browser-'));
  bridge = spawn('conda', ['run', '--no-capture-output', '-n', 'isaac6', 'python', 'tests/e2e/bridge_fixture.py', root], { stdio: ['ignore', 'pipe', 'pipe'], detached: true });
  bootstrap = await new Promise((resolve, reject) => {
    let output = ''; let errors = '';
    const timer = setTimeout(() => reject(new Error(`Bridge startup timed out: ${errors}`)), 15_000);
    bridge.stdout!.on('data', (data: Buffer) => {
      output += data.toString();
      if (output.includes('\n')) { clearTimeout(timer); try { resolve(JSON.parse(output.trim())); } catch { reject(new Error('Bridge bootstrap was not valid JSON')); } }
    });
    bridge.stderr!.on('data', (data: Buffer) => { errors += data.toString(); });
    bridge.on('exit', code => { clearTimeout(timer); reject(new Error(`Bridge exited ${code}: ${errors}`)); });
  });
});

test.afterAll(async () => {
  if (bridge?.pid) {
    process.kill(-bridge.pid, 'SIGINT');
    await new Promise<void>(resolve => { if (bridge.exitCode !== null) resolve(); else bridge.once('exit', () => resolve()); });
  }
  if (root) await rm(root, { recursive: true, force: true });
});

test('canvas edits preserve comments, validate, save and survive reload', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', error => errors.push(error.message));
  page.on('console', message => { if (message.type() === 'error') errors.push(message.text()); });
  await page.goto(bootstrap.url);
  await expect(page.locator('.mission-node')).toHaveCount(5);
  await expect(page.locator('.palette-item small').filter({ hasText: /^action$/ })).toHaveCount(1);
  await expect(page.locator('.palette-item small').filter({ hasText: /^(motion|coordinated_motion)$/ })).toHaveCount(0);
  await expect(page.getByRole('button', { name: '定位执行节点', exact: true })).toBeDisabled();
  const curves = await page.locator('.react-flow__edge-path').evaluateAll(paths => paths.map(path => path.getAttribute('d')));
  expect(curves.length).toBeGreaterThan(0);
  expect(curves.every(path => path?.includes('C'))).toBe(true);
  await expect(page).not.toHaveURL(/token=/);
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
  await page.locator('.react-flow__node').filter({ has: page.locator('code', { hasText: /^start$/ }) }).click();
  await page.getByLabel('节点显示名称').fill('装配任务');
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  expect(parse(await page.getByLabel('完整 YAML').inputValue()).start.title).toBe('装配任务');
  await expect(page.getByLabel('完整 YAML')).toContainText('# Mission 蓝图');
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('YAML 已保存');
  const saved = await readFile(join(root, 'workspace', 'mission.yaml'), 'utf8');
  expect(parse(saved).start.title).toBe('装配任务');
  await page.reload();
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('已打开 mission.yaml');
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  await expect(page.getByLabel('完整 YAML')).toHaveValue(saved);
  expect(errors).toEqual([]);
  await page.getByRole('button', { name: '画布', exact: true }).click();
  await page.screenshot({ path: 'test-results/editor-canvas.png', fullPage: true });
});

test('external save conflicts retain local draft and require explicit merge', async ({ page }) => {
  const original = '# keep this comment\nschema: mission-blueprint/3\nname: conflict\nentry: done\ndone: {kind: success}\n';
  await writeFile(join(root, 'workspace', 'conflict.yaml'), original);
  await page.goto(bootstrap.url);
  await page.getByLabel('工作区相对路径').fill('conflict.yaml');
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('已打开 conflict.yaml');
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  const local = original.replace('name: conflict', 'name: local');
  await page.getByLabel('完整 YAML').fill(local);
  const external = original + '# external change\n';
  await writeFile(join(root, 'workspace', 'conflict.yaml'), external);
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('dialog', { name: '保存冲突' })).toBeVisible();
  await expect(page.getByLabel('待合并草稿')).toHaveValue(local);
  await expect(page.getByLabel('服务器当前版本')).toHaveValue(external);
  expect(await readFile(join(root, 'workspace', 'conflict.yaml'), 'utf8')).toBe(external);
  await page.getByLabel('待合并草稿').fill(local + '# external change\n');
  await page.getByRole('button', { name: '使用合并草稿', exact: true }).click();
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('YAML 已保存');
  expect(await readFile(join(root, 'workspace', 'conflict.yaml'), 'utf8')).toBe(local + '# external change\n');
});

test('node insertion, real control-flow wiring, layout and invalid draft diagnostics', async ({ page }) => {
  await page.goto(bootstrap.url);
  await page.getByLabel('工作区相对路径').fill('wired.yaml');
  await page.getByRole('button', { name: /成功.*success/ }).click();
  await expect(page.locator('.mission-node')).toHaveCount(6);
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  expect(parse(await page.getByLabel('完整 YAML').inputValue()).success.kind).toBe('success');
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.locator('.diagnostics')).toContainText('UNREACHABLE');
  await page.getByRole('button', { name: '画布', exact: true }).click();
  const source = page.getByLabel('done success', { exact: true });
  const target = page.getByLabel('success 输入', { exact: true });
  await source.dragTo(target);
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  expect(parse(await page.getByLabel('完整 YAML').inputValue()).done.next.success).toEqual(['success']);
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
  await page.getByRole('button', { name: '画布', exact: true }).click();
  await page.getByRole('button', { name: '整理布局', exact: true }).click();
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('YAML 已保存');
  const layout = JSON.parse(await readFile(join(root, 'workspace', 'wired.yaml.layout.json'), 'utf8'));
  expect(layout.schema).toBe('mission-blueprint-layout/1');
  expect(Object.keys(layout.graphs.root.positions)).toHaveLength(6);
});

test('first edited draft is protected when opening a file', async ({ page }) => {
  await page.goto(bootstrap.url);
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  const source = page.getByLabel('完整 YAML');
  await source.fill((await source.inputValue()) + '# unsaved work\n');
  page.once('dialog', dialog => dialog.dismiss());
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(source).toContainText('# unsaved work');
});

const evaluationDocument = `schema: mission-evaluation/1
metrics:
  joint_offset:
    kind: joint_error
    entity_id: robots.arm
    joint_id: joint.0
    target: 0.1
    unit: rad
    tolerance: 0.02
    score: {kind: linear, full_at: 0.0, zero_at: 0.1}
aggregate:
  weights: {joint_offset: 1.0}
  require_pass: [joint_offset]
  missing: error
`;

test('evaluation edits wrap a standalone blueprint, validate and persist in the same YAML', async ({ page }) => {
  const url = new URL(bootstrap.url);
  await page.addInitScript(token => sessionStorage.setItem('mission.editor.token', token), new URLSearchParams(url.hash.slice(1)).get('token')!);
  await page.goto(url.origin);
  await page.getByLabel('工作区相对路径').fill('evaluated.yaml');
  await page.locator('.react-flow__node').filter({ has: page.locator('code', { hasText: /^start$/ }) }).click();
  const pendingNode = (await page.getByLabel('节点 YAML').inputValue()) + '\n# pending node input\n';
  await page.getByLabel('节点 YAML').fill(pendingNode);
  await page.getByRole('button', { name: '评测配置', exact: true }).click();
  await page.getByLabel('评测配置 YAML').fill(evaluationDocument);
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('请先应用评测配置');
  await page.getByRole('button', { name: '画布', exact: true }).click();
  await page.getByRole('button', { name: '评测配置', exact: true }).click();
  await expect(page.getByLabel('评测配置 YAML')).toHaveValue(evaluationDocument);
  await page.getByRole('button', { name: '应用评测配置', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('评测配置已应用');
  await expect(page.getByLabel('节点 YAML')).toHaveValue(pendingNode);
  await page.getByRole('button', { name: '应用节点参数', exact: true }).click();
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('1 个评测指标');
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('YAML 已保存');
  const saved = await readFile(join(root, 'workspace', 'evaluated.yaml'), 'utf8');
  expect(saved).toContain('# Mission 蓝图');
  expect(parse(saved).behavior.task.schema).toBe('mission-blueprint/3');
  expect(parse(saved).evaluation).toEqual(parse(evaluationDocument));
  await page.reload();
  await page.getByLabel('工作区相对路径').fill('evaluated.yaml');
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('已打开 evaluated.yaml');
  await page.getByRole('button', { name: '评测配置', exact: true }).click();
  expect(parse(await page.getByLabel('评测配置 YAML').inputValue())).toEqual(parse(evaluationDocument));
  await page.getByRole('button', { name: '移除评测配置', exact: true }).click();
  await expect(page.getByLabel('评测配置 YAML')).toHaveValue('');
  await page.getByTitle('撤销', { exact: true }).click();
  await expect.poll(async () => parse(await page.getByLabel('评测配置 YAML').inputValue())).toEqual(parse(evaluationDocument));
});

test('evaluation rejects ambiguous scalar input and opening another file clears pending metric input', async ({ page }) => {
  const url = new URL(bootstrap.url);
  await page.addInitScript(token => sessionStorage.setItem('mission.editor.token', token), new URLSearchParams(url.hash.slice(1)).get('token')!);
  await page.goto(url.origin);
  await page.getByRole('button', { name: '评测配置', exact: true }).click();
  await page.getByLabel('评测配置 YAML').fill(evaluationDocument.replace('target: 0.1', 'target: 010'));
  await page.getByRole('button', { name: '应用评测配置', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('010');
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  expect(parse(await page.getByLabel('完整 YAML').inputValue()).evaluation).toBeUndefined();
  const clean = 'schema: mission-blueprint/3\nname: clean\nentry: done\ndone: {kind: success}\n';
  await writeFile(join(root, 'workspace', 'without-evaluation.yaml'), clean);
  await page.getByLabel('工作区相对路径').fill('without-evaluation.yaml');
  page.once('dialog', dialog => dialog.accept());
  await page.getByRole('button', { name: '打开', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('已打开 without-evaluation.yaml');
  await page.getByRole('button', { name: '评测配置', exact: true }).click();
  await expect(page.getByLabel('评测配置 YAML')).toHaveValue('');
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('0 个评测指标');
});

test('graphical subgraph creation, calls, member ordering and guarded deletion use the same YAML', async ({ page }) => {
  const url = new URL(bootstrap.url);
  await page.addInitScript(token => sessionStorage.setItem('mission.editor.token', token), new URLSearchParams(url.hash.slice(1)).get('token')!);
  await page.goto(url.origin);
  await page.getByLabel('工作区相对路径').fill('subgraphs.yaml');
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  await page.getByLabel('完整 YAML').fill('# preserved workflow\nschema: mission-blueprint/3\nname: scopes\nentry: main\nmain: {kind: sequence, children: [done]}\ndone: {kind: success}\n');
  await page.getByRole('button', { name: '＋ 子图', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: '新建子图', exact: true });
  await dialog.getByLabel('子图名称').fill('root');
  await dialog.getByRole('button', { name: '创建子图', exact: true }).click();
  await expect(dialog).not.toBeVisible();
  await expect(page.locator('.mission-node')).toHaveCount(1);
  await page.getByRole('button', { name: '主蓝图', exact: true }).click();
  await page.getByRole('button', { name: /子图调用.*subgraph/ }).click();
  await page.getByLabel('调用子图', { exact: true }).selectOption('root');
  await page.getByLabel('main children', { exact: true }).dragTo(page.getByLabel('subgraph 输入', { exact: true }));
  await page.locator('.react-flow__node').filter({ has: page.locator('code', { hasText: /^main$/ }) }).click();
  await page.getByLabel('上移 subgraph', { exact: true }).click();
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  expect(parse(await page.getByLabel('完整 YAML').inputValue()).main.children).toEqual(['subgraph', 'done']);
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
  await page.getByRole('button', { name: '画布', exact: true }).click();
  await page.getByRole('button', { name: 'root', exact: true }).click();
  await page.getByRole('button', { name: '删除子图', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('SUBGRAPH_REFERENCED');
  await expect(page.getByRole('button', { name: 'root', exact: true })).toBeVisible();
  await page.getByRole('button', { name: '主蓝图', exact: true }).click();
  await page.locator('.react-flow__node').filter({ has: page.locator('code', { hasText: /^subgraph$/ }) }).click();
  await page.getByRole('button', { name: '删除节点', exact: true }).click();
  await page.getByRole('button', { name: 'root', exact: true }).click();
  await page.getByRole('button', { name: '删除子图', exact: true }).click();
  await expect(page.getByRole('button', { name: 'root', exact: true })).not.toBeVisible();
  await page.getByTitle('撤销', { exact: true }).click();
  await expect(page.getByRole('button', { name: 'root', exact: true })).toBeVisible();
  await page.getByRole('button', { name: '保存 YAML', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('YAML 已保存');
  const saved = await readFile(join(root, 'workspace', 'subgraphs.yaml'), 'utf8');
  expect(saved).toContain('# preserved workflow');
  expect(parse(saved).subgraphs.root.entry).toBe('done');
  expect(parse(saved).main.children).toEqual(['done']);
});


test('checkpoint inspector puts the budget on restore and keeps explicit return edges', async ({ page }) => {
  await page.goto(bootstrap.url);
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  await page.getByLabel('完整 YAML').fill(`schema: mission-blueprint/3
name: recovery-editor
entry: save
save:
  kind: checkpoint
  operation: save
  checkpoint: before_action
  next: {success: [restore]}
restore:
  kind: checkpoint
  operation: restore
  checkpoint: before_action
  max_restores: 3
  next: {success: [restore], exhausted: [done]}
done: {kind: success}
`);
  await page.getByRole('button', { name: '画布', exact: true }).click();
  await page.locator('.react-flow__node').filter({ has: page.locator('code', { hasText: /^restore$/ }) }).click();
  await expect(page.getByLabel('检查点操作')).toHaveValue('restore');
  await expect(page.getByLabel('参数 max_restores')).toHaveValue('3');
  await page.getByLabel('参数 max_restores').fill('2');
  await page.getByRole('button', { name: '✓ 校验', exact: true }).click();
  await expect(page.getByRole('status')).toContainText('离线校验通过');
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  const task = parse(await page.getByLabel('完整 YAML').inputValue());
  expect(task.restore.max_restores).toBe(2);
  expect(task.restore.next).toEqual({success: ['restore'], exhausted: ['done']});
  expect(task.save.max_restores).toBeUndefined();
  await page.getByRole('button', { name: '画布', exact: true }).click();
  await page.getByLabel('检查点操作').selectOption('save');
  await expect(page.getByLabel('参数 max_restores')).toHaveCount(0);
  await page.getByRole('button', { name: 'YAML', exact: true }).click();
  expect(parse(await page.getByLabel('完整 YAML').inputValue()).restore.next.exhausted).toBeUndefined();
});
