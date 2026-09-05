import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import test from 'node:test';
import { RuntimeClient, RuntimeRequestError, parseConnectionEvent, parseIdentity, validateSocketPath } from '../src/runtime/client.ts';
import type { ControlIdentity, RuntimeConnection, ValueReference } from '../src/runtime/types.ts';

const identity: ControlIdentity = {
  run_id: 'run-one', plugin_instance: 'mission', plan_digest: 'a'.repeat(64),
  blueprint_digest: 'b'.repeat(64), execution_id: 'execution-one',
};
const connection: RuntimeConnection = { identity, socket: 'execution-one/control.sock', socketPath: '/runs/execution-one/control.sock' };
const inline = { representation: 'inline', value: {} };

function snapshot() {
  return { identity, revision: 5, generation: null, state: 'paused', paused_dispatch: true,
    total: 1, offset: 0, next_offset: 1, has_more: false,
    nodes: [{ invocation_id: 'node-1', parent_invocation_id: null, node_id: 'move', node_key: 'move', kind: 'motion', state: 'ready' }],
    inputs: { representation: 'inline', value: { flag: false, count: 0, absent: null } },
    breakpoints: { representation: 'inline', value: [] }, resources: inline, result: null, evaluation: null };
}

function response(result: unknown, status = 200): Response {
  return new Response(JSON.stringify(status === 200 ? { ok: true, result } : { ok: false, error: result }), {
    status, headers: { 'Content-Type': 'application/json' },
  });
}

function errorCode(code: string, uncertain?: boolean) {
  return (error: unknown) => error instanceof RuntimeRequestError && error.code === code
    && (uncertain === undefined || error.uncertain === uncertain);
}

test('控制事件只保留完整冻结身份，支持原始payload', () => {
  const result = parseConnectionEvent(JSON.stringify({ topic: 'mission.blueprint.control', payload: { identity, socket_path: connection.socketPath } }));
  assert.deepEqual(result, { identity, socketPath: connection.socketPath });
  assert.ok(Object.isFrozen(result.identity));
  assert.throws(() => parseIdentity({ ...identity, run_id: '' }), errorCode('INVALID_RESPONSE'));
  assert.throws(() => parseIdentity({ ...identity, blueprint_digest: 'wrong' }), errorCode('INVALID_RESPONSE'));
  assert.throws(() => parseIdentity({ ...identity, extra: 'not allowed' }), errorCode('INVALID_RESPONSE'));
  assert.throws(() => parseConnectionEvent('['), errorCode('EVENT_INVALID'));
});

test('socket必须是有界的runs相对路径', () => {
  assert.equal(validateSocketPath(' 执行一/control.sock '), '执行一/control.sock');
  for (const value of ['/run/socket', '../socket', 'run/../socket', 'run//socket', 'run/./socket', 'run\\socket', 'run/\u0000socket']) {
    assert.throws(() => validateSocketPath(value), errorCode('PATH_FORBIDDEN'));
  }
});

test('真实HTTP封装仅发送同源地址、Bearer和桥接五字段', async () => {
  const calls: { url: string; options: RequestInit }[] = [];
  const client = new RuntimeClient('local-token', connection, { fetch: async (url, options) => {
    calls.push({ url: String(url), options: options! }); return response(snapshot());
  } });
  const result = await client.snapshot();
  assert.equal(calls.length, 1);
  assert.equal(calls[0].url, '/api/control');
  assert.equal(new Headers(calls[0].options.headers).get('Authorization'), 'Bearer local-token');
  const body = JSON.parse(String(calls[0].options.body));
  assert.deepEqual(Object.keys(body).sort(), ['identity', 'method', 'params', 'request_id', 'socket']);
  assert.equal(body.socket, connection.socket);
  assert.equal(body.method, 'snapshot');
  assert.deepEqual(body.params, { offset: 0, limit: 100 });
  assert.equal(result.generation, null);
  assert.equal(result.evaluation, null);
  assert.deepEqual(result.inputs, { representation: 'inline', value: { flag: false, count: 0, absent: null } });
});

test('五种身份字段任意变化都拒绝快照', async () => {
  for (const key of Object.keys(identity) as (keyof ControlIdentity)[]) {
    const changed = { ...identity, [key]: key.endsWith('_digest') ? 'c'.repeat(64) : 'another' };
    const client = new RuntimeClient('token', connection, { fetch: async () => response({ ...snapshot(), identity: changed }) });
    await assert.rejects(client.snapshot(), errorCode('IDENTITY_MISMATCH'));
  }
});

test('自适应快照短页保留服务端offset，不虚构整页', async () => {
  const page = { ...snapshot(), offset: 17, next_offset: 18, total: 100, has_more: true };
  const client = new RuntimeClient('token', connection, { fetch: async () => response(page) });
  assert.equal((await client.snapshot(17)).next_offset, 18);
  const broken = new RuntimeClient('token', connection, { fetch: async () => response({ ...page, next_offset: 117 }) });
  await assert.rejects(broken.snapshot(17), errorCode('INVALID_RESPONSE'));
});

test('事件必须按完整execution身份和cursor前进', async () => {
  const page = { revision: 6, cursor: 5, has_more: true, events: [{ sequence: 5, kind: 'node.created', execution_id: identity.execution_id }] };
  const client = new RuntimeClient('token', connection, { fetch: async () => response(page) });
  assert.equal((await client.events(4)).events[0].sequence, 5);
  for (const bad of [
    { ...page, events: [{ ...page.events[0], execution_id: 'other' }] },
    { ...page, cursor: 4, events: [] },
    { ...page, events: [{ ...page.events[0], sequence: 4 }] },
  ]) {
    const broken = new RuntimeClient('token', connection, { fetch: async () => response(bad) });
    await assert.rejects(broken.events(4), errorCode('INVALID_RESPONSE'));
  }
});

test('revision冲突明确拒绝且不自动重发', async () => {
  let calls = 0;
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    calls += 1;
    const body = JSON.parse(String(options?.body));
    assert.deepEqual(body.params, { command_id: 'command-1', expected_revision: 5, kind: 'pause_dispatch', args: {} });
    return response({ code: 'REVISION_CONFLICT', message: 'changed' }, 409);
  } });
  await assert.rejects(client.command('command-1', 5, 'pause_dispatch', {}), errorCode('REVISION_CONFLICT', false));
  assert.equal(calls, 1);
});

test('pending与传输失败保留命令结果未知语义', async () => {
  const client = new RuntimeClient('token', connection, { fetch: async () => response({ code: 'COMMAND_PENDING', details: { command_id: 'command-1', outcome: 'pending' } }, 502) });
  await assert.rejects(client.command('command-1', 5, 'pause_dispatch', {}), (error: unknown) => errorCode('COMMAND_PENDING', true)(error)
    && (error as RuntimeRequestError).details.command_id === 'command-1');
  const offline = new RuntimeClient('token', connection, { fetch: async () => { throw new TypeError('network'); } });
  await assert.rejects(offline.command('command-2', 5, 'resume_dispatch', {}), errorCode('CONNECTION_LOST', true));
  const empty = new RuntimeClient('token', connection, { fetch: async () => new Response('', { status: 503 }) });
  await assert.rejects(empty.command('command-3', 5, 'cancel_scope', {}), errorCode('HTTP_RESPONSE_INVALID', true));
});

test('查询收据只查询原command_id且accepted不被改成completed', async () => {
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    const body = JSON.parse(String(options?.body));
    assert.equal(body.method, 'command_status');
    assert.deepEqual(body.params, { command_id: 'command-1' });
    return response({ command_id: 'command-1', status: 'accepted', revision: 6, state: 'pausing' });
  } });
  assert.deepEqual(await client.commandStatus('command-1'), { command_id: 'command-1', status: 'accepted', revision: 6, state: 'pausing' });
});

test('关闭连接使迟到响应失效，不发送取消命令', async () => {
  let resolve!: (response: Response) => void;
  const calls: string[] = [];
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    calls.push(JSON.parse(String(options?.body)).method);
    return await new Promise<Response>((done) => { resolve = done; });
  } });
  const pending = client.command('command-1', 5, 'pause_dispatch', {});
  client.close();
  resolve(response({ command_id: 'command-1', status: 'accepted', revision: 6, state: 'paused' }));
  await assert.rejects(pending, errorCode('CLIENT_ABORTED', true));
  assert.deepEqual(calls, ['command']);
});

function valueFixture(value: unknown) {
  const bytes = Buffer.from(JSON.stringify(value), 'utf8');
  const digest = createHash('sha256').update(bytes).digest('hex');
  const reference: ValueReference = { representation: 'reference', value_id: `outputs/${digest}`, sha256: digest, byte_size: bytes.length };
  return { bytes, reference };
}

test('完整值以UTF8字节分片并验证摘要，保留false和null', async () => {
  const expected = { text: '机器人🦾'.repeat(7000), score: null, passed: false };
  const { bytes, reference } = valueFixture(expected);
  const offsets: number[] = [];
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    const request = JSON.parse(String(options?.body));
    const { offset, limit, content_digest } = request.params;
    assert.equal(request.method, 'value');
    assert.equal(limit, 32768);
    assert.equal(content_digest, reference.sha256);
    assert.ok(!Object.hasOwn(request.params, 'expected_revision'));
    offsets.push(offset);
    const chunk = bytes.subarray(offset, offset + limit);
    return response({ value_id: reference.value_id, revision: offsets.length, sha256: reference.sha256,
      encoding: 'base64', media_type: 'application/json; charset=utf-8', total_bytes: bytes.length,
      offset, next_offset: offset + chunk.length, has_more: offset + chunk.length < bytes.length, data: chunk.toString('base64') });
  } });
  const result = await client.loadValue(reference);
  assert.deepEqual(result.value, expected);
  assert.equal(result.sha256, reference.sha256);
  assert.ok(offsets.length >= 3);
  assert.deepEqual(offsets, offsets.map((_, index) => index * 32768));
});

test('值内容摘要不符时不返回伪完整结果', async () => {
  const { bytes, reference } = valueFixture({ value: 1 });
  const corrupt = Buffer.from(bytes);
  corrupt[corrupt.indexOf('1')] = '2'.charCodeAt(0);
  const client = new RuntimeClient('token', connection, { fetch: async () => response({
    value_id: reference.value_id, sha256: reference.sha256, encoding: 'base64', total_bytes: bytes.length,
    offset: 0, next_offset: bytes.length, has_more: false, data: corrupt.toString('base64'),
  }) });
  await assert.rejects(client.loadValue(reference), errorCode('VALUE_DIGEST_MISMATCH'));
});

test('值分页身份变化或零进展被拒绝', async () => {
  const { reference } = valueFixture({ text: 'something' });
  for (const overrides of [{ value_id: 'different' }, { next_offset: 0 }]) {
    const client = new RuntimeClient('token', connection, { fetch: async () => response({
      value_id: reference.value_id, sha256: reference.sha256, encoding: 'base64', total_bytes: reference.byte_size,
      offset: 0, next_offset: 0, has_more: true, data: '', ...overrides,
    }) });
    await assert.rejects(client.loadValue(reference), errorCode('INVALID_RESPONSE'));
  }
});

test('非有限JSON数值不能变成缺失值或有效评测', async () => {
  const client = new RuntimeClient('token', connection, { fetch: async () => new Response('{"ok":true,"result":{"value":1e999}}') });
  await assert.rejects(client.request('snapshot', {}), errorCode('INVALID_RESPONSE'));
});

function snapshotPage(total: number, offset: number, revision = 5, pageSize = 100) {
  const count = Math.min(pageSize, Math.max(0, total - offset));
  return { ...snapshot(), total, offset, next_offset: offset + count, has_more: offset + count < total, revision,
    nodes: Array.from({ length: count }, (_, index) => ({ invocation_id: `node-${offset + index}`,
      parent_invocation_id: offset + index === 0 ? null : 'node-0', node_id: `work-${offset + index}`,
      node_key: `work-${offset + index}`, kind: 'success', state: revision === 5 ? 'ready' : 'succeeded' })) };
}

test('超过100个实例按首个revision读完全部自适应页面，返回完整快照', async () => {
  const requests: { offset: number; expected_revision?: number }[] = [];
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    const request = JSON.parse(String(options?.body));
    assert.equal(request.method, 'snapshot');
    requests.push(request.params);
    return response(snapshotPage(237, request.params.offset, 5, 71));
  } });
  const complete = await client.completeSnapshot();
  assert.deepEqual(requests.map(item => [item.offset, item.expected_revision]), [[0, undefined], [71, 5], [142, 5], [213, 5]]);
  assert.equal(complete.nodes.length, 237);
  assert.equal(new Set(complete.nodes.map(node => node.invocation_id)).size, 237);
  assert.deepEqual([complete.offset, complete.next_offset, complete.has_more], [0, 237, false]);
});

test('版本变化只重启只读分页，丢弃此前页面，不返回混合节点', async () => {
  const requests: { offset: number; expected_revision?: number }[] = [];
  let changed = false;
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    const request = JSON.parse(String(options?.body));
    assert.equal(request.method, 'snapshot'); requests.push(request.params);
    if (request.params.offset === 100 && !changed) { changed = true; return response({ code: 'SNAPSHOT_CHANGED' }, 409); }
    return response(snapshotPage(201, request.params.offset, changed ? 8 : 5));
  } });
  const complete = await client.completeSnapshot();
  assert.deepEqual(requests.map(item => [item.offset, item.expected_revision]), [[0, undefined], [100, 5], [0, undefined], [100, 8], [200, 8]]);
  assert.equal(complete.revision, 8);
  assert.ok(complete.nodes.every(node => node.state === 'succeeded'));
});

test('服务端未显式拒绝却返回不同revision时仍重新读取全部页面', async () => {
  let calls = 0;
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    const { params } = JSON.parse(String(options?.body)); calls += 1;
    return response(snapshotPage(101, params.offset, calls === 1 ? 5 : 6));
  } });
  const complete = await client.completeSnapshot();
  assert.equal(calls, 4);
  assert.equal(complete.revision, 6);
  assert.ok(complete.nodes.every(node => node.state === 'succeeded'));
});

test('持续变化最多重启两次并保留可用于暂停的真实首页', async () => {
  let calls = 0;
  const heads: number[] = [];
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    const { method, params } = JSON.parse(String(options?.body));
    assert.equal(method, 'snapshot'); calls += 1;
    return params.offset === 0 ? response(snapshotPage(101, 0, calls)) : response({ code: 'SNAPSHOT_CHANGED' }, 409);
  } });
  await assert.rejects(client.completeSnapshot({ onHead: head => heads.push(head.revision) }), errorCode('SNAPSHOT_UNSTABLE'));
  assert.equal(calls, 6);
  assert.deepEqual(heads, [1, 3, 5]);
});

test('实例数、累计字节与预算配置边界明确拒绝且不返回部分结果', async () => {
  for (const [page, options, code] of [
    [snapshotPage(100_001, 0), {}, 'SNAPSHOT_BUDGET_EXCEEDED'],
    [snapshotPage(2, 0), { maxNodes: 1 }, 'SNAPSHOT_BUDGET_EXCEEDED'],
    [snapshotPage(1, 0), { maxBytes: 10 }, 'SNAPSHOT_BUDGET_EXCEEDED'],
    [snapshotPage(1, 0), { maxNodes: 100_001 }, 'SNAPSHOT_LIMIT_INVALID'],
    [snapshotPage(1, 0), { timeoutMs: 0 }, 'SNAPSHOT_LIMIT_INVALID'],
    [snapshotPage(1, 0), { maxRestarts: 3 }, 'SNAPSHOT_LIMIT_INVALID'],
  ] as const) {
    const client = new RuntimeClient('token', connection, { fetch: async () => response(page) });
    await assert.rejects(client.completeSnapshot(options), errorCode(code));
  }
});

test('同revision元数据冲突、重复实例和缺失父实例都fail closed', async () => {
  for (const mutation of [
    (page: ReturnType<typeof snapshotPage>) => ({ ...page, state: 'failed' }),
    (page: ReturnType<typeof snapshotPage>) => ({ ...page, nodes: [{ ...page.nodes[0], invocation_id: 'node-0' }] }),
    (page: ReturnType<typeof snapshotPage>) => ({ ...page, nodes: [{ ...page.nodes[0], parent_invocation_id: 'missing-parent' }] }),
  ]) {
    const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
      const { params } = JSON.parse(String(options?.body));
      const page = snapshotPage(101, params.offset);
      return response(params.offset === 0 ? page : mutation(page));
    } });
    await assert.rejects(client.completeSnapshot(), errorCode('INVALID_RESPONSE'));
  }
});

test('完整快照总时限中止阻塞页面，不依赖任意sleep', async context => {
  context.mock.timers.enable({ apis: ['setTimeout'] });
  let started!: () => void;
  const ready = new Promise<void>(resolve => { started = resolve; });
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    started();
    return await new Promise<Response>((_resolve, reject) => {
      options?.signal?.addEventListener('abort', () => reject(new DOMException('aborted', 'AbortError')), { once: true });
    });
  } });
  const pending = client.completeSnapshot({ timeoutMs: 50 });
  await ready;
  const rejected = assert.rejects(pending, errorCode('SNAPSHOT_TIMEOUT'));
  context.mock.timers.tick(50);
  await rejected;
});

test('断线后迟到的后续页面不能发布完整快照', async () => {
  let started!: () => void;
  let finish!: (response: Response) => void;
  const ready = new Promise<void>(resolve => { started = resolve; });
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    const { params } = JSON.parse(String(options?.body));
    if (params.offset === 0) return response(snapshotPage(101, 0));
    started(); return await new Promise<Response>(resolve => { finish = resolve; });
  } });
  const pending = client.completeSnapshot();
  await ready; client.close(); finish(response(snapshotPage(101, 100)));
  await assert.rejects(pending, errorCode('CLIENT_ABORTED'));
});

test('事件淘汰先完整重建，再提供可安全提交的新游标', async () => {
  const requests: { method: string; params: Record<string, number> }[] = [];
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    const request = JSON.parse(String(options?.body)); requests.push(request);
    return request.method === 'events' ? response({ code: 'CURSOR_EVICTED' }, 502)
      : response(snapshotPage(201, request.params.offset, 500));
  } });
  const update = await client.eventsOrSnapshot(3);
  assert.equal(update.kind, 'rebuild');
  if (update.kind !== 'rebuild') throw new Error('Expected rebuild');
  assert.equal(update.cursor, 500);
  assert.equal(update.snapshot.nodes.length, 201);
  assert.equal(update.snapshot.has_more, false);
  assert.deepEqual(requests.map(item => [item.method, item.params.after ?? item.params.offset]), [['events', 3], ['snapshot', 0], ['snapshot', 100], ['snapshot', 200]]);
});

test('淘汰后的重建失败不提供新游标，普通事件读取不额外读快照', async () => {
  let cursor = 3;
  const client = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    const { method, params } = JSON.parse(String(options?.body));
    if (method === 'events') return response({ code: 'CURSOR_EVICTED' }, 502);
    return params.offset === 0 ? response(snapshotPage(101, 0)) : response({ code: 'SNAPSHOT_CHANGED' }, 409);
  } });
  await assert.rejects(async () => {
    const update = await client.eventsOrSnapshot(cursor);
    if (update.kind === 'rebuild') cursor = update.cursor;
  }, errorCode('SNAPSHOT_UNSTABLE'));
  assert.equal(cursor, 3);
  const ordinary = new RuntimeClient('token', connection, { fetch: async (_url, options) => {
    assert.equal(JSON.parse(String(options?.body)).method, 'events');
    return response({ revision: 3, cursor: 3, has_more: false, events: [] });
  } });
  assert.equal((await ordinary.eventsOrSnapshot(3)).kind, 'events');
});
