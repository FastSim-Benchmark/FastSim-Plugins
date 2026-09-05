import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import test from 'node:test';
import {
  ARTIFACT_LIMITS, parseArtifactPublication, parseExecutionArtifact,
} from '../src/runtime/artifact.ts';
import { RuntimeRequestError } from '../src/runtime/client.ts';
import type { ControlIdentity, ValueReference } from '../src/runtime/types.ts';

const identity: ControlIdentity = {
  run_id: 'run-one', plugin_instance: 'mission', plan_digest: 'a'.repeat(64),
  blueprint_digest: 'b'.repeat(64), execution_id: 'execution-one',
};
const encoder = new TextEncoder();
const hash = (value: string | Uint8Array) => createHash('sha256').update(value).digest('hex');
const encode = (value: unknown) => encoder.encode(JSON.stringify(value));
const valueId = 'execution/result/' + 'c'.repeat(64);
function ref(text = '{}', representation: 'inline' | 'reference' = 'reference') {
  return { representation, value_id: valueId, sha256: hash(text), byte_size: encoder.encode(text).length,
    ...(representation === 'inline' ? { value: JSON.parse(text) } : {}) };
}
function fixture() {
  const reference = ref();
  return {
    schema: 'mission-execution/1', identity, blueprint_digest: identity.blueprint_digest,
    state: 'succeeded', mission_outcome: 'succeeded', generation: 1, revision: 2,
    inputs: reference, result: reference, evaluation: reference,
    nodes: [{ invocation_id: 'node-1', parent_invocation_id: null, node_id: 'done', node_key: 'done',
      kind: 'succeed', state: 'succeeded', outputs: reference, started_monotonic_s: 0, finished_monotonic_s: 1 }],
    values: { [valueId]: {} },
    events: { first_sequence: 1, last_sequence: 2, complete: true, records: [
      { sequence: 1, kind: 'node.state', execution_id: identity.execution_id, outputs: reference },
      { sequence: 2, kind: 'execution.completed', execution_id: identity.execution_id, outputs: reference },
    ] },
    resources: { held: {}, waiting: [] }, blueprint_definition: { schema: 'mission-blueprint/1' },
    evaluation_definition: null, authored_inputs: {}, terminal_error: null,
  };
}
function rawValue(text: string, inline = false): Uint8Array {
  const document = fixture();
  const reference = ref(text, inline ? 'inline' : 'reference');
  document.inputs = reference;
  document.result = reference;
  document.evaluation = reference;
  document.nodes[0].outputs = reference;
  document.events.records.forEach((event) => { event.outputs = reference; });
  // Simulate Python's writer: each fragment keeps its exact numeric spelling.
  const marker = '__ORIGINAL_VALUE__';
  const serialized = JSON.stringify(document, (key, value) =>
    key === valueId || (inline && key === 'value') ? marker : value);
  return encoder.encode(serialized.replaceAll(JSON.stringify(marker), text));
}
const code = (expected: string) => (error: unknown) =>
  error instanceof RuntimeRequestError && error.code === expected;
async function rejects(document: unknown, expected: string) {
  await assert.rejects(parseExecutionArtifact(encode(document)), code(expected));
}

test('历史报告提供可clone的只读metadata和按需校验值，不暴露values目录', async () => {
  const bytes = encode(fixture());
  const loaded = await parseExecutionArtifact(bytes);
  assert.equal(loaded.metadata.verification, 'unverified');
  assert.equal(loaded.metadata.sha256, hash(bytes));
  assert.equal(loaded.metadata.byte_size, bytes.length);
  assert.equal(loaded.metadata.state, 'succeeded');
  assert.equal(loaded.metadata.mission_outcome, 'succeeded');
  assert.equal(loaded.metadata.generation, 1);
  assert.equal(loaded.metadata.nodes.length, 1);
  assert.equal(loaded.metadata.events.records.length, 2);
  assert.equal('values' in loaded.metadata, false);
  assert.deepEqual(structuredClone(loaded.metadata), loaded.metadata);
  const progress: number[] = [];
  const value = await loaded.loadValue(loaded.metadata.result!, { onProgress: (current) => progress.push(current) });
  assert.deepEqual(value, { value: {}, text: '{}', sha256: hash('{}'), byteLength: 2, integrity: 'reference-digest' });
  assert.deepEqual(progress, [0, 2]);
});

test('Python小数、负零、科学记数法和Unicode按原始字节验证', async () => {
  const text = '{"float":1.0,"large":9007199254740993,"negative_zero":-0.0,"small":1e-08,"text":"指标😀"}';
  assert.notEqual(hash(text), hash(JSON.stringify(JSON.parse(text))));
  const loaded = await parseExecutionArtifact(rawValue(text, true));
  assert.equal(loaded.metadata.result!.representation, 'reference');
  assert.equal('value' in loaded.metadata.result!, false);
  const value = await loaded.loadValue(loaded.metadata.result!);
  assert.equal(value.text, text);
  assert.equal(value.sha256, hash(text));
  assert.equal(value.byteLength, encoder.encode(text).length);
  assert.equal(Object.is((value.value as Record<string, unknown>).negative_zero, -0), true);
});

test('原始值对象保留Python键顺序以及转义，不依赖JS对象枚举重排', async () => {
  const text = '{"10":1.0,"2":2.0,"quote":"\\\\\\"","slash":"a/b","escaped":"\\u0061"}';
  const loaded = await parseExecutionArtifact(rawValue(text));
  assert.equal((await loaded.loadValue(loaded.metadata.result!)).text, text);
});

test('独立摘要在展示前lazy检查，篡改保留值绝不能显示', async () => {
  const document = fixture();
  document.inputs.sha256 = 'f'.repeat(64);
  const loaded = await parseExecutionArtifact(encode(document));
  await assert.rejects(loaded.loadValue(loaded.metadata.result!), code('ARTIFACT_VALUE_DIGEST_MISMATCH'));
});

test('报告事件可核对整文件字节和完整身份，path只作为展示数据', async () => {
  const raw = encode(fixture());
  const event = { identity, sha256: hash(raw), byte_size: raw.length, path: '/never/open/execution.json' };
  const publication = parseArtifactPublication(JSON.stringify({ topic: 'mission.blueprint.report', payload: event }));
  assert.deepEqual(publication, event);
  const loaded = await parseExecutionArtifact(raw, publication);
  assert.equal(loaded.metadata.verification, 'matched_report_event');
  assert.equal(loaded.metadata.publication!.path, event.path);
  await assert.rejects(parseExecutionArtifact(raw, { ...publication, byte_size: raw.length + 1 }), code('ARTIFACT_SIZE_MISMATCH'));
  await assert.rejects(parseExecutionArtifact(raw, { ...publication, sha256: 'f'.repeat(64) }), code('ARTIFACT_DIGEST_MISMATCH'));
  for (const key of Object.keys(identity) as (keyof ControlIdentity)[]) {
    await assert.rejects(parseExecutionArtifact(raw, { ...publication,
      identity: { ...identity, [key]: key.endsWith('_digest') ? 'd'.repeat(64) : 'other' } }), code('ARTIFACT_IDENTITY_MISMATCH'));
  }
});

test('报告事件严格拒绝重复键、非JSON、非有限数和超限，不能以payload绕过', () => {
  const event = { identity, sha256: 'a'.repeat(64), byte_size: 2 };
  assert.throws(() => parseArtifactPublication('{"payload":' + JSON.stringify(event) + ',"payload":{}}'), code('ARTIFACT_DUPLICATE_KEY'));
  assert.throws(() => parseArtifactPublication(JSON.stringify(event).replace('"byte_size":2', '"byte_size":1e999')), code('ARTIFACT_NUMBER_INVALID'));
  assert.throws(() => parseArtifactPublication('identity: one'), code('ARTIFACT_JSON_INVALID'));
  assert.throws(() => parseArtifactPublication(' '.repeat(65_537)), code('ARTIFACT_PUBLICATION_LIMIT'));
  assert.throws(() => parseArtifactPublication('{"extra":"' + '😀'.repeat(16_384) + '"}'), code('ARTIFACT_PUBLICATION_LIMIT'));
  assert.throws(() => parseArtifactPublication(JSON.stringify({ ...event, sha256: 'x' })), code('ARTIFACT_PUBLICATION_INVALID'));
});

test('重复键包括Unicode等价键、不同结构、__proto__均被拒绝且不挂起', async () => {
  for (const raw of [
    '{"a":1,"a":2}', '{"a":[],"a":{}}', '{"a":{},"a":[]}',
    '{"a":[{}],"a":null}', '{"a":{"x":1},"a":"text"}',
    '{"a":1,"\\u0061":2}', '{"__proto__":1,"__proto__":2}',
    '{"a":[{"x":1,"x":2}]}',
  ]) await assert.rejects(parseExecutionArtifact(encoder.encode(raw)), code('ARTIFACT_DUPLICATE_KEY'));
});

test('JSON必须严格UTF8、单文档、有限数，BOM不能悄悄剥离', async () => {
  await assert.rejects(parseExecutionArtifact(new Uint8Array([0x7b, 0x22, 0xc0, 0xaf])), code('ARTIFACT_UTF8_INVALID'));
  const base = JSON.stringify(fixture());
  for (const text of ['\ufeff' + base, base + '{}', base + '\n---', '{"x":NaN}', '{"x":Infinity}', '{"x":01}', '{"x":1,}']) {
    await assert.rejects(parseExecutionArtifact(encoder.encode(text)), code('ARTIFACT_JSON_INVALID'));
  }
  await assert.rejects(parseExecutionArtifact(encoder.encode('{"x":1e999}')), code('ARTIFACT_NUMBER_INVALID'));
});

test('文件深度128允许，129拒绝，不套整份JSON的100000元素限制', async () => {
  const raw = (count: number) => encoder.encode(JSON.stringify(fixture()).replace(/}$/, '')
    + ',"extra":' + '['.repeat(count) + '0' + ']'.repeat(count) + '}');
  await parseExecutionArtifact(raw(127));
  await assert.rejects(parseExecutionArtifact(raw(128)), code('ARTIFACT_DEPTH_LIMIT'));
  // 100001 primitive values are valid; activation and event counts have separate budgets.
  const loaded = await parseExecutionArtifact(rawValue('[' + Array(100_001).fill('0').join(',') + ']'));
  assert.equal(loaded.metadata.nodes.length, 1);
});

test('发布事件深度限制独立保持32层', () => {
  const event = JSON.stringify({ identity, sha256: 'a'.repeat(64), byte_size: 2 });
  const raw = (count: number) => event.slice(0, -1)
    + ',"extra":' + '['.repeat(count) + '0' + ']'.repeat(count) + '}';
  assert.equal(parseArtifactPublication(raw(31)).byte_size, 2);
  assert.throws(() => parseArtifactPublication(raw(32)), code('ARTIFACT_DEPTH_LIMIT'));
});

test('真实Runtime导出的64层输入保留引用与原始摘要', async () => {
  // Captured from BlueprintRuntime.run()/export_execution(): 63 nested mappings
  // plus the inputs mapping reach the writer's depth-64 limit. Only the repeated
  // payload is abbreviated here; the byte count and full digest pin the export.
  const template = [
    "{\"schema\":\"mission-execution/1\",\"identity\":{\"run_id\":\"run-1\",\"plugin_instance\":\"mission\",\"plan_digest\":\"aaaaaa",
    "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\",\"blueprint_digest\":\"645230e2815b53c6e7db56ae8a94d6",
    "9a53ef7ff43c78479deb9db924bd910e94\",\"execution_id\":\"execution-1\"},\"blueprint_digest\":\"645230e2815b53c6e7db56ae",
    "8a94d69a53ef7ff43c78479deb9db924bd910e94\",\"state\":\"succeeded\",\"generation\":null,\"inputs\":{\"representation\":\"re",
    "ference\",\"value_id\":\"inputs/5a437c56f02609b6ac1ce46d8167b68bac2d19e060681a0ab5ac0bd265096973\",\"byte_size\":707,",
    "\"sha256\":\"5a437c56f02609b6ac1ce46d8167b68bac2d19e060681a0ab5ac0bd265096973\"},\"revision\":5,\"result\":{\"represent",
    "ation\":\"inline\",\"value_id\":\"execution/result/070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe601cb\"",
    ",\"byte_size\":45,\"sha256\":\"070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe601cb\",\"value\":{\"error\":{",
    "},\"result\":{},\"status\":\"succeeded\"}},\"evaluation\":null,\"nodes\":[{\"invocation_id\":\"node-00000001\",\"parent_invoc",
    "ation_id\":null,\"node_id\":\"done\",\"node_key\":\"done\",\"kind\":\"success\",\"state\":\"succeeded\",\"inputs\":{\"representati",
    "on\":\"reference\",\"value_id\":\"inputs/5a437c56f02609b6ac1ce46d8167b68bac2d19e060681a0ab5ac0bd265096973\",\"byte_siz",
    "e\":707,\"sha256\":\"5a437c56f02609b6ac1ce46d8167b68bac2d19e060681a0ab5ac0bd265096973\"},\"locals\":{\"representation\"",
    ":\"inline\",\"value_id\":\"node/node-00000001/locals/44136fa355b3678a1146ad16f7e8649e94fb4fc21fe77e8310c060f61caaff",
    "8a\",\"byte_size\":2,\"sha256\":\"44136fa355b3678a1146ad16f7e8649e94fb4fc21fe77e8310c060f61caaff8a\",\"value\":{}},\"sta",
    "rted_monotonic_s\":235701.781500219,\"outputs\":{\"representation\":\"inline\",\"value_id\":\"node/node-00000001/outputs",
    "/070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe601cb\",\"byte_size\":45,\"sha256\":\"070c2f62c6d3bc0c8c",
    "8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe601cb\",\"value\":{\"error\":{},\"result\":{},\"status\":\"succeeded\"}},\"finish",
    "ed_monotonic_s\":235701.781591955}],\"values\":{\"inputs/5a437c56f02609b6ac1ce46d8167b68bac2d19e060681a0ab5ac0bd26",
    "5096973\":\"__DEEP_INPUT__\",\"node/node-00000001/locals/44136fa355b3678a1146ad16f7e8649e94fb4fc21fe77e8310c060f61",
    "caaff8a\":{},\"node/node-00000001/outputs/070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe601cb\":{\"er",
    "ror\":{},\"result\":{},\"status\":\"succeeded\"},\"execution/result/070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed",
    "02ba66dbe601cb\":{\"error\":{},\"result\":{},\"status\":\"succeeded\"}},\"events\":{\"first_sequence\":1,\"last_sequence\":5,",
    "\"complete\":true,\"records\":[{\"sequence\":1,\"kind\":\"execution.started\",\"execution_id\":\"execution-1\",\"monotonic_s\"",
    ":235701.781451523,\"state\":\"running\"},{\"sequence\":2,\"kind\":\"node.created\",\"execution_id\":\"execution-1\",\"monoton",
    "ic_s\":235701.78150364,\"invocation_id\":\"node-00000001\",\"parent_invocation_id\":null,\"node_id\":\"done\",\"node_key\":",
    "\"done\",\"state\":\"ready\",\"inputs\":{\"representation\":\"reference\",\"value_id\":\"inputs/5a437c56f02609b6ac1ce46d8167b",
    "68bac2d19e060681a0ab5ac0bd265096973\",\"byte_size\":707,\"sha256\":\"5a437c56f02609b6ac1ce46d8167b68bac2d19e060681a0",
    "ab5ac0bd265096973\"},\"locals\":{\"representation\":\"inline\",\"value_id\":\"node/node-00000001/locals/44136fa355b3678a",
    "1146ad16f7e8649e94fb4fc21fe77e8310c060f61caaff8a\",\"byte_size\":2,\"sha256\":\"44136fa355b3678a1146ad16f7e8649e94fb",
    "4fc21fe77e8310c060f61caaff8a\",\"value\":{}},\"started_monotonic_s\":235701.781500219,\"node_kind\":\"success\"},{\"sequ",
    "ence\":3,\"kind\":\"node.state\",\"execution_id\":\"execution-1\",\"monotonic_s\":235701.781560695,\"invocation_id\":\"node-",
    "00000001\",\"node_id\":\"done\",\"state\":\"running\"},{\"sequence\":4,\"kind\":\"node.state\",\"execution_id\":\"execution-1\",\"",
    "monotonic_s\":235701.781593903,\"invocation_id\":\"node-00000001\",\"node_id\":\"done\",\"state\":\"succeeded\",\"outputs\":{",
    "\"representation\":\"inline\",\"value_id\":\"node/node-00000001/outputs/070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fca",
    "ab2ed02ba66dbe601cb\",\"byte_size\":45,\"sha256\":\"070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe601cb",
    "\",\"value\":{\"error\":{},\"result\":{},\"status\":\"succeeded\"}},\"finished_monotonic_s\":235701.781591955},{\"sequence\":",
    "5,\"kind\":\"execution.completed\",\"execution_id\":\"execution-1\",\"monotonic_s\":235701.781634225,\"state\":\"succeeded\"",
    ",\"outputs\":{\"representation\":\"inline\",\"value_id\":\"execution/result/070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9f",
    "caab2ed02ba66dbe601cb\",\"byte_size\":45,\"sha256\":\"070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe601",
    "cb\",\"value\":{\"error\":{},\"result\":{},\"status\":\"succeeded\"}}}]},\"resources\":{\"held\":{},\"waiting\":[]}}",
  ].join('');
  const inputs = '{"payload":' + '{"nested":'.repeat(63) + '{}' + '}'.repeat(63) + '}';
  const raw = encoder.encode(template.replaceAll('"__DEEP_INPUT__"', inputs));
  assert.equal(raw.length, 5080);
  assert.equal(hash(raw), 'c04301beda004b35640c7b18ce16038770ce4cd5124f39bafa56b28b6d7c368b');
  const loaded = await parseExecutionArtifact(raw);
  assert.equal(loaded.metadata.state, 'succeeded');
  assert.equal(loaded.metadata.inputs.sha256, '5a437c56f02609b6ac1ce46d8167b68bac2d19e060681a0ab5ac0bd265096973');
  const value = await loaded.loadValue(loaded.metadata.inputs);
  assert.equal(value.text, inputs);
  assert.equal(value.integrity, 'reference-digest');
});

test('值引用存在、字节数、metadata一致性和inline片段都必须正确', async () => {
  const missing = fixture();
  delete missing.values[valueId];
  await rejects(missing, 'ARTIFACT_VALUE_MISSING');
  const wrongSize = fixture();
  wrongSize.inputs.byte_size++;
  await rejects(wrongSize, 'ARTIFACT_VALUE_SIZE_MISMATCH');
  const conflict = fixture();
  conflict.result = { ...conflict.result, sha256: 'd'.repeat(64) };
  await rejects(conflict, 'ARTIFACT_REFERENCE_CONFLICT');
  const partial = fixture();
  delete (partial.result as Partial<typeof partial.result>).sha256;
  await rejects(partial, 'ARTIFACT_REFERENCE_INVALID');
  const inline = fixture();
  inline.result = { ...ref(), representation: 'inline', value: [] };
  await rejects(inline, 'ARTIFACT_INLINE_MISMATCH');
  const malformedEvent = fixture();
  (malformedEvent.events.records[0].outputs as { representation: string }).representation = 'bad';
  await rejects(malformedEvent, 'ARTIFACT_REFERENCE_INVALID');
});

test('输出预算耗尽的metadata-less inline错误仍可读，准确标记file-bytes来源', async () => {
  const document = fixture() as unknown as Record<string, unknown>;
  const fallback = { representation: 'inline', value: { success: false, error: { code: 'OUTPUT_BUDGET' } } };
  document.state = 'failed';
  document.mission_outcome = 'failed';
  document.result = fallback;
  const nodes = document.nodes as Record<string, unknown>[];
  nodes[0].outputs = fallback;
  nodes[0].state = 'failed';
  const events = document.events as { records: Record<string, unknown>[] };
  events.records[1].outputs = fallback;
  const loaded = await parseExecutionArtifact(encode(document));
  assert.equal(loaded.metadata.state, 'failed');
  for (const reference of [loaded.metadata.result, loaded.metadata.nodes[0].outputs, loaded.metadata.events.records[1].outputs]) {
    const result = await loaded.loadValue(reference as ValueReference);
    assert.equal(result.integrity, 'file-bytes');
    assert.deepEqual(result.value, fallback.value);
    assert.equal(result.text, JSON.stringify(fallback.value));
  }
  assert.equal((await loaded.loadValue(loaded.metadata.inputs)).integrity, 'reference-digest');
});

test('定义和作者输入保留原始字节，synthetic ID不能碰撞实际目录', async () => {
  const document = fixture();
  (document.values as Record<string, unknown>)['artifact-inline/0'] = {};
  const raw = encoder.encode(JSON.stringify(document).replace('"authored_inputs":{}', '"authored_inputs":{"threshold":1.0e-08}'));
  const loaded = await parseExecutionArtifact(raw);
  assert.equal(loaded.metadata.evaluation_definition, null);
  assert.notEqual(loaded.metadata.blueprint_definition!.value_id, 'artifact-inline/0');
  const definition = await loaded.loadValue(loaded.metadata.blueprint_definition!);
  assert.deepEqual(definition.value, document.blueprint_definition);
  assert.equal(definition.integrity, 'file-bytes');
  assert.equal((await loaded.loadValue(loaded.metadata.authored_inputs!)).text, '{"threshold":1.0e-08}');
});

test('later source mutation、metadata mutation、load返回值mutation都不改变保留字节', async () => {
  const source = rawValue('{"x":[1.0]}');
  const loaded = await parseExecutionArtifact(source);
  source.fill(0);
  const reference = loaded.metadata.result!;
  const first = await loaded.loadValue(reference);
  (first.value as { x: number[] }).x[0] = 99;
  assert.equal((await loaded.loadValue(reference)).text, '{"x":[1.0]}');
  await assert.rejects(loaded.loadValue({ ...reference, sha256: 'f'.repeat(64) }), code('ARTIFACT_REFERENCE_INVALID'));
  const controller = new AbortController();
  controller.abort();
  await assert.rejects(loaded.loadValue(reference, { signal: controller.signal }), { name: 'AbortError' });
});

test('终态状态、generation、identity、资源释放和revision必须有效', async () => {
  for (const update of [
    { state: 'running' }, { mission_outcome: 'running' }, { generation: 0 },
    { generation: -1 }, { revision: 1.5 }, { resources: { held: { joint: 'owner' }, waiting: [] } },
    { resources: { held: {}, waiting: [{}] } }, { terminal_error: 'error' },
  ]) await rejects({ ...fixture(), ...update }, 'ARTIFACT_STATE_INVALID');
  await rejects({ ...fixture(), identity: { ...identity, run_id: '' } }, 'ARTIFACT_IDENTITY_INVALID');
  await rejects({ ...fixture(), blueprint_digest: 'd'.repeat(64) }, 'ARTIFACT_IDENTITY_MISMATCH');
  await rejects({ ...fixture(), schema: 'mission-execution/2' }, 'ARTIFACT_SCHEMA_INVALID');
  const base = fixture() as unknown as Record<string, unknown>;
  delete base.mission_outcome;
  delete base.blueprint_definition;
  delete base.authored_inputs;
  base.generation = null;
  base.result = null;
  base.evaluation = null;
  const exported = await parseExecutionArtifact(encode(base));
  assert.equal(exported.metadata.mission_outcome, null);
  assert.equal(exported.metadata.blueprint_definition, null);
});

test('节点ID、父关系、时刻与事件保留范围拒绝矛盾', async () => {
  const duplicate = fixture();
  duplicate.nodes.push(duplicate.nodes[0]);
  await rejects(duplicate, 'ARTIFACT_NODE_INVALID');
  const absent = fixture();
  (absent.nodes[0] as { parent_invocation_id: string | null }).parent_invocation_id = 'missing';
  await rejects(absent, 'ARTIFACT_NODE_INVALID');
  const cycle = fixture();
  (cycle.nodes[0] as { parent_invocation_id: string | null }).parent_invocation_id = 'node-1';
  await rejects(cycle, 'ARTIFACT_NODE_INVALID');
  const timestamp = fixture();
  timestamp.nodes[0].started_monotonic_s = -1;
  await rejects(timestamp, 'ARTIFACT_NODE_INVALID');
  for (const update of [
    { first_sequence: 2 }, { last_sequence: 3 }, { complete: false },
    { records: [{ sequence: 1, kind: 'x', execution_id: 'other' }, fixture().events.records[1]] },
    { records: [{ sequence: 0, kind: 'x', execution_id: identity.execution_id }, fixture().events.records[1]] },
  ]) await rejects({ ...fixture(), events: { ...fixture().events, ...update } }, 'ARTIFACT_EVENT_INVALID');
});

test('截断事件范围及空事件范围准确保留，不伪造完整历史', async () => {
  const truncated = fixture();
  truncated.events.first_sequence = 2;
  truncated.events.complete = false;
  truncated.events.records.shift();
  const loaded = await parseExecutionArtifact(encode(truncated));
  assert.equal(loaded.metadata.events.complete, false);
  assert.equal(loaded.metadata.events.records[0].sequence, 2);
  const empty = fixture();
  empty.events = { first_sequence: 3, last_sequence: 2, complete: false, records: [] };
  assert.equal((await parseExecutionArtifact(encode(empty))).metadata.events.records.length, 0);
});

test('合法深层node_key可以超过4096字符', async () => {
  const document = fixture();
  document.nodes[0].node_key = Array(33).fill('a'.repeat(128)).join('/');
  assert.ok(document.nodes[0].node_key.length > 4096);
  assert.equal((await parseExecutionArtifact(encode(document))).metadata.nodes[0].node_key, document.nodes[0].node_key);
});

test('文件、activation和event数量的上限独立且明确', async () => {
  await assert.rejects(parseExecutionArtifact(new Uint8Array(ARTIFACT_LIMITS.fileBytes + 1)), code('ARTIFACT_FILE_LIMIT'));
  const tooManyNodes = { ...fixture(), nodes: Array(100_001).fill(null) };
  await rejects(tooManyNodes, 'ARTIFACT_NODE_LIMIT');
  await rejects({ ...fixture(), events: { ...fixture().events, records: Array(10_001).fill(null) } }, 'ARTIFACT_EVENT_LIMIT');
  const oversizedReference = fixture();
  oversizedReference.result.byte_size = ARTIFACT_LIMITS.valueBytes + 1;
  await rejects(oversizedReference, 'ARTIFACT_REFERENCE_INVALID');
});

test('真实Runtime的35MB值目录与35MB作者输入副本使用独立预算', async () => {
  // Captured from a successful BlueprintRuntime with 140 admitted 250000-byte
  // strings and the plugin writer's definition/authored-input fields. Repeated
  // inputs/declarations are abbreviated; the full digest pins the original bytes.
  const template = [
    "{\"schema\":\"mission-execution/1\",\"identity\":{\"run_id\":\"run-1\",\"plugin_instance\":\"mission\",\"plan_digest\":\"aaaaaa",
    "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\",\"blueprint_digest\":\"2b08c1a309caafc827a9a03fa2c96a",
    "a5d8f3853a62c5f449ae02dda3a72b50a1\",\"execution_id\":\"execution-1\"},\"blueprint_digest\":\"2b08c1a309caafc827a9a03f",
    "a2c96aa5d8f3853a62c5f449ae02dda3a72b50a1\",\"state\":\"succeeded\",\"generation\":null,\"inputs\":{\"representation\":\"re",
    "ference\",\"value_id\":\"inputs/d1d716107c63da6de2c02bcc2ad6ae9ace2dfaad8362ef85fac9307db51b7b20\",\"byte_size\":3500",
    "2271,\"sha256\":\"d1d716107c63da6de2c02bcc2ad6ae9ace2dfaad8362ef85fac9307db51b7b20\"},\"revision\":5,\"result\":{\"repr",
    "esentation\":\"inline\",\"value_id\":\"execution/result/070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe6",
    "01cb\",\"byte_size\":45,\"sha256\":\"070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe601cb\",\"value\":{\"err",
    "or\":{},\"result\":{},\"status\":\"succeeded\"}},\"evaluation\":null,\"nodes\":[{\"invocation_id\":\"node-00000001\",\"parent_",
    "invocation_id\":null,\"node_id\":\"done\",\"node_key\":\"done\",\"kind\":\"success\",\"state\":\"succeeded\",\"inputs\":{\"represe",
    "ntation\":\"reference\",\"value_id\":\"inputs/d1d716107c63da6de2c02bcc2ad6ae9ace2dfaad8362ef85fac9307db51b7b20\",\"byt",
    "e_size\":35002271,\"sha256\":\"d1d716107c63da6de2c02bcc2ad6ae9ace2dfaad8362ef85fac9307db51b7b20\"},\"locals\":{\"repre",
    "sentation\":\"inline\",\"value_id\":\"node/node-00000001/locals/44136fa355b3678a1146ad16f7e8649e94fb4fc21fe77e8310c0",
    "60f61caaff8a\",\"byte_size\":2,\"sha256\":\"44136fa355b3678a1146ad16f7e8649e94fb4fc21fe77e8310c060f61caaff8a\",\"value",
    "\":{}},\"started_monotonic_s\":235875.640318399,\"outputs\":{\"representation\":\"inline\",\"value_id\":\"node/node-000000",
    "01/outputs/070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe601cb\",\"byte_size\":45,\"sha256\":\"070c2f62",
    "c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe601cb\",\"value\":{\"error\":{},\"result\":{},\"status\":\"succeeded\"",
    "}},\"finished_monotonic_s\":235875.640462399}],\"values\":{\"inputs/d1d716107c63da6de2c02bcc2ad6ae9ace2dfaad8362ef8",
    "5fac9307db51b7b20\":\"__RUNTIME_INPUTS__\",\"node/node-00000001/locals/44136fa355b3678a1146ad16f7e8649e94fb4fc21fe",
    "77e8310c060f61caaff8a\":{},\"node/node-00000001/outputs/070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fcaab2ed02ba66",
    "dbe601cb\":{\"error\":{},\"result\":{},\"status\":\"succeeded\"},\"execution/result/070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac",
    "6a2fb9fcaab2ed02ba66dbe601cb\":{\"error\":{},\"result\":{},\"status\":\"succeeded\"}},\"events\":{\"first_sequence\":1,\"las",
    "t_sequence\":5,\"complete\":true,\"records\":[{\"sequence\":1,\"kind\":\"execution.started\",\"execution_id\":\"execution-1\"",
    ",\"monotonic_s\":235875.640242415,\"state\":\"running\"},{\"sequence\":2,\"kind\":\"node.created\",\"execution_id\":\"executi",
    "on-1\",\"monotonic_s\":235875.640323082,\"invocation_id\":\"node-00000001\",\"parent_invocation_id\":null,\"node_id\":\"do",
    "ne\",\"node_key\":\"done\",\"state\":\"ready\",\"inputs\":{\"representation\":\"reference\",\"value_id\":\"inputs/d1d716107c63da",
    "6de2c02bcc2ad6ae9ace2dfaad8362ef85fac9307db51b7b20\",\"byte_size\":35002271,\"sha256\":\"d1d716107c63da6de2c02bcc2ad",
    "6ae9ace2dfaad8362ef85fac9307db51b7b20\"},\"locals\":{\"representation\":\"inline\",\"value_id\":\"node/node-00000001/loc",
    "als/44136fa355b3678a1146ad16f7e8649e94fb4fc21fe77e8310c060f61caaff8a\",\"byte_size\":2,\"sha256\":\"44136fa355b3678a",
    "1146ad16f7e8649e94fb4fc21fe77e8310c060f61caaff8a\",\"value\":{}},\"started_monotonic_s\":235875.640318399,\"node_kin",
    "d\":\"success\"},{\"sequence\":3,\"kind\":\"node.state\",\"execution_id\":\"execution-1\",\"monotonic_s\":235875.640414726,\"i",
    "nvocation_id\":\"node-00000001\",\"node_id\":\"done\",\"state\":\"running\"},{\"sequence\":4,\"kind\":\"node.state\",\"execution",
    "_id\":\"execution-1\",\"monotonic_s\":235875.640464736,\"invocation_id\":\"node-00000001\",\"node_id\":\"done\",\"state\":\"su",
    "cceeded\",\"outputs\":{\"representation\":\"inline\",\"value_id\":\"node/node-00000001/outputs/070c2f62c6d3bc0c8c8a9f1b6",
    "f6664bd76ac6a2fb9fcaab2ed02ba66dbe601cb\",\"byte_size\":45,\"sha256\":\"070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9fc",
    "aab2ed02ba66dbe601cb\",\"value\":{\"error\":{},\"result\":{},\"status\":\"succeeded\"}},\"finished_monotonic_s\":235875.640",
    "462399},{\"sequence\":5,\"kind\":\"execution.completed\",\"execution_id\":\"execution-1\",\"monotonic_s\":235875.640510602",
    ",\"state\":\"succeeded\",\"outputs\":{\"representation\":\"inline\",\"value_id\":\"execution/result/070c2f62c6d3bc0c8c8a9f1",
    "b6f6664bd76ac6a2fb9fcaab2ed02ba66dbe601cb\",\"byte_size\":45,\"sha256\":\"070c2f62c6d3bc0c8c8a9f1b6f6664bd76ac6a2fb9",
    "fcaab2ed02ba66dbe601cb\",\"value\":{\"error\":{},\"result\":{},\"status\":\"succeeded\"}}}]},\"resources\":{\"held\":{},\"wait",
    "ing\":[]},\"blueprint_definition\":{\"entry\":\"done\",\"inputs\":\"__INPUT_DECLARATIONS__\",\"name\":\"large_input\",\"nodes\"",
    ":{\"done\":{\"kind\":\"success\"}},\"schema\":\"mission-blueprint/1\",\"limits\":{\"max_activations\":100000,\"max_depth\":32,",
    "\"max_parallel\":32,\"timeout_s\":3600.0},\"subgraphs\":{},\"outputs\":{}},\"authored_inputs\":\"__AUTHORED_INPUTS__\",\"ev",
    "aluation_definition\":null,\"mission_outcome\":\"succeeded\",\"terminal_error\":null}",
  ].join('');
  const names = Array.from({ length: 140 }, (_, index) => 'payload_' + index);
  const text = 'x'.repeat(250_000);
  const authored = JSON.stringify(Object.fromEntries(names.map((name) => [name, text])));
  const canonical = JSON.stringify(Object.fromEntries([...names].sort().map((name) => [name, text])));
  const declarations = JSON.stringify(Object.fromEntries([...names].sort().map((name) => [name, { type: 'string' }])));
  const raw = encoder.encode(template.replace('"__RUNTIME_INPUTS__"', canonical)
    .replace('"__AUTHORED_INPUTS__"', authored).replace('"__INPUT_DECLARATIONS__"', declarations));
  assert.equal(raw.length, 70013656);
  assert.equal(hash(raw), '1077b344cd446baa1aa058e150ab081d3c9df1589d369b4e6dfc45bab655b6d1');
  assert.ok(raw.length > ARTIFACT_LIMITS.totalValueBytes);
  const loaded = await parseExecutionArtifact(raw);
  assert.equal(loaded.metadata.state, 'succeeded');
  assert.equal(loaded.metadata.inputs.sha256, 'd1d716107c63da6de2c02bcc2ad6ae9ace2dfaad8362ef85fac9307db51b7b20');
  const inputs = await loaded.loadValue(loaded.metadata.inputs);
  assert.equal(inputs.text, canonical);
  assert.equal(inputs.integrity, 'reference-digest');
  const original = await loaded.loadValue(loaded.metadata.authored_inputs!);
  assert.equal(original.text, authored);
  assert.equal(original.integrity, 'file-bytes');
});

test('单个原始片段超过64MiB和多个片段总和超限明确拒绝', async () => {
  const string = '"' + 'x'.repeat(ARTIFACT_LIMITS.valueBytes - 1) + '"';
  await assert.rejects(parseExecutionArtifact(encoder.encode('{"values":{"large":' + string + '}}')),
    code('ARTIFACT_VALUE_LIMIT'));
  const half = '"' + 'x'.repeat(ARTIFACT_LIMITS.totalValueBytes / 2 - 1) + '"';
  await assert.rejects(parseExecutionArtifact(encoder.encode('{"values":{"a":' + half + ',"b":' + half + '}}')),
    code('ARTIFACT_TOTAL_VALUE_LIMIT'));
});
