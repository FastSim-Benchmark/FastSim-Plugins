import test from 'node:test';
import assert from 'node:assert/strict';
import { parse } from 'yaml';
import { addJoinForFork, addNode, addSubgraph, connectNodes, controlPorts, parseBlueprint, readEvaluation, removeEdge, removeNode, setJoinMode, updateEvaluation, updateNode } from '../src/model/blueprint.ts';
import { createRuntimeGraphIndex } from '../src/model/runtimeGraph.ts';

const base = `# unified source
schema: mission-blueprint/3
name: unified
entry: a
a:
  kind: success
  next: {} # outlet comment
b: {kind: evaluation, metric_id: position, mode: check}
c: {kind: evaluation, metric_id: speed, mode: check}
recovery: {kind: success}
done: {kind: success}
`;
const graph = (text: string) => { const result = parseBlueprint(text); assert.equal(result.error, undefined); return result.graphs[0]; };
const edge = (text: string, source: string, target: string) => graph(text).edges.find(item => item.source === source && item.target === target)!;
const fork = () => connectNodes(connectNodes(base, 'root', 'a', 'b', 'success'), 'root', 'a', 'c', 'success');

test('actor metadata stays outside the graph and survives editing minimal Actions', () => {
  const source = `schema: mission-blueprint/3
name: actors
entry: pick
actors:
  left:
    robot: robot_a
    arm: left_arm
pick: {kind: action, action: {type: grasp}}
`;
  const before = graph(source);
  assert.deepEqual(before.nodes.map(item => item.id), ['pick']);
  const updated = updateNode(source, 'root', 'pick', {kind: 'action', action: {type: 'release'}});
  assert.deepEqual(parse(updated).actors, parse(source).actors);
  assert.deepEqual(parse(updated).pick.action, {type: 'release'});
});

test('same outlet appends parallel targets with stable derived IDs', () => {
  const text = fork(), view = graph(text);
  assert.equal(view.schema, 'mission-blueprint/3');
  assert.deepEqual(parse(text).a.next.success, ['b', 'c']);
  assert.deepEqual(view.edges.map(item => item.id), ['["a","success","b",null]', '["a","success","c",null]']);
  assert.ok(text.includes('# outlet comment'));
  assert.ok(text.endsWith(base.slice(base.indexOf('b:'))));
  assert.equal(connectNodes(text, 'root', 'a', 'b', 'success'), text);
  assert.equal(parse(text).nodes, undefined);
  assert.equal(parse(text).edges, undefined);
});

test('custom switch outlets support simultaneous matching and per-outlet fanout', () => {
  let text = updateNode(base, 'root', 'a', {kind: 'switch', match: 'all', cases: [{port: 'ready', when: true}, {port: 'retryable', when: false}], default: 'missing'});
  text = connectNodes(connectNodes(text, 'root', 'a', 'b', 'ready'), 'root', 'a', 'c', 'ready');
  text = connectNodes(text, 'root', 'a', 'recovery', 'retryable');
  assert.deepEqual(controlPorts(graph(text).nodes[0]), ['ready', 'retryable', 'missing', 'failure']);
  assert.deepEqual(parse(text).a.next, {ready: ['b', 'c'], retryable: ['recovery']});
  assert.throws(() => connectNodes(text, 'root', 'a', 'done', 'true'), /EDGE_SLOT_INVALID/);
});

test('AND and OR joins retain branch ownership and explicit input references', () => {
  for (const mode of ['and', 'or'] as const) {
    let text = addJoinForFork(fork(), 'root', 'a', 'success', mode);
    text = connectNodes(text, 'root', 'b', 'recovery', 'failure');
    text = connectNodes(text, 'root', 'recovery', 'join', 'success', 'b');
    assert.deepEqual(parse(text).join, {kind: 'join', mode, fork: {node: 'a', port: 'success'}, inputs: ['b', 'c']});
    assert.deepEqual(parse(text).b.next.success, [{node: 'join', input: 'b'}]);
    assert.equal(graph(text).edges.filter(item => item.target === 'join' && item.input === 'b').length, 2);
    assert.throws(() => connectNodes(text, 'root', 'recovery', 'join', 'success'), /JOIN_INPUT_REQUIRED/);
    assert.throws(() => connectNodes(text, 'root', 'b', 'done', 'success', 'b'), /JOIN_INPUT_INVALID/);
    assert.deepEqual(parse(connectNodes(text, 'root', 'join', 'a', 'success')).join.next, {success: ['a']});
  }
});

test('lifecycle changes preserve Action payloads and protect referenced peers', () => {
  let text = addNode(fork(), 'root', 'move', 'action');
  const action = parse(text).move;
  text = updateNode(text, 'root', 'b', {...parse(text).b, mode: 'maintain', timeout_s: 5, stop_when: {node: 'move', event: 'settled', boundary: 'logical_completion'}});
  text = updateNode(text, 'root', 'move', {...action, ready_after: ['b']});
  assert.deepEqual(parse(text).move.action, action.action);
  assert.throws(() => removeNode(text, 'root', 'move'), /CONTROL_REFERENCE_EXISTS/);
  assert.throws(() => removeNode(text, 'root', 'b'), /CONTROL_REFERENCE_EXISTS/);
});

test('automatic join refuses non-forks and already extended branch tails', () => {
  assert.throws(() => addJoinForFork(base, 'root', 'a', 'success', 'and'), /FORK_REQUIRED/);
  assert.throws(() => addJoinForFork(connectNodes(fork(), 'root', 'b', 'done', 'success'), 'root', 'a', 'success', 'and'), /JOIN_TAIL_REQUIRED/);
});

test('target deletion and append preserve sibling comments in block and flow lists', () => {
  for (const next of ['next:\n    success:\n      - b # remove\n      # retained\n      - c # keep', 'next: {success: [b, # retained\n    c,]} # keep']) {
    const text = base.replace('next: {} # outlet comment', next);
    const deleted = removeEdge(text, 'root', edge(text, 'a', 'b'));
    assert.deepEqual(parse(deleted).a.next.success, ['c']);
    assert.ok(deleted.includes('# retained'));
    assert.ok(deleted.includes('# keep'));
    const appended = connectNodes(deleted, 'root', 'a', 'done', 'success');
    assert.deepEqual(parse(appended).a.next.success, ['c', 'done']);
    assert.ok(appended.includes('# retained'));
  }
});

test('removing the last target removes its outlet and keeps a valid next mapping', () => {
  const text = connectNodes(base, 'root', 'a', 'b', 'success');
  const deleted = removeEdge(text, 'root', edge(text, 'a', 'b'));
  assert.deepEqual(parse(deleted).a.next, {});
  assert.throws(() => removeEdge(deleted, 'root', edge(text, 'a', 'b')), /EDGE_STALE/);
});

test('stale join identity is rejected and node deletion removes its routes', () => {
  let text = addJoinForFork(fork(), 'root', 'a', 'success', 'and');
  const selected = edge(text, 'b', 'join');
  assert.throws(() => removeEdge(text, 'root', {...selected, input: 'c'}), /EDGE_STALE/);
  assert.throws(() => removeNode(text, 'root', 'a'), /ENTRY_REFERENCED/);
  text = removeNode(text, 'root', 'b');
  assert.equal(parse(text).b, undefined);
  assert.ok(graph(text).edges.every(item => item.source !== 'b' && item.target !== 'b'));
});

test('flat subgraphs retain runtime keys and optional evaluation independently', () => {
  let text = addSubgraph(base, 'root');
  text = updateNode(text, 'root', 'b', {kind: 'subgraph', graph: 'root'});
  text = connectNodes(text, 'root', 'a', 'b', 'success');
  assert.deepEqual(parse(text).subgraphs.root, {entry: 'done', done: {kind: 'success'}});
  const parsed = parseBlueprint(text).graphs, index = createRuntimeGraphIndex(parsed);
  assert.equal(index.nodeKey(parsed[0], 'b'), 'b');
  assert.equal(index.nodeKey(parsed[1], 'done'), 'root/done');
  const evaluation = {schema: 'mission-evaluation/2', metrics: {}};
  text = updateEvaluation(text, evaluation);
  assert.deepEqual(readEvaluation(text), evaluation);
  assert.equal(parse(text).behavior.task.schema, 'mission-blueprint/3');
});

test('old authoring forms and ambiguous routes are rejected', () => {
  for (const old of [base.replace('/3', '/1'), base.replace('/3', '/2'), base + 'nodes: {}\n', base + 'edges: []\n']) assert.ok(parseBlueprint(old).error);
  for (const invalid of ['{success: []}', '{success: b}', '{success: [b, b]}', '{settled: [b]}', '{success: [missing]}']) assert.ok(parseBlueprint(base.replace('{} # outlet comment', invalid)).error);
});

test('automatic join uses the failure marker outlet', () => {
  const source = updateNode(fork(), 'root', 'b', {kind: 'fail', code: 'NOT_READY'});
  const joined = addJoinForFork(source, 'root', 'a', 'success', 'or');
  assert.equal(edge(joined, 'b', 'join').slot, 'failure');
});


test('checkpoint restore owns its budget and exhausted outlet, including self edges', () => {
  let text = addNode(base, 'root', 'restore', 'checkpoint');
  assert.equal(parse(text).restore.operation, 'save');
  assert.equal(parse(text).restore.max_restores, undefined);
  text = updateNode(text, 'root', 'restore', {...parse(text).restore, operation: 'restore', max_restores: 3});
  text = connectNodes(text, 'root', 'restore', 'recovery', 'exhausted');
  text = connectNodes(text, 'root', 'restore', 'restore', 'failure');
  assert.deepEqual(controlPorts(graph(text).nodes.find(item => item.id === 'restore')!), ['success', 'failure', 'exhausted']);
  assert.equal(parse(text).restore.max_restores, 3);
  assert.deepEqual(parse(text).restore.next, {exhausted: ['recovery'], failure: ['restore']});
});

test('choice and completion dependencies remain node-local through edits', () => {
  let text = addJoinForFork(fork(), 'root', 'a', 'success', 'choice');
  const b = graph(text).nodes.find(item => item.id === 'b')!;
  text = updateNode(text, 'root', 'b', {...b.data, after: ['a']});
  assert.equal(parse(text).join.mode, 'choice');
  assert.equal(parse(text).b.feedback, true);
  assert.equal(parse(text).c.feedback, true);
  assert.equal(parse(text).join.select_on, undefined);
  assert.deepEqual(parse(text).b.after, ['a']);
  assert.deepEqual(parse(text).a.next.success, ['b', 'c']);
  assert.equal(parse(text).edges, undefined);
  assert.equal(parse(text).nodes, undefined);
});

test('completion references prevent deleting a still-used node', () => {
  const text = updateNode(base, 'root', 'b', {...graph(base).nodes.find(item => item.id === 'b')!.data, after: ['c']});
  assert.throws(() => removeNode(text, 'root', 'c'), /CONTROL_REFERENCE_EXISTS/);
});

test('a success node with completion prerequisites exposes failure routing', () => {
  const text = updateNode(base, 'root', 'a', {kind: 'success', after: ['c']});
  assert.deepEqual(controlPorts(graph(text).nodes.find(item => item.id === 'a')!), ['success', 'failure']);
});

test('changing join mode sets feedback only on its candidate entries', () => {
  let text = addJoinForFork(fork(), 'root', 'a', 'success', 'and');
  assert.equal(parse(text).b.feedback, undefined);
  text = setJoinMode(text, 'root', 'join', 'choice');
  assert.equal(parse(text).b.feedback, true);
  assert.equal(parse(text).c.feedback, true);
  assert.equal(parse(text).a.feedback, undefined);
  text = setJoinMode(text, 'root', 'join', 'or');
  assert.equal(parse(text).b.feedback, undefined);
  assert.equal(parse(text).c.feedback, undefined);
  assert.equal(parse(text).join.mode, 'or');
  assert.deepEqual(parse(text).b.next.success, [{node: 'join', input: 'b'}]);
});
