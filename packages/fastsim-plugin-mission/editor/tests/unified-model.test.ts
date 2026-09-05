import test from 'node:test';
import assert from 'node:assert/strict';
import { parse } from 'yaml';
import { addJoinForFork, addNode, addSubgraph, connectNodes, parseBlueprint, readEvaluation, removeEdge, removeNode, setEntry, updateEvaluation, updateNode } from '../src/model/blueprint.ts';
import { createRuntimeGraphIndex } from '../src/model/runtimeGraph.ts';

const base = `# unified source
schema: mission-blueprint/2
name: unified
entry: a
nodes:
  a: {kind: success}
  b: {kind: evaluation, metric_id: position, mode: check}
  c: {kind: evaluation, metric_id: speed, mode: check}
  recovery: {kind: success}
  done: {kind: success}
edges: [] # edge list comment
`;
const graph = (text: string) => { const result = parseBlueprint(text); assert.equal(result.error, undefined); return result.graphs[0]; };
const edge = (text: string, source: string, target: string) => graph(text).edges.find(item => item.source === source && item.target === target)!;
const fork = () => connectNodes(connectNodes(base, 'root', 'a', 'b', 'success'), 'root', 'a', 'c', 'success');

test('v2 same outlet appends parallel edges with stable IDs and does not rewrite other fields', () => {
  const text = fork(), view = graph(text);
  assert.equal(view.schema, 'mission-blueprint/2');
  assert.deepEqual(view.edges.map(item => [item.source, item.slot, item.target]), [['a', 'success', 'b'], ['a', 'success', 'c']]);
  assert.equal(new Set(view.edges.map(item => item.id)).size, 2);
  assert.ok(text.startsWith(base.slice(0, base.indexOf('edges:'))));
  assert.ok(text.includes('# edge list comment'));
  assert.equal(connectNodes(text, 'root', 'a', 'b', 'success'), text);
});

test('success/failure remain different edges and recovery can enter the same join slot', () => {
  let text = addJoinForFork(fork(), 'root', 'a', 'success', 'and');
  text = connectNodes(text, 'root', 'b', 'recovery', 'failure');
  text = connectNodes(text, 'root', 'recovery', 'join', 'success', 'b');
  const authored = parse(text);
  assert.deepEqual(authored.nodes.join, { kind: 'join', mode: 'and', fork: { node: 'a', port: 'success' }, inputs: ['b', 'c'] });
  assert.equal(graph(text).edges.filter(item => item.target === 'join' && item.input === 'b').length, 2);
  assert.equal(graph(text).edges.filter(item => item.source === 'b').length, 2);
});

test('join mode and independent evaluation parameters round trip without modifying Action parameters', () => {
  let text = addJoinForFork(fork(), 'root', 'a', 'success', 'or');
  text = addNode(text, 'root', 'move', 'action');
  const action = parse(text).nodes.move;
  text = updateNode(text, 'root', 'b', { kind: 'evaluation', metric_id: 'position', mode: 'await', timeout_s: 5, stable_ticks: 2, stop_when: { node: 'move', event: 'settled', boundary: 'logical_completion' } });
  text = updateNode(text, 'root', 'move', { ...action, ready_after: ['b'] });
  assert.equal(parse(text).nodes.join.mode, 'or');
  assert.deepEqual(parse(text).nodes.move.action, action.action);
  assert.equal(parse(text).nodes.b.stop_when.node, 'move');
  assert.throws(() => removeNode(text, 'root', 'move'), /CONTROL_REFERENCE_EXISTS/);
  assert.throws(() => removeNode(text, 'root', 'b'), /CONTROL_REFERENCE_EXISTS/);
});

test('explicit edges require known ports and declared join slots', () => {
  const text = addJoinForFork(fork(), 'root', 'a', 'success', 'and');
  assert.throws(() => connectNodes(text, 'root', 'recovery', 'join', 'success'), /JOIN_INPUT_REQUIRED/);
  assert.throws(() => connectNodes(text, 'root', 'recovery', 'join', 'failure', 'unknown'), /JOIN_INPUT_REQUIRED/);
  assert.throws(() => connectNodes(text, 'root', 'b', 'done', 'success', 'b'), /JOIN_INPUT_INVALID/);
  assert.throws(() => connectNodes(text, 'root', 'b', 'done', 'finished'), /EDGE_SLOT_INVALID/);
  assert.throws(() => connectNodes(text, 'root', 'join', 'a', 'success'), /CONTROL_CYCLE/);
});

test('automatic join refuses non-forks and already extended branch tails', () => {
  assert.throws(() => addJoinForFork(base, 'root', 'a', 'success', 'and'), /FORK_REQUIRED/);
  const extended = connectNodes(fork(), 'root', 'b', 'done', 'success');
  assert.throws(() => addJoinForFork(extended, 'root', 'a', 'success', 'and'), /JOIN_TAIL_REQUIRED/);
});

test('deleting one explicit edge preserves sibling edge comments, identity and exact YAML', () => {
  const source = base.replace('edges: [] # edge list comment', `edges:
  # first edge
  - {id: ab, from: {node: a, port: success}, to: {node: b}} # remove
  # retained edge
  - id: ac
    from: {node: a, port: success} # preserve inline
    to: {node: c}
# end of graph`);
  const retained = source.slice(source.indexOf('  # retained edge'));
  const deleted = removeEdge(source, 'root', edge(source, 'a', 'b'));
  assert.ok(deleted.endsWith(retained));
  assert.equal(graph(deleted).edges.length, 1);
  const added = connectNodes(deleted, 'root', 'c', 'done', 'success');
  assert.ok(added.includes('    from: {node: a, port: success} # preserve inline'));
  assert.ok(added.includes('# end of graph'));
});

test('flow edge deletion and append retain neighboring comments and legal trailing separators', () => {
  const source = base.replace('edges: [] # edge list comment', `edges: [
  {id: ab, from: {node: a, port: success}, to: {node: b}}, # keep marker
  {id: ac, from: {node: a, port: success}, to: {node: c}},
]`);
  const deleted = removeEdge(source, 'root', edge(source, 'a', 'c'));
  assert.ok(deleted.includes('# keep marker'));
  const next = connectNodes(deleted, 'root', 'c', 'done', 'success');
  assert.equal(graph(next).edges.length, 2);
  assert.ok(next.includes('# keep marker'));
});

test('removing the last block edge leaves a valid empty list', () => {
  const source = base.replace('edges: [] # edge list comment', 'edges:\n  - {id: ab, from: {node: a, port: success}, to: {node: b}}\n# after');
  const next = removeEdge(source, 'root', edge(source, 'a', 'b'));
  assert.deepEqual(parse(next).edges, []);
  assert.ok(next.includes('# after'));
  assert.equal(graph(connectNodes(next, 'root', 'a', 'c', 'failure')).edges.length, 1);
});

test('edge stale input identity is rejected and node deletion removes its control edges only', () => {
  let source = addJoinForFork(fork(), 'root', 'a', 'success', 'and');
  const selected = edge(source, 'b', 'join');
  assert.throws(() => removeEdge(source, 'root', { ...selected, input: 'c' }), /EDGE_STALE/);
  assert.throws(() => removeNode(source, 'root', 'a'), /ENTRY_REFERENCED/);
  source = removeNode(source, 'root', 'b');
  assert.equal(parse(source).nodes.b, undefined);
  assert.ok(graph(source).edges.every(item => item.source !== 'b' && item.target !== 'b'));
  assert.deepEqual(parse(source).nodes.join.inputs, ['b', 'c']); // compiler diagnoses the retained unresolved ownership
  assert.throws(() => setEntry(source, 'root', 'c'), /ENTRY_HAS_OWNER/);
});

test('v2 structural bodies remain visible and independently editable', () => {
  const source = base.replace('a: {kind: success}', 'a: {kind: retry, body: recovery, max_attempts: 2, retry_on: [X]}');
  const view = graph(source);
  assert.equal(view.edges.find(item => item.source === 'a')?.slot, 'body');
  assert.throws(() => removeNode(source, 'root', 'recovery'), /CONTROL_REFERENCE_EXISTS/);
  assert.equal(parse(connectNodes(source, 'root', 'a', 'b', 'body')).nodes.a.body, 'b');
});

test('v2 subgraphs inherit edges and runtime keys follow explicit as well as structural links', () => {
  let source = addSubgraph(base, 'root');
  source = updateNode(source, 'root', 'b', { kind: 'subgraph', graph: 'root' });
  source = connectNodes(source, 'root', 'a', 'b', 'success');
  const parsed = parseBlueprint(source).graphs;
  assert.deepEqual(parse(source).subgraphs.root.edges, []);
  assert.equal(parsed[1].schema, 'mission-blueprint/2');
  const index = createRuntimeGraphIndex(parsed);
  assert.equal(index.nodeKey(parsed[0], 'b'), 'b');
  assert.equal(index.nodeKey(parsed[1], 'done'), 'root/done');
  assert.equal(index.nodeKey(parsed[0], 'c'), undefined);
});

test('independent v2 evaluation catalog and optional report retain exact Blueprint source', () => {
  const definition = { schema: 'mission-evaluation/2', metrics: { position: { kind: 'position_error', entity_id: 'objects.cube', target: [0, 0, 0], tolerance: 0.02 } } };
  let source = updateEvaluation(fork(), definition);
  assert.deepEqual(readEvaluation(source), definition);
  assert.equal(parse(source).behavior.task.schema, 'mission-blueprint/2');
  const graphSource = source.slice(source.indexOf('behavior:'));
  source = updateEvaluation(source, { ...definition, report: { boundary: 'execution_end', metrics: ['position'], aggregate: { require_pass: ['position'], weights: {}, missing: 'error' } } });
  assert.equal(source.slice(source.indexOf('behavior:')), graphSource);
  assert.ok(source.includes('# unified source'));
});

test('ambiguous edges refuse graph edits instead of drawing a different graph', () => {
  for (const invalid of [
    'edges: {}',
    'edges: [{id: x, from: {node: a, port: settled}, to: {node: b}}]',
    'edges: [{id: x, from: {node: a, port: success}, to: {node: b}}, {id: x, from: {node: a, port: success}, to: {node: c}}]',
  ]) assert.ok(parseBlueprint(base.replace('edges: [] # edge list comment', invalid)).error);
});

test('automatic join uses a failure marker’s reachable outlet without inventing success', () => {
  const source = updateNode(fork(), 'root', 'b', { kind: 'fail', code: 'NOT_READY' });
  const joined = addJoinForFork(source, 'root', 'a', 'success', 'or');
  assert.equal(edge(joined, 'b', 'join').slot, 'failure');
  assert.equal(edge(joined, 'b', 'join').input, 'b');
});
