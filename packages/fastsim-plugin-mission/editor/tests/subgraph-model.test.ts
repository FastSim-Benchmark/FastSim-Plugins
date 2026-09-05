import assert from 'node:assert/strict';
import test from 'node:test';
import { addSubgraph, parseBlueprint, parseNodeAttributes, removeSubgraph } from '../src/model/blueprint.ts';

const source = `# author header
schema: mission-blueprint/1
name: subgraph-authoring
entry: done # main entry
nodes:
  done: {kind: success} # keep main
`;
const empty = { entry: 'done', nodes: { done: { kind: 'success' } } };

function document(text: string) { return parseNodeAttributes(text); }
function definition(text: string, id: string) {
  return (document(text).subgraphs as Record<string, unknown>)[id];
}

test('adds the first complete subgraph without reserializing the main graph', () => {
  const edited = addSubgraph(source, 'helper');
  assert.deepEqual(definition(edited, 'helper'), empty);
  assert.ok(edited.startsWith('# author header\n'));
  assert.ok(edited.endsWith(source.slice(source.indexOf('schema:'))));
  const parsed = parseBlueprint(edited);
  assert.equal(parsed.error, undefined);
  assert.deepEqual(parsed.graphs.map(graph => [graph.id, graph.entry]), [['root', 'done'], ['helper', 'done']]);
});

test('preserves BOM, document directives and root indentation when prepending definitions', () => {
  const plain = source.slice(source.indexOf('schema:'));
  for (const [prefix, body] of [
    ['\ufeff', plain],
    ['%YAML 1.2\n---\n', plain],
    ['', plain.replace(/^/gm, '  ')],
  ]) {
    const input = prefix + body;
    const edited = addSubgraph(input, 'helper');
    assert.ok(edited.startsWith(prefix));
    assert.deepEqual(definition(edited, 'helper'), empty);
    const actual = document(edited);
    delete actual.subgraphs;
    assert.deepEqual(actual, document(input));
    assert.equal(parseBlueprint(edited).error, undefined);
  }
});

test('adds to existing definitions and preserves CRLF, other comments and all outer fields', () => {
  const original = (source + `subgraphs:
  # existing helper annotation
  first:
    entry: done
    nodes:
      done: {kind: success} # existing definition
# document tail
`).replace(/\n/g, '\r\n');
  const prefix = 'plugins:\r\n  mission: {config: {blueprint: {control_enabled: false}}}\r\nscenario:\r\n  scene: {entities: []} # scene annotation\r\n  behavior:\r\n    task:\r\n';
  const run = prefix + original.split('\r\n').filter(Boolean).map(line => `      ${line}`).join('\r\n') + '\r\n';
  const edited = addSubgraph(run, 'second');
  assert.ok(edited.startsWith(prefix));
  assert.equal(/(^|[^\r])\n/.test(edited), false);
  const before = document(run);
  const after = document(edited);
  const scenario = after.scenario as { behavior: { task: { subgraphs: Record<string, unknown> } } };
  assert.deepEqual(scenario.behavior.task.subgraphs.second, empty);
  delete scenario.behavior.task.subgraphs.second;
  assert.deepEqual(after, before);
  for (const comment of ['# existing helper annotation', '# existing definition', '# document tail', '# keep main']) {
    assert.ok(edited.includes(comment));
  }
  assert.equal(removeSubgraph(edited, 'second'), run);
});

test('flow documents, JSON, empty mappings and trailing commas support local additions', () => {
  for (const input of [
    JSON.stringify(document(source)),
    source + 'subgraphs: {}\n',
    source + 'subgraphs: {first: {entry: done, nodes: {done: {kind: success}}}, # keep flow comment\n}\n',
  ]) {
    const edited = addSubgraph(input, 'added');
    assert.deepEqual(definition(edited, 'added'), empty);
    assert.equal(parseBlueprint(edited).error, undefined);
    if (input.includes('# keep flow comment')) assert.ok(edited.includes('# keep flow comment'));
  }
});

test('subgraph name root uses its separate editor scope and cannot remove the main graph', () => {
  const edited = addSubgraph(source, 'root');
  const parsed = parseBlueprint(edited);
  assert.deepEqual(parsed.graphs.map(graph => [graph.id, graph.name]), [['root', 'subgraph-authoring'], ['subgraph:root', 'root']]);
  assert.throws(() => removeSubgraph(edited, 'root'), /ROOT_GRAPH_REMOVE_FORBIDDEN/);
  const removed = removeSubgraph(edited, 'subgraph:root');
  assert.deepEqual(document(removed).nodes, document(source).nodes);
  assert.deepEqual(document(removed).subgraphs, {});
  assert.equal(parseBlueprint(removed).graphs.length, 1);
});

test('rejects duplicate and invalid authored names, including trailing newlines', () => {
  assert.throws(() => addSubgraph(addSubgraph(source, 'helper'), 'helper'), /SUBGRAPH_ID_DUPLICATE/);
  for (const id of ['', 'with space', '1first', '中文', 'a/b', 'subgraph:root', 'a'.repeat(129), 'helper\n', 'helper\r\n']) {
    assert.throws(() => addSubgraph(source, id), /SUBGRAPH_ID_INVALID/);
  }
  for (const id of ['_helper', 'A-b_2', 'a'.repeat(128), '__proto__']) {
    assert.deepEqual(definition(addSubgraph(source, id), id), empty);
  }
});

test('allows 128 definitions and refuses the 129th without changing source', () => {
  const subgraphs = Object.fromEntries(Array.from({ length: 127 }, (_, index) => [`helper_${index}`, empty]));
  const input = JSON.stringify({ ...document(source), subgraphs });
  const full = addSubgraph(input, 'last');
  assert.equal(Object.keys(document(full).subgraphs as object).length, 128);
  assert.throws(() => addSubgraph(full, 'overflow'), /SUBGRAPH_BUDGET_EXCEEDED/);
  assert.deepEqual(definition(full, 'last'), empty);
});

test('removes an unreferenced definition while preserving other definitions and comments', () => {
  const input = source + `subgraphs:
  # first annotation
  first: {entry: done, nodes: {done: {kind: success}}} # untouched first
  remove_me:
    entry: done
    nodes:
      done: {kind: success}
  # last annotation
  last: {entry: done, nodes: {done: {kind: success}}} # untouched last
# outside tail
`;
  const edited = removeSubgraph(input, 'remove_me');
  assert.deepEqual(document(edited).nodes, document(input).nodes);
  assert.deepEqual(document(edited).subgraphs, { first: empty, last: empty });
  assert.ok(edited.includes('first: {entry: done, nodes: {done: {kind: success}}} # untouched first'));
  assert.ok(edited.includes('# last annotation\n  last: {entry: done, nodes: {done: {kind: success}}} # untouched last'));
  assert.ok(edited.endsWith('# outside tail\n'));
});

test('deletes the last block or flow definition into an explicit empty mapping', () => {
  for (const input of [
    source + 'subgraphs:\n  only:\n    entry: done\n    nodes:\n      done: {kind: success}\n',
    source + 'subgraphs: {only: {entry: done, nodes: {done: {kind: success}}}, # tail comment\n}\n',
  ]) {
    const edited = removeSubgraph(input, 'only');
    assert.deepEqual(document(edited).subgraphs, {});
    assert.equal(parseBlueprint(edited).error, undefined);
    if (input.includes('# tail comment')) assert.ok(edited.includes('# tail comment'));
  }
});

test('all static calls in the main graph, other subgraphs or the same definition prevent deletion', () => {
  const base = document(addSubgraph(source, 'target'));
  const mainCall = { ...base, nodes: { done: { kind: 'success' }, disconnected: { kind: 'subgraph', graph: 'target' } } };
  const otherCall = { ...base, subgraphs: { target: empty, caller: { entry: 'call', nodes: { call: { kind: 'subgraph', graph: 'target' } } } } };
  const selfCall = { ...base, subgraphs: { target: { entry: 'call', nodes: { call: { kind: 'subgraph', graph: 'target' } } } } };
  for (const value of [mainCall, otherCall, selfCall]) {
    assert.throws(() => removeSubgraph(JSON.stringify(value), 'target'), /SUBGRAPH_REFERENCED/);
  }
  const rootCall = { ...document(addSubgraph(source, 'root')), nodes: { done: { kind: 'subgraph', graph: 'root' } } };
  assert.throws(() => removeSubgraph(JSON.stringify(rootCall), 'subgraph:root'), /SUBGRAPH_REFERENCED/);
});

test('ordinary nested data that resembles a call does not prevent deletion', () => {
  const input = JSON.stringify({ ...document(addSubgraph(source, 'target')),
    inputs: { settings: { type: 'object', default: { kind: 'subgraph', graph: 'target' } } },
    nodes: { done: { kind: 'success', arbitrary: { literal: { kind: 'subgraph', graph: 'target' } } } },
  });
  const edited = removeSubgraph(input, 'target');
  assert.deepEqual(document(edited).subgraphs, {});
  assert.deepEqual(document(edited).inputs, document(input).inputs);
});

test('missing definitions and malformed documents fail explicitly', () => {
  assert.throws(() => removeSubgraph(source, 'missing'), /SUBGRAPH_NOT_FOUND/);
  assert.throws(() => removeSubgraph(source, 'bad/id'), /SUBGRAPH_ID_INVALID/);
  for (const input of [source + 'subgraphs: []\n', source + 'invalid: [', source + 'name: duplicate\n']) {
    assert.throws(() => addSubgraph(input, 'helper'));
    assert.throws(() => removeSubgraph(input, 'helper'));
  }
});

test('adding definitions preserves EOF block scalar values without adding a newline', () => {
  for (const input of [
    'schema: mission-blueprint/1\nname: eof\nentry: done\nnodes:\n  done:\n    kind: fail\n    code: STOP\n    message: |+\n      last line',
    source + 'subgraphs:\n  existing:\n    entry: done\n    nodes:\n      done:\n        kind: fail\n        code: STOP\n        message: |+\n          last line',
  ]) {
    const edited = addSubgraph(input, 'added');
    assert.equal(edited.endsWith('\n'), false);
    const expected = document(input);
    const actual = document(edited);
    const subgraphs = actual.subgraphs as Record<string, unknown>;
    delete subgraphs.added;
    if (!Object.hasOwn(expected, 'subgraphs')) delete actual.subgraphs;
    assert.deepEqual(actual, expected);
  }
});
