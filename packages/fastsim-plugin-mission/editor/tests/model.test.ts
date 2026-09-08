import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';
import {
  addNode, connectNodes, getNodeTemplate, parseBlueprint, parseNodeAttributes, removeEdge,
  removeNode, setEntry, updateNode,
} from '../src/model/blueprint.ts';

const source = `# document header
schema: mission-blueprint/3
name: example
entry: first # entry comment
# first comment
first:
  kind: sequence
  children: [measure, finish] # ordering
# metric comment
measure:
  kind: evaluation
  metric_id: accuracy
# terminal comment
finish: {kind: success} # terminal stays
# trailing document comment
`;

function graph(text: string, id = 'root') {
  const parsed = parseBlueprint(text);
  assert.equal(parsed.error, undefined);
  const found = parsed.graphs.find(item => item.id === id);
  assert.ok(found);
  return found;
}

function node(text: string, id: string, graphId = 'root') {
  const found = graph(text, graphId).nodes.find(item => item.id === id);
  assert.ok(found);
  return found;
}

test('reads the actual example and derives control edges from authoritative fields', () => {
  const example = readFileSync(new URL('../../examples/blueprint/single-robot-parts.yaml', import.meta.url), 'utf8');
  const actual = graph(example);
  assert.equal(actual.name, 'single-robot-independent-parts');
  assert.equal(actual.nodes.length, 19);
  assert.deepEqual(actual.edges.filter(edge => edge.source === 'prepare').map(edge => [edge.slot, edge.target]), [
    ['success', 'left_action'], ['success', 'right_motion'],
  ]);
  assert.equal(actual.edges.some(edge => edge.source === 'measure'), false);
});

test('node replacement preserves every other node, outer text, and comments byte for byte', () => {
  const prefix = source.slice(0, source.indexOf('  kind: evaluation'));
  const suffix = source.slice(source.indexOf('# terminal comment'));
  const edited = updateNode(source, 'root', 'measure', { kind: 'evaluation', metric_id: 'distance', title: 'Distance' });
  assert.ok(edited.startsWith(prefix));
  assert.ok(edited.endsWith(suffix));
  assert.deepEqual(node(edited, 'measure').data, { kind: 'evaluation', metric_id: 'distance', title: 'Distance' });
});

test('preserves CRLF when replacing block nodes and adding new nodes', () => {
  const crlf = source.replace(/\n/g, '\r\n');
  const replaced = updateNode(crlf, 'root', 'measure', { kind: 'evaluation', metric_id: 'distance' });
  const edited = addNode(replaced, 'root', '_new', 'success');
  assert.equal(/(^|[^\r])\n/.test(edited), false);
  assert.ok(edited.includes('# terminal comment\r\n'));
  assert.equal(node(edited, '_new').kind, 'success');
});

test('title changes preserve comments and formatting inside unchanged nested node attributes', () => {
  const text = `schema: mission-blueprint/3\r
name: annotated\r
entry: move\r
move: # node annotation\r
  kind: action # kind annotation\r
  title: 'Old title' # title annotation\r
  # recipe annotation\r
  action:\r
    name: move\r
    type: move_to_joint_state\r
    robot: robot\r
    motions:\r
      move:\r
        kind: joints\r
        arm: arm\r
        joints: {joint1: 0.25} # calibrated target\r
`;
  const data = { ...node(text, 'move').data, title: 'New title' };
  const edited = updateNode(text, 'root', 'move', data);
  assert.equal(edited, text.replace("'Old title'", '"New title"'));
  assert.equal(updateNode(edited, 'root', 'move', data), edited);
});

test('edits a nested Run while keeping plugin config and scene text untouched', () => {
  const prefix = '# Run settings\nplugins:\n  mission:\n    config:\n      blueprint: {control_enabled: false} # settings\nscenario:\n  scene: {entities: []} # scene\n  behavior:\n    task:\n';
  const text = prefix + source.split('\n').filter(Boolean).map(line => '      ' + line).join('\n') + '\n';
  const edited = updateNode(text, 'root', 'finish', { kind: 'fail', code: 'STOP' });
  assert.ok(edited.startsWith(prefix));
  assert.equal(node(edited, 'finish').data.code, 'STOP');
});

test('supports a Scenario fragment and scoped subgraph edits including a subgraph named root', () => {
  const text = `behavior:
  task:
    schema: mission-blueprint/3
    name: scoped
    entry: first
    first:
      kind: subgraph
      graph: root
    subgraphs:
      root:
        entry: first
        first:
          kind: success
      helper:
        entry: first
        first:
          kind: success
`;
  const edited = updateNode(text, 'subgraph:root', 'first', { kind: 'fail', code: 'INNER' });
  assert.equal(node(edited, 'first').kind, 'subgraph');
  assert.equal(node(edited, 'first', 'helper').kind, 'success');
  assert.equal(node(edited, 'first', 'subgraph:root').data.code, 'INNER');
  assert.equal(graph(edited, 'subgraph:root').name, 'root');
});

test('reports malformed YAML, duplicate keys, nonstring keys and nonfinite values', () => {
  for (const text of [source + 'bad: [', source + 'name: duplicate\n', source + '42: invalid\n', source + 'bad: .nan\n']) {
    const parsed = parseBlueprint(text);
    assert.deepEqual(parsed.graphs, []);
    assert.ok(parsed.error);
    assert.throws(() => updateNode(text, 'root', 'measure', { kind: 'success' }));
  }
});

test('rejects plain number spellings whose Python and YAML 1.2 interpretations differ', () => {
  for (const value of ['010', '0o10', '1e3', '1.0e3', '1_000', '12:30', '0b10', '0x10', '9007199254740993']) {
    assert.match(parseBlueprint(source.replace('metric_id: accuracy', `metric_id: accuracy\n  number: ${value}`)).error!, /YAML_NUMBER_/);
    assert.equal(parseBlueprint(source.replace('metric_id: accuracy', `metric_id: accuracy\n  number: "${value}"`)).error, undefined);
  }
  for (const value of ['10', '-10', '1.0e+3', '0.00001']) {
    assert.equal(parseBlueprint(source.replace('metric_id: accuracy', `metric_id: accuracy\n  number: ${value}`)).error, undefined);
  }
});

test('new numerical values and numeric-looking strings serialize identically for both loaders', () => {
  const text = updateNode(source, 'root', 'measure', { kind: 'action', action: { name: 'move', type: 'move_to_joint_state', robot: '12:30', motions: { move: { kind: 'joints', arm: 'arm', joints: { joint1: 1e-8 } } } } });
  assert.ok(text.includes('1.0e-8'));
  assert.ok(text.includes('"12:30"'));
  assert.equal((node(text, 'measure').data.action as Record<string, unknown>).robot, '12:30');
  assert.deepEqual(((node(text, 'measure').data.action as Record<string, unknown>).motions as Record<string, unknown>).move, { kind: 'joints', arm: 'arm', joints: { joint1: 1e-8 } });
  const replaced = updateNode(text, 'root', 'measure', { kind: 'success' });
  assert.deepEqual(node(replaced, 'measure').data, { kind: 'success' });
});

test('rejects anchors, alias editing, explicit tags, and multiple documents', () => {
  for (const text of [
    source.replace('finish: {kind: success}', 'finish: &shared {kind: success}'),
    source.replace('finish: {kind: success}', 'finish: *shared'),
    source.replace('metric_id: accuracy', 'metric_id: !!str accuracy'),
    source + '---\nother: document\n',
  ]) {
    assert.ok(parseBlueprint(text).error);
    assert.throws(() => addNode(text, 'root', 'new', 'success'));
  }
});

test('rejects YAML 1.1 directives which would change the codec boolean contract', () => {
  assert.match(parseBlueprint('%YAML 1.1\n---\n' + source).error!, /YAML_VERSION_UNSUPPORTED/);
  assert.equal(parseBlueprint('%YAML 1.2\n---\n' + source).error, undefined);
});

test('node YAML cannot normalize spellings rejected by the full document', () => {
  for (const value of ['010', '0o10', '1e3', '1.0e3', '1_000', '12:30', '0b10', '0x10', '9007199254740993']) {
    const attributes = `kind: checkpoint\noperation: restore\ncheckpoint: before_action\nmax_restores: ${value}\n`;
    assert.throws(() => parseNodeAttributes(attributes), /YAML_NUMBER_/);
    assert.match(parseBlueprint(source.replace('metric_id: accuracy', `metric_id: accuracy\n  number: ${value}`)).error!, /YAML_NUMBER_/);
  }
});

test('node YAML applies the same version, key, tag, alias, finite and budget policy', () => {
  const rejected: [string, RegExp][] = [
    ['kind: [', /DOCUMENT_PARSE_FAILED/],
    ['kind: success\nkind: fail\n', /DOCUMENT_PARSE_FAILED/],
    ['kind: success\n42: value\n', /STRING_REQUIRED/],
    ['kind: success\nvalue: .inf\n', /VALUE_INVALID/],
    ['kind: success\nvalue: .nan\n', /VALUE_INVALID/],
    ['kind: &shared success\n', /YAML_ANCHOR_FORBIDDEN/],
    ['kind: *shared\n', /YAML_ALIAS_FORBIDDEN/],
    ['kind: !!str success\n', /YAML_TAG_FORBIDDEN/],
    ['%YAML 1.1\n---\nkind: success\n', /YAML_VERSION_UNSUPPORTED/],
    ['kind: success\n---\nkind: fail\n', /DOCUMENT_PARSE_FAILED/],
    ['[success]', /MAPPING_REQUIRED/],
    [`kind: success\nnested: ${'['.repeat(130)}0${']'.repeat(130)}\n`, /DOCUMENT_DEPTH_EXCEEDED/],
    [`kind: success\nvalue: ${'x'.repeat(8 * 1_048_576)}\n`, /DOCUMENT_BUDGET_EXCEEDED/],
  ];
  for (const [attributes, error] of rejected) assert.throws(() => parseNodeAttributes(attributes), error);
});

test('ordinary node YAML retains portable parameters and applies without changing other nodes', () => {
  const attributes = `%YAML 1.2
---
kind: action
action:
  name: move
  type: move_to_joint_state
  robot: "010"
  motions:
    move:
      kind: joints
      arm: arm
      joints: {joint1: 1.0e-8, joint2: 0.25}
bindings:
  - {path: [motions, move, joints, joint2], type: number, value: {input: angle}}
`;
  const data = parseNodeAttributes(attributes);
  const action = data.action as Record<string, unknown>;
  assert.equal(action.robot, '010');
  assert.deepEqual((action.motions as Record<string, unknown>).move, { kind: 'joints', arm: 'arm', joints: { joint1: 1e-8, joint2: 0.25 } });
  const edited = updateNode(source, 'root', 'measure', data);
  assert.deepEqual(node(edited, 'measure').data, data);
  assert.deepEqual(node(edited, 'finish').data, node(source, 'finish').data);
  assert.ok(edited.includes('# terminal stays'));
});

test('changed block properties quote numeric-looking strings and normalize exponent numbers', () => {
  const text = `schema: mission-blueprint/3
name: numeric
entry: move
move:
  kind: action
  action:
    name: move
    type: move_to_joint_state
    robot: robot
    motions:
      move:
        kind: joints
        arm: arm
        joints:
          joint1: 0
`;
  const edited = updateNode(text, 'root', 'move', {
    ...node(text, 'move').data,
    action: { name: 'move', type: 'move_to_joint_state', robot: 'robot', motions: { move: { kind: 'joints', arm: '12:30', joints: { joint1: 1e-8 } } } },
  });
  assert.ok(edited.includes('1.0e-8'));
  assert.ok(edited.includes('"12:30"'));
  assert.deepEqual(((node(edited, 'move').data.action as Record<string, unknown>).motions as Record<string, unknown>).move, { kind: 'joints', arm: '12:30', joints: { joint1: 1e-8 } });
});

test('does not confuse runtime plugin settings with a Blueprint authoring document', () => {
  assert.ok(parseBlueprint('plugins: {mission: {config: {task: {blueprint: {}}}}}').error);
});

test('templates cover every compiler node kind and return independent values', () => {
  for (const kind of ['sequence', 'switch', 'join', 'checkpoint', 'foreach', 'subgraph', 'evaluation', 'action', 'success', 'fail']) {
    assert.equal(getNodeTemplate(kind).kind, kind);
  }
  const template = getNodeTemplate('sequence');
  (template.children as unknown[]).push('changed');
  assert.deepEqual(getNodeTemplate('sequence').children, []);
  assert.deepEqual(getNodeTemplate('action'), {
    kind: 'action', action: { type: 'move_to_joint_state', joints: { joint1: 0 } },
  });
  for (const kind of ['motion', 'coordinated_motion']) {
    assert.throws(() => getNodeTemplate(kind), /NODE_KIND_INVALID/);
    assert.throws(() => addNode(source, 'root', 'forbidden', kind), /NODE_KIND_INVALID/);
    assert.throws(() => updateNode(source, 'root', 'first', { kind }), /NODE_KIND_INVALID/);
  }
  assert.throws(() => getNodeTemplate('__proto__'), /NODE_KIND_INVALID/);
});

test('new node identifiers match the compiler and duplicates are rejected', () => {
  assert.equal(node(addNode(source, 'root', '_new-node', 'success'), '_new-node').kind, 'success');
  for (const id of ['first', 'bad.name', '1bad', 'bad: id']) assert.throws(() => addNode(source, 'root', id, 'success'));
  assert.throws(() => updateNode(source, 'root', 'measure', { kind: 'evaluation', metric_id: undefined }), /VALUE_INVALID/);
});

test('flow mappings and JSON documents support local add, edit and removal', () => {
  let text = '{"schema":"mission-blueprint/3","name":"flow","entry":"first","first":{"kind":"sequence","children":["second"]},"second":{"kind":"success"}}';
  text = addNode(text, 'root', 'third', 'success');
  text = updateNode(text, 'root', 'second', { kind: 'fail', code: 'SECOND' });
  text = removeNode(text, 'root', 'second');
  assert.deepEqual(node(text, 'first').data.children, []);
  assert.equal(node(text, 'third').kind, 'success');
  assert.equal(graph(text).nodes.length, 2);
});

test('complete property replacement can remove multiple adjacent fields in a flow node', () => {
  const text = source.replace('finish: {kind: success}', 'finish: {kind: fail, code: STOP, message: stopped}');
  const edited = updateNode(text, 'root', 'finish', { kind: 'success' });
  assert.deepEqual(node(edited, 'finish').data, { kind: 'success' });
  assert.ok(edited.includes('# terminal stays'));
});

test('adds the first node to an empty flow nodes mapping', () => {
  const text = 'schema: mission-blueprint/3\nname: empty\nentry: first\n# empty\n';
  const edited = addNode(text, 'root', 'first', 'success');
  assert.ok(edited.includes('# empty\n'));
  assert.equal(node(edited, 'first').kind, 'success');
});

test('connects list ports without introducing a second edges mapping', () => {
  let text = addNode(source, 'root', 'third', 'success');
  text = connectNodes(text, 'root', 'first', 'third', 'children');
  assert.deepEqual(node(text, 'first').data.children, ['measure', 'finish', 'third']);
  assert.ok(text.includes('# ordering'));
  assert.equal(text.includes('\nedges:'), false);
  assert.equal(connectNodes(text, 'root', 'first', 'third', 'children'), text);
  const edge = graph(text).edges.find(item => item.target === 'third')!;
  text = removeEdge(text, 'root', edge);
  assert.deepEqual(node(text, 'first').data.children, ['measure', 'finish']);
  assert.throws(() => removeEdge(text, 'root', edge), /EDGE_STALE/);
});

test('connects each real scalar and parallel port and retains required empty draft ports', () => {
  for (const [kind, slot] of [
    ['switch', 'ready'], ['switch', 'otherwise'], ['checkpoint', 'success'], ['checkpoint', 'failure'], ['foreach', 'body'], ['action', 'success'], ['action', 'failure'],
  ]) {
    let text = updateNode(source, 'root', 'first', getNodeTemplate(kind!));
    text = connectNodes(text, 'root', 'first', 'finish', slot!);
    const edge = graph(text).edges.find(item => item.slot === slot)!;
    assert.equal(edge.target, 'finish');
    text = removeEdge(text, 'root', edge);
    assert.equal(graph(text).edges.some(item => item.slot === slot), false);
    if (['if_true', 'if_false', 'body'].includes(slot!)) assert.equal(node(text, 'first').data[slot!], '');
  }
});

test('rejects invalid ports and container cycles but permits explicit return edges', () => {
  assert.throws(() => connectNodes(source, 'root', 'measure', 'finish', 'children'), /EDGE_SLOT_INVALID/);
  assert.throws(() => connectNodes(source, 'root', 'finish', 'measure', 'failure'), /EDGE_SLOT_INVALID/);
  assert.throws(() => connectNodes(source, 'root', 'measure', 'finish', 'success'), /NODE_MULTIPLE_OWNERS/);
  assert.throws(() => connectNodes(source, 'root', 'first', 'first', 'children'), /CONTROL_CYCLE/);
  assert.deepEqual(node(connectNodes(source, 'root', 'measure', 'first', 'success'), 'measure').data.next, {success: ['first']});
});

test('deletes safe list and optional continuation references while preserving other comments', () => {
  let text = source.replace('metric_id: accuracy', 'metric_id: accuracy\n  next: {success: [extra]} # optional');
  text = addNode(text, 'root', 'extra', 'success');
  text = removeNode(text, 'root', 'extra');
  assert.deepEqual(node(text, 'measure').data.next, {});
  text = removeNode(text, 'root', 'measure');
  assert.deepEqual(node(text, 'first').data.children, ['finish']);
  assert.ok(text.includes('# terminal comment\nfinish: {kind: success} # terminal stays\n'));
});

test('refuses deletion of graph entry or required single-target control links', () => {
  assert.throws(() => removeNode(source, 'root', 'first'), /ENTRY_REFERENCED/);
  const text = updateNode(source, 'root', 'first', { kind: 'foreach', body: 'measure', items: [1], max_items: 1 });
  assert.throws(() => removeNode(text, 'root', 'measure'), /CONTROL_REFERENCE_EXISTS/);
});

test('refuses deletion while node attributes or graph outputs consume its data', () => {
  const withNodeRef = updateNode(source, 'root', 'finish', { kind: 'switch', match: 'first', cases: [{port: 'matched', when: {from: {node: 'measure', output: 'passed'}}}], default: 'otherwise' });
  assert.throws(() => removeNode(withNodeRef, 'root', 'measure'), /DATA_REFERENCE_EXISTS/);
  const withOutput = source + 'outputs:\n  accuracy: {from: {node: measure, output: value}}\n';
  assert.throws(() => removeNode(withOutput, 'root', 'measure'), /DATA_REFERENCE_EXISTS/);
});

test('literal objects and another subgraph with the same node ID are not cross-scope data refs', () => {
  const text = source + `outputs:
  sample: {literal: {from: {node: measure, output: value}}}
subgraphs:
  helper:
    entry: measure
    measure: {kind: evaluation, metric_id: accuracy}
    outputs:
      sample: {from: {node: measure, output: value}}
`;
  const edited = removeNode(text, 'root', 'measure');
  assert.equal(node(edited, 'measure', 'helper').kind, 'evaluation');
});

test('changes entry locally and refuses selecting an owned node', () => {
  assert.throws(() => setEntry(source, 'root', 'measure'), /ENTRY_HAS_OWNER/);
  let text = addNode(source, 'root', 'fresh', 'success');
  const before = text;
  text = setEntry(text, 'root', 'fresh');
  assert.equal(text, before.replace('entry: first # entry comment', 'entry: "fresh" # entry comment'));
  assert.equal(graph(text).entry, 'fresh');
});
