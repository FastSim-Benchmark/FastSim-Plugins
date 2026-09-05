import assert from 'node:assert/strict';
import { test } from 'node:test';
import { formatAttributes, parseBlueprint, parseNodeAttributes, readEvaluation, updateEvaluation } from '../src/model/blueprint.ts';

const blueprint = [
  'schema: mission-blueprint/1', 'name: evaluation-example', 'entry: done',
  'nodes:', '  done: {kind: success} # node comment', '',
].join('\n');
const metricText = [
  'schema: mission-evaluation/1', 'metrics:', '  placement:', '    kind: position_error',
  '    entity_id: objects.payload', '    target: [0.5, 0.0, 0.2] # target comment',
  '    tolerance: 0.01 # tolerance comment',
  '    score: {kind: linear, full_at: 0.0, zero_at: 0.1}',
  'aggregate:', '  weights: {placement: 1.0}', '  require_pass: [placement]', '  missing: error', '',
].join('\n');
const attributes = () => parseNodeAttributes(metricText);
const indent = (text: string, spaces: number) => text.replace(/(^|\n)([^\r\n]+)/g, '$1' + ' '.repeat(spaces) + '$2');
const scenario = '# scene comment\nscene: {objects: {}} # scene stays\nbehavior:\n  task:\n'
  + indent(blueprint, 4) + 'evaluation: # evaluation comment\n' + indent(metricText, 2) + '# document tail\n';
const taskFlow = JSON.stringify(parseNodeAttributes(blueprint));

function embeddedBlueprint(text: string): unknown {
  const document = parseNodeAttributes(text);
  const scenario = (document.scenario ?? document) as Record<string, unknown>;
  return (scenario.behavior as Record<string, unknown>).task;
}

test('reads absent and embedded evaluation independently of unrelated Run plugin settings', () => {
  assert.equal(readEvaluation(blueprint), null);
  assert.deepEqual(readEvaluation(scenario), attributes());
  const run = 'plugins: {mission: {config: {evaluation: {unrelated: true}}}}\nscenario:\n' + indent(scenario, 2);
  assert.deepEqual(readEvaluation(run), attributes());
  const detached = readEvaluation(run)!;
  detached.schema = 'changed';
  assert.deepEqual(readEvaluation(run), attributes());
});

test('semantic no-ops preserve bytes, key order, directives, markers and CRLF', () => {
  const original = ('%YAML 1.2\n--- # start\n' + scenario + '... # end\n# after marker\n').replace(/\n/g, '\r\n');
  const data = attributes();
  assert.equal(updateEvaluation(original, { aggregate: data.aggregate, metrics: data.metrics, schema: data.schema }), original);
  assert.equal(updateEvaluation(blueprint, null), blueprint);
});

test('a single nested metric change preserves every unrelated byte in Scenario and Run', () => {
  const data = attributes();
  (data.metrics as Record<string, Record<string, unknown>>).placement.tolerance = 0.02;
  const run = 'schema: fastsim/2\nbackend: isaaclab # backend stays\nscenario:\n'
    + indent(scenario, 2) + 'plugins: {mission: {config: {keep: true}}} # plugins stay\n';
  for (const original of [scenario, run, run.replace(/\n/g, '\r\n')]) {
    assert.equal(updateEvaluation(original, data), original.replace('tolerance: 0.01', 'tolerance: 0.02'));
  }
});

test('inserting and removing evaluation preserves Blueprint and outer Run bytes', () => {
  const before = 'schema: fastsim/2\nscenario:\n  behavior:\n    task:\n' + indent(blueprint, 6);
  const after = 'plugins: {mission: {config: {keep: true}}} # keep\n';
  const original = before + after;
  const changed = updateEvaluation(original, attributes());
  assert.ok(changed.startsWith('schema: fastsim/2\nscenario:\n'));
  assert.ok(changed.includes('  behavior:\n    task:\n' + indent(blueprint, 6)));
  assert.ok(changed.endsWith(after));
  assert.deepEqual(readEvaluation(changed), attributes());
  assert.equal(updateEvaluation(changed, null), original);
});

test('invalid explicit null or scalar evaluation can be replaced or removed, never read as missing', () => {
  for (const value of ['null', 'invalid', '']) {
    const original = 'behavior: {task: ' + taskFlow + '}\nevaluation: ' + value + ' # field comment\n';
    assert.throws(() => readEvaluation(original), /MAPPING_REQUIRED/);
    assert.equal(readEvaluation(updateEvaluation(original, null)), null);
    const changed = updateEvaluation(original, attributes());
    assert.ok(changed.endsWith(' # field comment\n'));
    assert.deepEqual(readEvaluation(changed), attributes());
  }
});

test('standalone wrapping preserves Blueprint source and document boundary annotations', () => {
  const prefix = '%YAML 1.2\n--- # start marker\n# author header\n';
  const suffix = '# trailing comment\n... # end marker\n# after document\n';
  const original = prefix + blueprint + suffix;
  const changed = updateEvaluation(original, attributes());
  assert.ok(changed.startsWith(prefix + 'evaluation: '));
  assert.ok(changed.includes('behavior:\n  task:\n' + indent(blueprint, 4)));
  assert.ok(changed.endsWith(suffix));
  assert.deepEqual(embeddedBlueprint(changed), parseNodeAttributes(original));
  assert.deepEqual(readEvaluation(changed), attributes());
  assert.equal(parseBlueprint(changed).error, undefined);
  assert.equal(updateEvaluation(changed, attributes()), changed);
  const removed = updateEvaluation(changed, null);
  assert.equal(readEvaluation(removed), null);
  assert.deepEqual(embeddedBlueprint(removed), parseNodeAttributes(original));
});

test('wrapping handles inline markers, indented roots, BOM and multiline flow maps', () => {
  const flow = '{schema: mission-blueprint/1, name: flow,\nentry: done, nodes: {done: {kind: success}}}';
  for (const original of ['--- ' + flow + ' # root comment\n...\n', indent(blueprint, 2), '\uFEFF' + blueprint, taskFlow]) {
    const changed = updateEvaluation(original, attributes());
    assert.deepEqual(embeddedBlueprint(changed), parseNodeAttributes(original));
    assert.deepEqual(readEvaluation(changed), attributes());
  }
});

test('wrapping retains CRLF and exact EOF block-scalar values for every chomping mode', () => {
  for (const mode of ['|', '|-', '|+', '>', '>-', '>+']) {
    for (const ending of ['', '\n', '\n\n']) {
      const original = ('%YAML 1.2\n---\nschema: mission-blueprint/1\nname: scalar\nentry: done\nnodes:\n'
        + '  done:\n    kind: fail\n    code: STOP\n    message: ' + mode + '\n      first line\n\n      final line' + ending)
        .replace(/\n/g, '\r\n');
      const changed = updateEvaluation(original, attributes());
      assert.equal(/(^|[^\r])\n/.test(changed), false);
      assert.deepEqual(embeddedBlueprint(changed), parseNodeAttributes(original));
      assert.equal(changed.endsWith('\r\n'), original.endsWith('\r\n'));
    }
  }
});

test('flow insertion honors trailing commas and preserves existing comments', () => {
  for (const original of ['{behavior: {task: ' + taskFlow + '}}', '{behavior: {task: ' + taskFlow + '}, # trailing comma\n}']) {
    const changed = updateEvaluation(original, attributes());
    assert.deepEqual(readEvaluation(changed), attributes());
    assert.deepEqual(embeddedBlueprint(changed), embeddedBlueprint(original));
    if (original.includes('# trailing comma')) assert.ok(changed.includes('# trailing comma'));
    assert.equal(readEvaluation(updateEvaluation(changed, null)), null);
  }
});

test('flow removal preserves preceding comments and recursive updates replace, add and empty fields', () => {
  const original = '{behavior: {task: ' + taskFlow + '}, # previous field comment\nevaluation: {keep: 1, old: 2} # own comment\n}';
  const removed = updateEvaluation(original, null);
  assert.ok(removed.includes('# previous field comment'));
  assert.equal(readEvaluation(removed), null);
  const changed = updateEvaluation(original, { keep: 1, added_a: {}, added_b: [1] });
  assert.deepEqual(readEvaluation(changed), { keep: 1, added_a: {}, added_b: [1] });
  const replaced = updateEvaluation(changed, { entirely_new: { other: 5 } });
  assert.deepEqual(readEvaluation(replaced), { entirely_new: { other: 5 } });
  assert.deepEqual(readEvaluation(updateEvaluation(replaced, {})), {});
});

test('recursive metric edits preserve unchanged metric comments and support multiple added fields', () => {
  const original = scenario.replace('    placement:', '    obsolete: {kind: linear_speed, entity_id: objects.old}\n    placement:');
  const data = attributes();
  const metrics = data.metrics as Record<string, unknown>;
  metrics.new_a = { kind: 'linear_speed', entity_id: 'objects.a' };
  metrics.new_b = { kind: 'linear_speed', entity_id: 'objects.b' };
  const changed = updateEvaluation(original, data);
  assert.ok(changed.includes('target: [0.5, 0.0, 0.2] # target comment'));
  assert.ok(changed.includes('tolerance: 0.01 # tolerance comment'));
  assert.equal(changed.includes('obsolete:'), false);
  assert.deepEqual(readEvaluation(changed), data);
});

test('formatAttributes round-trips decimals, exponents, large integer-shaped floats and numeric text', () => {
  const data = { numbers: [1e-8, -2e-9, 1e21, 0.125], text: ['010', '1e3', '12:30'], flags: [false, null] };
  const formatted = formatAttributes(data);
  assert.ok(formatted.includes('1.0e-8'));
  assert.ok(formatted.includes('"010"'));
  assert.deepEqual(parseNodeAttributes(formatted), data);
  for (const text of ['value: 10000000000000000.0', 'value: -10000000000000000.0', 'motion: {joints: {joint1: 10000000000000000.0}}']) {
    const parsed = parseNodeAttributes(text);
    assert.deepEqual(parseNodeAttributes(formatAttributes(parsed)), parsed);
    assert.deepEqual(readEvaluation(updateEvaluation(blueprint, parsed)), parsed);
  }
});

test('editing applies strict source policy and rejects malformed or nonfinite attributes', () => {
  for (const original of ['%YAML 1.1\n---\n' + blueprint, blueprint + '---\nother: document\n',
    blueprint + 'unsafe: &anchor value\n', blueprint + 'unsafe: 010\n', blueprint + 'unsafe: .nan\n']) {
    assert.throws(() => readEvaluation(original));
    assert.throws(() => updateEvaluation(original, attributes()));
  }
  for (const value of [{ score: NaN }, { score: undefined }, { method: () => 0 }]) {
    assert.throws(() => updateEvaluation(scenario, value), /VALUE_INVALID/);
    assert.throws(() => formatAttributes(value), /VALUE_INVALID/);
  }
});

test('adding evaluation to an existing Scenario preserves a final unterminated Blueprint block scalar', () => {
  const task = 'schema: mission-blueprint/1\nname: end\nentry: done\nnodes:\n  done:\n    kind: fail\n    code: END\n    message: |\n      exact EOF';
  for (const original of ['behavior:\n  task:\n' + indent(task, 4), 'scenario:\n  behavior:\n    task:\n' + indent(task, 6)]) {
    const changed = updateEvaluation(original, attributes());
    assert.deepEqual(embeddedBlueprint(changed), embeddedBlueprint(original));
    assert.equal(changed.endsWith('\n'), false);
    assert.equal(updateEvaluation(changed, null), original);
  }
});

test('flow edits handle adjacent deletions and multiple additions with or without a final comma', () => {
  for (const fields of ['old_a: 2, old_b: 3, keep: 1', 'keep: 1, old_a: 2, old_b: 3', 'keep: 1, old_a: 2, old_b: 3,']) {
    const original = '{behavior: {task: ' + taskFlow + '}, evaluation: {' + fields + '}}';
    const data = { keep: 1, new_a: '1e-8', new_b: 1e-8 };
    assert.deepEqual(readEvaluation(updateEvaluation(original, data)), data);
  }
});

test('mapping-only attributes and plain unsafe integers remain rejected', () => {
  for (const value of [[], new Date(), null]) {
    assert.throws(() => formatAttributes(value as unknown as Record<string, unknown>), /MAPPING_REQUIRED/);
  }
  assert.throws(() => parseNodeAttributes('value: 10000000000000000'), /YAML_NUMBER_PRECISION/);
  assert.equal(parseNodeAttributes(formatAttributes({ value: 10000000000000000 })).value, 10000000000000000);
});
