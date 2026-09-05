import assert from 'node:assert/strict';
import { test } from 'node:test';
import type { GraphView, NodeView } from '../src/model/blueprint.ts';
import { createRuntimeGraphIndex, runtimeNodeKey } from '../src/model/runtimeGraph.ts';

function graph(id: string, calls: string[] = [], name = id): GraphView {
  const nodes: NodeView[] = calls.map((called, i) => ({
    id: `call_${i}`, kind: 'subgraph', title: called, data: { graph: called },
  }));
  nodes.push({ id: 'done', kind: 'success', title: 'Done', data: {} });
  return {
    id, name, entry: nodes[0].id, nodes,
    edges: nodes.slice(0, -1).map((node, i) => ({
      id: `edge_${i}`, source: node.id, target: nodes[i + 1].id, slot: 'on_success',
    })),
  };
}

function chain(length: number, duplicates = 1): GraphView[] {
  return [graph('root', Array<string>(duplicates).fill('level_1')), ...Array.from({ length }, (_, i) =>
    graph(`level_${i + 1}`, i + 1 === length ? [] : Array<string>(duplicates).fill(`level_${i + 2}`)))];
}

test('root node keys use node IDs and do not accept missing or unreachable nodes', () => {
  const root = graph('root', [], 'mission');
  root.nodes.push({ id: 'unreachable', kind: 'success', title: '', data: {} });
  assert.equal(runtimeNodeKey([root], root, 'done'), 'done');
  assert.equal(runtimeNodeKey([root], root, 'missing'), undefined);
  assert.equal(runtimeNodeKey([root], root, 'unreachable'), undefined);
  assert.equal(runtimeNodeKey([], root, 'done'), undefined);
});

test('a subgraph named root is distinct from the main graph', () => {
  const root = graph('root', ['root'], 'root');
  const nestedRoot = graph('subgraph:root', ['helper'], 'root');
  const helper = graph('helper');
  const graphs = [root, nestedRoot, helper];
  assert.equal(runtimeNodeKey(graphs, root, 'done'), 'done');
  assert.equal(runtimeNodeKey(graphs, nestedRoot, 'done'), 'root/done');
  assert.equal(runtimeNodeKey(graphs, helper, 'done'), 'root/helper/done');
});

test('nested definitions share cached prefixes across nodes', () => {
  const graphs = [graph('root', ['alpha']), graph('alpha', ['beta']), graph('beta', ['leaf']), graph('leaf')];
  const index = createRuntimeGraphIndex(graphs);
  assert.equal(index.nodeKey(graphs[2], 'call_0'), 'alpha/beta/call_0');
  assert.equal(index.nodeKey(graphs[2], 'done'), 'alpha/beta/done');
  assert.equal(index.nodeKey(graphs[3], 'done'), 'alpha/beta/leaf/done');
});

test('two calls of a definition produce one key, while distinct definition paths are ambiguous', () => {
  const shared = graph('shared');
  assert.equal(runtimeNodeKey([graph('root', ['shared', 'shared']), shared], shared, 'done'), 'shared/done');
  const graphs = [graph('root', ['left', 'right']), graph('left', ['shared']), graph('right', ['shared']), shared];
  assert.equal(runtimeNodeKey(graphs, shared, 'done'), undefined);
  assert.equal(runtimeNodeKey(graphs, graphs[1], 'done'), 'left/done');
});

test('25 levels of duplicate calls do not enumerate exponentially many activations', { timeout: 1000 }, () => {
  const graphs = chain(25, 2);
  const expected = [...Array.from({ length: 25 }, (_, i) => `level_${i + 1}`), 'done'].join('/');
  const index = createRuntimeGraphIndex(graphs);
  assert.equal(index.nodeKey(graphs.at(-1)!, 'done'), expected);
  assert.equal(index.nodeKey(graphs.at(-1)!, 'done'), expected);
});

test('reverse reachability prunes an exponentially branching graph unrelated to the target', { timeout: 1000 }, () => {
  const graphs = [graph('root', ['level_0a', 'level_0b', 'target']), graph('target'), graph('unreferenced')];
  for (let i = 0; i < 25; i++) {
    const calls = i === 24 ? [] : [`level_${i + 1}a`, `level_${i + 1}b`];
    graphs.push(graph(`level_${i}a`, calls), graph(`level_${i}b`, calls));
  }
  const index = createRuntimeGraphIndex(graphs);
  assert.equal(index.nodeKey(graphs[1], 'done'), 'target/done');
  assert.equal(index.nodeKey(graphs[2], 'done'), undefined);
});

test('cyclic drafts only consider finite paths without recursive definition calls', () => {
  const graphs = [graph('root', ['a']), graph('a', ['b']), graph('b', ['a', 'target']), graph('target')];
  assert.equal(runtimeNodeKey(graphs, graphs[3], 'done'), 'a/b/target/done');
  const self = graph('self', ['self']);
  assert.equal(runtimeNodeKey([graph('root', ['self']), self], self, 'done'), 'self/done');
  assert.equal(runtimeNodeKey([graph('root'), self], self, 'done'), undefined);
});

test('path depth 32 is accepted and deeper paths fail closed', () => {
  const graphs = chain(33);
  const index = createRuntimeGraphIndex(graphs);
  assert.equal(index.nodeKey(graphs[32], 'done'), [...Array.from({ length: 32 }, (_, i) => `level_${i + 1}`), 'done'].join('/'));
  assert.equal(index.nodeKey(graphs[33], 'done'), undefined);
});

test('missing, unreachable and nonstring call definitions do not invent paths', () => {
  const root = graph('root');
  root.nodes.push({ id: 'dead_call', kind: 'subgraph', title: '', data: { graph: 'target' } });
  const target = graph('target');
  assert.equal(runtimeNodeKey([root, target], target, 'done'), undefined);
  const broken = graph('root', ['missing']);
  broken.nodes[0].data.graph = 5;
  assert.equal(runtimeNodeKey([broken, target], target, 'done'), undefined);
});

test('duplicate graph identities, names or node IDs fail closed', () => {
  const root = graph('root', ['a']);
  const a = graph('a');
  assert.equal(runtimeNodeKey([root, root, a], a, 'done'), undefined);
  assert.equal(runtimeNodeKey([root, a, graph('other', [], 'a')], a, 'done'), undefined);
  a.nodes.push(a.nodes[0]);
  assert.equal(runtimeNodeKey([root, a], a, 'done'), undefined);
});

test('an oversized unvalidated draft fails closed within the indexing budget', { timeout: 1000 }, () => {
  const root = graph('root');
  root.nodes = Array.from({ length: 100_001 }, (_, i) => ({ id: `node_${i}`, kind: 'success', title: '', data: {} }));
  root.entry = 'node_0';
  assert.equal(runtimeNodeKey([root], root, 'node_0'), undefined);
});

test('exhausting path work cannot turn one discovered path into a claimed unique key', { timeout: 1000 }, () => {
  const target = graph('target');
  const graphs = [graph('root', ['target', 'level_0a', 'level_0b']), target];
  // These paths reach the target only beyond the legal depth. Reverse pruning
  // retains them, so the explicit work budget must bound their enumeration.
  for (let i = 0; i < 33; i++) {
    const calls = i === 32 ? ['target'] : [`level_${i + 1}a`, `level_${i + 1}b`];
    graphs.push(graph(`level_${i}a`, calls), graph(`level_${i}b`, calls));
  }
  assert.equal(runtimeNodeKey(graphs, target, 'done'), undefined);
});
