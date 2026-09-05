import type { GraphView } from './blueprint.ts';

const maxDepth = 32;
const workBudget = 100_000;
const identifier = /^[A-Za-z_][A-Za-z0-9_-]{0,127}$/;

interface IndexedGraph {
  name: string;
  nodes: Set<string>;
  calls: Set<string>;
  callers: Set<string>;
}

export interface RuntimeGraphIndex {
  /** Resolve a definition to its unique static runtime scope, not an invocation. */
  nodeKey(target: GraphView, nodeId: string): string | undefined;
}

function validIdentifier(value: string): boolean {
  return value.length <= 128 && identifier.test(value);
}

/** Build once per parsed document; repeated node lookups share scope resolution.
 *
 * Runtime scopes contain definition names, so two calls to the same definition
 * in one graph are one path. This is deliberately not a compiler: malformed or
 * over-budget drafts fail closed, and Python validation remains authoritative.
 */
export function createRuntimeGraphIndex(graphs: GraphView[]): RuntimeGraphIndex {
  const unavailable: RuntimeGraphIndex = { nodeKey: () => undefined };
  const index = new Map<string, IndexedGraph>();
  const definitions = new Map<string, string>();
  let remaining = workBudget;
  const spend = () => --remaining >= 0;
  for (const graph of graphs) {
    if (!spend() || index.has(graph.id)) return unavailable;
    if (graph.id !== 'root') {
      if (!validIdentifier(graph.name) || definitions.has(graph.name)) return unavailable;
      definitions.set(graph.name, graph.id);
    }
    const nodes = new Set<string>();
    for (const node of graph.nodes) {
      if (!spend() || !validIdentifier(node.id) || nodes.has(node.id)) return unavailable;
      nodes.add(node.id);
    }
    if (!nodes.has(graph.entry)) return unavailable;
    const successors = new Map<string, Set<string>>();
    for (const edge of graph.edges) {
      if (!spend()) return unavailable;
      if (!nodes.has(edge.source) || !nodes.has(edge.target)) continue;
      const targets = successors.get(edge.source) ?? new Set<string>();
      targets.add(edge.target);
      successors.set(edge.source, targets);
    }
    const reachable = new Set<string>([graph.entry]);
    const pending = [graph.entry];
    for (let cursor = 0; cursor < pending.length; cursor++) {
      if (!spend()) return unavailable;
      for (const next of successors.get(pending[cursor]) ?? []) {
        if (!spend()) return unavailable;
        if (!reachable.has(next)) {
          reachable.add(next);
          pending.push(next);
        }
      }
    }
    index.set(graph.id, { name: graph.name, nodes: reachable, calls: new Set(), callers: new Set() });
  }
  if (!index.has('root')) return unavailable;
  for (const graph of graphs) {
    const current = index.get(graph.id)!;
    for (const node of graph.nodes) {
      if (!spend()) return unavailable;
      if (!current.nodes.has(node.id) || node.kind !== 'subgraph' || typeof node.data.graph !== 'string') continue;
      const called = definitions.get(node.data.graph);
      if (called === undefined) continue;
      current.calls.add(called);
      index.get(called)!.callers.add(graph.id);
    }
  }

  const prefixes = new Map<string, string | undefined>();
  function prefix(targetId: string): string | undefined {
    if (prefixes.has(targetId)) return prefixes.get(targetId);
    let steps = workBudget;
    // Discard unrelated branches before enumerating paths through shared graphs.
    const relevant = new Set<string>([targetId]);
    const pending = [targetId];
    for (let cursor = 0; cursor < pending.length; cursor++) {
      if (--steps < 0) return undefined;
      for (const caller of index.get(pending[cursor])!.callers) {
        if (--steps < 0) return undefined;
        if (!relevant.has(caller)) {
          relevant.add(caller);
          pending.push(caller);
        }
      }
    }
    if (!relevant.has('root')) return undefined;
    const found = new Set<string>();
    const active = new Set<string>();
    const path: string[] = [];
    function visit(id: string): void {
      if (--steps < 0 || found.size > 1) return;
      if (id === targetId) {
        found.add(path.join('/'));
        return;
      }
      if (path.length >= maxDepth) return;
      active.add(id);
      for (const child of index.get(id)!.calls) {
        if (--steps < 0 || found.size > 1) break;
        if (!relevant.has(child) || active.has(child)) continue;
        path.push(index.get(child)!.name);
        visit(child);
        path.pop();
      }
      active.delete(id);
    }
    visit('root');
    return steps >= 0 && found.size === 1 ? found.values().next().value : undefined;
  }

  return {
    nodeKey(target, nodeId) {
      const graph = index.get(target.id);
      if (!graph || graph.name !== target.name || !graph.nodes.has(nodeId)) return undefined;
      if (!prefixes.has(target.id)) prefixes.set(target.id, prefix(target.id));
      const scope = prefixes.get(target.id);
      return scope === undefined ? undefined : scope ? `${scope}/${nodeId}` : nodeId;
    },
  };
}

export function runtimeNodeKey(graphs: GraphView[], target: GraphView, nodeId: string): string | undefined {
  return createRuntimeGraphIndex(graphs).nodeKey(target, nodeId);
}
