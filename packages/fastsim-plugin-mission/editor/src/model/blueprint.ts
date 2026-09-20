import { isAlias, isMap, isScalar, isSeq, parseDocument, stringify } from 'yaml';
import type { Node as YamlNode, Pair, YAMLMap } from 'yaml';

export interface NodeView {
  id: string;
  kind: string;
  title: string;
  data: Record<string, unknown>;
}

export interface EdgeView {
  id: string;
  source: string;
  target: string;
  slot: string;
  index?: number;
  input?: string;
  explicit?: boolean;
  relation?: 'control' | 'ready_after' | 'stop_when';
}

export interface GraphView {
  schema?: 'mission-blueprint/3';
  id: string;
  name: string;
  entry: string;
  nodes: NodeView[];
  edges: EdgeView[];
}

const listSlots = ['children'] as const;
const singleSlots = ['body'] as const;
const schemas = new Set(['mission-blueprint/3']);
const graphFields = new Set(['schema', 'name', 'entry', 'inputs', 'subgraphs', 'limits', 'outputs', 'actors']);
const identifier = /^[A-Za-z_][A-Za-z0-9_-]{0,127}$/;

type MapNode = YAMLMap<unknown, unknown>;
type Patch = { start: number; end: number; value: string };
type Context = { text: string; root: MapNode; scenario: MapNode | null; graphs: Map<string, MapNode>; newline: string };

function fail(code: string, message: string): never {
  throw new Error(`${code}: ${message}`);
}

function mapping(value: unknown, label: string): MapNode {
  if (!isMap(value)) fail('MAPPING_REQUIRED', `${label} must be a mapping`);
  return value;
}

function field(map: MapNode, key: string): unknown {
  return map.get(key, true);
}

function textValue(value: unknown, label: string): string {
  if (!isScalar(value) || typeof value.value !== 'string') fail('STRING_REQUIRED', `${label} must be text`);
  return value.value;
}

function bounds(value: unknown): [number, number, number] {
  const range = (value as YamlNode | null)?.range;
  if (!range) fail('SOURCE_RANGE_REQUIRED', 'the YAML value has no editable source range');
  return [range[0], range[1], range[2]];
}

function inspectYaml(value: unknown, text: string, depth = 0): void {
  if (depth > 128) fail('DOCUMENT_DEPTH_EXCEEDED', 'YAML nesting exceeds 128 levels');
  if (isAlias(value)) fail('YAML_ALIAS_FORBIDDEN', 'aliases cannot be edited unambiguously');
  if (isMap(value) || isSeq(value) || isScalar(value)) {
    if (value.anchor) fail('YAML_ANCHOR_FORBIDDEN', 'use node IDs and subgraphs instead of anchors');
    if (value.tag) fail('YAML_TAG_FORBIDDEN', 'explicit YAML tags are unsupported');
  }
  if (isMap(value)) {
    for (const pair of value.items) {
      textValue(pair.key, 'mapping key');
      inspectYaml(pair.key, text, depth + 1);
      inspectYaml(pair.value, text, depth + 1);
    }
  } else if (isSeq(value)) {
    for (const item of value.items) inspectYaml(item, text, depth + 1);
  } else if (isScalar(value)) {
    if (typeof value.value === 'number' && !Number.isFinite(value.value)) {
      fail('VALUE_INVALID', 'non-finite numbers are unsupported');
    }
    if (value.type === 'PLAIN') {
      const [start, end] = bounds(value);
      const raw = text.slice(start, end);
      // Python's strict authoring loader customizes booleans but retains its
      // numeric resolver. Only display number spellings that both loaders agree
      // on; notably 010, 0o10, 1e3 and 12:30 have different interpretations.
      const numeric = /^[+-]?(?:\d[\d_:.]*(?:[eE][+-]?\d+)?|\.\d[\d_]*(?:[eE][+-]?\d+)?|0[bBoOxX][\da-fA-F_]+)$/;
      const portable = /^[+-]?(?:0|[1-9]\d*)(?:\.\d*(?:[eE][+-]\d+)?)?$/;
      if (numeric.test(raw) && !portable.test(raw)) {
        fail('YAML_NUMBER_AMBIGUOUS', `use canonical decimal notation or quote ${JSON.stringify(raw)} as text`);
      }
      if (/^[+-]?\d+$/.test(raw) && typeof value.value === 'number' && !Number.isSafeInteger(value.value)) {
        fail('YAML_NUMBER_PRECISION', 'integer exceeds the editor exact numeric range');
      }
    }
  }
}

function parseMapping(text: string): MapNode {
  if (new TextEncoder().encode(text).byteLength > 8 * 1_048_576) {
    fail('DOCUMENT_BUDGET_EXCEEDED', 'YAML must not exceed eight MiB');
  }
  const document = parseDocument(text, { version: '1.2', keepSourceTokens: true, uniqueKeys: true });
  if (document.errors.length) fail('DOCUMENT_PARSE_FAILED', document.errors.map(error => error.message).join('\n'));
  if (document.directives?.yaml.version !== '1.2') {
    fail('YAML_VERSION_UNSUPPORTED', 'remove the YAML 1.1 directive or use %YAML 1.2');
  }
  inspectYaml(document.contents, text);
  return mapping(document.contents, 'document');
}

/** Node YAML uses the exact source policy of the full authoring document. */
export function parseNodeAttributes(text: string): Record<string, unknown> {
  return dataOf(parseMapping(text));
}

/** Render inspector values with the same portable scalar policy as parsing. */
export function formatAttributes(attributes: Record<string, unknown>): string {
  requireAttributes(attributes);
  const rendered = blockText(attributes);
  parseNodeAttributes(rendered);
  return rendered;
}

function context(text: string): Context {
  const outer = parseMapping(text);
  let root = outer;
  let scenario: MapNode | null = null;
  if (!isScalar(field(outer, 'schema')) || !schemas.has(textValue(field(outer, 'schema'), 'schema'))) {
    scenario = outer.has('scenario') ? mapping(field(outer, 'scenario'), 'scenario') : outer;
    const behavior = mapping(field(scenario, 'behavior'), 'scenario.behavior');
    root = mapping(field(behavior, 'task'), 'scenario.behavior.task');
  }
  if (!schemas.has(textValue(field(root, 'schema'), 'schema'))) {
    fail('SCHEMA_UNSUPPORTED', 'expected mission-blueprint/3');
  }
  const graphs = new Map<string, MapNode>([['root', root]]);
  if (root.has('subgraphs')) {
    for (const pair of mapping(field(root, 'subgraphs'), 'subgraphs').items) {
      const id = textValue(pair.key, 'subgraph ID');
      // The compiler permits a subgraph called root; its editor scope needs an
      // unambiguous ID without changing the authored subgraph name.
      graphs.set(id === 'root' ? 'subgraph:root' : id, mapping(pair.value, `subgraph ${id}`));
    }
  }
  for (const [id, graph] of graphs) {
    textValue(field(graph, 'entry'), `${id}.entry`);
    if (graph.has('nodes') || graph.has('edges')) fail('REMOVED_FIELD', 'declare nodes directly and connections in next');
  }
  return { text, root, scenario, graphs, newline: text.includes('\r\n') ? '\r\n' : '\n' };
}

function evaluationIn(ctx: Context): MapNode | null {
  if (!ctx.scenario || !ctx.scenario.has('evaluation')) return null;
  return mapping(field(ctx.scenario, 'evaluation'), 'evaluation');
}

/** Return detached embedded attributes, or null when no evaluation is authored. */
export function readEvaluation(text: string): Record<string, unknown> | null {
  const evaluation = evaluationIn(context(text));
  return evaluation === null ? null : dataOf(evaluation);
}

function requireAttributes(attributes: Record<string, unknown>): void {
  if (!attributes || typeof attributes !== 'object' || Object.getPrototypeOf(attributes) !== Object.prototype) {
    fail('MAPPING_REQUIRED', 'attributes must be a plain mapping');
  }
  jsonValue(attributes);
}

/** Persist evaluation in the existing Scenario format; null removes its definition.
 * A standalone Blueprint is explicitly wrapped once as behavior.task. Its source
 * is indented, never reserialized, and document directives/markers stay outside.
 */
export function updateEvaluation(text: string, attributes: Record<string, unknown> | null): string {
  const ctx = context(text);
  if (attributes === null) {
    return !ctx.scenario?.has('evaluation') ? text : apply(ctx, [deleteEvaluationField(ctx, ctx.scenario, 'evaluation')]);
  }
  requireAttributes(attributes);
  const existing = ctx.scenario && field(ctx.scenario, 'evaluation');
  const previous = isMap(existing) ? existing : null;
  if (previous && canonical(dataOf(previous)) === canonical(attributes)) return text;
  if (ctx.scenario) {
    const patches = previous
      ? mappingPatches(ctx, previous, attributes)
      : ctx.scenario.has('evaluation')
        ? [setField(ctx, ctx.scenario, 'evaluation', attributes)]
        : [prependMappingField(ctx, ctx.scenario, 'evaluation', attributes)];
    return apply(ctx, patches);
  }

  const [start, , end] = bounds(ctx.root);
  const lineStart = text.lastIndexOf('\n', start - 1) + 1;
  const contentStart = /^ *$/.test(text.slice(lineStart, start)) ? lineStart : start;
  let prefix = text.slice(0, contentStart);
  if (prefix && !prefix.endsWith('\n')) prefix += ctx.newline;
  const body = text.slice(contentStart, end).replace(/(^|\n)([^\r\n]+)/g, '$1    $2');
  // Put evaluation first so an EOF block scalar keeps its exact chomping behavior.
  const result = prefix + `evaluation: ${flowText(attributes)}${ctx.newline}behavior:${ctx.newline}  task:${ctx.newline}`
    + body + text.slice(end);
  const wrapped = context(result);
  if (canonical(dataOf(wrapped.root)) !== canonical(dataOf(ctx.root))) {
    fail('EDIT_AMBIGUOUS', 'wrapping would change Blueprint scalar values');
  }
  return result;
}

function requireSubgraphName(id: string): void {
  if (typeof id !== 'string' || id.length > 128 || id.trim() !== id || !identifier.test(id)) {
    fail('SUBGRAPH_ID_INVALID', 'subgraph name must be a stable ASCII identifier of at most 128 characters');
  }
}

/** Add an authored definition. The name root is shown as scope subgraph:root. */
export function addSubgraph(text: string, id: string): string {
  requireSubgraphName(id);
  const ctx = context(text);
  const definitions = ctx.root.has('subgraphs') ? mapping(field(ctx.root, 'subgraphs'), 'subgraphs') : null;
  if (definitions?.has(id)) fail('SUBGRAPH_ID_DUPLICATE', `subgraph ${id} already exists`);
  if (definitions && definitions.items.length >= 128) fail('SUBGRAPH_BUDGET_EXCEEDED', 'at most 128 subgraphs are allowed');
  const definition = { entry: 'done', done: { kind: 'success' } };
  return apply(ctx, [definitions
    ? prependMappingField(ctx, definitions, id, definition)
    : prependMappingField(ctx, ctx.root, 'subgraphs', { [id]: definition })]);
}

/** Remove an editor scope ID, never the main root scope. All static calls count. */
export function removeSubgraph(text: string, id: string): string {
  if (id === 'root') fail('ROOT_GRAPH_REMOVE_FORBIDDEN', 'the main Blueprint cannot be removed as a subgraph');
  const name = id === 'subgraph:root' ? 'root' : id;
  requireSubgraphName(name);
  const ctx = context(text);
  const definitions = ctx.root.has('subgraphs') ? mapping(field(ctx.root, 'subgraphs'), 'subgraphs') : null;
  if (!definitions?.has(name)) fail('SUBGRAPH_NOT_FOUND', `subgraph ${name} does not exist`);
  for (const [scope, graph] of ctx.graphs) {
    for (const pair of nodePairs(graph)) {
      const nodeId = textValue(pair.key, 'node ID');
      const attributes = dataOf(mapping(pair.value, `node ${nodeId}`));
      if (attributes.kind === 'subgraph' && attributes.graph === name) {
        fail('SUBGRAPH_REFERENCED', `${scope}.nodes.${nodeId} still calls subgraph ${name}`);
      }
    }
  }
  return apply(ctx, [deleteEvaluationField(ctx, definitions, name)]);
}

function graphAt(ctx: Context, id: string): MapNode {
  const graph = ctx.graphs.get(id);
  if (!graph) fail('GRAPH_NOT_FOUND', `graph ${id} does not exist`);
  return graph;
}

function nodesAt(graph: MapNode): MapNode {
  return graph;
}

function nodePairs(graph: MapNode) {
  return graph.items.filter(pair => !graphFields.has(textValue(pair.key, 'field')));
}

function nodeAt(graph: MapNode, id: string): MapNode {
  if (graphFields.has(id)) fail('NODE_ID_RESERVED', `${id} is task metadata`);
  const nodes = nodesAt(graph);
  if (!nodes.has(id)) fail('NODE_NOT_FOUND', `node ${id} does not exist`);
  return mapping(field(nodes, id), `node ${id}`);
}

function dataOf(node: MapNode): Record<string, unknown> {
  return node.toJSON() as Record<string, unknown>;
}

function edgesOf(nodes: NodeView[]): EdgeView[] {
  const edges: EdgeView[] = [];
  for (const node of nodes) {
    for (const slot of listSlots) {
      const targets = node.data[slot];
      if (targets === undefined) continue;
      if (!Array.isArray(targets) || targets.some(target => typeof target !== 'string')) {
        fail('EDGE_VALUE_INVALID', `${node.id}.${slot} must be a list of node IDs`);
      }
      targets.forEach((target: string, index: number) => {
        if (target) edges.push({ id: JSON.stringify([node.id, slot, index, target]), source: node.id, target, slot, index });
      });
    }
    for (const slot of singleSlots) {
      const target = node.data[slot];
      if (target === undefined) continue;
      if (typeof target !== 'string') fail('EDGE_VALUE_INVALID', `${node.id}.${slot} must be a node ID`);
      if (target) edges.push({ id: JSON.stringify([node.id, slot, target]), source: node.id, target, slot });
    }
  }
  return edges;
}

export function controlPorts(node: NodeView): string[] {
  if (node.kind === 'checkpoint' && node.data.operation === 'restore') return ['success', 'failure', 'exhausted'];
  if (node.kind === 'switch') {
    const cases = Array.isArray(node.data.cases) ? node.data.cases as { port?: string }[] : [];
    return [...cases.flatMap(item => typeof item.port === 'string' ? [item.port] : []),
      ...(typeof node.data.default === 'string' ? [node.data.default] : []), 'failure'];
  }
  return node.kind === 'success' && !node.data.after ? ['success'] : node.kind === 'fail' ? ['failure'] : ['success', 'failure'];
}

function explicitEdges(graph: MapNode): EdgeView[] {
  const edges: EdgeView[] = [];
  for (const pair of nodePairs(graph)) {
    const source = textValue(pair.key, 'node ID');
    const node = mapping(pair.value, source);
    if (!node.has('next')) continue;
    const next = mapping(field(node, 'next'), `${source}.next`);
    for (const outlet of next.items) {
      const slot = textValue(outlet.key, 'outlet');
      if (!controlPorts({id: source, kind: String(dataOf(node).kind), title: source, data: dataOf(node)}).includes(slot)) fail('CONTROL_PORT_INVALID', 'outlet is not declared by its node');
      if (!isSeq(outlet.value) || !outlet.value.items.length) fail('EDGE_VALUE_INVALID', `${source}.next.${slot} must be a nonempty target list`);
      for (const raw of outlet.value.items) {
        const target = isScalar(raw) ? textValue(raw, 'target') : textValue(field(mapping(raw, 'target'), 'node'), 'target.node');
        const input = isMap(raw) ? textValue(field(raw, 'input'), 'target.input') : undefined;
        const id = JSON.stringify([source, slot, target, input ?? null]);
        if (edges.some(edge => edge.id === id)) fail('EDGE_DUPLICATE', 'duplicate target');
        const targetNode = nodeAt(graph, target);
        if (String(dataOf(targetNode).kind) === 'join') {
          if (!input || !Array.isArray(dataOf(targetNode).inputs) || !(dataOf(targetNode).inputs as unknown[]).includes(input)) fail('JOIN_INPUT_REQUIRED', 'target must select a declared join input');
        } else if (input) fail('JOIN_INPUT_INVALID', 'only join nodes have input slots');
        edges.push({ id, explicit: true, source, target, slot, ...(input ? { input } : {}) });
      }
    }
  }
  return edges;
}

function graphView(ctx: Context, id: string, graph: MapNode): GraphView {
  const nodes = nodePairs(graph).map(pair => {
    const nodeId = textValue(pair.key, 'node ID');
    const data = dataOf(mapping(pair.value, `node ${nodeId}`));
    if (typeof data.kind !== 'string') fail('NODE_KIND_INVALID', `${nodeId}.kind must be text`);
    getNodeTemplate(data.kind);
    if ('on_success' in data || 'on_failure' in data) fail('REMOVED_FIELD', 'use named outlets in next');
    return { id: nodeId, kind: data.kind, title: typeof data.title === 'string' ? data.title : nodeId, data };
  });
  return {
    id,
    schema: 'mission-blueprint/3',
    name: id === 'root' ? textValue(field(ctx.root, 'name'), 'name') : id === 'subgraph:root' ? 'root' : id,
    entry: textValue(field(graph, 'entry'), 'entry'),
    nodes,
    edges: [...edgesOf(nodes), ...explicitEdges(graph)],
  };
}

/** Parse editor structure only. The Python compiler remains the semantic authority. */
export function parseBlueprint(text: string): { graphs: GraphView[]; error?: string } {
  try {
    const ctx = context(text);
    return { graphs: [...ctx.graphs].map(([id, graph]) => graphView(ctx, id, graph)) };
  } catch (error) {
    return { graphs: [], error: error instanceof Error ? error.message : String(error) };
  }
}

function jsonValue(value: unknown, depth = 0): void {
  if (depth > 128) fail('VALUE_INVALID', 'value nesting exceeds 128 levels');
  if (value === null || typeof value === 'string' || typeof value === 'boolean') return;
  if (typeof value === 'number' && Number.isFinite(value)) return;
  if (Array.isArray(value)) {
    value.forEach(item => jsonValue(item, depth + 1));
    return;
  }
  if (typeof value === 'object' && value !== null && Object.getPrototypeOf(value) === Object.prototype) {
    Object.values(value).forEach(item => jsonValue(item, depth + 1));
    return;
  }
  fail('VALUE_INVALID', 'node attributes must contain finite JSON values');
}

function apply(ctx: Context, patches: Patch[]): string {
  let result = ctx.text;
  let previous = result.length + 1;
  const merged: Patch[] = [];
  for (const patch of [...patches].sort((a, b) => a.start - b.start)) {
    const last = merged.at(-1);
    if (last && last.value === '' && patch.value === '' && patch.start <= last.end) {
      last.end = Math.max(last.end, patch.end);
    } else merged.push({ ...patch });
  }
  for (const patch of merged.sort((a, b) => b.start - a.start)) {
    if (patch.end > previous) fail('PATCH_CONFLICT', 'overlapping edits require an explicit choice');
    result = result.slice(0, patch.start) + patch.value + result.slice(patch.end);
    previous = patch.start;
  }
  // Source patches must always leave a parseable document, including flow YAML.
  context(result);
  return result;
}

function column(text: string, offset: number): number {
  return offset - (text.lastIndexOf('\n', offset - 1) + 1);
}

function numberText(value: number): string {
  const rendered = JSON.stringify(value).replace(/^(-?\d+)(e[+-]?\d+)$/, '$1.0$2').replace(/e(\d)/, 'e+$1');
  // A parsed floating-point value may be integer-shaped but exceed the exact
  // integer range. Preserve its float spelling for the strict authoring loader.
  return Number.isInteger(value) && !Number.isSafeInteger(value) && !/[.e]/i.test(rendered) ? `${rendered}.0` : rendered;
}

function flowText(value: unknown): string {
  if (typeof value === 'number') return numberText(value);
  if (Array.isArray(value)) return `[${value.map(flowText).join(', ')}]`;
  if (value !== null && typeof value === 'object') {
    return `{${Object.entries(value).map(([key, item]) => `${JSON.stringify(key)}: ${flowText(item)}`).join(', ')}}`;
  }
  return JSON.stringify(value);
}

function blockText(value: unknown): string {
  let rendered = stringify(value, {
    indent: 2, lineWidth: 0, defaultStringType: 'QUOTE_DOUBLE', defaultKeyType: 'QUOTE_DOUBLE', doubleQuotedAsJSON: true,
  });
  const patches: Patch[] = [];
  function numbers(item: unknown): void {
    if (isMap(item)) item.items.forEach(pair => numbers(pair.value));
    else if (isSeq(item)) item.items.forEach(numbers);
    else if (isScalar(item) && typeof item.value === 'number') {
      const [start, end] = bounds(item);
      patches.push({ start, end, value: numberText(item.value) });
    }
  }
  numbers(parseDocument(rendered).contents);
  for (const patch of patches.sort((a, b) => b.start - a.start)) {
    rendered = rendered.slice(0, patch.start) + patch.value + rendered.slice(patch.end);
  }
  return rendered;
}

function replacement(ctx: Context, value: unknown, data: unknown): Patch {
  jsonValue(data);
  const [start, end] = bounds(value);
  const original = ctx.text.slice(start, end);
  if ((isMap(value) || isSeq(value)) && !value.flow) {
    const indent = ' '.repeat(column(ctx.text, start));
    let rendered = blockText(data).trimEnd().replace(/\n/g, ctx.newline + indent);
    if (original.endsWith('\n')) rendered += ctx.newline;
    return { start, end, value: rendered };
  }
  const commentSpace = start === end && ctx.text[end] === '#' ? ' ' : '';
  return { start, end, value: flowText(data) + commentSpace };
}

function setField(ctx: Context, map: MapNode, key: string, data: unknown): Patch {
  if (map.has(key)) return replacement(ctx, field(map, key), data);
  jsonValue(data);
  const [, end] = bounds(map);
  if (map.flow) {
    const closing = ctx.text.lastIndexOf('}', end - 1);
    return { start: closing, end: closing, value: `${map.items.length ? ', ' : ''}${JSON.stringify(key)}: ${flowText(data)}` };
  }
  const indent = ' '.repeat(column(ctx.text, bounds(map)[0]));
  const prefix = ctx.text[end - 1] === '\n' ? '' : ctx.newline;
  return { start: end, end, value: `${prefix}${indent}${JSON.stringify(key)}: ${flowText(data)}${ctx.newline}` };
}

function pairAt(map: MapNode, key: string): Pair<unknown, unknown> {
  const pair = map.items.find(item => isScalar(item.key) && item.key.value === key);
  if (!pair) fail('FIELD_NOT_FOUND', `${key} does not exist`);
  return pair;
}

function deleteField(ctx: Context, map: MapNode, key: string): Patch {
  const pair = pairAt(map, key);
  let start = bounds(pair.key)[0];
  let end = bounds(pair.value)[1];
  if (map.flow) {
    const after = ctx.text.slice(end, bounds(map)[1]);
    const commaAfter = /^\s*,/.exec(after);
    if (commaAfter) end += commaAfter[0].length;
    else {
      const before = ctx.text.slice(bounds(map)[0], start);
      const commaBefore = /,\s*$/.exec(before);
      if (commaBefore) start = bounds(map)[0] + commaBefore.index;
      else if (map.items.length > 1) fail('EDIT_AMBIGUOUS', 'flow comments obscure the pair separator');
    }
  } else {
    const lineStart = ctx.text.lastIndexOf('\n', start - 1) + 1;
    if (!/^ *$/.test(ctx.text.slice(lineStart, start))) fail('EDIT_AMBIGUOUS', 'mapping key is not on its own block line');
    start = lineStart;
    if (ctx.text[end - 1] !== '\n') {
      const nextLine = ctx.text.indexOf('\n', end);
      const tail = ctx.text.slice(end, nextLine < 0 ? undefined : nextLine);
      if (!/^\s*(?:#.*)?$/.test(tail)) fail('EDIT_AMBIGUOUS', 'mapping value has an ambiguous trailing token');
      end = nextLine < 0 ? ctx.text.length : nextLine + 1;
    }
    if (map.items.length === 1) {
      // Keep an explicit empty mapping; a bare `nodes:` means null in YAML.
      return { start, end, value: `${' '.repeat(column(ctx.text, bounds(map)[0]))}{}${ctx.newline}` };
    }
  }
  return { start, end, value: '' };
}

function insertMappingFields(ctx: Context, map: MapNode, entries: [string, unknown][], removedLast = false): Patch {
  const [, end] = bounds(map);
  if (map.flow) {
    const closing = ctx.text.lastIndexOf('}', end - 1);
    const token = map.srcToken;
    const tail = token?.type === 'flow-collection' ? token.items.at(-1) : undefined;
    const trailingComma = tail && !tail.key && tail.start.some(item => item.type === 'comma');
    const separator = map.items.length && !trailingComma && !removedLast ? ', ' : '';
    const value = entries.map(([key, data]) => `${JSON.stringify(key)}: ${flowText(data)}`).join(', ');
    const lineStart = ctx.text.lastIndexOf('\n', closing - 1) + 1;
    // A closing brace may be dedented; newly inserted keys must still be inside
    // the surrounding block collection when a comment precedes that brace.
    const padding = /^ *$/.test(ctx.text.slice(lineStart, closing))
      ? ' '.repeat(Math.max(0, column(ctx.text, bounds(map)[0]) + 1 - column(ctx.text, closing))) : '';
    return { start: closing, end: closing, value: padding + separator + value };
  }
  const indent = ' '.repeat(column(ctx.text, bounds(map)[0]));
  const prefix = ctx.text[end - 1] === '\n' ? '' : ctx.newline;
  return {
    start: end, end,
    value: prefix + entries.map(([key, data]) => `${indent}${JSON.stringify(key)}: ${flowText(data)}${ctx.newline}`).join(''),
  };
}

function prependMappingField(ctx: Context, map: MapNode, key: string, attributes: Record<string, unknown>): Patch {
  if (map.flow) return insertMappingFields(ctx, map, [[key, attributes]]);
  const start = bounds(map)[0];
  const token = map.srcToken;
  const indent = ' '.repeat(token?.type === 'block-map' ? token.indent : column(ctx.text, start));
  // Prepending leaves a last block scalar's EOF/chomping untouched.
  return { start, end: start, value: `${JSON.stringify(key)}: ${flowText(attributes)}${ctx.newline}${indent}` };
}

function deleteEvaluationField(ctx: Context, map: MapNode, key: string): Patch {
  if (!map.flow) return deleteField(ctx, map, key);
  const pair = pairAt(map, key);
  const start = bounds(pair.key)[0];
  let end = bounds(pair.value)[1];
  const token = map.srcToken;
  if (token?.type !== 'flow-collection') fail('EDIT_AMBIGUOUS', 'flow mapping source tokens are required');
  const itemIndex = token.items.findIndex(item => item.key?.offset === start);
  if (itemIndex < 0) fail('EDIT_AMBIGUOUS', 'flow mapping pair has no source token');
  const comma = token.items[itemIndex + 1]?.start.find(item => item.type === 'comma');
  if (comma) end = comma.offset + comma.source.length;
  // A preceding comma may remain as a legal YAML trailing comma. This preserves
  // comments between the preceding field and the field being removed.
  return { start, end, value: '' };
}

function mappingPatches(ctx: Context, map: MapNode, attributes: Record<string, unknown>): Patch[] {
  const previous = dataOf(map);
  if (canonical(previous) === canonical(attributes)) return [];
  if (!Object.keys(previous).some(key => Object.hasOwn(attributes, key))) {
    return [replacement(ctx, map, attributes)];
  }
  const patches: Patch[] = [];
  for (const key of Object.keys(previous)) {
    if (!Object.hasOwn(attributes, key)) patches.push(deleteEvaluationField(ctx, map, key));
  }
  const added: [string, unknown][] = [];
  for (const [key, value] of Object.entries(attributes)) {
    if (!Object.hasOwn(previous, key)) added.push([key, value]);
    else if (canonical(previous[key]) !== canonical(value)) {
      const existing = field(map, key);
      if (isMap(existing) && value !== null && typeof value === 'object' && !Array.isArray(value)) {
        patches.push(...mappingPatches(ctx, existing, value as Record<string, unknown>));
      } else patches.push(replacement(ctx, existing, value));
    }
  }
  if (added.length) {
    const last = map.items.at(-1);
    const removedLast = last !== undefined && !Object.hasOwn(attributes, textValue(last.key, 'mapping key'));
    patches.push(insertMappingFields(ctx, map, added, removedLast));
  }
  return patches;
}

export function getNodeTemplate(kind: string): Record<string, unknown> {
  const templates: Record<string, Record<string, unknown>> = {
    sequence: { kind, children: [] },
    switch: { kind, match: 'first', cases: [{ port: 'ready', when: true }], default: 'otherwise' },
    checkpoint: { kind, operation: 'save', checkpoint: 'before_action', timeout_s: 30 },
    foreach: { kind, body: '', items: [], max_items: 10, item_type: 'object' },
    subgraph: { kind, graph: 'subgraph', inputs: {} },
    evaluation: { kind, metric_id: 'metric', mode: 'check' },
    join: { kind, mode: 'and', fork: { node: '', port: 'success' }, inputs: [] },
    action: { kind, action: { type: 'move_to_joint_state', joints: { joint1: 0 } } },
    success: { kind },
    fail: { kind, code: 'MISSION_FAILED', message: 'Mission condition failed.' },
  };
  if (!Object.hasOwn(templates, kind)) fail('NODE_KIND_INVALID', `unknown node kind ${kind}`);
  return templates[kind]!;
}

export function updateNode(text: string, graphId: string, nodeId: string, data: Record<string, unknown>): string {
  const ctx = context(text);
  const node = nodeAt(graphAt(ctx, graphId), nodeId);
  if (typeof data.kind !== 'string') fail('NODE_KIND_INVALID', 'node kind must be text');
  getNodeTemplate(data.kind);
  jsonValue(data);
  return apply(ctx, mappingPatches(ctx, node, data));
}

function canonical(value: unknown): string {
  if (Array.isArray(value)) return `[${value.map(canonical).join(',')}]`;
  if (value !== null && typeof value === 'object') {
    const record = value as Record<string, unknown>;
    return `{${Object.keys(record).sort().map(key => `${JSON.stringify(key)}:${canonical(record[key])}`).join(',')}}`;
  }
  return JSON.stringify(value);
}

export function addNode(text: string, graphId: string, nodeId: string, kind: string): string {
  if (!identifier.test(nodeId) || graphFields.has(nodeId)) fail('NODE_ID_INVALID', 'node ID must be non-reserved and stable');
  const ctx = context(text);
  const nodes = nodesAt(graphAt(ctx, graphId));
  if (nodes.has(nodeId)) fail('NODE_ID_DUPLICATE', `${nodeId} already exists`);
  return apply(ctx, [setField(ctx, nodes, nodeId, getNodeTemplate(kind))]);
}

function references(value: unknown, nodeId: string): boolean {
  if (Array.isArray(value)) return value.some(item => references(item, nodeId));
  if (!value || typeof value !== 'object') return false;
  const item = value as Record<string, unknown>;
  if (Object.keys(item).length === 1 && Object.hasOwn(item, 'literal')) return false;
  if (item.from && typeof item.from === 'object' && (item.from as Record<string, unknown>).node === nodeId) return true;
  return Object.values(item).some(child => references(child, nodeId));
}

export function removeNode(text: string, graphId: string, nodeId: string): string {
  const ctx = context(text);
  const graph = graphAt(ctx, graphId);
  nodeAt(graph, nodeId);
  if (textValue(field(graph, 'entry'), 'entry') === nodeId) fail('ENTRY_REFERENCED', 'set a different entry before deleting this node');
  const view = graphView(ctx, graphId, graph);
  const graphData = dataOf(graph);
  for (const [key, value] of Object.entries(graphData)) {
    if (graphFields.has(key) && key !== 'subgraphs' && references(value, nodeId)) {
      fail('DATA_REFERENCE_EXISTS', `${key} still consumes an output of ${nodeId}`);
    }
  }
  for (const node of view.nodes) {
    if (node.id !== nodeId && references(node.data, nodeId)) fail('DATA_REFERENCE_EXISTS', `${node.id} still consumes an output of ${nodeId}`);
  }
  {
    for (const node of view.nodes) {
      if (node.id === nodeId) continue;
      const fork = node.data.fork as Record<string, unknown> | undefined;
      const stop = node.data.stop_when as Record<string, unknown> | undefined;
      if (fork?.node === nodeId || stop?.node === nodeId || (['ready_after', 'after'].some(key => Array.isArray(node.data[key]) && (node.data[key] as unknown[]).includes(nodeId)))) {
        fail('CONTROL_REFERENCE_EXISTS', `${node.id} still references ${nodeId} through ownership or lifecycle`);
      }
    }
    for (const edge of view.edges.filter(edge => edge.target === nodeId && edge.source !== nodeId && !edge.explicit)) {
      if (edge.index === undefined) fail('CONTROL_REFERENCE_EXISTS', `${edge.source}.${edge.slot} requires a replacement target`);
    }
    let next = text;
    for (const edge of view.edges.filter(edge => edge.source === nodeId || edge.target === nodeId)) next = removeEdge(next, graphId, edge);
    const current = context(next);
    return apply(current, [deleteField(current, nodesAt(graphAt(current, graphId)), nodeId)]);
  }
}

function checkSlot(kind: string, slot: string): void {
  const allowed: Record<string, string[]> = {
    sequence: ['children'],
    foreach: ['body'],
  };
  if (!allowed[kind]?.includes(slot)) fail('EDGE_SLOT_INVALID', `${kind} does not support ${slot}`);
}

export function connectNodes(text: string, graphId: string, source: string, target: string, slot: string, input?: string): string {
  const ctx = context(text);
  const graph = graphAt(ctx, graphId);
  const node = nodeAt(graph, source);
  nodeAt(graph, target);
  const sourceData = dataOf(node);
  if (controlPorts({ id: source, title: source, kind: String(sourceData.kind), data: sourceData }).includes(slot)) return connectExplicit(ctx, graphId, source, target, slot, input);
  checkSlot(textValue(field(node, 'kind'), 'kind'), slot);
  const edges = graphView(ctx, graphId, graph).edges;
  if (edges.some(edge => edge.source === source && edge.target === target && edge.slot === slot)) return text;
  if (edges.some(edge => edge.target === target)) fail('NODE_MULTIPLE_OWNERS', `${target} already has a control owner`);
  const pending = [target];
  const seen = new Set<string>();
  while (pending.length) {
    const current = pending.pop()!;
    if (current === source) fail('CONTROL_CYCLE', 'container ownership cannot form a cycle');
    if (seen.has(current)) continue;
    seen.add(current);
    pending.push(...edges.filter(edge => edge.source === current).map(edge => edge.target));
  }
  if ((listSlots as readonly string[]).includes(slot)) {
    const values = dataOf(node)[slot];
    if (!Array.isArray(values)) fail('EDGE_VALUE_INVALID', `${slot} must be a list`);
    return apply(ctx, [setField(ctx, node, slot, [...values, target])]);
  }
  return apply(ctx, [setField(ctx, node, slot, target)]);
}

export function removeEdge(text: string, graphId: string, edge: EdgeView): string {
  const ctx = context(text);
  const graph = graphAt(ctx, graphId);
  const node = nodeAt(graph, edge.source);
  const actual = graphView(ctx, graphId, graph).edges.find(item => item.id === edge.id);
  if (!actual || actual.source !== edge.source || actual.target !== edge.target || actual.slot !== edge.slot || actual.index !== edge.index || actual.input !== edge.input) {
    fail('EDGE_STALE', 'the edge changed since it was selected');
  }
  if (actual.explicit) {
    const next = mapping(field(node, 'next'), 'next');
    const sequence = field(next, edge.slot);
    if (!isSeq(sequence)) fail('EDGE_STALE', 'outlet no longer exists');
    const index = sequence.items.findIndex(raw => {
      const target = isScalar(raw) ? textValue(raw, 'target') : textValue(field(mapping(raw, 'target'), 'node'), 'node');
      const input = isMap(raw) ? textValue(field(raw, 'input'), 'input') : undefined;
      return target === edge.target && input === edge.input;
    });
    return apply(ctx, [sequence.items.length === 1 ? deleteField(ctx, next, edge.slot) : deleteSequenceItem(ctx, sequence, index)]);
  }
  if (edge.index !== undefined) {
    const values = dataOf(node)[edge.slot] as string[];
    return apply(ctx, [setField(ctx, node, edge.slot, values.filter((_, index) => index !== edge.index))]);
  }
  // Required ports remain visible as empty draft ports until reconnected.
  return apply(ctx, [setField(ctx, node, edge.slot, '')]);
}

export function setEntry(text: string, graphId: string, nodeId: string): string {
  const ctx = context(text);
  const graph = graphAt(ctx, graphId);
  nodeAt(graph, nodeId);
  if (graphView(ctx, graphId, graph).edges.some(edge => edge.target === nodeId)) {
    fail('ENTRY_HAS_OWNER', 'disconnect the incoming control edge before selecting this entry');
  }
  return apply(ctx, [setField(ctx, graph, 'entry', nodeId)]);
}

function appendSequenceItem(ctx: Context, graph: MapNode, slot: string, data: unknown): Patch {
  const sequence = field(graph, slot);
  if (sequence === undefined) return setField(ctx, graph, slot, [data]);
  if (!isSeq(sequence)) fail('EDGE_VALUE_INVALID', 'edges must be a list');
  const [start, end] = bounds(sequence);
  if (sequence.flow) {
    const closing = ctx.text.lastIndexOf(']', end - 1);
    const token = sequence.srcToken;
    if (token?.type !== 'flow-collection') fail('EDIT_AMBIGUOUS', 'flow edge source tokens are required');
    const tail = token.items.at(-1);
    const hasTrailingComma = tail && !tail.value && tail.start.some(item => item.type === 'comma');
    const lineStart = ctx.text.lastIndexOf('\n', closing - 1) + 1;
    const prefix = /^ *$/.test(ctx.text.slice(lineStart, closing)) ? ' '.repeat(Math.max(1, column(ctx.text, bounds(graph)[0]) + 2 - column(ctx.text, closing))) : '';
    return { start: closing, end: closing, value: `${prefix}${sequence.items.length && !hasTrailingComma ? ', ' : ''}${flowText(data)}` };
  }
  const indent = ' '.repeat(column(ctx.text, start));
  return { start: end, end, value: `${ctx.text[end - 1] === '\n' ? '' : ctx.newline}${indent}- ${flowText(data)}${ctx.newline}` };
}

function deleteSequenceItem(ctx: Context, sequence: ReturnType<typeof parseDocument>['contents'], index: number): Patch {
  if (!isSeq(sequence) || index < 0 || index >= sequence.items.length) fail('EDGE_STALE', 'edge no longer exists');
  const item = sequence.items[index];
  let [start, end] = bounds(item);
  if (sequence.flow) {
    const token = sequence.srcToken;
    if (token?.type !== 'flow-collection') fail('EDIT_AMBIGUOUS', 'flow edge source tokens are required');
    const comma = token.items[index + 1]?.start.find(part => part.type === 'comma');
    if (comma) end = comma.offset + comma.source.length;
    return { start, end, value: '' };
  }
  const token = sequence.srcToken;
  if (token?.type !== 'block-seq') fail('EDIT_AMBIGUOUS', 'block edge source tokens are required');
  const dash = token.items[index]?.start.find(part => part.type === 'seq-item-ind');
  if (!dash) fail('EDIT_AMBIGUOUS', 'edge sequence marker is unavailable');
  start = ctx.text.lastIndexOf('\n', dash.offset - 1) + 1;
  if (ctx.text[end - 1] !== '\n') {
    const nextLine = ctx.text.indexOf('\n', end);
    const tail = ctx.text.slice(end, nextLine < 0 ? undefined : nextLine);
    if (!/^\s*(?:#.*)?$/.test(tail)) fail('EDIT_AMBIGUOUS', 'edge shares its closing line with another value');
    end = nextLine < 0 ? ctx.text.length : nextLine + 1;
  }
  if (sequence.items.length === 1) {
    // Keep a valid empty list without changing adjacent graph fields/comments.
    return { start, end, value: `${' '.repeat(column(ctx.text, dash.offset))}[]${ctx.newline}` };
  }
  return { start, end, value: '' };
}

function connectExplicit(ctx: Context, graphId: string, source: string, target: string, slot: string, input?: string): string {
  const graph = graphAt(ctx, graphId);
  const sourceNode = nodeAt(graph, source);
  const sourceData = dataOf(sourceNode);
  if (!controlPorts({ id: source, title: source, kind: String(sourceData.kind), data: sourceData }).includes(slot)) fail('EDGE_SLOT_INVALID', 'outlet is not declared by this node');
  const targetData = dataOf(nodeAt(graph, target));
  if (targetData.kind === 'join') {
    if (!input || !Array.isArray(targetData.inputs) || !targetData.inputs.includes(input)) fail('JOIN_INPUT_REQUIRED', 'select a declared join input slot');
  } else if (input !== undefined) fail('JOIN_INPUT_INVALID', 'only joins accept named input slots');
  const edges = graphView(ctx, graphId, graph).edges;
  if (edges.some(edge => edge.source === source && edge.target === target && edge.slot === slot && edge.input === input)) return ctx.text;
  if (edges.some(edge => !edge.explicit && edge.target === target)) fail('NODE_MULTIPLE_OWNERS', 'target is already owned by a container');
  const destination = input ? { node: target, input } : target;
  if (!sourceNode.has('next')) return apply(ctx, [setField(ctx, sourceNode, 'next', { [slot]: [destination] })]);
  return apply(ctx, [appendSequenceItem(ctx, mapping(field(sourceNode, 'next'), 'next'), slot, destination)]);
}

/** Create an ordinary fork/join region without assigning two parallel arrivals
 * to one slot. More complex recovery tails are wired explicitly by the author.
 */
export function addJoinForFork(text: string, graphId: string, source: string, port: string, mode: 'and' | 'or' | 'choice'): string {
  const ctx = context(text);
  const graph = graphAt(ctx, graphId), view = graphView(ctx, graphId, graph);
  const branches = view.edges.filter(edge => edge.source === source && edge.slot === port && edge.explicit).map(edge => edge.target);
  if (branches.length < 2 || new Set(branches).size !== branches.length) fail('FORK_REQUIRED', 'choose an outlet with at least two distinct branches');
  if (branches.some(id => view.nodes.find(node => node.id === id)?.kind === 'join' || view.edges.some(edge => edge.source === id))) {
    fail('JOIN_TAIL_REQUIRED', 'branches with existing continuations need explicitly selected completion tails');
  }
  let id = 'join', suffix = 1;
  while (nodesAt(graph).has(id)) id = `join_${suffix++}`;
  let next = apply(ctx, [setField(ctx, nodesAt(graph), id, { kind: 'join', mode, fork: { node: source, port }, inputs: branches })]);
  for (const branch of branches) {
    const port = view.nodes.find(node => node.id === branch)?.kind === 'fail' ? 'failure' : 'success';
    if (mode === 'choice') {
      const candidate = view.nodes.find(node => node.id === branch)!;
      if (candidate.kind === 'fail' || candidate.kind === 'switch') fail('CHOICE_ENTRY_INVALID', 'choose entries with a success outlet');
      next = updateNode(next, graphId, branch, {...candidate.data, feedback: true});
    }
    next = connectNodes(next, graphId, branch, id, port, branch);
  }
  return next;
}

/** Keep the candidate feedback role consistent when changing an owning join. */
export function setJoinMode(text: string, graphId: string, nodeId: string, mode: string): string {
  const ctx = context(text), graph = graphAt(ctx, graphId), view = graphView(ctx, graphId, graph);
  const node = view.nodes.find(item => item.id === nodeId);
  if (!node || node.kind !== 'join') fail('JOIN_REQUIRED', 'select a join node');
  const fork = node.data.fork as {node?: string; port?: string} | undefined;
  const entries = view.edges.filter(edge => edge.explicit && edge.source === fork?.node && edge.slot === fork?.port).map(edge => edge.target);
  let result = updateNode(text, graphId, nodeId, {...node.data, mode});
  if (mode === 'choice' || node.data.mode === 'choice') for (const entry of entries) {
    const candidate = view.nodes.find(item => item.id === entry)!;
    const data = {...candidate.data};
    if (mode === 'choice') data.feedback = true;
    else delete data.feedback;
    result = updateNode(result, graphId, entry, data);
  }
  return result;
}
