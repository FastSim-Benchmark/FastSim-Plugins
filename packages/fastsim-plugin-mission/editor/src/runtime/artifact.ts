import { isObject, parseIdentity, RuntimeRequestError, sameIdentity } from './client.ts';
import type {
  ControlIdentity, JsonObject, JsonValue, LoadedValue, RuntimeActivation, RuntimeEvent, ValueReference,
} from './types.ts';

export const ARTIFACT_LIMITS = Object.freeze({
  fileBytes: 128 * 1024 * 1024, valueBytes: 64 * 1024 * 1024,
  totalValueBytes: 64 * 1024 * 1024, syntheticValueBytes: 128 * 1024 * 1024,
  nodes: 100_000, events: 10_000,
  // Runtime values permit depth 64; the artifact adds reference/event wrappers.
  depth: 128, publicationDepth: 32, publicationBytes: 65_536,
});
const DIGEST = /^[0-9a-f]{64}$/;
const IDENTIFIER = /^[A-Za-z0-9_.:/-]{1,256}$/;
const decoder = new TextDecoder('utf-8', { fatal: true, ignoreBOM: true });
const encoder = new TextEncoder();

export interface ArtifactPublication {
  identity: ControlIdentity;
  sha256: string;
  byte_size: number;
  /** Display only. Never used to open or fetch a file. */
  path?: string;
}
export interface ExecutionArtifactMetadata {
  schema: 'mission-execution/1';
  identity: ControlIdentity;
  blueprint_digest: string;
  state: 'succeeded' | 'failed' | 'cancelled';
  mission_outcome: 'succeeded' | 'failed' | 'cancelled' | null;
  generation: number | null;
  revision: number;
  nodes: RuntimeActivation[];
  events: { first_sequence: number; last_sequence: number; complete: boolean; records: RuntimeEvent[] };
  inputs: ValueReference;
  result: ValueReference | null;
  evaluation: ValueReference | null;
  resources: JsonObject;
  blueprint_definition: ValueReference | null;
  evaluation_definition: ValueReference | null;
  authored_inputs: ValueReference | null;
  terminal_error: JsonObject | null;
  /** Matching a supplied event proves agreement with that event, not its provenance. */
  verification: 'unverified' | 'matched_report_event';
  sha256: string;
  byte_size: number;
  publication: ArtifactPublication | null;
}
export type ArtifactLoadedValue = LoadedValue & { integrity: 'reference-digest' | 'file-bytes' };
export interface LoadedExecutionArtifact {
  /** Structured-cloneable; the values directory and original bytes stay in the loader. */
  metadata: ExecutionArtifactMetadata;
  loadValue(reference: ValueReference, options?: {
    signal?: AbortSignal; onProgress?: (loaded: number, total: number) => void;
  }): Promise<ArtifactLoadedValue>;
}
interface Span { start: number; end: number }
interface ValueEntry extends Span {
  sha256: string;
  byte_size: number;
  integrity: ArtifactLoadedValue['integrity'];
}

function fail(code: string, message: string): never {
  throw new RuntimeRequestError(code, message);
}
function nonnegative(value: unknown): value is number {
  return typeof value === 'number' && Number.isSafeInteger(value) && value >= 0;
}
function terminal(value: unknown): value is ExecutionArtifactMetadata['state'] {
  return value === 'succeeded' || value === 'failed' || value === 'cancelled';
}
function boundedString(value: unknown, maximum = 4096): value is string {
  return typeof value === 'string' && value.length > 0 && value.length <= maximum;
}
function identity(value: unknown): ControlIdentity {
  try { return parseIdentity(value); }
  catch { return fail('ARTIFACT_IDENTITY_INVALID', '历史执行身份不完整或无效。'); }
}
async function digest(bytes: Uint8Array): Promise<string> {
  return Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256', bytes as Uint8Array<ArrayBuffer>)),
    (part) => part.toString(16).padStart(2, '0')).join('');
}
function sameBytes(raw: Uint8Array, a: Span, b: Span): boolean {
  if (a.end - a.start !== b.end - b.start) return false;
  for (let offset = 0; offset < a.end - a.start; offset++) {
    if (raw[a.start + offset] !== raw[b.start + offset]) return false;
  }
  return true;
}

/**
 * JSON.parse establishes JSON grammar; this byte walk rejects duplicate decoded
 * keys, non-finite numbers and excessive depth, while preserving Python's exact
 * numeric spelling and UTF-8 byte offsets. It never reserializes a value.
 */
function strictJson(raw: Uint8Array, collectValues = false, maximumDepth: number = ARTIFACT_LIMITS.publicationDepth): {
  document: JsonValue; values: Map<string, Span>; inline: WeakMap<object, Span>; fields: Map<string, Span>;
} {
  let text: string;
  try { text = decoder.decode(raw); }
  catch { return fail('ARTIFACT_UTF8_INVALID', '文件必须是严格 UTF-8。'); }
  let document: JsonValue;
  try { document = JSON.parse(text) as JsonValue; }
  catch { return fail('ARTIFACT_JSON_INVALID', '文件不是有效的纯 JSON。'); }
  if (collectValues && isObject(document)) {
    if (Array.isArray(document.nodes) && document.nodes.length > ARTIFACT_LIMITS.nodes) {
      fail('ARTIFACT_NODE_LIMIT', '历史执行最多保留 100000 个节点实例。');
    }
    if (isObject(document.events) && Array.isArray(document.events.records)
      && document.events.records.length > ARTIFACT_LIMITS.events) {
      fail('ARTIFACT_EVENT_LIMIT', '历史执行最多保留 10000 条事件。');
    }
  }
  const values = new Map<string, Span>();
  const inline = new WeakMap<object, Span>();
  const fields = new Map<string, Span>();
  let at = 0;
  let total = 0;
  const whitespace = () => {
    while (raw[at] === 32 || raw[at] === 9 || raw[at] === 10 || raw[at] === 13) at++;
  };
  const stringEnd = () => {
    at++;
    while (raw[at] !== 34) {
      if (raw[at] === 92) at++;
      at++;
    }
    at++;
  };
  const walk = (value: JsonValue | undefined, depth: number, directory = false): Span => {
    if (depth > maximumDepth) fail('ARTIFACT_DEPTH_LIMIT', 'JSON 嵌套深度不能超过 ' + maximumDepth + '。');
    whitespace();
    const start = at;
    if (raw[at] === 123) {
      at++;
      whitespace();
      const keys = new Set<string>();
      while (raw[at] !== 125) {
        const keyStart = at;
        stringEnd();
        const key = JSON.parse(decoder.decode(raw.subarray(keyStart, at))) as string;
        if (keys.has(key)) fail('ARTIFACT_DUPLICATE_KEY', 'JSON 对象包含重复键。');
        keys.add(key);
        whitespace();
        at++; // colon: grammar was already checked by JSON.parse.
        const span = walk(isObject(value) ? value[key] : undefined, depth + 1,
          collectValues && depth === 0 && key === 'values');
        if (collectValues && depth === 0) fields.set(key, span);
        if (directory) {
          if (!IDENTIFIER.test(key)) fail('ARTIFACT_REFERENCE_INVALID', '值目录 ID 无效。');
          const size = span.end - span.start;
          if (size > ARTIFACT_LIMITS.valueBytes) fail('ARTIFACT_VALUE_LIMIT', '单个值不能超过 64 MiB。');
          total += size;
          if (total > ARTIFACT_LIMITS.totalValueBytes) fail('ARTIFACT_TOTAL_VALUE_LIMIT', '值目录合计不能超过 64 MiB。');
          values.set(key, span);
        }
        if (key === 'value' && isObject(value) && value.representation === 'inline') inline.set(value, span);
        whitespace();
        if (raw[at] !== 44) break;
        at++;
        whitespace();
      }
      at++;
    } else if (raw[at] === 91) {
      at++;
      whitespace();
      let index = 0;
      while (raw[at] !== 93) {
        walk(Array.isArray(value) ? value[index] : undefined, depth + 1);
        index++;
        whitespace();
        if (raw[at] !== 44) break;
        at++;
        whitespace();
      }
      whitespace();
      at++;
    } else if (raw[at] === 34) stringEnd();
    else {
      while (at < raw.length && raw[at] !== 44 && raw[at] !== 93 && raw[at] !== 125
        && raw[at] !== 32 && raw[at] !== 9 && raw[at] !== 10 && raw[at] !== 13) at++;
      if ((raw[start] === 45 || (raw[start] >= 48 && raw[start] <= 57))
        && !Number.isFinite(Number(decoder.decode(raw.subarray(start, at))))) {
        fail('ARTIFACT_NUMBER_INVALID', 'JSON 数值必须有限。');
      }
    }
    return { start, end: at };
  };
  walk(document, 0);
  return { document, values, inline, fields };
}

function publication(value: unknown): ArtifactPublication {
  if (!isObject(value) || typeof value.sha256 !== 'string' || !DIGEST.test(value.sha256)
    || !nonnegative(value.byte_size) || value.byte_size > ARTIFACT_LIMITS.fileBytes
    || (value.path !== undefined && !boundedString(value.path))) {
    return fail('ARTIFACT_PUBLICATION_INVALID', '报告事件需要 identity、SHA-256 和有界 byte_size。');
  }
  return { identity: identity(value.identity), sha256: value.sha256, byte_size: value.byte_size,
    ...(typeof value.path === 'string' ? { path: value.path } : {}) };
}

export function parseArtifactPublication(text: string): ArtifactPublication {
  // The character check avoids allocating an arbitrarily large encoded copy.
  if (text.length > ARTIFACT_LIMITS.publicationBytes) {
    fail('ARTIFACT_PUBLICATION_LIMIT', '报告事件不能超过 64 KiB。');
  }
  const raw = encoder.encode(text);
  if (raw.length > ARTIFACT_LIMITS.publicationBytes) fail('ARTIFACT_PUBLICATION_LIMIT', '报告事件不能超过 64 KiB。');
  let { document } = strictJson(raw);
  if (isObject(document) && !Object.hasOwn(document, 'identity') && Object.hasOwn(document, 'payload')) {
    document = document.payload;
  }
  return publication(document);
}

/** Run this worker-compatible parser off the UI thread for large local files. */
export async function parseExecutionArtifact(
  source: Uint8Array, expected?: ArtifactPublication,
): Promise<LoadedExecutionArtifact> {
  if (source.byteLength > ARTIFACT_LIMITS.fileBytes) fail('ARTIFACT_FILE_LIMIT', '执行报告不能超过 128 MiB。');
  const expectedPublication = expected === undefined ? null : publication(expected);
  if (expectedPublication && source.byteLength !== expectedPublication.byte_size) {
    fail('ARTIFACT_SIZE_MISMATCH', '文件字节数与报告事件不一致。');
  }
  // Own the bytes: later caller mutation must not change a deferred value read.
  const raw = new Uint8Array(source);
  const { document, values, inline, fields } = strictJson(raw, true, ARTIFACT_LIMITS.depth);
  if (!isObject(document) || document.schema !== 'mission-execution/1') {
    fail('ARTIFACT_SCHEMA_INVALID', '需要 mission-execution/1 执行报告。');
  }
  const actualIdentity = identity(document.identity);
  if (expectedPublication && !sameIdentity(actualIdentity, expectedPublication.identity)) {
    fail('ARTIFACT_IDENTITY_MISMATCH', '文件执行身份与报告事件不一致。');
  }
  if (document.blueprint_digest !== actualIdentity.blueprint_digest) {
    fail('ARTIFACT_IDENTITY_MISMATCH', 'Blueprint 摘要与执行身份不一致。');
  }
  if (!terminal(document.state) || (document.mission_outcome !== undefined && !terminal(document.mission_outcome))
    || !nonnegative(document.revision) || !(document.generation === null
      || (nonnegative(document.generation) && document.generation > 0))
    || !Array.isArray(document.nodes) || !isObject(document.values) || !isObject(document.events)
    || !isObject(document.resources) || !isObject(document.resources.held)
    || Object.keys(document.resources.held).length !== 0 || !Array.isArray(document.resources.waiting)
    || document.resources.waiting.length !== 0) {
    fail('ARTIFACT_STATE_INVALID', '报告必须是终态、资源已释放的完整执行记录。');
  }
  const hash = await digest(raw);
  if (expectedPublication && hash !== expectedPublication.sha256) {
    fail('ARTIFACT_DIGEST_MISMATCH', '文件 SHA-256 与报告事件不一致。');
  }
  const entries = new Map<string, ValueEntry>();
  const synthetic: { ref: Extract<ValueReference, { representation: 'reference' }>; span: Span }[] = [];
  // Authored definitions/inputs are writer-owned copies outside the runtime's
  // retained values budget. Their disjoint file slices share the file budget.
  let syntheticValueBytes = 0;
  let syntheticCounter = 0;
  const fileReference = (span: Span): ValueReference => {
    const size = span.end - span.start;
    if (size > ARTIFACT_LIMITS.valueBytes) fail('ARTIFACT_VALUE_LIMIT', '单个值不能超过 64 MiB。');
    syntheticValueBytes += size;
    if (syntheticValueBytes > ARTIFACT_LIMITS.syntheticValueBytes) {
      fail('ARTIFACT_SYNTHETIC_VALUE_LIMIT', '独立文件片段合计不能超过 128 MiB。');
    }
    let valueId: string;
    do { valueId = 'artifact-inline/' + syntheticCounter++; } while (values.has(valueId));
    const ref = { representation: 'reference' as const, value_id: valueId, sha256: '', byte_size: size };
    synthetic.push({ ref, span });
    return ref;
  };
  const reference = (value: JsonValue): ValueReference => {
    if (!isObject(value) || (value.representation !== 'inline' && value.representation !== 'reference')) {
      return fail('ARTIFACT_REFERENCE_INVALID', '历史值引用无效。');
    }
    if (value.representation === 'inline' && !Object.hasOwn(value, 'value')) {
      return fail('ARTIFACT_REFERENCE_INVALID', '内联引用缺少值。');
    }
    const hasMetadata = ['value_id', 'sha256', 'byte_size'].some((key) => Object.hasOwn(value, key));
    if (!hasMetadata && value.representation === 'inline') {
      const span = inline.get(value);
      if (!span) return fail('ARTIFACT_REFERENCE_INVALID', '内联值缺少原始字节范围。');
      return fileReference(span);
    }
    if (typeof value.value_id !== 'string' || !IDENTIFIER.test(value.value_id)
      || typeof value.sha256 !== 'string' || !DIGEST.test(value.sha256)
      || !nonnegative(value.byte_size) || value.byte_size > ARTIFACT_LIMITS.valueBytes
      || (value.representation === 'reference' && Object.hasOwn(value, 'value'))) {
      return fail('ARTIFACT_REFERENCE_INVALID', '历史值引用缺少完整 ID、摘要或字节数。');
    }
    const span = values.get(value.value_id);
    if (!span) return fail('ARTIFACT_VALUE_MISSING', '引用的值不在报告值目录中。');
    if (span.end - span.start !== value.byte_size) fail('ARTIFACT_VALUE_SIZE_MISMATCH', '引用字节数与原始值片段不一致。');
    const previous = entries.get(value.value_id);
    if (previous && (previous.sha256 !== value.sha256 || previous.byte_size !== value.byte_size)) {
      fail('ARTIFACT_REFERENCE_CONFLICT', '同一值 ID 的引用元数据互相矛盾。');
    }
    if (value.representation === 'inline') {
      const inlineSpan = inline.get(value);
      if (!inlineSpan || !sameBytes(raw, span, inlineSpan)) {
        fail('ARTIFACT_INLINE_MISMATCH', '内联值与值目录的原始片段不一致。');
      }
    }
    entries.set(value.value_id, { ...span, sha256: value.sha256, byte_size: value.byte_size, integrity: 'reference-digest' });
    return { representation: 'reference', value_id: value.value_id, sha256: value.sha256, byte_size: value.byte_size };
  };
  const normalize = (value: JsonValue): JsonValue => {
    if (Array.isArray(value)) return value.map(normalize);
    if (!isObject(value)) return value;
    if (value.representation === 'inline' || value.representation === 'reference') {
      return reference(value) as unknown as JsonObject;
    }
    return Object.fromEntries(Object.entries(value).map(([key, child]) => [key, normalize(child)]));
  };
  const inputs = reference(document.inputs);
  const result = document.result === null ? null : reference(document.result);
  const evaluation = document.evaluation === null ? null : reference(document.evaluation);
  const invocationIds = new Map<string, string | null>();
  const nodes = document.nodes.map((value) => {
    if (!isObject(value) || !boundedString(value.invocation_id, 256)
      || !(value.parent_invocation_id === null || boundedString(value.parent_invocation_id, 256))
      || !boundedString(value.node_id, 256) || !boundedString(value.node_key, 8192)
      || !boundedString(value.kind, 256) || !boundedString(value.state, 256)) {
      return fail('ARTIFACT_NODE_INVALID', '节点实例缺少身份、父实例或状态。');
    }
    if (invocationIds.has(value.invocation_id)) fail('ARTIFACT_NODE_INVALID', '节点实例 ID 重复。');
    invocationIds.set(value.invocation_id, value.parent_invocation_id);
    for (const field of ['started_monotonic_s', 'finished_monotonic_s']) {
      if (value[field] !== undefined && !(typeof value[field] === 'number' && value[field] >= 0)) {
        fail('ARTIFACT_NODE_INVALID', '节点时间戳无效。');
      }
    }
    const node = normalize(value) as JsonObject;
    for (const field of ['inputs', 'locals', 'arguments', 'outputs', 'resources', 'blocked_by']) {
      if (value[field] !== undefined && (!isObject(node[field]) || node[field].representation !== 'reference')) {
        fail('ARTIFACT_REFERENCE_INVALID', '节点值字段必须使用值引用。');
      }
    }
    return node as unknown as RuntimeActivation;
  });
  // Iterative coloring bounds work even for a malicious 100000-node parent chain.
  const complete = new Set<string>();
  for (const id of invocationIds.keys()) {
    const path = new Set<string>();
    let current: string | null = id;
    while (current !== null && !complete.has(current)) {
      if (path.has(current) || !invocationIds.has(current)) fail('ARTIFACT_NODE_INVALID', '节点父引用缺失或形成循环。');
      path.add(current);
      current = invocationIds.get(current)!;
    }
    for (const member of path) complete.add(member);
  }
  const eventData = document.events;
  if (!nonnegative(eventData.first_sequence) || eventData.first_sequence < 1
    || eventData.last_sequence !== document.revision || typeof eventData.complete !== 'boolean'
    || !Array.isArray(eventData.records) || eventData.complete !== (eventData.first_sequence <= 1)
    || eventData.records.length !== document.revision - eventData.first_sequence + 1) {
    fail('ARTIFACT_EVENT_INVALID', '事件保留范围与最终 revision 不一致。');
  }
  const records = eventData.records.map((value, index) => {
    if (!isObject(value) || value.sequence !== Number(eventData.first_sequence) + index
      || value.execution_id !== actualIdentity.execution_id || !boundedString(value.kind, 256)) {
      return fail('ARTIFACT_EVENT_INVALID', '事件序列不连续或属于其他执行。');
    }
    const event = normalize(value) as JsonObject;
    for (const field of ['inputs', 'locals', 'arguments', 'outputs', 'resources', 'blocked_by', 'report']) {
      if (value[field] !== undefined && (!isObject(event[field]) || event[field].representation !== 'reference')) {
        fail('ARTIFACT_REFERENCE_INVALID', '事件值字段必须使用值引用。');
      }
    }
    return event as RuntimeEvent;
  });
  if (document.terminal_error !== undefined && document.terminal_error !== null && !isObject(document.terminal_error)) {
    fail('ARTIFACT_STATE_INVALID', '终态错误需要对象或 null。');
  }
  const definition = (field: string): ValueReference | null => {
    const span = fields.get(field);
    return span && document[field] !== null ? fileReference(span) : null;
  };
  const blueprintDefinition = definition('blueprint_definition');
  const evaluationDefinition = definition('evaluation_definition');
  const authoredInputs = definition('authored_inputs');
  for (const { ref, span } of synthetic) {
    ref.sha256 = await digest(raw.subarray(span.start, span.end));
    entries.set(ref.value_id, { ...span, sha256: ref.sha256, byte_size: ref.byte_size, integrity: 'file-bytes' });
  }
  const metadata: ExecutionArtifactMetadata = {
    schema: 'mission-execution/1', identity: actualIdentity, blueprint_digest: actualIdentity.blueprint_digest,
    state: document.state, mission_outcome: document.mission_outcome ?? null,
    generation: document.generation, revision: document.revision, nodes,
    events: { first_sequence: eventData.first_sequence, last_sequence: document.revision,
      complete: eventData.complete, records },
    inputs, result, evaluation, resources: document.resources,
    blueprint_definition: blueprintDefinition,
    evaluation_definition: evaluationDefinition,
    authored_inputs: authoredInputs,
    terminal_error: document.terminal_error ?? null,
    verification: expectedPublication ? 'matched_report_event' : 'unverified',
    sha256: hash, byte_size: raw.length, publication: expectedPublication,
  };
  return { metadata, loadValue: makeLoader(raw, entries) };
}

function makeLoader(raw: Uint8Array, entries: Map<string, ValueEntry>): LoadedExecutionArtifact['loadValue'] {
  return async (reference, options = {}) => {
    options.signal?.throwIfAborted();
    const entry = reference.value_id === undefined ? undefined : entries.get(reference.value_id);
    if (!entry || reference.sha256 !== entry.sha256 || reference.byte_size !== entry.byte_size) {
      fail('ARTIFACT_REFERENCE_INVALID', '该引用不属于已加载报告或元数据已改变。');
    }
    options.onProgress?.(0, entry.byte_size);
    const bytes = raw.subarray(entry.start, entry.end);
    const hash = await digest(bytes);
    options.signal?.throwIfAborted();
    if (hash !== entry.sha256) fail('ARTIFACT_VALUE_DIGEST_MISMATCH', '值 SHA-256 与独立引用不一致。');
    const text = decoder.decode(bytes);
    const value = JSON.parse(text) as JsonValue;
    options.onProgress?.(entry.byte_size, entry.byte_size);
    return { value, text, sha256: hash, byteLength: entry.byte_size, integrity: entry.integrity };
  };
}
