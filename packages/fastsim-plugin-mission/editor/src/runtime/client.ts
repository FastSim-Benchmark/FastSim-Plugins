import type {
  CommandKind, CommandReceipt, ConnectionEvent, ControlIdentity, ControlMethod, EventPage,
  JsonObject, JsonValue, LoadedValue, RuntimeActivation, RuntimeConnection, RuntimeEventUpdate,
  RuntimeSnapshot, SnapshotReadOptions, ValueReference,
} from './types.ts';

const IDENTIFIER = /^[A-Za-z0-9_.:/-]{1,256}$/;
const DIGEST = /^[0-9a-f]{64}$/;
const MAX_VALUE_BYTES = 64 * 1024 * 1024;
const MAX_RESPONSE_BYTES = 1024 * 1024;
const KNOWN_REJECTIONS = new Set([
  'REVISION_CONFLICT', 'IDENTITY_MISMATCH', 'INVALID_COMMAND', 'INVALID_REQUEST', 'COMMAND_CONFLICT',
  'COMMAND_LIMIT', 'COMMAND_BUDGET_EXHAUSTED', 'EXECUTION_TERMINAL', 'EXECUTION_FATAL', 'NODE_NOT_READY',
  'SCOPE_NOT_ACTIVE', 'INVALID_BREAKPOINT', 'TOKEN_REQUIRED', 'HOST_FORBIDDEN', 'ORIGIN_FORBIDDEN',
  'SOCKET_FORBIDDEN', 'PATH_FORBIDDEN', 'FILE_NOT_FOUND', 'IDENTITY_INVALID', 'FIELDS_INVALID',
  'SERVER_CLOSING', 'CONNECTION_FAILED', 'SOCKET_PLATFORM_UNSUPPORTED',
]);

export class RuntimeRequestError extends Error {
  readonly code: string;
  readonly details: JsonObject;
  readonly uncertain: boolean;
  readonly httpStatus?: number;

  constructor(code: string, message: string, options: {
    details?: JsonObject; uncertain?: boolean; httpStatus?: number;
  } = {}) {
    super(message);
    this.name = 'RuntimeRequestError';
    this.code = code;
    this.details = options.details ?? {};
    this.uncertain = options.uncertain ?? false;
    this.httpStatus = options.httpStatus;
  }
}

export function isObject(value: unknown): value is JsonObject {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

function invalid(message: string): never {
  throw new RuntimeRequestError('INVALID_RESPONSE', message);
}

function integer(value: unknown): value is number {
  return typeof value === 'number' && Number.isSafeInteger(value) && value >= 0;
}

function portable(value: unknown): asserts value is JsonValue {
  const pending: { item: unknown; depth: number }[] = [{ item: value, depth: 0 }];
  let count = 0;
  while (pending.length) {
    const entry = pending.pop()!;
    if (++count > 100_000 || entry.depth > 64) invalid('运行数据超出结构限制。');
    const item = entry.item;
    if (Array.isArray(item) || isObject(item)) {
      for (const child of Object.values(item)) pending.push({ item: child, depth: entry.depth + 1 });
    } else if (item !== null && typeof item !== 'boolean' && typeof item !== 'string'
      && !(typeof item === 'number' && Number.isFinite(item))) invalid('运行数据包含无效 JSON 值。');
  }
}

export function parseIdentity(value: unknown): ControlIdentity {
  const fields = ['run_id', 'plugin_instance', 'plan_digest', 'blueprint_digest', 'execution_id'] as const;
  if (!isObject(value) || Object.keys(value).length !== fields.length) invalid('执行身份必须包含完整的五个字段。');
  for (const field of fields) {
    const content = value[field];
    if (typeof content !== 'string' || !(field.endsWith('_digest') ? DIGEST : IDENTIFIER).test(content)) {
      invalid(`执行身份字段 ${field} 无效。`);
    }
  }
  return Object.freeze(Object.fromEntries(fields.map((field) => [field, value[field]]))) as unknown as ControlIdentity;
}

export function sameIdentity(a: ControlIdentity, b: ControlIdentity): boolean {
  return a.run_id === b.run_id && a.plugin_instance === b.plugin_instance && a.plan_digest === b.plan_digest
    && a.blueprint_digest === b.blueprint_digest && a.execution_id === b.execution_id;
}

export function connectionKey(connection: RuntimeConnection): string {
  return JSON.stringify([connection.socket, connection.identity.run_id, connection.identity.plugin_instance,
    connection.identity.plan_digest, connection.identity.blueprint_digest, connection.identity.execution_id]);
}

export function parseConnectionEvent(text: string): ConnectionEvent {
  if (new TextEncoder().encode(text).length > 65_536) throw new RuntimeRequestError('EVENT_TOO_LARGE', '控制事件不能超过 64 KiB。');
  let parsed: unknown;
  try { parsed = JSON.parse(text); } catch { throw new RuntimeRequestError('EVENT_INVALID', '控制事件不是有效 JSON。'); }
  if (isObject(parsed) && !('identity' in parsed) && isObject(parsed.payload)) parsed = parsed.payload;
  if (!isObject(parsed) || typeof parsed.socket_path !== 'string' || !parsed.socket_path.trim()
    || parsed.socket_path.length > 4096) throw new RuntimeRequestError('EVENT_INVALID', '控制事件需要 identity 和 socket_path。');
  return { identity: parseIdentity(parsed.identity), socketPath: parsed.socket_path };
}

export function validateSocketPath(path: string): string {
  const value = path.trim();
  if (!value || new TextEncoder().encode(value).length > 4096 || /[\\\u0000-\u001f]/.test(value)
    || value.split('/').some((part) => !part || part === '.' || part === '..')) {
    throw new RuntimeRequestError('PATH_FORBIDDEN', '请填写 runs 根目录内的相对 socket 路径，不能包含绝对路径或 ..。');
  }
  return value;
}

export function isValueReference(value: unknown): value is ValueReference {
  if (!isObject(value)) return false;
  if (value.representation === 'inline') return Object.hasOwn(value, 'value');
  return value.representation === 'reference' && typeof value.value_id === 'string' && IDENTIFIER.test(value.value_id)
    && typeof value.sha256 === 'string' && DIGEST.test(value.sha256) && integer(value.byte_size)
    && value.byte_size <= MAX_VALUE_BYTES;
}

function reference(value: unknown): ValueReference {
  if (!isValueReference(value)) invalid('运行值引用格式无效。');
  return value;
}

function activation(value: unknown): RuntimeActivation {
  if (!isObject(value)) invalid('节点实例格式无效。');
  for (const key of ['invocation_id', 'node_id', 'node_key', 'kind', 'state']) {
    if (typeof value[key] !== 'string' || !value[key]) invalid('节点实例缺少身份或状态。');
  }
  if (value.parent_invocation_id !== null && typeof value.parent_invocation_id !== 'string') invalid('父节点实例无效。');
  for (const key of ['inputs', 'locals', 'arguments', 'outputs', 'resources', 'blocked_by']) {
    if (value[key] !== undefined) reference(value[key]);
  }
  return value as unknown as RuntimeActivation;
}

export function parseSnapshot(value: unknown, identity: ControlIdentity, offset: number): RuntimeSnapshot {
  if (!isObject(value)) invalid('运行快照格式无效。');
  const actual = parseIdentity(value.identity);
  if (!sameIdentity(actual, identity)) throw new RuntimeRequestError('IDENTITY_MISMATCH', '收到其他执行的快照，连接已失效。');
  for (const field of ['revision', 'offset', 'next_offset', 'total']) if (!integer(value[field])) invalid('快照分页字段无效。');
  if (value.offset !== offset || typeof value.state !== 'string' || typeof value.paused_dispatch !== 'boolean'
    || typeof value.has_more !== 'boolean' || !Array.isArray(value.nodes) || value.nodes.length > 200
    || !(value.generation === null || (integer(value.generation) && value.generation > 0))) invalid('快照状态或分页字段无效。');
  const nodes = value.nodes.map(activation);
  if (value.next_offset !== offset + nodes.length || value.has_more !== (Number(value.next_offset) < Number(value.total))
    || (value.has_more && nodes.length === 0)) invalid('快照分页没有正确推进。');
  reference(value.breakpoints);
  reference(value.resources);
  if (value.inputs !== undefined) reference(value.inputs);
  if (value.result !== null) reference(value.result);
  if (value.evaluation !== null) reference(value.evaluation);
  return { ...value, identity: actual, nodes } as unknown as RuntimeSnapshot;
}

function receipt(value: JsonObject, commandId: string): CommandReceipt {
  if (value.command_id !== commandId || value.status !== 'accepted' || !integer(value.revision)
    || typeof value.state !== 'string') invalid('命令收据与请求不一致。');
  return value as unknown as CommandReceipt;
}

export class RuntimeClient {
  readonly connection: RuntimeConnection;
  private readonly token: string;
  private readonly fetcher: typeof fetch;
  private readonly timeoutMs: number;
  private readonly lifetime = new AbortController();

  constructor(token: string, connection: RuntimeConnection, options: { fetch?: typeof fetch; timeoutMs?: number } = {}) {
    this.token = token;
    this.connection = { ...connection, identity: parseIdentity(connection.identity), socket: validateSocketPath(connection.socket) };
    this.fetcher = options.fetch ?? globalThis.fetch.bind(globalThis);
    this.timeoutMs = options.timeoutMs ?? 15_000;
  }

  close(): void { this.lifetime.abort(); }

  async request(method: ControlMethod, params: JsonObject, signal?: AbortSignal): Promise<JsonObject> {
    if (!this.token) throw new RuntimeRequestError('TOKEN_REQUIRED', '编辑会话令牌缺失，请从服务启动地址重新打开。');
    const controller = new AbortController();
    const abort = () => controller.abort();
    const parents = [this.lifetime.signal, signal].filter((item): item is AbortSignal => item !== undefined);
    parents.forEach((parent) => { if (parent.aborted) abort(); else parent.addEventListener('abort', abort, { once: true }); });
    let timedOut = false;
    const timer = setTimeout(() => { timedOut = true; abort(); }, this.timeoutMs);
    try {
      const response = await this.fetcher('/api/control', {
        method: 'POST', cache: 'no-store', credentials: 'omit', signal: controller.signal,
        headers: { Authorization: `Bearer ${this.token}`, 'Content-Type': 'application/json' },
        body: JSON.stringify({ socket: this.connection.socket, identity: this.connection.identity,
          method, params, request_id: `request-${crypto.randomUUID()}` }),
      });
      const reader = response.body?.getReader();
      const chunks: Uint8Array[] = [];
      let length = 0;
      if (reader) {
        try {
          while (true) {
            const item = await reader.read();
            if (item.done) break;
            length += item.value.length;
            if (length > MAX_RESPONSE_BYTES) {
              await reader.cancel();
              invalid('控制响应超出显示限制。');
            }
            chunks.push(item.value);
          }
        } finally { reader.releaseLock(); }
      }
      const bytes = new Uint8Array(length);
      let position = 0;
      for (const chunk of chunks) { bytes.set(chunk, position); position += chunk.length; }
      if (controller.signal.aborted) throw new DOMException('本地请求已停止。', 'AbortError');
      let body: unknown;
      try { body = JSON.parse(new TextDecoder('utf-8', { fatal: true }).decode(bytes)); }
      catch { throw new RuntimeRequestError('HTTP_RESPONSE_INVALID', `控制服务未返回有效响应（HTTP ${response.status}）。`, { httpStatus: response.status }); }
      portable(body);
      if (!isObject(body)) invalid('控制响应必须是对象。');
      if (!response.ok || body.ok !== true) {
        const error = isObject(body.error) ? body.error : {};
        throw new RuntimeRequestError(typeof error.code === 'string' ? error.code : 'HTTP_ERROR',
          typeof error.message === 'string' ? error.message : `控制请求失败（HTTP ${response.status}）。`,
          { details: isObject(error.details) ? error.details : {}, httpStatus: response.status });
      }
      if (!isObject(body.result)) invalid('控制响应缺少结果对象。');
      return body.result;
    } catch (cause) {
      const error = cause instanceof RuntimeRequestError ? cause : new RuntimeRequestError(
        controller.signal.aborted ? (timedOut ? 'REQUEST_TIMEOUT' : 'CLIENT_ABORTED') : 'CONNECTION_LOST',
        timedOut ? '控制请求超时。' : controller.signal.aborted ? '本地请求已停止。' : '控制连接中断。',
      );
      throw new RuntimeRequestError(error.code, error.message, {
        details: error.details, httpStatus: error.httpStatus,
        uncertain: method === 'command' && !KNOWN_REJECTIONS.has(error.code),
      });
    } finally {
      clearTimeout(timer);
      parents.forEach((parent) => parent.removeEventListener('abort', abort));
    }
  }

  async snapshot(offset = 0, signal?: AbortSignal, expectedRevision?: number): Promise<RuntimeSnapshot> {
    const params: JsonObject = { offset, limit: 100 };
    if (expectedRevision !== undefined) params.expected_revision = expectedRevision;
    return parseSnapshot(await this.request('snapshot', params, signal), this.connection.identity, offset);
  }

  async completeSnapshot(options: SnapshotReadOptions = {}): Promise<RuntimeSnapshot> {
    const limits = { maxNodes: 100_000, maxBytes: 128 * 1_048_576, timeoutMs: 30_000, maxRestarts: 2 };
    for (const field of Object.keys(limits) as (keyof typeof limits)[]) {
      const proposed = options[field];
      if (proposed === undefined) continue;
      if (!integer(proposed) || proposed > limits[field] || (field !== 'maxRestarts' && proposed === 0)) {
        throw new RuntimeRequestError('SNAPSHOT_LIMIT_INVALID', '完整快照读取预算无效。');
      }
      limits[field] = proposed;
    }
    const controller = new AbortController();
    const abort = () => controller.abort();
    const parents = [this.lifetime.signal, options.signal].filter((item): item is AbortSignal => item !== undefined);
    parents.forEach((parent) => { if (parent.aborted) abort(); else parent.addEventListener('abort', abort, { once: true }); });
    let timedOut = false;
    const timer = setTimeout(() => { timedOut = true; abort(); }, limits.timeoutMs);
    const deadline = performance.now() + limits.timeoutMs;
    let bytes = 0;
    const checkBudget = () => {
      if (timedOut || performance.now() >= deadline) throw new RuntimeRequestError('SNAPSHOT_TIMEOUT', '完整快照读取超过总时限，未替换最后完整结果。');
      if (controller.signal.aborted) throw new RuntimeRequestError('CLIENT_ABORTED', '完整快照读取已停止。');
    };
    try {
      for (let attempt = 0; attempt <= limits.maxRestarts; attempt += 1) {
        checkBudget();
        try {
          let head: RuntimeSnapshot | undefined;
          let offset = 0;
          const nodes: RuntimeActivation[] = [];
          const seen = new Set<string>();
          while (true) {
            checkBudget();
            const page = await this.snapshot(offset, controller.signal, head?.revision);
            checkBudget();
            bytes += new TextEncoder().encode(JSON.stringify(page)).byteLength;
            if (page.total > limits.maxNodes || bytes > limits.maxBytes) {
              throw new RuntimeRequestError('SNAPSHOT_BUDGET_EXCEEDED', '完整快照超出实例数或累计字节预算，未返回部分结果。');
            }
            if (!head) { head = page; options.onHead?.(page); }
            else if (page.revision !== head.revision) {
              throw new RuntimeRequestError('SNAPSHOT_CHANGED', '快照版本变化，需要重新读取全部页面。');
            } else if (page.total !== head.total || page.state !== head.state || page.generation !== head.generation
              || page.paused_dispatch !== head.paused_dispatch) invalid('同版本快照的执行元数据互相矛盾。');
            for (const node of page.nodes) {
              if (seen.has(node.invocation_id)) invalid('完整快照包含重复节点实例。');
              seen.add(node.invocation_id); nodes.push(node);
            }
            if (nodes.length > limits.maxNodes || nodes.length > head.total) invalid('完整快照的实例总数无效。');
            if (!page.has_more) {
              if (nodes.length !== head.total) invalid('完整快照缺少节点实例。');
              for (const node of nodes) {
                if (node.parent_invocation_id !== null && !seen.has(node.parent_invocation_id)) invalid('完整快照缺少父节点实例。');
              }
              checkBudget();
              return { ...head, nodes, offset: 0, next_offset: nodes.length, has_more: false };
            }
            offset = page.next_offset;
          }
        } catch (cause) {
          checkBudget();
          if (!(cause instanceof RuntimeRequestError) || cause.code !== 'SNAPSHOT_CHANGED') throw cause;
          if (attempt === limits.maxRestarts) throw new RuntimeRequestError('SNAPSHOT_UNSTABLE', '运行持续变化，完整快照未更新；可先暂停派发，再刷新。');
        }
      }
      throw new RuntimeRequestError('SNAPSHOT_UNSTABLE', '未取得完整一致快照。');
    } finally {
      clearTimeout(timer);
      parents.forEach((parent) => parent.removeEventListener('abort', abort));
    }
  }

  async eventsOrSnapshot(after: number, options: SnapshotReadOptions = {}): Promise<RuntimeEventUpdate> {
    try { return { kind: 'events', page: await this.events(after, options.signal) }; }
    catch (cause) {
      if (!(cause instanceof RuntimeRequestError) || cause.code !== 'CURSOR_EVICTED') throw cause;
      const snapshot = await this.completeSnapshot(options);
      return { kind: 'rebuild', snapshot, cursor: snapshot.revision };
    }
  }

  async events(after: number, signal?: AbortSignal): Promise<EventPage> {
    const result = await this.request('events', { after, limit: 200 }, signal);
    if (!integer(result.revision) || !integer(result.cursor) || result.cursor < after || result.cursor > result.revision
      || typeof result.has_more !== 'boolean' || result.has_more !== (result.cursor < result.revision)
      || !Array.isArray(result.events) || result.events.length > 200) invalid('事件分页格式无效。');
    let cursor = after;
    for (const event of result.events) {
      if (!isObject(event) || !integer(event.sequence) || event.sequence <= cursor || event.sequence > result.cursor
        || typeof event.kind !== 'string' || event.execution_id !== this.connection.identity.execution_id) invalid('事件身份或顺序无效。');
      cursor = event.sequence;
    }
    if (cursor !== result.cursor || (result.has_more && cursor === after)) invalid('事件分页没有正确推进。');
    return result as unknown as EventPage;
  }

  async command(commandId: string, revision: number, kind: CommandKind, args: JsonObject): Promise<CommandReceipt> {
    const result = await this.request('command', { command_id: commandId, expected_revision: revision, kind, args });
    try { return receipt(result, commandId); }
    catch (error) { throw new RuntimeRequestError('INVALID_RESPONSE', error instanceof Error ? error.message : '收据无效。', { uncertain: true }); }
  }

  async commandStatus(commandId: string): Promise<CommandReceipt> {
    return receipt(await this.request('command_status', { command_id: commandId }), commandId);
  }

  async loadValue(ref: ValueReference, options: { signal?: AbortSignal; onProgress?: (loaded: number, total: number) => void } = {}): Promise<LoadedValue> {
    if (!ref.value_id || !ref.sha256 || !DIGEST.test(ref.sha256) || !integer(ref.byte_size) || ref.byte_size > MAX_VALUE_BYTES) {
      throw new RuntimeRequestError('VALUE_REFERENCE_INVALID', '完整值引用缺少有效摘要或长度。');
    }
    const bytes = new Uint8Array(ref.byte_size);
    let offset = 0;
    do {
      const page = await this.request('value', { value_id: ref.value_id, content_digest: ref.sha256, offset, limit: 32_768 }, options.signal);
      if (page.value_id !== ref.value_id || page.sha256 !== ref.sha256 || page.encoding !== 'base64'
        || page.total_bytes !== ref.byte_size || page.offset !== offset || typeof page.data !== 'string'
        || page.data.length > 43_692 || !/^(?:[A-Za-z0-9+/]{4})*(?:[A-Za-z0-9+/]{2}==|[A-Za-z0-9+/]{3}=)?$/.test(page.data)) invalid('值分片的身份、长度或编码不一致。');
      const binary = atob(page.data);
      const next = offset + binary.length;
      if (binary.length > 32_768 || next > bytes.length || page.next_offset !== next || page.has_more !== (next < bytes.length)
        || (page.has_more && next === offset)) invalid('值分片没有正确推进。');
      bytes.set(Uint8Array.from(binary, (character) => character.charCodeAt(0)), offset);
      offset = next;
      options.onProgress?.(offset, bytes.length);
      if (!page.has_more) break;
    } while (offset < bytes.length);
    if (options.signal?.aborted || this.lifetime.signal.aborted) throw new RuntimeRequestError('CLIENT_ABORTED', '值读取已停止。');
    const digest = Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256', bytes)), (byte) => byte.toString(16).padStart(2, '0')).join('');
    if (options.signal?.aborted || this.lifetime.signal.aborted) throw new RuntimeRequestError('CLIENT_ABORTED', '值读取已停止。');
    if (digest !== ref.sha256) throw new RuntimeRequestError('VALUE_DIGEST_MISMATCH', '完整值摘要校验失败，内容未显示。');
    let value: unknown;
    let text: string;
    try { text = new TextDecoder('utf-8', { fatal: true }).decode(bytes); value = JSON.parse(text); }
    catch { throw new RuntimeRequestError('VALUE_ENCODING_INVALID', '完整值不是有效 UTF-8 JSON。'); }
    portable(value);
    return { value, text, sha256: digest, byteLength: bytes.length };
  }
}

const ERROR_LABELS: Record<string, string> = {
  REVISION_CONFLICT: '运行版本已变化；请刷新并核对后重新操作，命令未重发。',
  COMMAND_PENDING: '命令仍在处理中；保留命令编号查询收据，不要重复提交。',
  CONNECTION_LOST: '连接中断；已提交命令的结果可能未知。',
  IDENTITY_MISMATCH: '执行身份不匹配，请断开并重新连接正确的 Run。',
  SNAPSHOT_CHANGED: '读取期间运行版本发生变化，请刷新。',
  CURSOR_EVICTED: '早期事件已被服务端淘汰，需要重新读取快照。',
  VALUE_NOT_FOUND: '该值已不存在；查询元数据可能过期，请刷新快照。',
  VALUE_CHANGED: '值摘要不匹配，请刷新对应引用。',
  NODE_NOT_READY: '节点当前不可单步；需要暂停且没有正在执行的叶节点。',
  SCOPE_NOT_ACTIVE: '该作用域已经结束或不存在。',
  EXECUTION_TERMINAL: '执行已经结束，不再接受调度命令。',
  COMMAND_NOT_FOUND: '服务端尚未找到该命令收据；不能据此重发结果未知的命令。',
  TOKEN_REQUIRED: '编辑会话已失效，请使用当前服务启动地址重新打开。',
  FILE_NOT_FOUND: '找不到控制 socket；请检查相对路径和 Run 是否仍在运行。',
  SERVER_CLOSING: '运行控制服务正在关闭。',
};

export function describeRuntimeError(error: unknown): string {
  if (error instanceof RuntimeRequestError) return `${ERROR_LABELS[error.code] ?? (/[\u3400-\u9fff]/.test(error.message) ? error.message : '控制请求未成功，请检查错误代码并刷新状态。')}（${error.code}）`;
  return '读取运行数据失败，请检查连接后重试。';
}
