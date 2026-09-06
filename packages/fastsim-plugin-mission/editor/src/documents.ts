export class BridgeError extends Error {
  code: string;
  status: number;
  constructor(code: string, message: string, status: number) {
    super(message);
    this.code = code;
    this.status = status;
  }
}

export type SavedDocument = { path: string; text: string; etag: string };
export type Diagnostic = { code: string; path: string; message: string; source: string };
export type Validation = { valid: boolean; blueprint_digest: string | null; diagnostics: Diagnostic[]; node_count?: number; metric_count?: number };

export async function request<T>(token: string, path: string, init: RequestInit = {}): Promise<T> {
  const response = await fetch(path, {
    ...init,
    signal: init.signal ?? AbortSignal.timeout(10_000),
    headers: { Authorization: `Bearer ${token}`, 'Content-Type': 'application/json', ...init.headers },
  });
  const payload = await response.json();
  if (!response.ok || payload.ok !== true) {
    throw new BridgeError(payload.error?.code ?? 'HTTP_ERROR', payload.error?.message ?? `HTTP ${response.status}`, response.status);
  }
  return payload.result as T;
}

export const readDocument = (token: string, path: string, layout = false) =>
  request<SavedDocument>(token, `/api/${layout ? 'layout' : 'document'}?path=${encodeURIComponent(path)}`);

export const saveDocument = (token: string, path: string, text: string, etag: string | null, layout = false) =>
  request<SavedDocument>(token, `/api/${layout ? 'layout' : 'document'}?path=${encodeURIComponent(path)}`, {
    method: 'PUT', headers: etag ? { 'If-Match': `"${etag}"` } : { 'If-None-Match': '*' }, body: JSON.stringify({ text }),
  });

export const validateDocument = (token: string, text: string, evaluation: string) =>
  request<Validation>(token, '/api/validate', {
    method: 'POST', body: JSON.stringify({ text, ...(evaluation.trim() ? { evaluation_text: evaluation } : {}) }),
  });

export type Layout = { schema: 'mission-blueprint-layout/1'; graphs: Record<string, { positions: Record<string, { x: number; y: number }> }> };
export function parseLayout(text: string): Layout {
  const value: unknown = JSON.parse(text);
  if (!value || typeof value !== 'object' || !('schema' in value) || value.schema !== 'mission-blueprint-layout/1' || !('graphs' in value) || !value.graphs || typeof value.graphs !== 'object' || Array.isArray(value.graphs)) throw new Error('不支持的布局文件格式');
  for (const graph of Object.values(value.graphs)) {
    if (!graph || typeof graph !== 'object' || !graph.positions || typeof graph.positions !== 'object' || Array.isArray(graph.positions)) throw new Error('布局缺少节点位置');
    for (const position of Object.values(graph.positions)) {
      if (!position || typeof position !== 'object' || !('x' in position) || !('y' in position) || typeof position.x !== 'number' || typeof position.y !== 'number' || !Number.isFinite(position.x) || !Number.isFinite(position.y) || Math.abs(position.x) > 1e7 || Math.abs(position.y) > 1e7) throw new Error('布局含有无效坐标');
    }
  }
  return value as Layout;
}

export const EMPTY_LAYOUT: Layout = { schema: 'mission-blueprint-layout/1', graphs: {} };

export const INITIAL_DOCUMENT = `# Mission 蓝图 · 统一执行图 · 具名出口并行分发
schema: mission-blueprint/3
name: my-mission
entry: start
start:
  kind: success
  title: 入口
  next:
    success: [left, right]
left:
  kind: success
  title: 左侧分支
  next:
    success: [{node: join, input: left}]
right:
  kind: success
  title: 右侧分支
  next:
    success: [{node: join, input: right}]
join:
  kind: join
  mode: and
  fork: {node: start, port: success}
  inputs: [left, right]
  next:
    success: [done]
done:
  kind: success
  title: 完成
`;
