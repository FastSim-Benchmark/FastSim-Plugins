import { RuntimeRequestError } from './client.ts';
import type { ExecutionArtifactMetadata } from './artifact.ts';
import type { LoadedValue, RuntimeActivation, RuntimeEvent, ValueReference } from './types.ts';

export const MAX_ARTIFACT_BYTES = 128 * 1024 * 1024;
const REQUEST_TIMEOUT_MS = 30_000;
const MAX_PENDING = 32;

/** Only this small header crosses the worker boundary when a file is opened. */
export type ArtifactHeader = Omit<ExecutionArtifactMetadata, 'nodes' | 'events'> & {
  node_count: number;
  events: Omit<ExecutionArtifactMetadata['events'], 'records'> & { count: number };
};
export interface ArtifactPage<T> { offset: number; total: number; next_offset: number; has_more: boolean; records: T[] }
export type ArtifactWorkerRequest = { id: number } & (
  { method: 'open'; file: File; publicationText: string }
  | { method: 'nodes' | 'events'; offset: number; limit: number }
  | { method: 'value'; reference: ValueReference }
);
export type ArtifactWorkerResponse = { id: number } & (
  { ok: true; result: unknown }
  | { ok: false; error: { code: string; message: string } }
);
type RequestBody = ArtifactWorkerRequest extends infer T ? T extends ArtifactWorkerRequest ? Omit<T, 'id'> : never : never;
type Pending = {
  resolve: (value: unknown) => void;
  reject: (error: Error) => void;
  timer: ReturnType<typeof setTimeout>;
  cleanup: () => void;
};

/** One explicitly selected local file, with no HTTP or runtime-control methods. */
export class ArtifactClient {
  private readonly worker: Worker;
  private readonly pending = new Map<number, Pending>();
  private nextId = 0;
  private closed = false;

  constructor() {
    this.worker = new Worker(new URL('./artifact.worker.ts', import.meta.url), { type: 'module' });
    this.worker.onmessage = (event: MessageEvent<ArtifactWorkerResponse>) => {
      const response = event.data;
      const entry = this.pending.get(response.id);
      if (!entry) return;
      this.pending.delete(response.id); clearTimeout(entry.timer); entry.cleanup();
      if (response.ok) entry.resolve(response.result);
      else entry.reject(new RuntimeRequestError(response.error.code, response.error.message));
    };
    this.worker.onerror = () => this.stop(new RuntimeRequestError('ARTIFACT_WORKER_FAILED', '历史报告解析线程已停止，请重新选择文件。'));
    this.worker.onmessageerror = () => this.stop(new RuntimeRequestError('ARTIFACT_WORKER_FAILED', '历史报告线程返回了不可读取的数据。'));
  }

  private request<T>(request: RequestBody, signal?: AbortSignal): Promise<T> {
    if (this.closed || signal?.aborted) return Promise.reject(new RuntimeRequestError('CLIENT_ABORTED', '历史报告读取已停止。'));
    if (this.pending.size >= MAX_PENDING) return Promise.reject(new RuntimeRequestError('ARTIFACT_REQUEST_LIMIT', '同时读取的历史详情过多，请等待当前读取结束。'));
    const id = ++this.nextId;
    return new Promise<T>((resolve, reject) => {
      const abort = () => {
        const entry = this.pending.get(id);
        if (!entry) return;
        this.pending.delete(id); clearTimeout(entry.timer); entry.cleanup();
        reject(new RuntimeRequestError('CLIENT_ABORTED', '历史报告读取已停止。'));
      };
      const timer = setTimeout(() => this.stop(new RuntimeRequestError('ARTIFACT_TIMEOUT', '历史报告读取超过 30 秒预算，解析线程已关闭。')), REQUEST_TIMEOUT_MS);
      this.pending.set(id, { resolve: value => resolve(value as T), reject, timer,
        cleanup: () => signal?.removeEventListener('abort', abort) });
      signal?.addEventListener('abort', abort, { once: true });
      try { this.worker.postMessage({ ...request, id }); }
      catch {
        this.stop(new RuntimeRequestError('ARTIFACT_WORKER_FAILED', '无法将本地文件交给解析线程。'));
      }
    });
  }

  async open(file: File, publicationText = ''): Promise<ArtifactHeader> {
    if (file.size < 1 || file.size > MAX_ARTIFACT_BYTES) throw new RuntimeRequestError('ARTIFACT_FILE_BUDGET', '历史报告必须是非空文件，且不超过 128 MiB。');
    if (new TextEncoder().encode(publicationText).byteLength > 65_536) throw new RuntimeRequestError('ARTIFACT_PUBLICATION_BUDGET', '发布事件不得超过 64 KiB。');
    return this.request<ArtifactHeader>({ method: 'open', file, publicationText });
  }

  nodes(offset = 0, signal?: AbortSignal): Promise<ArtifactPage<RuntimeActivation>> {
    return this.request({ method: 'nodes', offset, limit: 100 }, signal);
  }

  events(offset = 0, signal?: AbortSignal): Promise<ArtifactPage<RuntimeEvent>> {
    return this.request({ method: 'events', offset, limit: 100 }, signal);
  }

  async loadValue(reference: ValueReference, options: {
    signal?: AbortSignal; onProgress?: (loaded: number, total: number) => void;
  } = {}): Promise<LoadedValue> {
    const value = await this.request<LoadedValue>({ method: 'value', reference }, options.signal);
    options.onProgress?.(value.byteLength, value.byteLength);
    return value;
  }

  private stop(error: Error): void {
    if (this.closed) return;
    this.closed = true;
    this.worker.terminate();
    for (const entry of this.pending.values()) { clearTimeout(entry.timer); entry.cleanup(); entry.reject(error); }
    this.pending.clear();
  }

  close(): void { this.stop(new RuntimeRequestError('CLIENT_ABORTED', '历史报告已关闭。')); }
}
