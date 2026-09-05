import { parseArtifactPublication, parseExecutionArtifact } from './artifact.ts';
import type { ArtifactHeader, ArtifactPage, ArtifactWorkerRequest, ArtifactWorkerResponse } from './artifactClient.ts';

const MAX_BYTES = 128 * 1024 * 1024;
const MAX_METADATA_BYTES = 1024 * 1024;
const scope = self as unknown as {
  onmessage: ((event: MessageEvent<ArtifactWorkerRequest>) => void) | null;
  postMessage: (message: ArtifactWorkerResponse) => void;
};
let artifact: Awaited<ReturnType<typeof parseExecutionArtifact>> | null = null;
let opened = false;
let pending = 0;
let valueQueue: Promise<unknown> = Promise.resolve();

function boundedMetadata<T>(value: T): T {
  if (new TextEncoder().encode(JSON.stringify(value)).byteLength > MAX_METADATA_BYTES) {
    throw new Error('ARTIFACT_METADATA_LIMIT: 单页历史元数据超过 1 MiB，已拒绝传送到界面。');
  }
  return value;
}

function page<T>(records: T[], offset: number, limit: number): ArtifactPage<T> {
  if (!Number.isSafeInteger(offset) || offset < 0 || offset > records.length
    || !Number.isSafeInteger(limit) || limit < 1 || limit > 100) throw new Error('ARTIFACT_PAGE_INVALID: 历史分页范围无效。');
  const selected = records.slice(offset, offset + limit);
  return { offset, total: records.length, next_offset: offset + selected.length,
    has_more: offset + selected.length < records.length, records: selected };
}

async function dispatch(request: ArtifactWorkerRequest): Promise<unknown> {
  if (request.method === 'open') {
    if (opened) throw new Error('ARTIFACT_ALREADY_OPEN: 每个历史解析线程只能读取一个文件。');
    opened = true;
    if (!(request.file instanceof File) || request.file.size < 1 || request.file.size > MAX_BYTES) {
      throw new Error('ARTIFACT_FILE_BUDGET: 历史报告必须是非空文件，且不超过 128 MiB。');
    }
    if (typeof request.publicationText !== 'string' || new TextEncoder().encode(request.publicationText).byteLength > 65_536) {
      throw new Error('ARTIFACT_PUBLICATION_BUDGET: 发布事件不得超过 64 KiB。');
    }
    const expected = request.publicationText.trim() ? parseArtifactPublication(request.publicationText) : undefined;
    const bytes = new Uint8Array(await request.file.arrayBuffer());
    artifact = await parseExecutionArtifact(bytes, expected);
    const { nodes, events, ...summary } = artifact.metadata;
    const header: ArtifactHeader = { ...summary, node_count: nodes.length,
      events: { first_sequence: events.first_sequence, last_sequence: events.last_sequence,
        complete: events.complete, count: events.records.length } };
    return boundedMetadata(header);
  }
  if (!artifact) throw new Error('ARTIFACT_NOT_OPEN: 请先选择历史报告文件。');
  if (request.method === 'nodes') return boundedMetadata(page(artifact.metadata.nodes, request.offset, request.limit));
  if (request.method === 'events') return boundedMetadata(page(artifact.metadata.events.records, request.offset, request.limit));
  if (request.method === 'value') {
    const reader = artifact;
    const result = valueQueue.then(() => reader.loadValue(request.reference));
    valueQueue = result.then(() => undefined, () => undefined);
    return result;
  }
  throw new Error('ARTIFACT_METHOD_INVALID: 历史读取方法无效。');
}

scope.onmessage = event => {
  const request = event.data;
  if (!Number.isSafeInteger(request?.id) || request.id < 1) return;
  if (pending >= 32) {
    scope.postMessage({ id: request.id, ok: false, error: { code: 'ARTIFACT_REQUEST_LIMIT', message: '同时读取的历史详情过多。' } });
    return;
  }
  pending += 1;
  void dispatch(request).then(result => {
    scope.postMessage({ id: request.id, ok: true, result });
  }, error => {
    const raw = error instanceof Error ? error.message : '历史报告读取失败。';
    const match = /^([A-Z][A-Z0-9_]+):\s*(.*)$/s.exec(raw);
    const code = error && typeof error.code === 'string' ? error.code : match?.[1] ?? 'ARTIFACT_INVALID';
    scope.postMessage({ id: request.id, ok: false, error: { code: code.slice(0, 128), message: (match?.[2] ?? raw).slice(0, 1024) } });
  }).finally(() => { pending -= 1; });
};
