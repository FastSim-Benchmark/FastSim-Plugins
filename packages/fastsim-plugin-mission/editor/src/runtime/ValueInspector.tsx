import { useEffect, useRef, useState } from 'react';
import { describeRuntimeError, isObject } from './client.ts';
import type { RuntimeClient } from './client.ts';
import type { JsonValue, LoadedValue, ValueReference } from './types.ts';

const TEXT_PAGE = 8192;

function scalar(value: JsonValue | undefined): string {
  if (value === null || value === undefined) return '未提供';
  if (value === true) return '是';
  if (value === false) return '否';
  if (typeof value === 'number') return Number.isFinite(value) ? String(value) : '无效';
  return typeof value === 'string' ? value : '查看完整值';
}

function pass(value: JsonValue | undefined): string {
  return value === true ? '通过' : value === false ? '未通过' : '未定义';
}

function Assessment({ value }: { value: JsonValue }) {
  if (!isObject(value)) return null;
  const metrics = isObject(value.metrics) ? Object.entries(value.metrics) : [];
  return <div className="runtime-assessment">
    <dl className="runtime-facts">
      {typeof value.metric_id === 'string' && <>
        <div><dt>指标</dt><dd>{value.metric_id}</dd></div>
        <div><dt>原始值</dt><dd>{scalar(value.value)}</dd></div>
        <div><dt>单位</dt><dd>{scalar(value.unit)}</dd></div>
      </>}
      <div><dt>证据有效性</dt><dd>{value.validity === 'valid' ? '有效' : value.validity === 'invalid' ? '无效' : value.validity === 'unavailable' ? '不可用' : '未提供'}</dd></div>
      <div><dt>通过判定</dt><dd>{pass(value.passed)}</dd></div>
      <div><dt>归一化得分</dt><dd>{scalar(value.score)}</dd></div>
    </dl>
    {isObject(value.evidence) && <p className="runtime-muted">证据 generation {scalar(value.evidence.generation)} · tick {scalar(value.evidence.sim_tick)} · sequence {scalar(value.evidence.sequence)}</p>}
    {metrics.length > 0 && <div className="runtime-table-wrap"><table className="runtime-metrics">
      <thead><tr><th>指标</th><th>原始值</th><th>单位</th><th>得分</th><th>通过</th></tr></thead>
      <tbody>{metrics.slice(0, 50).map(([name, metric]) => <tr key={name}>
        <td>{name}</td><td>{isObject(metric) ? scalar(metric.value) : '未提供'}</td>
        <td>{isObject(metric) ? scalar(metric.unit) : '未提供'}</td>
        <td>{isObject(metric) ? scalar(metric.score) : '未提供'}</td>
        <td>{isObject(metric) ? pass(metric.passed) : '未定义'}</td>
      </tr>)}</tbody>
    </table>{metrics.length > 50 && <p>表格显示前 50 项；完整指标可在下方 JSON 中分页查看。</p>}</div>}
    <p className="runtime-muted">得分、通过判定与执行结果分别记录；缺失值不会被替换为 0 或 false。</p>
  </div>;
}

export interface ValueInspectorProps {
  label: string;
  reference: ValueReference | null | undefined;
  client: Pick<RuntimeClient, 'loadValue'> | null;
  assessment?: boolean;
  autoLoad?: boolean;
  preserveSource?: boolean;
}

export function ValueInspector({ label, reference, client, assessment = false, autoLoad = false, preserveSource = false }: ValueInspectorProps) {
  const key = reference ? `${reference.value_id ?? ''}:${reference.sha256 ?? JSON.stringify(reference)}` : 'missing';
  const [loaded, setLoaded] = useState<{ key: string; data: LoadedValue } | null>(null);
  const [loading, setLoading] = useState(false);
  const [progress, setProgress] = useState<[number, number]>([0, 0]);
  const [error, setError] = useState('');
  const [page, setPage] = useState(0);
  const sequence = useRef(0);
  const pending = useRef<AbortController | null>(null);

  useEffect(() => {
    sequence.current += 1;
    pending.current?.abort();
    setLoaded(null); setLoading(false); setError(''); setPage(0);
    return () => { sequence.current += 1; pending.current?.abort(); };
  }, [key, client]);

  async function load() {
    if (!reference || !client) return;
    pending.current?.abort();
    const abort = new AbortController();
    pending.current = abort;
    const version = ++sequence.current;
    setLoading(true); setError(''); setProgress([0, reference.byte_size ?? 0]);
    try {
      const data = await client.loadValue(reference, { signal: abort.signal,
        onProgress: (count, total) => { if (version === sequence.current) setProgress([count, total]); } });
      if (version === sequence.current) { setLoaded({ key, data }); setPage(0); }
    } catch (cause) {
      if (version === sequence.current && !abort.signal.aborted) setError(describeRuntimeError(cause));
    } finally { if (version === sequence.current) setLoading(false); }
  }

  useEffect(() => {
    if (autoLoad && reference?.representation === 'reference' && client) void load();
  }, [autoLoad, key, client]);

  if (!reference) return <div className="runtime-value"><h4>{label}</h4><p className="runtime-muted">{reference === null ? '尚未产生' : '未提供'}</p></div>;
  const complete = loaded?.key === key ? loaded.data : null;
  const value = reference.representation === 'inline' ? reference.value : complete?.value;
  const text = complete && (preserveSource || complete.byteLength > 65_536) ? complete.text : value === undefined ? '' : JSON.stringify(value, null, 2);
  const pages = Math.max(1, Math.ceil(text.length / TEXT_PAGE));
  const current = Math.min(page, pages - 1);
  let start = current * TEXT_PAGE;
  let end = Math.min(text.length, start + TEXT_PAGE);
  if (start > 0 && /[\uDC00-\uDFFF]/.test(text[start] ?? '')) start -= 1;
  if (/[\uD800-\uDBFF]/.test(text[end - 1] ?? '')) end += 1;

  return <div className="runtime-value">
    <h4>{label}</h4>
    {reference.byte_size !== undefined && <p className="runtime-muted">{reference.byte_size.toLocaleString()} 字节{complete ? complete.integrity === 'file-bytes' ? ' · 本地文件片段，未携带独立值摘要' : ' · SHA-256 校验通过' : reference.representation === 'inline' ? ' · 内联值' : ' · 按需读取'}</p>}
    {reference.representation === 'reference' && !complete && <div className="runtime-toolbar">
      <button type="button" onClick={() => void load()} disabled={!client || loading}>读取完整值</button>
      {loading && <><span role="status">已读取 {progress[0].toLocaleString()} / {progress[1].toLocaleString()} 字节</span>
        <button type="button" onClick={() => { sequence.current += 1; pending.current?.abort(); setLoading(false); }}>停止读取</button></>}
    </div>}
    {error && <p className="runtime-notice runtime-error" role="alert">{error}</p>}
    {assessment && value !== undefined && <Assessment value={value} />}
    {value !== undefined && <details className="runtime-json-details">
      <summary>查看完整 JSON</summary>
      <pre className="runtime-json">{text.slice(start, end)}</pre>
      {pages > 1 && <div className="runtime-toolbar">
        <button type="button" disabled={current === 0} onClick={() => setPage(current - 1)}>上一段</button>
        <span>文本第 {current + 1} / {pages} 段</span>
        <button type="button" disabled={current + 1 === pages} onClick={() => setPage(current + 1)}>下一段</button>
      </div>}
    </details>}
  </div>;
}
