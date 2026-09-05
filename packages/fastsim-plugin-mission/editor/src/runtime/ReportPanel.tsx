import { useEffect, useRef, useState } from 'react';
import { ArtifactClient } from './artifactClient.ts';
import type { ArtifactHeader, ArtifactPage } from './artifactClient.ts';
import { describeRuntimeError, isValueReference } from './client.ts';
import { ValueInspector } from './ValueInspector.tsx';
import type { RuntimeActivation, RuntimeEvent, ValueReference } from './types.ts';

const STATES: Record<string, string> = { succeeded: '成功', failed: '失败', cancelled: '已取消',
  ready: '就绪', running: '执行中', waiting_resource: '等待资源' };
const stateName = (value: string | null) => value === null ? '未提供' : STATES[value] ?? value;
const NODE_VALUES = [['inputs', '实际输入'], ['locals', '局部变量'], ['arguments', '实际执行参数'],
  ['outputs', '节点输出'], ['resources', '节点资源'], ['blocked_by', '资源等待记录']] as const;

function HistoricalEvent({ event, client }: { event: RuntimeEvent; client: ArtifactClient }) {
  const [expanded, setExpanded] = useState(false);
  const refs = Object.entries(event).filter((entry): entry is [string, ValueReference] => isValueReference(entry[1]));
  const fields = Object.fromEntries(Object.entries(event).filter(([, value]) => !isValueReference(value)));
  return <details className="runtime-event" onToggle={e => setExpanded(e.currentTarget.open)}>
    <summary>#{event.sequence} · {event.kind}{typeof event.node_id === 'string' ? ` · ${event.node_id}` : ''}</summary>
    {expanded && <>
      <pre className="runtime-json">{JSON.stringify(fields, null, 2)}</pre>
      {refs.map(([name, reference]) => <ValueInspector key={name} label={name} reference={reference}
        client={client} assessment={name === 'report' || name === 'sample'} autoLoad preserveSource />)}
    </>}
  </details>;
}

function Pager({ label, page, busy, onOffset }: {
  label: string; page: { offset: number; total: number; next_offset: number; has_more: boolean } | null;
  busy: boolean; onOffset: (offset: number) => void;
}) {
  return <div className="runtime-toolbar">
    <button type="button" disabled={busy || !page || page.offset === 0}
      onClick={() => page && onOffset(Math.max(0, page.offset - 100))}>上一页{label}</button>
    <span>{page ? `${page.total ? page.offset + 1 : 0}–${page.next_offset} / ${page.total}` : '正在读取分页…'}</span>
    <button type="button" disabled={busy || !page?.has_more}
      onClick={() => page && onOffset(page.next_offset)}>下一页{label}</button>
  </div>;
}

/** Read-only inspection of one explicitly selected immutable execution artifact. */
export function ReportPanel() {
  const [publicationText, setPublicationText] = useState('');
  const [appliedPublication, setAppliedPublication] = useState('');
  const [file, setFile] = useState<File | null>(null);
  const [header, setHeader] = useState<ArtifactHeader | null>(null);
  const [client, setClient] = useState<ArtifactClient | null>(null);
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState('');
  const [nodeOffset, setNodeOffset] = useState(0);
  const [eventOffset, setEventOffset] = useState(0);
  const [nodes, setNodes] = useState<ArtifactPage<RuntimeActivation> | null>(null);
  const [events, setEvents] = useState<ArtifactPage<RuntimeEvent> | null>(null);
  const [nodeBusy, setNodeBusy] = useState(false);
  const [eventBusy, setEventBusy] = useState(false);
  const [selected, setSelected] = useState<RuntimeActivation | null>(null);
  const active = useRef<ArtifactClient | null>(null);
  const version = useRef(0);
  const input = useRef<HTMLInputElement | null>(null);

  function discard() {
    version.current += 1; active.current?.close(); active.current = null;
    setClient(null); setHeader(null); setNodes(null); setEvents(null); setSelected(null);
    setLoading(false); setNodeBusy(false); setEventBusy(false); setNodeOffset(0); setEventOffset(0);
  }

  useEffect(() => () => { version.current += 1; active.current?.close(); }, []);

  async function open(next: File) {
    discard(); setFile(next); setError(''); setLoading(true);
    const current = version.current;
    let reader: ArtifactClient | null = null;
    try {
      reader = new ArtifactClient(); active.current = reader;
      const metadata = await reader.open(next, publicationText);
      if (current !== version.current || active.current !== reader) return;
      setHeader(metadata); setClient(reader); setAppliedPublication(publicationText);
    } catch (cause) {
      if (current !== version.current) return;
      reader?.close(); active.current = null; setError(describeRuntimeError(cause));
    } finally { if (current === version.current) setLoading(false); }
  }

  useEffect(() => {
    if (!client || !header) return;
    const abort = new AbortController();
    setNodeBusy(true); setNodes(null); setSelected(null);
    void client.nodes(nodeOffset, abort.signal).then(value => {
      if (!abort.signal.aborted) setNodes(value);
    }, cause => { if (!abort.signal.aborted) setError(describeRuntimeError(cause)); })
      .finally(() => { if (!abort.signal.aborted) setNodeBusy(false); });
    return () => abort.abort();
  }, [client, header, nodeOffset]);

  useEffect(() => {
    if (!client || !header) return;
    const abort = new AbortController();
    setEventBusy(true); setEvents(null);
    void client.events(eventOffset, abort.signal).then(value => {
      if (!abort.signal.aborted) setEvents(value);
    }, cause => { if (!abort.signal.aborted) setError(describeRuntimeError(cause)); })
      .finally(() => { if (!abort.signal.aborted) setEventBusy(false); });
    return () => abort.abort();
  }, [client, header, eventOffset]);

  return <section className="runtime-panel report-panel" aria-label="Mission 历史报告">
    <header className="runtime-heading"><h2>历史报告，只读</h2><span className="runtime-badge">本地文件</span></header>
    <p className="runtime-muted">选择既有 execution.json 查看终态。历史报告不连接正在执行的 Mission，不提供派发、单步或取消操作。</p>
    <div className="runtime-connect">
      <label>Mission 发布事件 JSON（可选）
        <textarea aria-label="Mission 发布事件 JSON（可选）" value={publicationText} rows={4}
          onChange={event => setPublicationText(event.target.value)} placeholder="可粘贴 mission.blueprint.report 的 identity、sha256、byte_size 等字段" />
      </label>
      <label>选择 execution.json
        <input ref={input} type="file" accept=".json,application/json" aria-label="选择 execution.json"
          onChange={event => { const chosen = event.target.files?.[0]; if (chosen) void open(chosen); }} />
      </label>
      <p className="runtime-muted">文件上限 128 MiB；解析和摘要检查在独立线程完成，每次请求限时 30 秒。发布事件中的路径仅作信息展示，不会自动读取。</p>
      <div className="runtime-toolbar">
        <button type="button" disabled={!file || loading} onClick={() => file && void open(file)}>按当前发布事件重新读取</button>
        <button type="button" disabled={!file && !loading} onClick={() => {
          discard(); setFile(null); setError(''); if (input.current) input.current.value = '';
        }}>关闭历史报告</button>
        {loading && <span role="status">正在本地读取并核对报告…</span>}
      </div>
      {header && appliedPublication !== publicationText && <p className="runtime-notice">发布事件输入已修改；当前报告仍使用导入时的核对结果。点击重新读取应用新事件。</p>}
    </div>
    {error && <p className="runtime-notice runtime-error" role="alert">{error}</p>}
    {header && client && <>
      <p className="runtime-notice report-verification">{header.verification === 'matched_report_event'
        ? '与提供的发布事件一致。' : '本地文件身份声明；未提供独立发布事件核对。'} 摘要核对不证明物理碰撞安全。</p>
      <dl className="runtime-facts report-facts">
        <div><dt>文件</dt><dd>{file?.name} · {header.byte_size.toLocaleString()} 字节</dd></div>
        <div><dt>执行状态</dt><dd>{stateName(header.state)}</dd></div>
        <div><dt>Mission 最终结果</dt><dd>{stateName(header.mission_outcome)}</dd></div>
        <div><dt>Run ID</dt><dd>{header.identity.run_id}</dd></div>
        <div><dt>插件实例</dt><dd>{header.identity.plugin_instance}</dd></div>
        <div><dt>Execution ID</dt><dd>{header.identity.execution_id}</dd></div>
        <div><dt>Plan digest</dt><dd>{header.identity.plan_digest}</dd></div>
        <div><dt>冻结 Blueprint digest</dt><dd>{header.blueprint_digest}</dd></div>
        <div><dt>文件 SHA-256</dt><dd>{header.sha256}</dd></div>
        <div><dt>证据 generation / 最终 revision</dt><dd>{header.generation ?? '未提供'} / {header.revision}</dd></div>
      </dl>
      {header.publication?.path && <p className="runtime-muted">发布事件声明的路径：{header.publication.path}</p>}
      {header.terminal_error && <div className="runtime-notice runtime-error"><h3>终态清理或执行错误</h3><pre className="runtime-json">{JSON.stringify(header.terminal_error, null, 2)}</pre></div>}
      {header.evaluation === null
        ? <div className="runtime-value"><h4>最终评测</h4><p className="runtime-muted">未生成最终评测；这不表示零分或未达标。请查看评测定义及执行结果中的原因。</p></div>
        : <ValueInspector label="最终评测" reference={header.evaluation} client={client} assessment autoLoad preserveSource />}
      <ValueInspector label="执行结果" reference={header.result} client={client} autoLoad preserveSource />
      <ValueInspector label="执行实际输入" reference={header.inputs} client={client} preserveSource />
      <ValueInspector label="冻结 Blueprint 定义" reference={header.blueprint_definition} client={client} preserveSource />
      <ValueInspector label="冻结评测定义" reference={header.evaluation_definition} client={client} preserveSource />
      <ValueInspector label="作者输入配置" reference={header.authored_inputs} client={client} preserveSource />
      <details><summary>终态资源记录</summary><pre className="runtime-json">{JSON.stringify(header.resources, null, 2)}</pre></details>
      <div className="runtime-activations report-activations">
        <h3>历史节点实例</h3>
        <Pager label="节点" page={nodes} busy={nodeBusy} onOffset={setNodeOffset} />
        {nodes?.records.map(node => <button key={node.invocation_id} type="button" className="runtime-activation" data-state={node.state}
          aria-pressed={selected?.invocation_id === node.invocation_id} onClick={() => setSelected(node)}>
          <strong>{node.node_key}</strong><span>{node.invocation_id} · {node.kind} · {stateName(node.state)}</span>
        </button>)}
        {selected && <div className="runtime-node-detail" key={`${header.sha256}/${selected.invocation_id}`}>
          <h4>{selected.node_key} · {selected.invocation_id}</h4>{typeof selected.domain_id === 'string' && <p className="runtime-muted">激活域：<code>{selected.domain_id}</code></p>}
          <p className="runtime-muted">父实例：{selected.parent_invocation_id ?? '主图入口'}。以下为该次实际激活记录。</p>
          {NODE_VALUES.map(([field, label]) => <ValueInspector key={field} label={label} reference={selected[field]}
            client={client} assessment={field === 'outputs' && ['evaluate', 'wait', 'evaluation'].includes(selected.kind)} autoLoad preserveSource />)}
        </div>}
      </div>
      <div className="runtime-timeline report-timeline">
        <h3>历史事件</h3>
        <p>保留序号 {header.events.first_sequence}–{header.events.last_sequence}，共 {header.events.count} 条。</p>
        {!header.events.complete && <p className="runtime-notice">早期事件已淘汰；这是保留的事件区间，不是完整执行时间线。节点终态记录仍可分页查看。</p>}
        <p className="runtime-muted">事件时间属于调度日志，不是物理控制帧。历史记录不用于判定仍未知的实时命令收据。</p>
        <Pager label="事件" page={events} busy={eventBusy} onOffset={setEventOffset} />
        {events?.records.map(event => <HistoricalEvent key={`${header.sha256}/${event.sequence}`} event={event} client={client} />)}
      </div>
    </>}
  </section>;
}

export default ReportPanel;
