import { useEffect, useRef, useState } from 'react';
import { RuntimeClient, RuntimeRequestError, connectionKey, describeRuntimeError, isValueReference,
  parseConnectionEvent, validateSocketPath } from './client.ts';
import { ValueInspector } from './ValueInspector.tsx';
import type { CommandKind, CommandReceipt, JsonObject, RuntimeConnection, RuntimeEvent,
  RuntimeSnapshot, ValueReference } from './types.ts';

export interface RuntimePanelProps {
  token: string;
  blueprintDigest?: string;
  selectedNodeKey?: string;
  onObservation?: (snapshot: RuntimeSnapshot | null, connected: boolean) => void;
  suspended?: boolean;
}

interface ActiveConnection {
  client: RuntimeClient;
  key: string;
  sequence: number;
  timer: ReturnType<typeof setTimeout> | null;
  cursor: number;
  stopped: boolean;
}

interface ReceiptEntry {
  id: string;
  key: string;
  execution: string;
  kind: CommandKind;
  status: 'pending' | 'unknown' | 'accepted' | 'rejected';
  receipt?: CommandReceipt;
  message?: string;
}

const STATE_LABELS: Record<string, string> = {
  ready: '就绪', running: '执行中', paused: '已暂停派发', pausing: '等待已派发节点完成',
  cancelling: '取消并排空中', succeeded: '成功', failed: '失败', cancelled: '已取消', waiting_resources: '等待资源',
};
const COMMAND_LABELS: Record<CommandKind, string> = {
  pause_dispatch: '暂停派发', resume_dispatch: '继续派发', step_node: '单步节点', cancel_scope: '取消作用域', set_breakpoints: '替换断点集合',
};
const EVENT_LABELS: Record<string, string> = {
  'execution.started': '执行开始', 'execution.completed': '执行结束', 'execution.generation_bound': '证据代次绑定',
  'fork.created': '并行域创建', 'fork.branch_settled': '分支完成收尾', 'fork.decided': '汇合已决定',
  'evaluation.ready': '检测订阅就绪', 'evaluation.sample': '新的检测结果', 'node.settled': '节点完成收尾',
  'node.created': '节点实例创建', 'node.state': '节点状态变化', 'node.arguments': '实际参数就绪',
  'branch.selected': '分支已选择', 'cycle.reentered': '开始新一轮', 'checkpoint.exhausted': '恢复次数已用尽', 'execution.checkpoint_restored': '检查点已恢复', 'evaluation.completed': '评测完成',
  'command.accepted': '命令已受理', 'breakpoint.reached': '命中断点', 'dispatcher.paused': '派发已暂停',
};
const TERMINAL = new Set(['succeeded', 'failed', 'cancelled']);
const HARD_CONNECTION_ERRORS = new Set(['IDENTITY_MISMATCH', 'TOKEN_REQUIRED', 'INVALID_RESPONSE', 'SNAPSHOT_BUDGET_EXCEEDED', 'SNAPSHOT_LIMIT_INVALID']);

function stateLabel(state: string): string { return STATE_LABELS[state] ?? state; }

function breakpointsFrom(value: unknown): string[] {
  if (!Array.isArray(value) || value.some((item) => typeof item !== 'string')) {
    throw new RuntimeRequestError('INVALID_RESPONSE', '服务端断点集合格式无效。');
  }
  return value;
}

function EventDetails({ event, client }: { event: RuntimeEvent; client: RuntimeClient | null }) {
  const values = Object.entries(event).filter((entry): entry is [string, ValueReference] => isValueReference(entry[1]));
  const metadata = Object.fromEntries(Object.entries(event).filter(([, item]) => !isValueReference(item)));
  return <details className="runtime-event">
    <summary><span>#{event.sequence}</span> {EVENT_LABELS[event.kind] ?? event.kind}
      {typeof event.node_id === 'string' ? ` · ${event.node_id}` : ''}
      {typeof event.state === 'string' ? ` · ${stateLabel(event.state)}` : ''}</summary>
    <pre className="runtime-json">{JSON.stringify(metadata, null, 2)}</pre>
    {values.map(([label, reference]) => <ValueInspector key={label} label={label} reference={reference} client={client} assessment={label === 'report'} />)}
  </details>;
}

export function RuntimePanel({ token, blueprintDigest, selectedNodeKey, onObservation, suspended = false }: RuntimePanelProps) {
  const [eventText, setEventText] = useState('');
  const [socketPath, setSocketPath] = useState('');
  const [confirmed, setConfirmed] = useState(false);
  const [connection, setConnection] = useState<RuntimeConnection | null>(null);
  const [status, setStatus] = useState<'disconnected' | 'connecting' | 'connected' | 'error'>('disconnected');
  const [snapshot, setSnapshot] = useState<RuntimeSnapshot | null>(null);
  const [head, setHead] = useState<RuntimeSnapshot | null>(null);
  const [observedRevision, setObservedRevision] = useState(0);
  const [events, setEvents] = useState<RuntimeEvent[]>([]);
  const [eventNotice, setEventNotice] = useState('');
  const [error, setError] = useState('');
  const [commandError, setCommandError] = useState('');
  const [commandBusy, setCommandBusy] = useState(false);
  const [receipts, setReceipts] = useState<ReceiptEntry[]>([]);
  const [selectedInvocation, setSelectedInvocation] = useState('');
  const [pageOffset, setPageOffset] = useState(0);
  const [refreshing, setRefreshing] = useState(false);
  const active = useRef<ActiveConnection | null>(null);
  const generation = useRef(0);
  const snapshotVersion = useRef(0);
  const snapshotRef = useRef<RuntimeSnapshot | null>(null);
  const headRef = useRef<RuntimeSnapshot | null>(null);
  const snapshotRead = useRef<AbortController | null>(null);
  const tokenRef = useRef(token);
  const commandInFlight = useRef(false);

  const isCurrent = (entry: ActiveConnection) => active.current === entry && !entry.stopped;

  function stopCurrent() {
    const previous = active.current;
    active.current = null;
    generation.current += 1; snapshotVersion.current += 1;
    snapshotRead.current?.abort();
    if (previous) { previous.stopped = true; if (previous.timer) clearTimeout(previous.timer); previous.client.close(); }
  }

  function disconnect() {
    stopCurrent(); commandInFlight.current = false; setStatus('disconnected'); setCommandBusy(false); setRefreshing(false);
    setReceipts((items) => items.map((item) => item.status === 'pending'
      ? { ...item, status: 'unknown', message: '本地连接已断开；已受理动作不会因此取消。请保留编号查询。' } : item));
  }

  useEffect(() => () => stopCurrent(), []);
  useEffect(() => { if (suspended) disconnect(); }, [suspended]);
  useEffect(() => {
    if (tokenRef.current !== token) { tokenRef.current = token; disconnect(); setError('编辑会话令牌已变化，请重新连接。'); }
  }, [token]);
  const hasUnconfirmedReceipts = receipts.some((item) => item.status === 'pending' || item.status === 'unknown');
  useEffect(() => {
    if (!hasUnconfirmedReceipts) return;
    function warnBeforeLeaving(event: BeforeUnloadEvent) {
      event.preventDefault(); event.returnValue = '';
    }
    window.addEventListener('beforeunload', warnBeforeLeaving);
    return () => window.removeEventListener('beforeunload', warnBeforeLeaving);
  }, [hasUnconfirmedReceipts]);

  function acceptHead(entry: ActiveConnection, version: number, next: RuntimeSnapshot) {
    if (!isCurrent(entry) || version !== snapshotVersion.current) return;
    headRef.current = next; setHead(next); setObservedRevision(value => Math.max(value, next.revision)); setStatus('connected');
  }

  async function refreshSnapshot(entry: ActiveConnection): Promise<RuntimeSnapshot | null> {
    const version = ++snapshotVersion.current;
    snapshotRead.current?.abort();
    const controller = new AbortController(); snapshotRead.current = controller;
    try {
      const next = await entry.client.completeSnapshot({ signal: controller.signal, onHead: page => acceptHead(entry, version, page) });
      if (!isCurrent(entry) || version !== snapshotVersion.current) return null;
      snapshotRef.current = next; setSnapshot(next); setStatus('connected'); setError('');
      return next;
    } catch (cause) {
      if (!isCurrent(entry) || version !== snapshotVersion.current) return null;
      throw cause;
    }
  }

  async function poll(entry: ActiveConnection) {
    if (!isCurrent(entry)) return;
    let delay = 1000;
    try {
      const refreshed = await refreshSnapshot(entry);
      if (!isCurrent(entry) || !refreshed) return;
      for (let page = 0; page < 4; page += 1) {
        const version = ++snapshotVersion.current;
        snapshotRead.current?.abort();
        const controller = new AbortController(); snapshotRead.current = controller;
        try {
          const update = await entry.client.eventsOrSnapshot(entry.cursor, {
            signal: controller.signal, onHead: next => acceptHead(entry, version, next),
          });
          if (!isCurrent(entry) || version !== snapshotVersion.current) return;
          if (update.kind === 'rebuild') {
            snapshotRef.current = update.snapshot; setSnapshot(update.snapshot);
            headRef.current = update.snapshot; setHead(update.snapshot);
            entry.cursor = update.cursor; setEvents([]); setError(''); setStatus('connected');
            setEventNotice(`早期事件已被服务端淘汰；已从版本 ${update.cursor} 的完整快照重建，清除不连续的旧时间线，并从该版本继续读取。时间线不是完整执行历史。`);
            break;
          }
          const batch = update.page;
          setObservedRevision(value => Math.max(value, batch.revision));
          entry.cursor = batch.cursor;
          if (batch.events.length) setEvents((previous) => {
            const bySequence = new Map(previous.map((item) => [item.sequence, item]));
            batch.events.forEach((item) => bySequence.set(item.sequence, item));
            return [...bySequence.values()].sort((a, b) => a.sequence - b.sequence).slice(-300);
          });
          if (!batch.has_more) break;
          if (page === 3) setEventNotice('事件较多，正在继续分批读取；面板保留最近 300 条已读取事件。');
        } catch (cause) {
          if (!isCurrent(entry) || version !== snapshotVersion.current) return;
          throw cause;
        }
      }
    } catch (cause) {
      if (!isCurrent(entry)) return;
      setError(describeRuntimeError(cause)); delay = 3000;
      setStatus(cause instanceof RuntimeRequestError && cause.code === 'SNAPSHOT_UNSTABLE' && headRef.current ? 'connected' : 'error');
      if (cause instanceof RuntimeRequestError && HARD_CONNECTION_ERRORS.has(cause.code)) {
        disconnect(); setStatus('error'); return;
      }
    } finally {
      if (isCurrent(entry)) entry.timer = setTimeout(() => { void poll(entry); }, delay);
    }
  }

  function connect() {
    try {
      if (!confirmed) throw new RuntimeRequestError('PATH_CONFIRMATION_REQUIRED', '请确认 socket 相对路径属于编辑服务授权的 runs 根目录。');
      if (!token) throw new RuntimeRequestError('TOKEN_REQUIRED', '编辑会话令牌缺失。');
      const proposed = { ...parseConnectionEvent(eventText), socket: validateSocketPath(socketPath) };
      disconnect();
      const entry: ActiveConnection = { client: new RuntimeClient(token, proposed), key: connectionKey(proposed),
        sequence: ++generation.current, timer: null, cursor: 0, stopped: false };
      active.current = entry; snapshotRef.current = null; headRef.current = null;
      setConnection(proposed); setSnapshot(null); setHead(null); setObservedRevision(0); setEvents([]); setEventNotice('面板最多保留最近 300 条已读取事件。');
      setPageOffset(0); setSelectedInvocation(''); setError(''); setCommandError(''); setStatus('connecting');
      void poll(entry);
    } catch (cause) { setError(describeRuntimeError(cause)); }
  }

  async function refresh() {
    const entry = active.current;
    if (!entry || !isCurrent(entry)) return;
    setRefreshing(true);
    try { await refreshSnapshot(entry); }
    catch (cause) {
      if (isCurrent(entry)) {
        setError(describeRuntimeError(cause));
        setStatus(cause instanceof RuntimeRequestError && cause.code === 'SNAPSHOT_UNSTABLE' && headRef.current ? 'connected' : 'error');
        if (cause instanceof RuntimeRequestError && HARD_CONNECTION_ERRORS.has(cause.code)) { disconnect(); setStatus('error'); }
      }
    }
    finally { if (isCurrent(entry)) setRefreshing(false); }
  }

  function updateReceipt(id: string, changes: Partial<ReceiptEntry>) {
    setReceipts((items) => trimReceipts(items.map((item) => item.id === id ? { ...item, ...changes } : item)));
  }

  function trimReceipts(items: ReceiptEntry[]): ReceiptEntry[] {
    const settled = items.filter((item) => item.status === 'accepted' || item.status === 'rejected').slice(-30);
    const keep = new Set(settled.map((item) => item.id));
    return items.filter((item) => item.status === 'pending' || item.status === 'unknown' || keep.has(item.id));
  }

  async function sendCommand(kind: CommandKind, args: JsonObject, expectedRevision?: number) {
    const entry = active.current;
    const state = headRef.current;
    if (!entry || !isCurrent(entry) || !state || commandInFlight.current) return;
    if (receipts.filter((item) => item.status === 'pending' || item.status === 'unknown').length >= 50) {
      setCommandError('已有 50 条未确认命令，已停止新增操作。请先查询收据；未确认编号会保留。'); return;
    }
    const id = `command-${crypto.randomUUID()}`;
    const revision = expectedRevision ?? state.revision;
    commandInFlight.current = true; setCommandBusy(true); setCommandError(''); snapshotVersion.current += 1;
    setReceipts((items) => trimReceipts([...items, { id, key: entry.key, execution: entry.client.connection.identity.execution_id,
      kind, status: 'pending' }]));
    try {
      const result = await entry.client.command(id, revision, kind, args);
      if (isCurrent(entry)) updateReceipt(id, { status: 'accepted', receipt: result, message: '命令已受理；是否执行完成以快照和事件为准。' });
    } catch (cause) {
      if (!isCurrent(entry)) return;
      const uncertain = !(cause instanceof RuntimeRequestError) || cause.uncertain;
      const message = describeRuntimeError(cause);
      updateReceipt(id, { status: uncertain ? 'unknown' : 'rejected', message });
      setCommandError(`${message}${uncertain ? ` 命令编号：${id}。不会自动重发。` : ''}`);
    } finally {
      if (isCurrent(entry)) { commandInFlight.current = false; setCommandBusy(false); void refresh(); }
    }
  }

  async function queryReceipt(item: ReceiptEntry) {
    const entry = active.current;
    if (!entry || !isCurrent(entry) || entry.key !== item.key) return;
    try {
      const result = await entry.client.commandStatus(item.id);
      if (isCurrent(entry)) updateReceipt(item.id, { status: 'accepted', receipt: result, message: '已找到原始受理收据；请结合运行状态确认后续结果。' });
    } catch (cause) { if (isCurrent(entry)) updateReceipt(item.id, { message: describeRuntimeError(cause) }); }
  }

  async function changeBreakpoint(operation: 'add' | 'remove' | 'clear') {
    const entry = active.current;
    const state = headRef.current;
    if (!entry || !isCurrent(entry) || !state || commandBusy) return;
    if (operation !== 'clear' && (!selectedNodeKey || blueprintDigest !== state.identity.blueprint_digest)) return;
    try {
      const value = operation === 'clear' ? [] : state.breakpoints.representation === 'inline'
        ? state.breakpoints.value : (await entry.client.loadValue(state.breakpoints)).value;
      if (!isCurrent(entry)) return;
      const nodes = new Set(breakpointsFrom(value));
      if (operation === 'add') nodes.add(selectedNodeKey!);
      if (operation === 'remove') nodes.delete(selectedNodeKey!);
      await sendCommand('set_breakpoints', { nodes: [...nodes].sort() }, state.revision);
    } catch (cause) { if (isCurrent(entry)) setCommandError(describeRuntimeError(cause)); }
  }

  function movePage(offset: number) {
    setPageOffset(offset); setSelectedInvocation('');
  }

  const current = active.current;
  const connected = status === 'connected' && current !== null && isCurrent(current);
  const observedLive = connected && !!snapshot && snapshot.revision === observedRevision;
  useEffect(() => { onObservation?.(snapshot, observedLive); }, [snapshot, observedLive, onObservation]);
  const client = connected ? current.client : null;
  const frozenDigest = connection?.identity.blueprint_digest;
  const matchesDraft = !!blueprintDigest && blueprintDigest === frozenDigest;
  const selected = snapshot?.nodes.find((node) => node.invocation_id === selectedInvocation);
  const terminal = head ? TERMINAL.has(head.state) : false;
  const canCommand = connected && !!head && !terminal && !commandBusy;
  const breakpoints = head?.breakpoints.representation === 'inline' && Array.isArray(head.breakpoints.value)
    ? head.breakpoints.value.filter((item): item is string => typeof item === 'string') : null;
  const displayOffset = snapshot ? Math.min(pageOffset, Math.max(0, Math.floor((snapshot.total - 1) / 100) * 100)) : 0;
  const displayNodes = snapshot?.nodes.slice(displayOffset, displayOffset + 100) ?? [];

  return <section className="runtime-panel" aria-label="Mission 运行与调试">
    <header className="runtime-header"><h2>运行与调试</h2>
      <span className="runtime-badge" data-state={status}>{status === 'connected' ? '已连接' : status === 'connecting' ? '连接中' : status === 'error' ? '连接失效' : '未连接'}</span>
    </header>
    <details className="runtime-connect" open={!connection || status === 'disconnected' || status === 'error'}>
      <summary>连接已有 Run</summary>
      <form onSubmit={(event) => { event.preventDefault(); connect(); }}>
        <label>Mission 控制事件 JSON<textarea value={eventText} rows={5} spellCheck={false}
          onChange={(event) => { setEventText(event.target.value); setConfirmed(false); }}
          placeholder={'粘贴包含 identity 和 socket_path 的控制事件'} /></label>
        <label>相对于 runs 根目录的 socket 路径<input value={socketPath} spellCheck={false}
          onChange={(event) => { setSocketPath(event.target.value); setConfirmed(false); }} placeholder="执行目录/control.sock" /></label>
        <p className="runtime-muted">控制事件中的路径通常是绝对路径。请按编辑服务启动时授权的 runs 根目录填写相对路径。</p>
        <label className="runtime-checkbox"><input type="checkbox" checked={confirmed} onChange={(event) => setConfirmed(event.target.checked)} />我已确认该相对路径对应事件中的 socket。</label>
        <button type="submit" disabled={!token || !confirmed || !eventText.trim() || !socketPath.trim()}>连接已有运行</button>
      </form>
    </details>
    {connection && <div className="runtime-identity">
      <p>Run：<code>{connection.identity.run_id}</code></p><p>执行：<code>{connection.identity.execution_id}</code></p>
      <details><summary>查看冻结身份与路径</summary><pre className="runtime-json">{JSON.stringify({ identity: connection.identity, socket_path: connection.socketPath, relative_socket: connection.socket }, null, 2)}</pre></details>
      <p className={`runtime-notice ${matchesDraft ? '' : 'runtime-warning'}`}>
        {matchesDraft ? '草稿与运行的 Blueprint 摘要一致。' : blueprintDigest ? '草稿与冻结 Blueprint 摘要不同；运行记录独立显示，不叠加到当前画布。' : '草稿尚无有效摘要；运行记录独立显示，画布节点断点操作不可用。'}
      </p>
      <p className="runtime-muted">断开只停止本地读取，不会取消服务器已经受理的动作。</p>
      <div className="runtime-toolbar"><button type="button" onClick={disconnect} disabled={status === 'disconnected'}>断开连接</button>
        <button type="button" onClick={() => void refresh()} disabled={!current || !isCurrent(current) || refreshing}>刷新状态</button></div>
    </div>}
    {error && <p className="runtime-notice runtime-error" role="alert">{error}</p>}
    {commandError && <p className="runtime-notice runtime-error" role="alert">{commandError}</p>}
    {head && <>
      <p className="runtime-muted">服务端最新已读版本 {head.revision}；控制命令使用该版本，完整节点状态使用下方独立标明的快照版本。</p>
      <dl className="runtime-facts">
        <div><dt>运行状态</dt><dd>{stateLabel(head.state)}</dd></div><div><dt>版本</dt><dd>{head.revision}</dd></div>
        <div><dt>Generation</dt><dd>{head.generation === null ? '尚未建立' : head.generation}</dd></div>
        <div><dt>累计节点实例</dt><dd>{head.total}</dd></div>
      </dl>
      <div className="runtime-toolbar">
        <button type="button" disabled={!canCommand || head.paused_dispatch} onClick={() => void sendCommand('pause_dispatch', {})}>暂停派发</button>
        <button type="button" disabled={!canCommand || !head.paused_dispatch} onClick={() => void sendCommand('resume_dispatch', {})}>继续派发</button>
        <button type="button" className="runtime-danger" disabled={!canCommand} onClick={() => void sendCommand('cancel_scope', {})}>取消整个运行</button>
      </div>
      <p className="runtime-muted">暂停作用于后续派发；正在执行的物理动作会继续结算。</p>
      <div className="runtime-breakpoints"><h3>断点</h3>
        <p>画布所选节点：<code>{selectedNodeKey ?? '未选择'}</code></p>
        <p>{breakpoints ? breakpoints.length ? breakpoints.join('、') : '当前没有断点' : '断点集合为引用；操作时读取完整集合。'}</p>
        <div className="runtime-toolbar">
          <button type="button" disabled={!canCommand || !matchesDraft || !selectedNodeKey} onClick={() => void changeBreakpoint('add')}>添加所选节点断点</button>
          <button type="button" disabled={!canCommand || !matchesDraft || !selectedNodeKey} onClick={() => void changeBreakpoint('remove')}>移除所选节点断点</button>
          <button type="button" disabled={!canCommand} onClick={() => void changeBreakpoint('clear')}>清空全部断点</button>
        </div><p className="runtime-muted">每次提交完整断点集合，并校验读取时的运行版本。</p>
      </div>
    </>}
    {snapshot && <>
      {!connected && <p className="runtime-notice runtime-warning">以下是最后收到的快照，当前不再更新。</p>}
      {connected && !observedLive && <p className="runtime-notice runtime-warning">以下完整快照为版本 {snapshot.revision}，与最新已知版本 {observedRevision} 不同；正在重新组装，不混合不同版本的节点。</p>}
      <div className="runtime-activations"><h3>节点实例</h3>
        <p className="runtime-muted">完整一致快照版本 {snapshot.revision} · 显示 {displayNodes.length ? displayOffset + 1 : 0}–{displayOffset + displayNodes.length} / {snapshot.total}。每页显示至多 100 条，切页不改变快照版本。</p>
        <div className="runtime-activation-list">{displayNodes.map((node) => <button type="button" key={node.invocation_id}
          className="runtime-activation" data-state={node.state} aria-pressed={node.invocation_id === selectedInvocation}
          data-canvas-selected={matchesDraft && node.node_key === selectedNodeKey ? 'true' : undefined}
          onClick={() => setSelectedInvocation(node.invocation_id)}>
          <strong>{node.node_key}</strong><span>{stateLabel(node.state)}</span><small>{node.invocation_id} · {node.kind}</small>
        </button>)}</div>
        <div className="runtime-toolbar"><button type="button" disabled={displayOffset === 0} onClick={() => movePage(displayOffset - 100)}>上一页</button>
          <button type="button" disabled={displayOffset + displayNodes.length >= snapshot.total} onClick={() => movePage(displayOffset + 100)}>下一页</button></div>
        {selected && <div className="runtime-selected"><h4>{selected.node_key} · {selected.invocation_id}</h4>{typeof selected.domain_id === 'string' && <p className="runtime-muted">激活域：<code>{selected.domain_id}</code></p>}
          <div className="runtime-toolbar"><button type="button" disabled={!canCommand || !observedLive || head?.state !== 'paused' || selected.state !== 'ready'}
            onClick={() => void sendCommand('step_node', { invocation_id: selected.invocation_id })}>单步此节点</button>
            <button type="button" disabled={!canCommand || !observedLive || TERMINAL.has(selected.state)}
              onClick={() => void sendCommand('cancel_scope', { invocation_id: selected.invocation_id })}>取消此作用域</button></div>
          <div className="runtime-values">{(['inputs', 'locals', 'arguments', 'resources', 'blocked_by', 'outputs'] as const).map((field) =>
            <ValueInspector key={`${selected.invocation_id}:${field}`} label={({ inputs: '作用域输入', locals: '局部变量', arguments: '实际执行参数', resources: '资源', blocked_by: '资源等待来源', outputs: '节点输出' })[field]}
              reference={selected[field]} client={client} assessment={field === 'outputs' && ['evaluate', 'wait', 'evaluation'].includes(selected.kind)} />)}</div>
        </div>}
      </div>
      <div className="runtime-values"><ValueInspector label="本次执行输入" reference={snapshot.inputs} client={client} />
        <ValueInspector label="资源占用" reference={snapshot.resources} client={client} />
        <ValueInspector label="执行结果" reference={snapshot.result} client={client} />
        <ValueInspector label="最终评测" reference={snapshot.evaluation} client={client} assessment /></div>
    </>}
    {receipts.length > 0 && <div className="runtime-receipts"><h3>命令收据</h3>
      <p className="runtime-muted">“已受理”不等于动作完成；未知结果的编号持续保留，不自动重发，另保留最近 30 条已明确收据。50 条未知结果未确认时停止新增命令。</p>
      {[...receipts].reverse().map((item) => <div className="runtime-receipt" key={item.id}>
        <p><strong>{COMMAND_LABELS[item.kind]}</strong> · {({ pending: '等待响应', unknown: '结果未知', accepted: '已受理', rejected: '已拒绝' })[item.status]}</p>
        <code>{item.id}</code><p className="runtime-muted">来源执行：{item.execution}</p>
        {item.message && <p>{item.message}</p>}
        {item.receipt && <p>受理版本 {item.receipt.revision} · 当时状态 {stateLabel(item.receipt.state)}</p>}
        <button type="button" disabled={!connected || current?.key !== item.key} onClick={() => void queryReceipt(item)}>查询原始收据</button>
      </div>)}
    </div>}
    <div className="runtime-timeline"><h3>运行时间线</h3><p className="runtime-muted">{eventNotice || '连接后显示真实运行事件。'}</p>
      {[...events].reverse().map((event) => <EventDetails key={event.sequence} event={event} client={client} />)}
    </div>
  </section>;
}

export default RuntimePanel;
