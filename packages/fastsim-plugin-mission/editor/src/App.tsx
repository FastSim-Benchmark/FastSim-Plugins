import { controlPorts } from './model/blueprint';
import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { Background, BackgroundVariant, Controls, Handle, MiniMap, Panel, Position, ReactFlow, ReactFlowProvider, applyNodeChanges, useReactFlow } from '@xyflow/react';
import type { Connection, Edge, Node, NodeChange, NodeProps } from '@xyflow/react';
import { addNode, addSubgraph, connectNodes, formatAttributes, parseBlueprint, parseNodeAttributes, removeEdge, removeNode, removeSubgraph, setEntry, updateNode } from './model/blueprint';
import type { GraphView, NodeView } from './model/blueprint';
import { createRuntimeGraphIndex } from './model/runtimeGraph';
import { UnifiedConnections, JoinFields, LifecycleFields } from './UnifiedNodeFields';
import { EvaluationEditor } from './EvaluationEditor';
import { RuntimePanel } from './runtime/RuntimePanel';
import { ReportPanel } from './runtime/ReportPanel';
import type { RuntimeSnapshot } from './runtime/types';
import { BridgeError, EMPTY_LAYOUT, INITIAL_DOCUMENT, parseLayout, readDocument, saveDocument, validateDocument } from './documents';
import type { Layout, SavedDocument, Validation } from './documents';

const KIND_INFO: Record<string, { label: string; symbol: string; category: string; description: string }> = {
  switch: { label: '多路条件', symbol: '◇', category: 'control', description: '按条件选择一个或多个具名出口' },
  sequence: { label: '顺序', symbol: '≡', category: 'control', description: '按列表顺序执行子节点' },
  checkpoint: { label: '检查点', symbol: '↻', category: 'control', description: '显式保存或恢复场景，在恢复节点设置次数上限' },
  foreach: { label: '遍历', symbol: '⋯', category: 'control', description: '逐项执行子节点' },
  subgraph: { label: '子图调用', symbol: '▧', category: 'control', description: '调用已定义的可复用子图' },
  action: { label: 'Action', symbol: '▣', category: 'motion', description: '执行现有固定 Motion 组合' },
  join: { label: 'AND / OR 汇合', symbol: '⋈', category: 'control', description: '按本次分叉的分支槽汇合，取消并排空后只放行一次' },
  evaluation: { label: 'Evaluation', symbol: '◎', category: 'evaluation', description: '独立检测：单次判断、等待达标或持续监视' },
  success: { label: '成功', symbol: '✓', category: 'terminal', description: '当前作用域成功结束' },
  fail: { label: '失败', symbol: '×', category: 'failure', description: '返回明确错误码' },
};

function slots(kind: string, _schema?: string) {
  const own: Record<string, string[]> = { sequence: ['children'], foreach: ['body'] };
  return [...(own[kind] ?? []), 'success', 'failure'];
}

type CanvasData = Record<string, unknown> & { node: NodeView; schema?: string; entry: boolean; runtimeState?: string; live?: boolean };
function MissionNode({ data, selected }: NodeProps<Node<CanvasData>>) {
  const info = KIND_INFO[data.node.kind] ?? { label: data.node.kind, symbol: '?', category: 'control' };
  return <div className={`mission-node ${info.category} ${selected ? 'selected' : ''}`} data-runtime-state={data.live ? data.runtimeState : undefined}>
    {data.schema === 'mission-blueprint/3' && data.node.kind === 'join' ? <div className="node-inputs">{(Array.isArray(data.node.data.inputs) ? data.node.data.inputs as string[] : []).map(input => <div className="node-input" key={input}><Handle type="target" id={input} position={Position.Left} aria-label={`${data.node.id} 输入 ${input}`} /><span>{input}</span></div>)}</div> : <Handle type="target" position={Position.Left} aria-label={`${data.node.id} 输入`} />}
    <div className="node-caption"><span className="node-symbol">{info.symbol}</span><span>{data.node.kind === 'join' ? `${String(data.node.data.mode ?? 'and').toUpperCase()} 汇合` : info.label}</span>{data.entry && <span className="entry-tag">入口</span>}{data.node.data.feedback === true && <span className="entry-tag">反馈</span>}</div>
    <strong>{data.node.title || data.node.id}</strong><code>{data.node.id}</code>{data.node.kind === 'evaluation' && <span className="node-mode">{String(data.node.data.mode)} · {String(data.node.data.metric_id)}</span>}
    {data.runtimeState && <span className={`node-runtime ${data.live ? '' : 'stale'}`} data-state={data.runtimeState}>{({ ready: '就绪', running: '执行中', succeeded: '成功', failed: '失败', cancelled: '已取消', waiting_resources: '等待资源' } as Record<string, string>)[data.runtimeState] ?? data.runtimeState}</span>}
    <div className="node-ports">{[...slots(data.node.kind, data.schema).filter(slot => !['success', 'failure'].includes(slot)), ...controlPorts(data.node)].map(slot => <div className="node-port" key={slot}><span>{slot}</span><Handle type="source" id={slot} position={Position.Right} aria-label={`${data.node.id} ${slot}`} /></div>)}</div>
  </div>;
}
const nodeTypes = { mission: MissionNode };

type NodeDraft = { graphId: string; nodeId: string; base: string; text: string };
const NODE_DRAFT_BYTES = 8 * 1024 * 1024;
const draftKey = (graphId: string, nodeId: string) => JSON.stringify([graphId, nodeId]);

function PendingNodeDrafts({ drafts, focus, discard }: {
  drafts: Map<string, NodeDraft>; focus: (draft: NodeDraft) => void; discard: (key: string) => void;
}) {
  const [page, setPage] = useState(0);
  const entries = [...drafts.entries()];
  const pages = Math.max(1, Math.ceil(entries.length / 20));
  const current = Math.min(page, pages - 1);
  if (!entries.length) return null;
  return <section className="inspector-content" aria-label="未应用的节点参数">
    <details><summary>未应用的节点参数（{entries.length}）</summary>
      <p className="hint">切换节点会保留输入。节点被移除后，仍可在此查看；撤销文档修改可恢复节点。</p>
      {entries.slice(current * 20, (current + 1) * 20).map(([key, draft]) => <details key={key}>
        <summary>{draft.graphId}/{draft.nodeId}</summary>
        <textarea className="code-input properties-code" aria-label={`保留的未应用节点参数 ${draft.graphId}/${draft.nodeId}`} value={draft.text} readOnly />
        <div className="inline-actions"><button onClick={() => focus(draft)}>定位节点</button>
          <button onClick={() => discard(key)}>放弃此节点未应用参数</button></div>
      </details>)}
      {pages > 1 && <div className="inline-actions"><button disabled={current === 0} onClick={() => setPage(current - 1)}>上一页草稿</button>
        <span>{current + 1} / {pages}</span><button disabled={current + 1 === pages} onClick={() => setPage(current + 1)}>下一页草稿</button></div>}
    </details>
  </section>;
}

function positions(graph: GraphView): Record<string, { x: number; y: number }> {
  const depth = new Map<string, number>([[graph.entry, 0]]);
  const queue = [graph.entry];
  for (let i = 0; i < queue.length; i++) {
    for (const edge of graph.edges.filter(e => e.source === queue[i])) {
      if (!depth.has(edge.target)) { depth.set(edge.target, (depth.get(queue[i]) ?? 0) + 1); queue.push(edge.target); }
    }
  }
  const row = new Map<number, number>();
  return Object.fromEntries(graph.nodes.map(node => {
    const column = depth.get(node.id) ?? 0;
    const y = row.get(column) ?? 0;
    row.set(column, y + 1);
    return [node.id, { x: column * 300, y: y * 310 }];
  }));
}

function Canvas({ graph, layout, selected, select, change, move, notice, runtimeStates, live }: {
  graph: GraphView; layout: Layout; selected: string | null; select: (id: string | null) => void;
  change: (fn: (text: string) => string) => void; move: (positions: Record<string, { x: number; y: number }>) => void; notice: (value: string) => void;
  runtimeStates: Record<string, string>; live: boolean;
}) {
  const defaults = useMemo(() => positions(graph), [graph]);
  const { fitView } = useReactFlow();
  const activeNodes = graph.nodes.filter(node => runtimeStates[node.id] && !['succeeded', 'failed', 'cancelled'].includes(runtimeStates[node.id]));
  const [nodes, setNodes] = useState<Node<CanvasData>[]>([]);
  useEffect(() => setNodes(current => graph.nodes.map(node => {
    const previous = current.find(item => item.id === node.id);
    return { id: node.id, type: 'mission', dragging: previous?.dragging, position: previous?.dragging ? previous.position : layout.graphs[graph.id]?.positions[node.id] ?? defaults[node.id], selected: node.id === selected, data: { node, schema: graph.schema, entry: node.id === graph.entry, runtimeState: runtimeStates[node.id], live } };
  })), [graph, layout, defaults, selected, runtimeStates, live]);
  const edges: Edge[] = graph.edges.filter(edge => graph.nodes.some(node => node.id === edge.target)).map(edge => ({ ...edge, sourceHandle: edge.slot, targetHandle: edge.input, label: edge.index === undefined ? `${edge.slot}${edge.input ? ` → ${edge.input}` : ''}` : `${edge.slot} · ${edge.index + 1}`, type: 'default', style: { stroke: '#829fa5', strokeWidth: 2 }, labelStyle: { fill: '#bdced1', fontSize: 11 }, labelBgStyle: { fill: '#192326' } }));
  const connect = (connection: Connection) => {
    if (connection.source && connection.target && connection.sourceHandle) change(text => connectNodes(text, graph.id, connection.source!, connection.target!, connection.sourceHandle!, connection.targetHandle || undefined));
  };
  if (graph.schema === 'mission-blueprint/3') for (const node of graph.nodes) {
    const stop = node.data.stop_when as { node?: string } | undefined;
    const ready = Array.isArray(node.data.ready_after) ? node.data.ready_after as string[] : [];
    const after = Array.isArray(node.data.after) ? node.data.after as string[] : [];
    const relations = [...after.map(source => ({ source, label: 'after · success' })), ...ready.map(source => ({ source, label: 'ready_after' })), ...(stop?.node ? [{ source: stop.node, label: 'stop_when · settled' }] : [])];
    for (const relation of relations) if (graph.nodes.some(item => item.id === relation.source)) edges.push({ id: `lifecycle:${node.id}:${relation.label}:${relation.source}`, source: relation.source, target: node.id, label: relation.label, type: 'default', deletable: false, selectable: false, style: { stroke: '#c5a970', strokeDasharray: '6 5' }, labelStyle: { fill: '#c5a970', fontSize: 11 }, labelBgStyle: { fill: '#192326' } });
  }
  const onChanges = (changes: NodeChange<Node<CanvasData>>[]) => setNodes(current => applyNodeChanges(changes, current));
  return <ReactFlow nodes={nodes} edges={edges} nodeTypes={nodeTypes} onNodesChange={onChanges} onConnect={connect}
    onNodeClick={(_, node) => select(node.id)} onPaneClick={() => select(null)}
    onNodeDragStop={(_, node) => move({ ...layout.graphs[graph.id]?.positions, [node.id]: node.position })}
    onEdgesDelete={deleted => change(text => deleted.reduce((value, edge) => {
      const authored = graph.edges.find(item => item.id === edge.id);
      return authored ? removeEdge(value, graph.id, authored) : value;
    }, text))}
    onBeforeDelete={async ({ nodes: removed }) => { if (removed.length) { notice('请使用属性面板的删除按钮，以检查引用和入口。'); return false; } return true; }}
    fitView fitViewOptions={{ padding: 0.2 }} minZoom={0.2} maxZoom={1.5} colorMode="dark" aria-label="Mission 蓝图画布" >
    <Background variant={BackgroundVariant.Dots} gap={24} size={1} color="#303a4a" />
    <Panel position="top-right"><button disabled={!live || !activeNodes.length} onClick={() => void fitView({ nodes: activeNodes.map(node => ({ id: node.id })), padding: 0.35, minZoom: 0.7, maxZoom: 1 })}>定位执行节点</button></Panel>
    <Controls showInteractive={false} /><MiniMap nodeColor="#596f91" maskColor="rgba(10,14,20,.7)" pannable zoomable />
  </ReactFlow>;
}

function Inspector({ node, graph, graphs, change, notice, hidden = false, drafts, editDraft, discardDraft, focusDraft }: {
  node?: NodeView; graph?: GraphView; graphs: GraphView[]; change: (fn: (text: string) => string) => boolean;
  notice: (value: string) => void; hidden?: boolean; drafts: Map<string, NodeDraft>;
  editDraft: (graphId: string, nodeId: string, base: string, value: string) => void;
  discardDraft: (key: string) => void; focusDraft: (draft: NodeDraft) => void;
}) {
  const nodeFields = useMemo(() => {
    try { return { text: node ? formatAttributes(node.data) : '', error: '' }; }
    catch (error) { return { text: '', error: String(error) }; }
  }, [node]);
  const pendingList = <PendingNodeDrafts drafts={drafts} focus={focusDraft} discard={discardDraft} />;
  if (!node || !graph) return <aside className="inspector" hidden={hidden}><div className="section-heading">节点属性</div>{pendingList}<div className="empty-selection"><span>◇</span><h3>选择一个节点</h3><p>编辑参数、设置入口，或从端口拖出连线。</p><p>{graph?.schema === 'mission-blueprint/3' ? '同一具名出口的多个目标会并行分发；通过 AND / OR 汇合。' : '连线标签中的序号决定顺序节点的执行顺序。'}</p></div></aside>;
  const key = draftKey(graph.id, node.id);
  const draft = drafts.get(key);
  const fields = draft?.text ?? nodeFields.text;
  const fieldsError = nodeFields.error;
  const conflict = Boolean(draft && (draft.base !== nodeFields.text || fieldsError));
  const field = (key: string, value: unknown) => change(text => updateNode(text, graph.id, node.id, { ...node.data, [key]: value }));
  const textFields = ['robot', 'metric_id', 'checkpoint', 'code', 'message'].filter(key => key in node.data);
  const numberFields = ['max_restores', 'max_items', 'stable_ticks', 'timeout_s'].filter(key => typeof node.data[key] === 'number');
  const evaluationMode = (mode: string) => {
    const data: Record<string, unknown> = { ...node.data, mode };
    if (mode === 'check') delete data.stable_ticks;
    else { data.stable_ticks ??= 1; if (mode === 'await' && !data.stop_when) data.timeout_s ??= 5; }
    return change(text => updateNode(text, graph.id, node.id, data));
  };
  const memberSlot = node.kind === 'sequence' ? 'children' : null;
  const members = memberSlot && Array.isArray(node.data[memberSlot]) ? node.data[memberSlot] as string[] : [];
  const reorder = (index: number, delta: number) => {
    const next = [...members];
    [next[index], next[index + delta]] = [next[index + delta], next[index]];
    field(memberSlot!, next);
  };
  const apply = () => {
    try {
      if (conflict) throw new Error('YAML 中的节点已改变。当前输入已保留，请先放弃未应用参数并重新载入。');
      const data = parseNodeAttributes(fields);
      if (change(text => updateNode(text, graph.id, node.id, data))) {
        discardDraft(key); notice('节点参数已应用到 YAML 草稿，尚未保存');
      }
    } catch (error) { notice(String(error)); }
  };
  return <aside className="inspector" hidden={hidden}><div className="section-heading">节点属性 <code>{node.kind}</code></div>{pendingList}
    <div className="inspector-content"><h2>{node.title || node.id}</h2><code className="muted">{node.id}</code><p>{KIND_INFO[node.kind]?.description}</p>
      {draft && <p className="hint">有尚未应用的节点参数。快捷属性暂不可修改，请先应用或明确放弃输入。</p>}
      <fieldset disabled={Boolean(draft)} style={{ border: 0, padding: 0, margin: 0, minWidth: 0 }}>
      <label>显示名称<input aria-label="节点显示名称" value={node.title || ''} onChange={event => change(text => updateNode(text, graph.id, node.id, { ...node.data, title: event.target.value }))} /></label>
      {graph.schema === 'mission-blueprint/3' && node.kind === 'join' && <JoinFields key={`join:${graph.id}:${node.id}`} graph={graph} node={node} field={field} change={change} />}
      {node.kind === 'switch' && <label>条件匹配<select aria-label="条件匹配" value={String(node.data.match)} onChange={event => field('match', event.target.value)}><option value="first">按顺序选择首个匹配</option><option value="all">分发所有匹配出口</option></select></label>}
      {node.kind === 'evaluation' && <label>检测模式<select aria-label="检测模式" value={String(node.data.mode ?? 'check')} onChange={event => evaluationMode(event.target.value)}><option value="measure">measure · 读取测量</option><option value="check">check · 单次判断</option><option value="await">await · 等待达标</option><option value="maintain">maintain · 持续监视</option></select></label>}
      {memberSlot && <div className="member-list" aria-label="容器成员顺序"><p>{memberSlot === 'children' ? '执行顺序' : '分支顺序（并发执行）'}</p>{members.map((member, index) => <div key={`${index}:${member}`}><code>{index + 1}. {member}</code><button aria-label={`上移 ${member}`} disabled={index === 0} onClick={() => reorder(index, -1)}>↑</button><button aria-label={`下移 ${member}`} disabled={index === members.length - 1} onClick={() => reorder(index, 1)}>↓</button></div>)}</div>}
      {node.kind === 'subgraph' && <label>调用子图<select aria-label="调用子图" value={String(node.data.graph ?? '')} onChange={event => field('graph', event.target.value)}>{!graphs.some(item => item.id !== 'root' && item.name === node.data.graph) && <option value={String(node.data.graph ?? '')}>未定义：{String(node.data.graph ?? '')}</option>}{graphs.filter(item => item.id !== 'root').map(item => <option key={item.id} value={item.name}>{item.name}</option>)}</select></label>}
      {node.kind === 'checkpoint' && <label>检查点操作<select aria-label="检查点操作" value={String(node.data.operation)} onChange={event => {
        const data: Record<string, unknown> = { ...node.data, operation: event.target.value };
        if (event.target.value === 'restore') data.max_restores ??= 3;
        else { delete data.max_restores; const next = { ...(data.next as Record<string, unknown> | undefined) }; delete next.exhausted; data.next = next; }
        change(text => updateNode(text, graph.id, node.id, data));
      }}><option value="save">保存</option><option value="restore">恢复</option></select></label>}
      {textFields.map(key => typeof node.data[key] === 'string' && <label key={key}>{key}<input aria-label={`参数 ${key}`} value={String(node.data[key])} onChange={event => field(key, event.target.value)} /></label>)}
      {numberFields.map(key => <label key={key}>{key}<input type="number" step={key === 'timeout_s' ? 'any' : 1} min={key === 'timeout_s' ? '0.001' : 1} aria-label={`参数 ${key}`} value={String(node.data[key])} onChange={event => { if (event.target.value !== '' && Number.isFinite(event.target.valueAsNumber)) field(key, event.target.valueAsNumber); }} /></label>)}
      {typeof node.data.condition === 'boolean' && <label>条件（常量）<select aria-label="条件常量" value={String(node.data.condition)} onChange={event => field('condition', event.target.value === 'true')}><option value="true">true</option><option value="false">false</option></select></label>}
      <div className="inline-actions"><button onClick={() => change(text => setEntry(text, graph.id, node.id))} disabled={graph.entry === node.id}>{graph.entry === node.id ? '当前入口' : '设为入口'}</button><button className="danger subtle" onClick={() => change(text => removeNode(text, graph.id, node.id))}>删除节点</button></div>
      {graph.schema === 'mission-blueprint/3' && <><UnifiedConnections key={`edges:${graph.id}:${node.id}`} graph={graph} node={node} change={change} /><LifecycleFields graph={graph} node={node} update={data => change(text => updateNode(text, graph.id, node.id, data))} /></>}
      </fieldset>
      <label>节点 YAML<textarea className="code-input properties-code" spellCheck={false} aria-label="节点 YAML" value={fields} onChange={event => editDraft(graph.id, node.id, nodeFields.text, event.target.value)} /></label>
      {fieldsError && <p className="error-text" role="alert">{fieldsError}；可在完整 YAML 中修复此节点。</p>}
      {conflict && <p className="error-text" role="alert">YAML 中的节点已改变。当前输入已保留，请先比较并重新载入。</p>}
      <button className="primary full" onClick={apply} disabled={Boolean(fieldsError) || conflict}>应用节点参数</button>
      {draft && <button onClick={() => discardDraft(key)}>放弃未应用参数并重新载入</button>}
      <p className="hint">Action 和 Motion 使用现有配置格式。修改后点击“校验”检查类型、引用、资源声明与有界控制流。</p>
    </div></aside>;
}

function bootstrapToken() {
  const params = new URLSearchParams(window.location.hash.slice(1));
  const token = params.get('token') ?? '';
  if (token) { window.history.replaceState(null, '', window.location.pathname); sessionStorage.setItem('mission.editor.token', token); }
  return token || sessionStorage.getItem('mission.editor.token') || '';
}

export function App() {
  const [token, setToken] = useState(bootstrapToken);
  const [tokenDraft, setTokenDraft] = useState('');
  const [history, setHistory] = useState({ past: [] as string[], text: INITIAL_DOCUMENT, future: [] as string[] });
  const { text } = history;
  const textRef = useRef(text); textRef.current = text;
  const [savedText, setSavedText] = useState<string | null>(null);
  const [path, setPath] = useState('mission.yaml');
  const [activePath, setActivePath] = useState<string | null>(null);
  const [etag, setEtag] = useState<string | null>(null);
  const [layout, setLayout] = useState<Layout>(EMPTY_LAYOUT);
  const [layoutEtag, setLayoutEtag] = useState<string | null>(null);
  const [layoutSaved, setLayoutSaved] = useState(JSON.stringify(EMPTY_LAYOUT));
  const [layoutBlocked, setLayoutBlocked] = useState(false);
  const [scope, setScope] = useState('root');
  const [selected, setSelected] = useState<string | null>(null);
  const [tab, setTab] = useState<'canvas' | 'yaml' | 'evaluation' | 'report'>('canvas');
  const [runtime, setRuntime] = useState(false);
  const [observation, setObservation] = useState<{ snapshot: RuntimeSnapshot | null; connected: boolean }>({ snapshot: null, connected: false });
  const observe = useCallback((snapshot: RuntimeSnapshot | null, connected: boolean) => setObservation(previous => previous.snapshot === snapshot && previous.connected === connected ? previous : { snapshot, connected }), []);
  const [evaluationDirty, setEvaluationDirty] = useState(false);
  const [nodeDrafts, setNodeDrafts] = useState(() => new Map<string, NodeDraft>());
  const nodeDraftsRef = useRef(nodeDrafts); nodeDraftsRef.current = nodeDrafts;
  const [documentEpoch, setDocumentEpoch] = useState(0);
  const [validation, setValidation] = useState<{ text: string; result: Validation } | null>(null);
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState('本地新草稿 · 从左侧添加节点，或打开已有 YAML');
  const [conflict, setConflict] = useState<SavedDocument | null>(null);
  const [mergeText, setMergeText] = useState('');
  const [search, setSearch] = useState('');
  const [newGraphName, setNewGraphName] = useState<string | null>(null);
  const [graphError, setGraphError] = useState('');
  const dirty = text !== savedText;
  const nodeDirty = nodeDrafts.size > 0;
  const layoutDirty = JSON.stringify(layout) !== layoutSaved;
  const parsed = useMemo(() => parseBlueprint(text), [text]);
  const runtimeGraph = useMemo(() => createRuntimeGraphIndex(parsed.graphs), [parsed.graphs]);
  const graph = parsed.graphs.find(item => item.id === scope) ?? parsed.graphs[0];
  const activeSelection = graph?.id === scope ? selected : null;
  const node = graph?.nodes.find(item => item.id === activeSelection);
  const currentValidation = validation?.text === text && !evaluationDirty && !nodeDirty ? validation.result : null;
  const runtimeStates = useMemo(() => {
    const snapshot = observation.snapshot;
    const result: Record<string, string> = {};
    if (!snapshot || !graph || snapshot.identity.blueprint_digest !== currentValidation?.blueprint_digest || snapshot.offset !== 0 || snapshot.has_more) return result;
    for (const authored of graph.nodes) {
      const key = runtimeGraph.nodeKey(graph, authored.id);
      const instances = snapshot.nodes.filter(item => item.node_key === key);
      const active = instances.filter(item => !['succeeded', 'failed', 'cancelled'].includes(item.state));
      if (active.length > 1) result[authored.id] = `${active.length} 个活动实例`;
      else if (active.length === 1) result[authored.id] = active[0].state;
      else if (instances.length) result[authored.id] = instances.at(-1)!.state;
    }
    return result;
  }, [observation.snapshot, graph, runtimeGraph, currentValidation?.blueprint_digest]);
  const commit = useCallback((next: string) => setHistory(current => next === current.text ? current : { past: [...current.past.slice(-79), current.text], text: next, future: [] }), []);
  const change = useCallback((fn: (text: string) => string) => { try { commit(fn(textRef.current)); return true; } catch (error) { setMessage(String(error)); return false; } }, [commit]);
  const discardNodeDraft = useCallback((key: string) => {
    const next = new Map(nodeDraftsRef.current); next.delete(key);
    nodeDraftsRef.current = next; setNodeDrafts(next);
  }, []);
  const editNodeDraft = useCallback((graphId: string, nodeId: string, base: string, value: string) => {
    const key = draftKey(graphId, nodeId);
    const next = new Map(nodeDraftsRef.current);
    if (value === base) next.delete(key);
    else next.set(key, { graphId, nodeId, base: next.get(key)?.base ?? base, text: value });
    let bytes = 0;
    const encoder = new TextEncoder();
    for (const draft of next.values()) {
      bytes += encoder.encode(draft.graphId).byteLength + encoder.encode(draft.nodeId).byteLength
        + encoder.encode(draft.base).byteLength + encoder.encode(draft.text).byteLength;
      if (bytes > NODE_DRAFT_BYTES) {
        setMessage('节点参数草稿总量超过 8 MiB，已保留之前的输入。请先应用或放弃其他节点草稿。'); return;
      }
    }
    nodeDraftsRef.current = next; setNodeDrafts(next);
  }, []);
  const focusNodeDraft = (draft: NodeDraft) => {
    const target = parsed.graphs.find(item => item.id === draft.graphId);
    if (target) setScope(target.id);
    setSelected(target ? draft.nodeId : null); setTab('canvas');
  };
  const hasPendingNodes = (action: string) => {
    const first = nodeDraftsRef.current.values().next().value;
    if (!first) return false;
    focusNodeDraft(first); setMessage(`有未应用的节点参数，请先应用或明确放弃，再${action}。`); return true;
  };
  const undo = () => setHistory(current => current.past.length ? { past: current.past.slice(0, -1), text: current.past.at(-1)!, future: [current.text, ...current.future] } : current);
  const redo = () => setHistory(current => current.future.length ? { past: [...current.past, current.text], text: current.future[0], future: current.future.slice(1) } : current);
  useEffect(() => {
    const warn = (event: BeforeUnloadEvent) => { if (dirty || layoutDirty || evaluationDirty || nodeDraftsRef.current.size) { event.preventDefault(); event.returnValue = ''; } };
    window.addEventListener('beforeunload', warn); return () => window.removeEventListener('beforeunload', warn);
  }, [dirty, layoutDirty, evaluationDirty]);
  const open = async () => {
    if ((dirty && (savedText !== null || text !== INITIAL_DOCUMENT) || layoutDirty || evaluationDirty || nodeDraftsRef.current.size) && !window.confirm('当前修改尚未保存，打开文件会替换草稿（包括未应用的节点参数）。继续？')) return;
    setBusy(true);
    try {
      const file = await readDocument(token, path);
      let nextLayout = EMPTY_LAYOUT;
      let nextLayoutEtag: string | null = null;
      let layoutWarning = '';
      try { const item = await readDocument(token, path, true); nextLayoutEtag = item.etag; nextLayout = parseLayout(item.text); }
      catch (error) { if (!(error instanceof BridgeError && error.status === 404)) layoutWarning = `；布局读取失败，已禁用布局保存：${String(error)}`; }
      setHistory({ past: [], text: file.text, future: [] }); setSavedText(file.text); setEtag(file.etag); setActivePath(path);
      setDocumentEpoch(value => value + 1); setEvaluationDirty(false);
      nodeDraftsRef.current = new Map(); setNodeDrafts(nodeDraftsRef.current);
      if (tab === 'report') setTab('canvas');
      setLayout(nextLayout); setLayoutSaved(JSON.stringify(nextLayout)); setLayoutEtag(nextLayoutEtag); setLayoutBlocked(Boolean(layoutWarning)); setSelected(null); setScope('root'); setValidation(null); setConflict(null);
      setMessage(`已打开 ${file.path}${layoutWarning}`);
    } catch (error) { setMessage(String(error)); }
    finally { setBusy(false); }
  };
  const save = async () => {
    if (evaluationDirty) { setMessage('请先应用评测配置或重新载入，再保存 YAML。'); setTab('evaluation'); return; }
    if (hasPendingNodes('保存 YAML')) return;
    setBusy(true);
    const captured = text;
    const destination = path;
    try {
      const file = await saveDocument(token, destination, captured, destination === activePath ? etag : null);
      setSavedText(captured); setEtag(file.etag); setActivePath(destination); setMessage(`YAML 已保存 · ${file.path}`);
      if (!layoutBlocked && (layoutDirty || destination !== activePath)) {
        try {
          const layoutText = JSON.stringify(layout);
          const saved = await saveDocument(token, destination, layoutText, destination === activePath ? layoutEtag : null, true);
          setLayoutEtag(saved.etag); setLayoutSaved(layoutText);
        } catch (error) { setLayoutBlocked(true); setMessage(`YAML 已保存，布局保存失败：${String(error)}。重新打开文件可载入服务器布局。`); }
      }
    } catch (error) {
      setMessage(String(error));
      if (error instanceof BridgeError && error.code === 'DOCUMENT_CHANGED') {
        try { setConflict(await readDocument(token, destination)); setMergeText(captured); } catch (readError) { setMessage(`保存冲突；读取服务器版本失败：${String(readError)}`); }
      }
    } finally { setBusy(false); }
  };
  const validate = async () => {
    if (evaluationDirty) { setMessage('请先应用评测配置或重新载入，再校验。'); setTab('evaluation'); return; }
    if (hasPendingNodes('校验')) return;
    setBusy(true);
    try { const result = await validateDocument(token, text, ''); setValidation({ text, result }); setMessage(result.valid ? `离线校验通过 · ${result.node_count} 个节点 · ${result.metric_count} 个评测指标` : '校验发现问题，点击诊断定位节点'); }
    catch (error) { setMessage(String(error)); }
    finally { setBusy(false); }
  };
  const add = (kind: string) => {
    if (!graph) { setMessage('请先修复 YAML，或打开一个有效蓝图结构。'); return; }
    let id = kind; let number = 2;
    while (graph.nodes.some(item => item.id === id)) id = `${kind}_${number++}`;
    change(source => addNode(source, graph.id, id, kind)); setSelected(id); setTab('canvas');
  };
  const createGraph = () => {
    if (newGraphName === null) return;
    try {
      commit(addSubgraph(textRef.current, newGraphName));
      setScope(newGraphName === 'root' ? 'subgraph:root' : newGraphName); setSelected(null); setTab('canvas');
      setNewGraphName(null); setGraphError(''); setMessage('子图已加入 YAML 草稿，可添加节点并从主图调用');
    } catch (error) { setGraphError(String(error)); }
  };
  const deleteGraph = () => {
    if (!graph || graph.id === 'root') return;
    try { commit(removeSubgraph(textRef.current, graph.id)); setScope('root'); setSelected(null); setMessage('子图已删除，可撤销恢复'); }
    catch (error) { setMessage(String(error)); }
  };
  const move = (next: Record<string, { x: number; y: number }>) => { if (graph) setLayout(current => ({ ...current, graphs: { ...current.graphs, [graph.id]: { positions: next } } })); };
  const newV2 = () => {
    if ((text !== INITIAL_DOCUMENT || nodeDirty || evaluationDirty) && !window.confirm('新建蓝图会替换当前文档草稿；完整文档可撤销恢复。尚未应用的节点和评测输入请先应用或放弃。')) return;
    if (nodeDirty || evaluationDirty) { setMessage('请先应用或放弃未应用的节点与评测参数，再新建蓝图'); return; }
    commit(INITIAL_DOCUMENT); setScope('root'); setSelected(null); setTab('canvas'); setMessage('已新建蓝图 草稿；保存到新路径可保留原文件');
  };
  const paletteKinds = Object.entries(KIND_INFO).filter(([kind]) => graph?.schema === 'mission-blueprint/3' || !['join', 'evaluation'].includes(kind));
  const status = currentValidation ? currentValidation.valid ? '校验通过' : '校验未通过' : '待校验';

  if (!token) return <div className="login"><div className="brand-icon">M</div><h1>Mission 蓝图编辑器</h1><p>请使用本地桥接服务输出的完整地址打开，或输入该服务的访问 token。</p><form onSubmit={event => { event.preventDefault(); sessionStorage.setItem('mission.editor.token', tokenDraft); setToken(tokenDraft); }}><input type="password" aria-label="访问 token" value={tokenDraft} onChange={event => setTokenDraft(event.target.value)} autoComplete="off" required /><button className="primary" type="submit">连接本地服务</button></form></div>;

  return <div className="app-shell">
    <header className="topbar"><div className="brand"><span className="brand-icon">M</span><div>MISSION <span>蓝图编辑器</span></div></div><div className="project-title">{graph?.name || 'YAML 草稿'}<span className={dirty || evaluationDirty || nodeDirty ? 'unsaved-dot' : 'saved-dot'} title={dirty || evaluationDirty || nodeDirty ? '未保存' : '已保存'} /></div><div className="toolbar"><button onClick={undo} disabled={!history.past.length || busy || tab === 'report'} title="撤销">↶</button><button onClick={redo} disabled={!history.future.length || busy || tab === 'report'} title="重做">↷</button><span className="divider" /><button onClick={validate} disabled={busy || tab === 'report'}>✓ 校验</button><button className="primary" onClick={save} disabled={busy || tab === 'report'}>保存 YAML</button><button className={runtime ? 'active' : ''} onClick={() => { if (tab === 'report') { setTab('canvas'); setRuntime(true); } else setRuntime(value => !value); }}>◎ 运行调试</button></div></header>
    <div className="filebar"><span className="file-icon">YAML</span><input aria-label="工作区相对路径" value={path} onChange={event => setPath(event.target.value)} disabled={busy} /><button onClick={open} disabled={busy}>打开</button><span className="file-state">{activePath === path ? '已打开文件' : '新建 / 另存路径'}{dirty ? ' · 有未保存修改' : ''}{nodeDirty ? ` · ${nodeDrafts.size} 个节点参数未应用` : ''}{layoutDirty ? ' · 布局未保存' : ''}</span><span className={`validation-pill ${currentValidation?.valid ? 'valid' : ''}`}>{status}</span></div>
    <main className="workspace" inert={busy}><aside className="palette" inert={tab === 'report'}><div className="section-heading">节点库 <span>{paletteKinds.length}</span></div><input className="palette-search" aria-label="搜索节点" placeholder="搜索节点…" value={search} onChange={event => setSearch(event.target.value)} />
      {(['control', 'motion', 'evaluation', 'terminal'] as const).map(category => <section key={category}><h3>{{ control: '控制流', motion: '执行', evaluation: '评测', terminal: '结束' }[category]}</h3>{paletteKinds.filter(([kind, info]) => (info.category === category || category === 'terminal' && info.category === 'failure') && `${kind} ${info.label}`.toLowerCase().includes(search.toLowerCase())).map(([kind, info]) => <button className={`palette-item ${info.category}`} key={kind} onClick={() => add(kind)} disabled={busy} title={info.description}><span>{info.symbol}</span><div>{info.label}<small>{kind}</small></div><b>+</b></button>)}</section>)}
      <button onClick={newV2} disabled={busy}>新建蓝图</button><p className="palette-note">从节点端口拖动以连接。<br />布局独立保存，不改变执行定义。</p></aside>
      <section className="center-pane"><nav className="canvas-tabs"><div inert={tab === 'report'}>{parsed.graphs.map(item => <button key={item.id} className={graph?.id === item.id ? 'selected' : ''} onClick={() => { setScope(item.id); setSelected(null); }}>{item.id === 'root' ? '主蓝图' : item.name}</button>)}<button onClick={() => { setNewGraphName(''); setGraphError(''); }} disabled={!graph}>＋ 子图</button></div><div className="view-switch"><button className={tab === 'canvas' ? 'selected' : ''} onClick={() => setTab('canvas')}>画布</button><button className={tab === 'yaml' ? 'selected' : ''} onClick={() => setTab('yaml')}>YAML</button><button className={tab === 'evaluation' ? 'selected' : ''} onClick={() => setTab('evaluation')}>评测配置</button><button className={tab === 'report' ? 'selected' : ''} onClick={() => setTab('report')}>历史报告</button></div></nav>
        <div className="editor-area">{tab === 'canvas' ? graph ? <><div className="canvas-info"><span>{graph.nodes.length} 节点</span><span>{graph.edges.length} 连线</span>{Object.keys(runtimeStates).length > 0 && <span>{observation.connected ? "运行状态" : "最后快照"} · v{observation.snapshot?.revision}</span>}<button onClick={() => move(positions(graph))} disabled={busy}>整理布局</button>{graph.id !== 'root' && <button className="danger" onClick={deleteGraph}>删除子图</button>}</div><ReactFlowProvider key={`${activePath}:${graph.id}`}><Canvas graph={graph} layout={layout} selected={activeSelection} select={id => { setScope(graph.id); setSelected(id); }} change={change} move={move} notice={setMessage} runtimeStates={runtimeStates} live={observation.connected} /></ReactFlowProvider></> : <div className="canvas-empty"><h2>YAML 需要修复</h2><p>{parsed.error}</p><button onClick={() => setTab('yaml')}>编辑 YAML</button></div> : tab === 'yaml' ? <div className="source-pane"><div className="source-caption">完整文件 · 注释与外层配置保留{parsed.error && <span className="error-text">{parsed.error}</span>}</div><textarea aria-label="完整 YAML" className="code-input source-code" spellCheck={false} value={text} onChange={event => commit(event.target.value)} disabled={busy} /></div> : null}<div hidden={tab !== 'evaluation'}><EvaluationEditor key={documentEpoch} text={text} commit={commit} notice={setMessage} onDirty={setEvaluationDirty} /></div><div className="report-view" hidden={tab !== 'report'}><ReportPanel /></div></div>
        {tab !== 'report' && currentValidation && !currentValidation.valid && <div className="diagnostics" role="alert">{currentValidation.diagnostics.map((diagnostic, index) => <button key={index} onClick={() => { const match = diagnostic.path.match(/\.nodes\.([^.[\]]+)/); if (match) { const targetGraph = parsed.graphs.find(item => diagnostic.path.includes(`.subgraphs.${item.name}.`) || item.id === 'root' && !diagnostic.path.includes('.subgraphs.')); if (targetGraph) setScope(targetGraph.id); setSelected(match[1]); setTab('canvas'); } else setTab('yaml'); }}><strong>{diagnostic.code}</strong><code>{diagnostic.path}</code><span>{diagnostic.message}</span></button>)}</div>}
        <div hidden={!runtime || tab === 'report'}><RuntimePanel token={token} suspended={tab === 'report'} onObservation={observe} blueprintDigest={currentValidation?.blueprint_digest ?? undefined} selectedNodeKey={activeSelection && graph ? runtimeGraph.nodeKey(graph, activeSelection) : undefined} /></div>
      </section><Inspector hidden={tab === 'report'} node={node} graph={graph} graphs={parsed.graphs} change={change} notice={setMessage}
        drafts={nodeDrafts} editDraft={editNodeDraft} discardDraft={discardNodeDraft} focusDraft={focusNodeDraft} />
    </main><footer className="statusbar"><span className={busy ? 'status-dot working' : 'status-dot'} /><span role="status">{busy ? '处理中…' : message}</span><span className="status-end">{graph?.schema ?? 'YAML'} · {currentValidation?.blueprint_digest?.slice(0, 10) ?? '草稿'} · 离线校验不代表物理验收</span></footer>
    {newGraphName !== null && <div className="modal-backdrop"><form className="conflict-dialog subgraph-dialog" role="dialog" aria-modal="true" aria-label="新建子图" onSubmit={event => { event.preventDefault(); createGraph(); }}><h2>新建子图</h2><p>子图可由多个调用节点复用。输入与输出沿用蓝图的类型化配置。</p><label>子图名称<input aria-label="子图名称" autoFocus required value={newGraphName} onChange={event => setNewGraphName(event.target.value)} /></label>{graphError && <p className="error-text" role="alert">{graphError}</p>}<div className="inline-actions"><button type="button" onClick={() => setNewGraphName(null)}>取消</button><button className="primary" type="submit">创建子图</button></div></form></div>}
    {conflict && <div className="modal-backdrop"><section className="conflict-dialog" role="dialog" aria-modal="true" aria-label="保存冲突"><h2>文件已在外部修改</h2><p>本地草稿已保留。比较两份内容后，将合并结果设为草稿，再点击保存。</p><div className="conflict-columns"><label>服务器当前版本<textarea className="code-input" value={conflict.text} readOnly /></label><label>待合并草稿<textarea className="code-input" value={mergeText} onChange={event => setMergeText(event.target.value)} /></label></div><div className="inline-actions"><button onClick={() => setConflict(null)}>继续编辑，稍后处理</button><button onClick={() => { commit(conflict.text); setSavedText(conflict.text); setEtag(conflict.etag); setActivePath(conflict.path); setPath(conflict.path); setConflict(null); }}>采用服务器版本</button><button className="primary" onClick={() => { commit(mergeText); setSavedText(conflict.text); setEtag(conflict.etag); setActivePath(conflict.path); setPath(conflict.path); setConflict(null); setMessage('合并结果已设为草稿，尚未保存'); }}>使用合并草稿</button></div></section></div>}
  </div>;
}
