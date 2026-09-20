import { useState } from 'react';
import { addJoinForFork, connectNodes, controlPorts, removeEdge, setJoinMode } from './model/blueprint';
import type { GraphView, NodeView } from './model/blueprint';

type Change = (fn: (text: string) => string) => boolean;

export function UnifiedConnections({ graph, node, change }: { graph: GraphView; node: NodeView; change: Change }) {
  const ports = controlPorts(node);
  const [port, setPort] = useState(ports[0] ?? 'failure');
  const [target, setTarget] = useState('');
  const [input, setInput] = useState('');
  const targetNode = graph.nodes.find(item => item.id === target);
  const inputs = targetNode?.kind === 'join' && Array.isArray(targetNode.data.inputs) ? targetNode.data.inputs as string[] : [];
  const outgoing = graph.edges.filter(edge => edge.source === node.id && edge.explicit);
  return <section className="unified-fields" aria-label="具名出口连线">
    <h3>具名出口连线</h3>
    <p className="hint">同一出口连接多条线会并行激活；失败出口只在此节点失败时触发。</p>
    {outgoing.map(edge => <div className="inline-actions" key={edge.id}><code>{edge.slot} → {edge.target}{edge.input ? ` [${edge.input}]` : ''}</code><button aria-label={`删除连线 ${edge.id}`} onClick={() => change(text => removeEdge(text, graph.id, edge))}>移除</button></div>)}
    <label>出口<select aria-label="连接出口" value={port} onChange={event => setPort(event.target.value)}>{ports.map(value => <option key={value} value={value}>{value}</option>)}</select></label>
    <label>后继节点<select aria-label="连接目标" value={target} onChange={event => { setTarget(event.target.value); setInput(''); }}><option value="">选择节点</option>{graph.nodes.filter(item => item.id !== node.id).map(item => <option key={item.id} value={item.id}>{item.id} · {item.kind}</option>)}</select></label>
    {targetNode?.kind === 'join' && <label>分支完成槽<select aria-label="连接输入槽" value={input} onChange={event => setInput(event.target.value)}><option value="">选择输入槽</option>{inputs.map(id => <option key={id} value={id}>{id}</option>)}</select></label>}
    <button disabled={!target || targetNode?.kind === 'join' && !input} onClick={() => change(text => connectNodes(text, graph.id, node.id, target, port, input || undefined))}>添加连线</button>
    {outgoing.filter(edge => edge.slot === port).length >= 2 && <div className="inline-actions"><button onClick={() => change(text => addJoinForFork(text, graph.id, node.id, port, 'and'))}>添加 AND 汇合</button><button onClick={() => change(text => addJoinForFork(text, graph.id, node.id, port, 'or'))}>添加 OR 汇合</button><button onClick={() => change(text => addJoinForFork(text, graph.id, node.id, port, 'choice'))}>添加候选择一</button></div>}
  </section>;
}

export function JoinFields({ graph, node, field, change }: { graph: GraphView; node: NodeView; field: (key: string, value: unknown) => boolean; change: Change }) {
  const [slot, setSlot] = useState('');
  const fork = node.data.fork as { node?: string; port?: string } | undefined;
  const inputs = Array.isArray(node.data.inputs) ? node.data.inputs as string[] : [];
  const forks = graph.nodes.flatMap(candidate => controlPorts(candidate).filter(port => graph.edges.filter(edge => edge.explicit && edge.source === candidate.id && edge.slot === port).length >= 2).map(port => ({ node: candidate.id, port })));
  const selected = JSON.stringify(fork ?? { node: '', port: 'success' });
  const incoming = graph.edges.filter(edge => edge.explicit && edge.target === node.id);
  return <section className="unified-fields" aria-label="汇合归属">
    <label>汇合规则<select aria-label="汇合规则" value={String(node.data.mode ?? 'and')} onChange={event => change(text => setJoinMode(text, graph.id, node.id, event.target.value))}><option value="and">AND · 所有分支成功</option><option value="or">OR · 任一分支成功</option><option value="all_settled">等待所有分支结束</option><option value="choice">候选择一 · 提前锁定一路</option></select></label>
    <label>分叉来源<select aria-label="汇合分叉来源" value={selected} onChange={event => field('fork', JSON.parse(event.target.value))}>{!forks.some(item => JSON.stringify(item) === selected) && <option value={selected}>{fork?.node || '未选择'} · {fork?.port ?? 'success'}</option>}{forks.map(item => <option key={JSON.stringify(item)} value={JSON.stringify(item)}>{item.node} · {item.port}</option>)}</select></label>
    <p className="hint">每个输入槽对应一路分支。直接成功和互斥恢复路径可以进入同一槽。</p>
    {inputs.map(id => <div className="inline-actions" key={id}><code>{id}</code><button disabled={incoming.some(edge => edge.input === id)} onClick={() => field('inputs', inputs.filter(item => item !== id))} aria-label={`删除输入槽 ${id}`}>移除槽</button></div>)}
    <label>新输入槽<input aria-label="新输入槽" value={slot} onChange={event => setSlot(event.target.value)} /></label><button disabled={!/^[A-Za-z_][A-Za-z0-9_-]{0,127}$/.test(slot) || inputs.includes(slot)} onClick={() => { if (field('inputs', [...inputs, slot])) setSlot(''); }}>添加输入槽</button>
    {incoming.map(edge => <div className="inline-actions" key={edge.id}><code>{edge.source}.{edge.slot} → {edge.input}</code><button aria-label={`删除汇合连线 ${edge.id}`} onClick={() => change(text => removeEdge(text, graph.id, edge))}>移除线</button></div>)}
    <p className="hint">OR 等待一路完成。候选择一由入口反馈节点成功完成后确认一路，先取消并排空其他候选，再继续选中路径；选中后失败不会改选。节点自行决定放行条件。</p>
  </section>;
}

export function LifecycleFields({ graph, node, update }: { graph: GraphView; node: NodeView; update: (data: Record<string, unknown>) => boolean }) {
  const stop = node.data.stop_when as { node?: string; boundary?: string } | undefined;
  const after = Array.isArray(node.data.after) ? node.data.after as string[] : [];
  const ready = Array.isArray(node.data.ready_after) ? node.data.ready_after as string[] : [];
  const candidates = graph.nodes.filter(item => item.id !== node.id);
  const remove = (key: string) => { const next = { ...node.data }; delete next[key]; update(next); };
  return <details className="unified-fields"><summary>启动与截止关系</summary>
    <p className="hint">这些是独立的生命周期约束；普通成功连线和 AND 不会隐含截止规则。逻辑结束边界不等于最后一个物理 tick。</p>
    <label className="checkbox-label"><input type="checkbox" aria-label="向前反馈选路结果" checked={node.data.feedback === true} onChange={event => event.target.checked ? update({ ...node.data, feedback: true }) : remove('feedback')} />反馈节点：成功完成后向所属选择分叉确认此路</label>
    <p className="hint">普通节点完成后直接沿 next 转发；只有候选确认节点需要反馈。</p>
    <p>等待以下节点成功后执行（完成事实可供多个节点复用）：</p>{candidates.map(item => <label className="checkbox-label" key={`after:${item.id}`}><input type="checkbox" aria-label={`等待完成 ${item.id}`} checked={after.includes(item.id)} onChange={event => { const next = event.target.checked ? [...after, item.id] : after.filter(id => id !== item.id); next.length ? update({ ...node.data, after: next }) : remove('after'); }} />{item.id}</label>)}
    <label>截止节点<select aria-label="截止节点" value={stop?.node ?? ''} onChange={event => event.target.value ? update({ ...node.data, stop_when: { node: event.target.value, event: 'settled', boundary: 'logical_completion' } }) : remove('stop_when')}><option value="">未绑定</option>{stop?.node && !candidates.some(item => item.id === stop.node) && <option value={stop.node}>{stop.node}（未定义）</option>}{candidates.map(item => <option key={item.id} value={item.id}>{item.id}</option>)}</select></label>
    {stop && <p>事件：settled · 边界：<code>{stop.boundary}</code></p>}
    <p>派发前等待以下检测器就绪：</p>{candidates.filter(item => item.kind === 'evaluation' || ready.includes(item.id)).map(item => <label className="checkbox-label" key={item.id}><input type="checkbox" aria-label={`等待就绪 ${item.id}`} checked={ready.includes(item.id)} onChange={event => { const next = event.target.checked ? [...ready, item.id] : ready.filter(id => id !== item.id); next.length ? update({ ...node.data, ready_after: next }) : remove('ready_after'); }} />{item.id}</label>)}
  </details>;
}
