import { useEffect, useMemo, useState } from 'react';
import { formatAttributes, parseNodeAttributes, readEvaluation, updateEvaluation } from './model/blueprint';

export function EvaluationEditor({ text, commit, notice, onDirty }: {
  text: string; commit: (text: string) => void; notice: (message: string) => void; onDirty: (dirty: boolean) => void;
}) {
  const source = useMemo(() => {
    try {
      const value = readEvaluation(text);
      return { value: value ? formatAttributes(value) : '', error: '' };
    } catch (error) { return { value: '', error: String(error) }; }
  }, [text]);
  const [base, setBase] = useState(source.value);
  const [draft, setDraft] = useState(source.value);
  const dirty = draft !== base;
  const conflict = dirty && source.value !== base;
  useEffect(() => { onDirty(dirty); }, [dirty, onDirty]);
  useEffect(() => {
    if (!dirty && source.value !== base) { setBase(source.value); setDraft(source.value); }
  }, [source.value, base, dirty]);
  const reload = () => { setBase(source.value); setDraft(source.value); onDirty(false); };
  const apply = (remove = false) => {
    try {
      if (conflict) throw new Error('文档中的评测已改变，请先重新载入评测配置。');
      const value = remove ? null : parseNodeAttributes(draft);
      const next = updateEvaluation(text, value);
      const formatted = value ? formatAttributes(value) : '';
      setBase(formatted); setDraft(formatted); onDirty(false);
      commit(next);
      notice(remove ? '评测配置已从 YAML 草稿移除，尚未保存' : '评测配置已应用到 YAML 草稿，尚未保存');
    } catch (error) { notice(String(error)); }
  };
  return <div className="evaluation-editor">
    <h2>独立 Evaluation 指标目录</h2>
    <p>指标与 Action/Motion 分开定义，Evaluation 节点引用指标并选择检测模式。mission-evaluation/2 的 report 可选；省略时只提供检测目录，不生成最终评分。</p>
    <p>评测配置与蓝图保存在同一份 YAML。独立蓝图首次添加评测时，会包装成含 <code>behavior.task</code> 和 <code>evaluation</code> 的 Scenario；可通过撤销恢复。</p>
    {source.error && <p className="error-text" role="alert">{source.error}</p>}
    {conflict && <p className="error-text" role="alert">YAML 中的评测已改变。当前输入已保留，请重新载入后再编辑。</p>}
    <label>mission-evaluation/1 或 /2 配置<textarea aria-label="评测配置 YAML" className="code-input" value={draft} spellCheck={false} onChange={event => setDraft(event.target.value)} placeholder={'schema: mission-evaluation/2\nmetrics:\n  placement:\n    kind: position_error\n    entity_id: objects.payload\n    target: [0.5, 0.0, 0.2]\n    tolerance: 0.02\n    score: {kind: linear, full_at: 0.0, zero_at: 0.10}\n# report 可选；省略时不生成最终评分\n'} /></label>
    <div className="inline-actions">
      <button className="primary" onClick={() => apply()} disabled={conflict || !draft.trim()}>应用评测配置</button>
      <button onClick={reload} disabled={!dirty}>重新载入评测配置</button>
      <button className="danger subtle" onClick={() => apply(true)} disabled={conflict || !(source.value || source.error)}>移除评测配置</button>
    </div>
    <p className="hint">{dirty ? '有尚未应用的评测输入。请先应用或重新载入，再校验和保存。' : '应用后使用顶部“校验”和“保存 YAML”。场景实体及关节身份需由运行环境确认。'}</p>
  </div>;
}
