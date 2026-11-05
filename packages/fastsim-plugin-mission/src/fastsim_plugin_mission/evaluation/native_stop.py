"""Settle an explicitly operator-ended native grasp/place attempt from its physical log.

Run only after stopping its dispatcher/producers. No policy actions are replayed,
no new observations are invented, and all earlier valid completions are retained.
"""
from pathlib import Path
from types import SimpleNamespace as S
import argparse, hashlib, json, time, fcntl
from .atomic import AtomicEvaluator
from .snapshot_log import decode_snapshot, decode_catalog
from .artifacts import write_json


def settle(directory, case, reason):
    if not reason.strip():raise ValueError('An explicit operator reason is required')
    root=Path(directory).resolve()
    with (root/'.dispatch.lock').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        state=json.loads((root/'state.json').read_text())
        row=next(r for r in state['cases'] if r['id']==case)
        if row.get('physical_task_score') is not None:raise ValueError('Do not replace a settled physical result')
        if row.get('pid') and (Path('/proc')/str(row['pid'])).exists():
            raise ValueError('Stop the dispatcher and its producers before settling')
        rolls=sorted(Path(row['output']).glob('cases/*/execution-*/rollout'))
        if not rolls:raise FileNotFoundError('No native physical rollout')
        rollout=rolls[-1];base=rollout/'mission-evaluation'
        spec_path=base/'specification.json';spec=json.loads(spec_path.read_text())
        if (base/'scene-catalog.json').exists():
            catalog=decode_catalog((base/'scene-catalog.json').read_text())
        else:
            # The geometry adapter's persisted bindings are sufficient for these
            # two scalar-joint/link rules; richer tasks require the full catalog.
            if any(a['kind'] not in ('grasp','place') for a in spec['atoms']):
                raise ValueError('This geometry log needs its complete scene catalog')
            binding=json.loads((base/'scoring-bindings.json').read_text());groups={}
            for joint in binding['joints']:
                joint=dict(joint);entity=joint.pop('entity_id')
                groups.setdefault(entity,[]).append(S(**joint,joint_type='prismatic' if joint['position_unit']=='m' else 'revolute',child_link_id=None))
            catalog=S(links=tuple(S(**v) for v in binding['links']),
                articulations=tuple(S(entity_id=k,joints=tuple(v)) for k,v in groups.items()))
        engine=AtomicEvaluator(spec,catalog);snapshots=base/'state-snapshots.jsonl';last=None
        for line in snapshots.read_text().splitlines():
            last=decode_snapshot(line);engine.update(last)
        if last is None:raise ValueError('No physical snapshots to settle')
        terminal=dict(status='task_failed',sim_duration_s=last.evidence.sim_time_s,
            task_failure=dict(kind='operator_confirmed_physical_failure',reason=reason,
                              source='explicit_operator_end_request'))
        report=engine.report(terminal)
        if report['validity']!='valid':raise ValueError('Physical prefix is not valid: '+str(report.get('evidence_errors')))
        audit=dict(schema='mission-native-operator-stop/1',case=case,reason=reason,
            stopped_at=time.time(),physical_prefix_end_s=last.evidence.sim_time_s,
            source_snapshot_sha256=hashlib.sha256(snapshots.read_bytes()).hexdigest(),
            specification_sha256=hashlib.sha256(spec_path.read_bytes()).hexdigest(),
            scoring_owner='Mission.AtomicEvaluator',new_actions_or_observations_generated=False)
        for name in ('scoring-final.json','scoring-live.json'):
            path=base/name
            if path.exists() and not path.with_name(name+'.before-operator-stop').exists():
                path.with_name(name+'.before-operator-stop').write_bytes(path.read_bytes())
            write_json(path,report)
        write_json(base/'operator-stop.json',audit)
        manifest_path=rollout/'manifest.json';manifest=json.loads(manifest_path.read_text())
        manifest_path.with_name('manifest.before-operator-stop.json').write_bytes(manifest_path.read_bytes())
        manifest.update(status='task_failed',task_failure=terminal['task_failure'],mission=report,
                        operator_stop_audit=str(base/'operator-stop.json'))
        write_json(manifest_path,manifest)
        row.update(status='model_failed',physical_task_score=report['total_score'],
            physical_task_success=report['success'],finished_at=time.time(),
            operator_ended=True,termination_reason=reason,video_export_status='pending',report_export_status='pending')
        state.update(active_case=case,status='stopped_for_diagnosis');state.pop('error',None)
        write_json(root/'state.json',state)
        return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('case');p.add_argument('--reason',required=True);a=p.parse_args()
    result=settle(a.directory,a.case,a.reason)
    print(json.dumps(dict(case=a.case,score=result['total_score'],success=result['success'],operator_ended=True)))
