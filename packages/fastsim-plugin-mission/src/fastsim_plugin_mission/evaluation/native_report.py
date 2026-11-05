"""Persist the same native live dashboard, statistics and physical evidence as artifacts."""
from pathlib import Path
import argparse,base64,csv,io,json,os
from . import native_dashboard as ui
from .dashboard import template_bytes
from .artifacts import atomic_bytes,write_json
from .report import export_report


def export_case(directory,case,*,image=True,browser_config=None):
    root=Path(directory).resolve();ui.F=root;status,row,rollout=ui.status(case_id=case)
    if status.get('validity')!='valid' or not status.get('final'):raise ValueError('Result delivery requires a valid settled physical result')
    folder=root/'exports'/case;folder.mkdir(parents=True,exist_ok=True)
    images={}
    for name,file in [('head','head.live.jpg'),('left_hand','left-hand.live.jpg'),('right_hand','right-hand.live.jpg')]:
        p=rollout/file
        if p.exists():images[name]='data:image/jpeg;base64,'+base64.b64encode(p.read_bytes()).decode()
    state=ui.read(root/'state.json');group=[r for r in state['cases'] if r['task']==row['task']]
    cases={str(i):r['id'] for i,r in enumerate(group,1)}
    payload=dict(status=status,images=images,source=Path(row['source_local']).read_text(),
        spec=(root/(case+'.specification.json')).read_text(),artifact_prefix='../../',native_cases=cases)
    encoded=json.dumps(payload,ensure_ascii=False,allow_nan=False).replace('<','\\u003c').replace('&','\\u0026')
    html=template_bytes().decode();a=html.index('const artifact=');b=html.index('\n',a)
    html=html[:a]+"const artifact=(id,name)=>location.protocol==='file:'?'../'+snapshot.native_cases[String(id)]+'/'+name:'/exports/'+snapshot.native_cases[String(id)]+'/'+name;"+html[b:]
    html=html.replace('<script>','<script id="snapshot-data" type="application/json">'+encoded+'</script><script>',1)
    for name in ('report.md','summary.png','atomic-results.csv','atomic-summary.csv','episodes.csv','all-episodes.mp4'):
        html=html.replace('href="'+name+'"','href="../../'+name+'"')
    atomic_bytes(folder/'dashboard.html',html.encode())
    summary=status['batch'];specs={r['id']:ui.read(root/(r['id']+'.specification.json')) for r in group}
    specs={key:value for key,value in specs.items() if 'atoms' in value}
    write_json(root/'summary.json',summary);export_report(root,summary,dict(evaluation_mode='model_inference',specs=specs))
    for filename,records in [('episodes.csv',summary.get('episodes',[])),('atomic-summary.csv',list(summary.get('atomic_tasks',{}).values())),('atomic-results.csv',[dict(episode_id=e['episode_id'],sample_id=e['sample_id'],**a) for e in summary.get('episodes',[]) for a in e.get('actions',{}).values()])]:
        keys=list(dict.fromkeys(k for record in records for k in record));stream=io.StringIO(newline='');writer=csv.DictWriter(stream,fieldnames=keys);writer.writeheader()
        for record in records:writer.writerow({k:json.dumps(v,ensure_ascii=False) if isinstance(v,(dict,list)) else v for k,v in record.items()})
        atomic_bytes(root/filename,stream.getvalue().encode())
    rendering=None
    if image:
        from .dashboard_worker import render_png
        png,rendering=render_png(folder/'dashboard.html',browser_config or {});atomic_bytes(folder/'dashboard.png',png)
    write_json(folder/'dashboard-export.json',dict(case=case,offline_html=True,image_exported=image,rendering=rendering))
    return folder


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('case');p.add_argument('--no-image',action='store_true');p.add_argument('--no-browser-sandbox',action='store_true');a=p.parse_args();export_case(a.directory,a.case,image=not a.no_image,browser_config=dict(browser_sandbox=not a.no_browser_sandbox))
