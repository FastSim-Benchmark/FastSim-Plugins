"""Use the existing Mission dashboard and aggregation for RPL-native evidence."""
from pathlib import Path
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
import json,time,sys,mimetypes,urllib.parse,html
F=Path.cwd()
from fastsim_plugin_mission.evaluation.dashboard import template_bytes
from fastsim_plugin_mission.evaluation.batch_statistics import aggregate
from fastsim_plugin_mission.evaluation.native_rollout import find_rollout

def read(p):
 try:return json.loads(p.read_text())
 except (OSError,ValueError):return {}
def rollout(row):
 return find_rollout(row['output'] if 'output' in row else F/'runs'/row['id'])

def status(case_id=None):
 state=read(F/'state.json');rows=state.get('cases',[]);active=case_id or state.get('active_case');row=next((r for r in rows if r['id']==active),None)
 if row is None:row=next((r for r in reversed(rows) if rollout(r)),rows[0] if rows else {})
 current=rollout(row) if row else None;base=current/'mission-evaluation' if current else F
 report=read(base/'scoring-final.json') or read(base/'scoring-live.json');binding=read(base/'binding.json');task=row.get('task');group=[r for r in rows if r['task']==task];specs={r['id']:read(F/(r['id']+'.specification.json')) for r in group};specs={k:v for k,v in specs.items() if v}
 records=[]
 for i,r in enumerate(group,1):
  root=rollout(r)
  final=read(root/'mission-evaluation/scoring-final.json') if root else {}
  recovery=read(root.parent.parent/'run-manifest.json') if root else {}
  # A failed intermediate execution is diagnostic until recovery is terminal.
  if final and (final.get('success') is True or r['status'] not in ('running','preparing','waiting_for_inputs')):
   final.update(episode_id=i,run_id=read(root/'mission-evaluation/binding.json').get('run_id'));records.append(final)
 batch=aggregate([dict(sample_id=k) for k in specs],specs,records) if specs else {}
 batch['planned_count']=len(group);batch['controller_failure_count']=sum(r.get('controller_failure') is True for r in records)
 report.update(run_id=binding.get('run_id'),episode_id=next((i for i,r in enumerate(group,1) if r['id']==row.get('id')),None),sample_id=row.get('id'),batch=batch,batch_directory=str(F),cameras={'head':'head','left_hand':'left_hand','right_hand':'right_hand'},identity='Mission Evaluation · '+str(task)+' · plain IK + 整段 cuRobo 恢复',runtime_status='observing' if current else 'preparing',evaluation_mode='model_inference',runner={'status':state.get('status'),'error':state.get('error')},provenance=read(F/(row.get('id','')+'.semantic-receipts.json')))
 now=time.time();score=base/'scoring-live.json';image=current/'head.live.jpg' if current else F/'not-yet'
 report['live_progress']=dict(score_updated_age_s=now-score.stat().st_mtime if score.exists() else None,rgb_updated_age_s=now-image.stat().st_mtime if image.exists() else None)
 recovery=read(current.parent.parent/'run-manifest.json') if current else {}
 report['display_message']='本任务共 '+str(len(group))+' 条；按当前任务独立结算。'+('cuRobo整段重规划中，保留最后一帧。' if recovery.get('status')=='planning' else 'Mission逐物理步读取实际状态并评分，全部达标自动结束。')
 if recovery.get('status')=='planning':
  attempts=recovery.get('planning', recovery.get('plans', []))
  if not attempts:
   attempts=next((v for v in recovery.values() if isinstance(v,list) and v and isinstance(v[-1],dict) and 'attempt' in v[-1]),[])
  attempt=attempts[-1] if attempts else {}
  elapsed=max(0,now-attempt.get('started_at',recovery.get('updated_at',now)))
  report['display_message']='机械臂 IK 执行失败，cuRobo 整段恢复规划中；第 '+str(attempt.get('attempt',recovery.get('attempt',0))+1)+' / '+str(recovery.get('retry_limit',3))+' 次，本次已用 '+str(round(elapsed))+' 秒。仿真已退出，画面为失败时保留帧；路径通过后重置并回放恢复。'
  report['recovery_progress']=dict(stage='planning',attempt=attempt.get('attempt'),elapsed_wall_s=elapsed,simulation_advancing=False)
 if recovery.get('status')=='replaying':
  attempt=recovery.get('attempt',0);limit=str(recovery.get('retry_limit',3));age=report['live_progress'].get('score_updated_age_s')
  report['display_message']='cuRobo恢复第 '+str(attempt)+' / '+limit+' 次：正在重新加载仿真并执行恢复路径；画面将在新执行产生相机帧后更新。' if age is None or age>20 else 'cuRobo恢复第 '+str(attempt)+' / '+limit+' 次：正在仿真执行恢复路径并检查物理跟踪，尚未结算本条。'
  report['recovery_progress']=dict(stage='replaying',attempt=attempt,elapsed_wall_s=max(0,now-recovery.get('updated_at',now)),simulation_advancing=age is not None and age<20)
 if state.get('status')=='stopped_for_diagnosis':
  report['runtime_status']='error'
  report['display_message']='批量调度暂停：'+str(state.get('error','调度异常'))+'。当前展示保留的最后一帧。'
 elif active and current is None:
  report['display_message']='正在启动 '+str(active)+' 的模型服务与仿真；尚未产生新画面。'
 if not binding.get('run_id'):
  report['runner']['status']='preparing'
  report['atomic_task_count']=len(specs.get(row.get('id'),{}).get('atoms',[]))
  report['actions']={a['id']:dict(a,status='pending',score=None,success=None,metrics={},rule=a.get('grasp_rule',dict(position_tolerance_m=a.get('position_tolerance_m'))),place_goal_criteria='position_only' if a.get('placement_policy')=='position_only/2' else None) for a in specs.get(row.get('id'),{}).get('atoms',[])}
 report['video_exports']=dict(batch=False,episodes={str(i):(F/'exports'/r['id']/'evaluation.mp4').is_file() and (F/'exports'/r['id']/'export.json').is_file() for i,r in enumerate(group,1)})
 report['video_exports']['playback']={str(i):'/replay/'+r['id'] for i,r in enumerate(group,1) if (F/'exports'/r['id']/'evaluation.mp4').is_file()}
 return report,row,current

class Handler(BaseHTTPRequestHandler):
 def log_message(self,*args):pass
 def do_HEAD(self):self.do_GET()
 def do_GET(self):
  path=urllib.parse.urlsplit(self.path).path;report,row,current=status();mime='text/html; charset=utf-8';data=None
  if path=='/':
   data=template_bytes()
   data=data.replace(b"url=snapshot&&location.protocol==='file:'?href:webArtifact(href)",b"url=exports?.playback?.[String(row.episode_id)]||(snapshot&&location.protocol==='file:'?href:webArtifact(href))")
   data=data.replace('单条最多300秒仿真，达到上限仍未完成即失败。'.encode(),'按本批配置的仿真窗口评测；物理任务完成会提前结束。'.encode())
  elif path in ('/status','/state'):data=json.dumps(report,ensure_ascii=False).encode();mime='application/json'
  elif path.lstrip('/') in ('summary.json','report.md','summary.png','episodes.csv','atomic-results.csv','atomic-summary.csv'):
   target=F/path.lstrip('/')
   if target.is_file():data=target.read_bytes();mime=mimetypes.guess_type(str(target))[0] or 'application/octet-stream'
  elif path in ('/dashboard.png','/dashboard.html'):
   target=F/'exports'/row['id']/path.lstrip('/')
   if target.is_file():data=target.read_bytes();mime=mimetypes.guess_type(str(target))[0] or 'application/octet-stream'
  elif path=='/spec':data=(F/(row['id']+'.specification.json')).read_bytes();mime='text/plain; charset=utf-8'
  elif path=='/source':
   source=F/'sources'/row['id']/'test.yaml'
   if not source.exists():source=Path(row.get('source_local',source))
   data=source.read_bytes();mime='text/plain; charset=utf-8'
  elif path.startswith('/replay/'):
   case_id=urllib.parse.unquote(path.split('/')[-1]);state=read(F/'state.json');cases=state.get('cases',[]);case=next((r for r in cases if r['id']==case_id),None)
   if case and (F/'exports'/case_id/'evaluation.mp4').is_file():
    group=[r for r in cases if r['task']==case['task']];i=group.index(case);safe=html.escape(case_id);video='/video/'+urllib.parse.quote(case_id,safe='')+'/evaluation.mp4'
    nav='<a href="/?view=mission-full">返回结算页面</a>'
    for j,label in [(i-1,'上一条'),(i+1,'下一条')]:
     if 0<=j<len(group):nav+=' · <a href="/replay/'+urllib.parse.quote(group[j]['id'],safe='')+'">'+label+'</a>'
    nav+=' · <a href="'+video+'" download="'+safe+'-three-views.mp4">下载视频</a>'
    data=('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>'+safe+' · 三视角回放</title><style>body{background:#101a29;color:#edf4ff;font:16px system-ui;margin:24px}a{color:#a8d7ff}video{width:100%;max-height:78vh;background:#000;margin:20px 0}h1{font-size:24px}</style><h1>'+safe+' · 三视角推理回放</h1><p>'+nav+'</p><video controls autoplay muted playsinline preload="metadata" src="'+video+'"></video><p>从左到右：头部、左手、右手。评分 '+str(round(case.get('physical_task_score') or 0,2))+'；'+('成功' if case.get('physical_task_success') else '失败')+'。</p></html>').encode()
  elif path.startswith('/video/') or path.startswith('/episode/') or path.startswith('/exports/'):
   parts=path.strip('/').split('/');state=read(F/'state.json')
   if len(parts)==3 and parts[0] in ('video','exports'):case=next((r for r in state.get('cases',[]) if r['id']==parts[1]),None)
   elif len(parts)==3 and parts[0]=='episode' and parts[1].isdigit():
    group=[r for r in state.get('cases',[]) if r['task']==row['task']];i=int(parts[1])-1;case=group[i] if 0<=i<len(group) else None
   else:case=None
   if case and parts[2] in ('evaluation.mp4','scoring-final.json','dashboard.html','dashboard.png'):
    target=F/'exports'/case['id']/parts[2]
    if target.is_file():
     size=target.stat().st_size;start,end=0,size-1;partial=False
     value=self.headers.get('Range')
     if value:
      import re
      m=re.fullmatch(r'bytes=(\d+)-(\d*)',value)
      if not m:self.send_error(416);return
      start=int(m[1]);end=min(size-1,int(m[2])) if m[2] else size-1;partial=True
      if start>end:self.send_error(416);return
     self.send_response(206 if partial else 200);self.send_header('Content-Type',mimetypes.guess_type(str(target))[0] or 'application/octet-stream');self.send_header('Accept-Ranges','bytes');self.send_header('Content-Length',str(end-start+1))
     if partial:self.send_header('Content-Range',f'bytes {start}-{end}/{size}')
     self.end_headers()
     if self.command=='HEAD':return
     with target.open('rb') as stream:
      stream.seek(start);remaining=end-start+1
      while remaining:
       chunk=stream.read(min(1024*1024,remaining))
       if not chunk:break
       try:self.wfile.write(chunk)
       except (BrokenPipeError,ConnectionResetError):break
       remaining-=len(chunk)
     return
  elif path.startswith('/rgb/'):
   name=urllib.parse.unquote(path[5:]);key={'head':'head','left_hand':'left-hand','right_hand':'right-hand'}.get(name)
   if key and current:
    image=current/(key+'.live.jpg')
    if not image.exists():image=current/('initial-'+name+'.png')
    if image.exists():data=image.read_bytes();mime=mimetypes.guess_type(str(image))[0] or 'image/jpeg'
  if data is None:self.send_error(404);return
  self.send_response(200);self.send_header('Content-Type',mime);self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(data)));self.end_headers();
  if self.command!='HEAD':self.wfile.write(data)
def serve(directory, host='127.0.0.1', port=8766):
 global F
 F=Path(directory).resolve()
 ThreadingHTTPServer((host,port),Handler).serve_forever()

if __name__=='__main__':
 import argparse
 parser=argparse.ArgumentParser(description='Mission native batch live scores and video playback')
 parser.add_argument('directory',type=Path)
 parser.add_argument('--host',default='127.0.0.1')
 parser.add_argument('--port',type=int,default=8766)
 args=parser.parse_args();serve(args.directory,args.host,args.port)
