"""Export actual native three-camera frames without changing scoring or Record."""
from pathlib import Path
import hashlib,json,subprocess

def export_case(directory, case):
 F=Path(directory);out=F/'runs'/case;roots=sorted(out.glob('cases/*/execution-*/rollout'))
 if not roots:raise FileNotFoundError('No native rollout found')
 root=roots[-1];dest=F/'exports'/case;dest.mkdir(parents=True,exist_ok=True)
 inputs=[root/(x+'.mp4') for x in ['head','left-hand','right-hand']]
 for p in inputs:
  subprocess.run(['ffprobe','-v','error','-show_entries','format=duration','-of','json',str(p)],check=True,stdout=subprocess.DEVNULL)
 args=['ffmpeg','-hide_banner','-loglevel','warning','-nostdin','-y']
 for p in inputs:args+=['-i',str(p)]
 args+=['-filter_complex','[0:v]scale=640:400:force_original_aspect_ratio=decrease,pad=640:400:(ow-iw)/2:(oh-ih)/2,setsar=1[a];[1:v]scale=640:400:force_original_aspect_ratio=decrease,pad=640:400:(ow-iw)/2:(oh-ih)/2,setsar=1[b];[2:v]scale=640:400:force_original_aspect_ratio=decrease,pad=640:400:(ow-iw)/2:(oh-ih)/2,setsar=1[c];[a][b][c]hstack=inputs=3:shortest=1[v]','-map','[v]','-an','-c:v','libx264','-threads','4','-preset','fast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(dest/'evaluation.mp4')]
 subprocess.run(args,check=True)
 score=json.loads((root/'mission-evaluation/scoring-final.json').read_text());(dest/'scoring-final.json').write_text(json.dumps(score,indent=2,ensure_ascii=False));receipt=dict(schema='rpl-mission-video-export/1',case=case,source_rollout=str(root),camera_order=['head','left_hand','right_hand'],combined_video=str(dest/'evaluation.mp4'),score=str(dest/'scoring-final.json'),mission_score_burned_into_video=False,source_videos={p.name:dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in inputs});(dest/'export.json').write_text(json.dumps(receipt,indent=2));print('VIDEO_READY',case,flush=True)

if __name__=='__main__':
 import argparse
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('case');a=p.parse_args();export_case(a.directory,a.case)
