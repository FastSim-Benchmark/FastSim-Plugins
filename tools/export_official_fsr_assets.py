"""Fetch existing official releases and expose verified bytes through the same repo Git transport."""
import hashlib,json,os,subprocess,tempfile
from pathlib import Path
EXPECTED = [{'package': 'fastsim-recording-format', 'tag': 'fastsim-recording-format-v0.3.7', 'source_sha': '273bb081d66bea2cb6fcd3d38263ee9a2cdcd7e7', 'name': 'fastsim_recording_format-0.3.7-py3-none-any.whl', 'sha256': '0b06b3cc5858529ba8ca16d319c7a592c5354f740823c2521fa548b6900f32ab', 'release_url': 'https://github.com/FastSim-Benchmark/FastSim-Plugins/releases/tag/fastsim-recording-format-v0.3.7'}, {'package': 'fastsim-plugin-record', 'tag': 'fastsim-plugin-record-v0.3.26', 'source_sha': '89f394ad96998d13aa639b632a6fedc1157d61f5', 'name': 'fastsim_plugin_record-0.3.26-py3-none-any.whl', 'sha256': 'f422fe1dafab89bf9c1e5dc36d9aeb7aa80e62cd203faff3078478cffff358d9', 'release_url': 'https://github.com/FastSim-Benchmark/FastSim-Plugins/releases/tag/fastsim-plugin-record-v0.3.26'}, {'package': 'fastsim-plugin-replay', 'tag': 'fastsim-plugin-replay-v0.2.30', 'source_sha': 'bf2d990f6e89e24aa0b917004c88fd6b8f8cd3bd', 'name': 'fastsim_plugin_replay-0.2.30-py3-none-any.whl', 'sha256': '2167d4f81c222b6fc389dc05e23aae2b08f2432b98463f1b35fb4a56a7cac954', 'release_url': 'https://github.com/FastSim-Benchmark/FastSim-Plugins/releases/tag/fastsim-plugin-replay-v0.2.30'}]
DEST = 'refs/heads/release/fsr-index-verified-assets-20261029'
def run(*a,**kw): return subprocess.run(a,check=True,text=True,**kw)
assert os.environ['GITHUB_REPOSITORY']=='FastSim-Benchmark/FastSim-Plugins'
assert os.environ['GITHUB_REF']=='refs/heads/release/fsr-index-asset-transport-20261029'
assert not run('git','ls-remote','origin',DEST,capture_output=True).stdout.strip(),'Destination already exists; never overwrite'
folder=Path(tempfile.mkdtemp(prefix='verified-fsr-release-'));assets=[]
for entry in EXPECTED:
 ref='refs/notes/releases/'+entry['package']
 run('git','fetch','origin',ref+':'+ref)
 receipt=json.loads(run('git','notes','--ref='+ref,'show',entry['source_sha'],capture_output=True).stdout)
 assert receipt['source_sha']==entry['source_sha'] and receipt['tag']==entry['tag']
 assert receipt['assets_sha256'][entry['name']]==entry['sha256']
 run('gh','release','download',entry['tag'],'--repo',os.environ['GITHUB_REPOSITORY'],'--pattern',entry['name'],'--dir',str(folder))
 file=folder/entry['name'];assert hashlib.sha256(file.read_bytes()).hexdigest()==entry['sha256']
 assets.append(dict(entry,bytes=file.stat().st_size))
manifest={'schema':'official-release-verified-git-transport/1','repository':os.environ['GITHUB_REPOSITORY'],'workflow_source':os.environ['GITHUB_SHA'],'workflow_url':'https://github.com/'+os.environ['GITHUB_REPOSITORY']+'/actions/runs/'+os.environ['GITHUB_RUN_ID'],'transport_ref':DEST,'rebuilt':False,'assets':assets}
(folder/'official-assets-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
lines=[]
for file in sorted(folder.iterdir()):
 blob=run('git','hash-object','-w',str(file),capture_output=True).stdout.strip();lines.append('100644 blob '+blob+'\t'+file.name+'\n')
tree=run('git','mktree',input=''.join(lines),capture_output=True).stdout.strip()
run('git','config','user.name','github-actions[bot]');run('git','config','user.email','41898282+github-actions[bot]@users.noreply.github.com')
commit=run('git','commit-tree',tree,'-m','Verified official FSR release wheel transport; no rebuild',capture_output=True).stdout.strip()
run('git','push','origin',commit+':'+DEST)
print(json.dumps({'transport_ref':DEST,'commit':commit,'assets':assets}))
