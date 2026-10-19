"""Resolve deployment volume placeholders; no scoring or task interpretation here."""
import argparse
import os
import json
from pathlib import Path
from string import Template

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('template', type=Path)
parser.add_argument('output', type=Path)
parser.add_argument('--versions', type=Path, help='source-versions.json from the verified delivery')
args = parser.parse_args()
variables = dict(os.environ)
versions = json.loads(args.versions.read_text())['repositories'] if args.versions else None
if versions:
    variables['RPL_COMMIT'] = versions['robot-policy-lab']['commit']
text = Template(args.template.read_text()).substitute(variables)
if versions:
    import yaml

    config = yaml.safe_load(text)
    if config.get('schema') == 'fastsim-evaluation-batch/1':
        config['software_versions'] = {name:{key:value for key,value in record.items() if key!='path'}
                                       for name,record in versions.items()}
        text = yaml.safe_dump(config,sort_keys=False,allow_unicode=True)
args.output.parent.mkdir(parents=True, exist_ok=True)
args.output.write_text(text)
print(args.output.resolve())
