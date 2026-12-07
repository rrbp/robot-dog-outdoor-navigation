"""Package candidate diff and evidence hashes without modifying production."""
from pathlib import Path
import difflib,hashlib,json,xml.etree.ElementTree as ET
R=Path('/home/zhaolab/outdoor_navigation');B=R/'runs/nav17_validated_fix_20261117';C=B/'candidate_agent';rel=Path('navigation_agent/src/dog_nav_agent/dog_nav_agent')
manifest={};patch=[]
for name in ['agent.py','guard.py','prompt.py']:
 p=rel/name;before=B/'baseline'/p;after=C/p;live=R/p
 sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
 manifest[str(p)]={'baseline_sha256':sha(before),'candidate_sha256':sha(after),'production_sha256':sha(live),'production_matches_baseline':sha(before)==sha(live)}
 patch.extend(difflib.unified_diff(before.read_text().splitlines(True),after.read_text().splitlines(True),fromfile='a/'+str(p),tofile='b/'+str(p)))
(C/'agent.patch').write_text(''.join(patch));(C/'source_hashes.json').write_text(json.dumps(manifest,indent=2))
counts={}
for flavor in ['baseline','candidate']:
 counts[flavor]={}
 for group in ['existing','new']:
  x=ET.parse(C/f'results/{flavor}_{group}.xml').getroot().find('testsuite');counts[flavor][group]={k:int(x.attrib[k]) for k in ['tests','failures','errors','skipped']}
 live=json.loads((C/f'results/{flavor}_real_model.json').read_text());counts[flavor]['real_model']={'passed':sum(r['passed'] for r in live),'cases':len(live),'model':live[0]['model']}
(C/'results/summary.json').write_text(json.dumps(counts,indent=2));print(json.dumps(manifest,indent=2));print(''.join(patch));print(json.dumps(counts,indent=2))
