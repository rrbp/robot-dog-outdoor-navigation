from pathlib import Path
import json
import argparse
from outdoor_navigation.field_profile import write_field_profile
parser=argparse.ArgumentParser();parser.add_argument('--output',default='terrain_final_profile');args=parser.parse_args()
out=Path('/home/zhaolab/outdoor_navigation/runs/nav_fix_20261117')/args.output
out.mkdir(parents=True,exist_ok=True)
arguments,limits,sources=write_field_profile(out)
(out/'profile_summary.json').write_text(json.dumps({'arguments':arguments,'limits':limits,'sources':[str(p)for p in sources]},indent=2))
print(json.dumps(arguments,indent=2))
