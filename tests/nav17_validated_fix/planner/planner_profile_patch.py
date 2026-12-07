from pathlib import Path
import difflib,os
R=Path('/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117');p=R/'baseline/application/outdoor_navigation/field_profile.py';s=p.read_text();candidate=s.replace('        "analytic_expansion_max_length": 0.0,','        "analytic_expansion_max_length": 120.0,\n        "analytic_expansion_start_only": True,');assert candidate!=s
(R/'candidate_planner/field_profile_candidate.py').write_text(candidate);(R/'candidate_planner/field_profile_delta.patch').write_text(''.join(difflib.unified_diff(s.splitlines(True),candidate.splitlines(True),'a/application/outdoor_navigation/field_profile.py','b/application/outdoor_navigation/field_profile.py')));os.sync()
