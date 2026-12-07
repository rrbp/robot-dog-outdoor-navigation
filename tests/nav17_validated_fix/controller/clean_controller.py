from pathlib import Path
import shutil,hashlib,json
R=Path('/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/candidate_controller')
f=R/'forward_segment_controller.cpp';raw=f.read_text();(R/'forward_segment_controller_ablation.cpp').write_text(raw)
stack=[];lines=[]
for line in raw.splitlines(keepends=True):
 s=line.strip()
 if s.startswith('#ifndef NAV17_'):stack.append(False)
 elif s.startswith('#if NAV17_'):stack.append(True)
 elif s=='#else' and stack:stack[-1]=not stack[-1]
 elif s=='#endif' and stack:stack.pop()
 elif s.startswith('#define NAV17_'):continue
 elif all(stack):lines.append(line)
assert not stack
clean=''.join(lines);assert 'NAV17_' not in clean;f.write_text(clean)
shutil.copy2(R/'build/combined',R/'build/combined_ablation')
(R/'clean_source_manifest.json').write_text(json.dumps({'ablation_sha256':hashlib.sha256(raw.encode()).hexdigest(),'clean_sha256':hashlib.sha256(clean.encode()).hexdigest()},indent=2))
print('Clean source:',str(f));print((R/'clean_source_manifest.json').read_text())
