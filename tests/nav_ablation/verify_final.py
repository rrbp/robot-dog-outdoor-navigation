import inspect,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from outdoor_navigation.planar_geometry import PlanarProjection
import outdoor_navigation.planar_navigation as node
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114'
assert inspect.signature(PlanarProjection).parameters['velocity_window'].default==0.
assert "declare_parameter('velocity_window_s', 0.0)" in inspect.getsource(node.PlanarNavigation)
identity=Rotation.identity();p=PlanarProjection()
for t,v in [(1.,[.1,.2,.3]),(1.013,[.4,-.2,-.3]),(1.06,[0.,.1,.2]),(.5,[.3,.4,.5])]:
    result=p.project(t,np.zeros(3),identity,identity,np.zeros(3),[v[0],v[1],0.],[0.,0.,v[2]])
    np.testing.assert_allclose(result['twist'],v,atol=1e-12)
# Run the recorded coordinate consistency checks using the deployed projection.
code=(root/'tests/nav_revision/offline_checks.py').read_text()
code=code[:code.index('\ndef plane(')]
code=code.replace("out=root/'runs/nav_revision_20261114'","out=root/'runs/nav_ablation_20261114'")
namespace={};exec(code,namespace)
report=namespace['report']
report['default_feedback']={'window_s':0.,'raw_twist_regular_irregular_reset':True,'module':inspect.getfile(node)}
(out/'final_geometry_checks.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
