"""Candidate/baseline pure-Python regression. No ROS or real navigation backend."""
import sys,json,hashlib
from pathlib import Path
import pytest
R=Path('/home/zhaolab/outdoor_navigation');ROOT=R/'runs/nav17_validated_fix_20261117';flavor=sys.argv[1]
pkg=ROOT/('baseline' if flavor=='baseline' else 'candidate_agent')/'navigation_agent/src/dog_nav_agent'
sys.path[:0]=[str(pkg),str(R/'navigation_agent/src/dog_nav_nodes'),str(R/'navigation_agent/src/dog_nav_map')]
class Fixtures:
 def pytest_collection_modifyitems(self,items):
  for item in items:
   if hasattr(item.module,'SAMPLE'):item.module.SAMPLE=str(R/'navigation_agent/maps/sample/current')
out=ROOT/'candidate_agent/results';out.mkdir(exist_ok=True,parents=True)
rc=pytest.main([str(pkg/'test'),'-q','--tb=short',f'--junitxml={out}/{flavor}_existing.xml'],plugins=[Fixtures()])
print('TEST_RETURN_CODE',rc)
sys.exit(rc)
