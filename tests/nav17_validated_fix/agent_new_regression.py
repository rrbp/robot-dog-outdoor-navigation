import sys
from pathlib import Path
import pytest
R=Path('/home/zhaolab/outdoor_navigation');root=R/'runs/nav17_validated_fix_20261117';flavor=sys.argv[1]
sys.path.insert(0,str(root/('baseline' if flavor=='baseline' else 'candidate_agent')/'navigation_agent/src/dog_nav_agent'))
out=root/'candidate_agent/results'
sys.exit(pytest.main([str(R/'tests/nav17_validated_fix/agent_cases.py'),'-q','--tb=short',f'--junitxml={out}/{flavor}_new.xml']))
