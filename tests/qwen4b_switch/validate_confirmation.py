import json,yaml,time
from pathlib import Path
from dog_nav_agent.llm import LLM
from dog_nav_agent.agent import AgentCore
from dog_nav_agent.mock_backend import MockBackend
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/qwen4b_switch_20261116'
params=yaml.safe_load((root/'navigation_agent/src/dog_nav_bringup/config/agent_params.yaml').read_text())['/**']['ros__parameters']
llm=LLM();backend=MockBackend(str(Path(params['map_root'])/'current'),params,{})
agent=AgentCore(backend,llm,params);results=[]
for text in ['带我去东门','确认，出发']:
 t=time.monotonic();response=agent.user_turn(text);results.append(dict(text=text,seconds=time.monotonic()-t,output=response));print(text,response['reply'],[c['name'] for c in response['calls']],flush=True)
passed=any(c['name']=='start_navigation' and not c['blocked'] and c['result'].get('accepted') for c in results[-1]['output']['calls'])
(out/'confirmation.json').write_text(json.dumps(dict(passed=passed,scope='real 4B and AgentCore, MockBackend only',turns=results),ensure_ascii=False,indent=2));assert passed
