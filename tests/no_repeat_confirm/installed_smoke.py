"""Production prompt/tool loop with real 4B and simulated tools; no ROS side effects."""
from pathlib import Path
import sys,json,yaml,time
root=Path('/home/zhaolab/outdoor_navigation')
from dog_nav_agent.agent import AgentCore
import dog_nav_agent.agent
assert '/install/' in dog_nav_agent.agent.__file__, dog_nav_agent.agent.__file__
print('Installed module:', dog_nav_agent.agent.__file__, flush=True)
from dog_nav_agent.llm import LLM
from dog_nav_agent.mock_backend import MockBackend
params=yaml.safe_load((root/'navigation_agent/src/dog_nav_bringup/config/agent_params.yaml').read_text())['/**']['ros__parameters']
class Backend(MockBackend):
 def __init__(self,scenario,long_route=False):
  self.long_route=long_route;super().__init__(str(Path(params['map_root'])/'current'),params,scenario)
 def preview_route(self,a):
  result=super().preview_route(a)
  if self.long_route and not result.get('error'):result.update(length_m=600.,est_duration_s=1200.)
  return result
cases=[
 ('east','带我去东门',{},False,True),
 ('library','导航去图书馆',{},False,True),
 ('canteen','去食堂',{},False,True),
 ('long','带我去东门',{},True,True),
 ('query','去东门要多久',{},False,False),
 ('ambiguous','带我去门',{},False,False),
 ('blocked','带我去看台',{},False,False),
 ('switch','不去东门了，改去图书馆',{'active_task':'east_gate'},False,True),
 ('query_active','图书馆离这里多远',{'active_task':'east_gate'},False,False),
 ('lost','带我去东门',{'loc':'LOST'},False,False),
]
out=root/'runs/no_repeat_confirm_20261116';rows=[];llm=LLM();assert llm.model=='Qwen3.5-4B'
selected=set(sys.argv[1:]);cases=[c for c in cases if not selected or c[0] in selected]
for name,text,scenario,long_route,want_start in cases:
 backend=Backend(scenario,long_route);agent=AgentCore(backend,llm,params);t=time.monotonic();reply=agent.user_turn(text)
 calls=[c for c in reply['calls'] if not c['blocked']];names=[c['name'] for c in calls]
 started=any(c['name']=='start_navigation' and c['result'].get('accepted') for c in calls)
 good=(started==want_start) and not reply.get('llm_error')
 if name in ('query','ambiguous','blocked','query_active'):good=good and 'start_navigation' not in names and 'cancel_navigation' not in names
 if name=='switch':good=good and names.index('preview_route')<names.index('cancel_navigation')<names.index('start_navigation')
 if name=='query_active':good=good and backend.active['place_id']=='east_gate'
 row=dict(name=name,text=text,synthetic_long_route=long_route,seconds=time.monotonic()-t,passed=good,output=reply);rows.append(row)
 print(name,good,names,reply['reply'],flush=True)
 (out/('installed_smoke.json')).write_text(json.dumps(dict(model=llm.model,passed=sum(r['passed'] for r in rows),total=len(rows),scope='Real 4B; MockBackend only; no ROS or physical navigation',cases=rows),ensure_ascii=False,indent=2))
assert all(r['passed'] for r in rows)
