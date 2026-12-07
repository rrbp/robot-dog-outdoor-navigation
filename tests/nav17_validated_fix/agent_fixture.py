"""Recorded conversation fixtures and an in-memory navigation backend only."""
import json,copy
from pathlib import Path
R=Path('/home/zhaolab/outdoor_navigation')
EVENTS=json.loads((R/'runs/nav_review_20261117_11/events/event_timeline.json').read_text())
TRACES=[e['value'] for e in EVENTS if e['topic']=='/agent/tool_trace']
FAILED=next(t['event_context'] for t in TRACES if t.get('event_context',{}).get('status',{}).get('state')=='FAILED')
SUCCEEDED=next(t['event_context'] for t in TRACES if t.get('event_context',{}).get('status',{}).get('state')=='SUCCEEDED')
BAD=next(t for t in TRACES if t.get('user_text')=='去曹东楼入口' and len(t['calls'])==1)
PARAMS={'max_tool_calls_per_turn':8,'history_token_budget':4000,'history_full_turns_min':2,'history_max_turns':30}
class ScriptedLLM:
 def __init__(self,script):self.script=list(script);self.seen=[]
 def chat(self,messages,tools=None,tool_choice='auto'):
  self.seen.append(copy.deepcopy((messages,tools)));step=self.script.pop(0)
  if isinstance(step,str):return {'role':'assistant','content':step},.001
  return {'role':'assistant','content':'','tool_calls':[{'id':f't{len(self.seen)}-{i}','type':'function','function':{'name':n,'arguments':json.dumps(a,ensure_ascii=False)}} for i,(n,a) in enumerate(step)]},.001
class RecordedBackend:
 """Mirror executive state transitions; all calls remain Python data operations."""
 def __init__(self,state='FAILED'):
  self.state=state;self.calls=[];self.started=0;self.status=copy.deepcopy(FAILED['status']);self.status['state']=state
  self.lookup={c['args']['place_id'] if 'place_id' in c['args'] else c['result']['candidates'][0]['place_id']:{} for t in TRACES[:4] for c in t['calls'] if c['name']=='find_place'}
 def call(self,name,args):
  self.calls.append((name,copy.deepcopy(args)))
  if name=='find_place':
   for t in TRACES[:4]:
    for c in t['calls']:
     if c['name']==name and (args['query'] in c['result']['candidates'][0]['name'] or c['result']['candidates'][0]['name'] in args['query']):return copy.deepcopy(c['result'])
   return {'candidates':[],'ambiguous':False}
  if name=='preview_route':
   for t in TRACES[:4]:
    for c in t['calls']:
     if c['name']==name and c['args']==args:return copy.deepcopy(c['result'])
   return {'error':'UNKNOWN_PLACE'}
  if name=='start_navigation':
   if self.state=='ACTIVE':return {'accepted':False,'reject_reason':'TASK_ALREADY_ACTIVE'}
   self.started+=1;self.state='ACTIVE';self.status.update(state='ACTIVE',place_id=args['place_id'],task_id=f'task-mock-new-{self.started}');return {'accepted':True,'task_id':self.status['task_id']}
  if name=='get_navigation_status':return {'found':False} if self.state is None else dict(self.status,state=self.state)
  if name=='pause_navigation':
   if self.state!='ACTIVE':return {'success':False,'message':'没有正在执行的导航任务。'}
   self.state='PAUSED';return {'success':True,'message':'已暂停，目标保留。'}
  if name=='resume_navigation':
   if self.state!='PAUSED':return {'success':False,'message':'没有可恢复的暂停任务。'}
   self.state='ACTIVE';return {'success':True,'message':'从当前位置重新规划。'}
  if name=='cancel_navigation':
   ok=self.state in ('ACTIVE','PAUSED');self.state='CANCELED' if ok else self.state;return {'canceled':ok,'final_state':self.state or ''}
  if name=='get_robot_state':return {'localization_state':'OK','battery_pct':73,'pose':{'x':-.61,'y':-92.24,'yaw':1.2}}
  if name=='list_places':return {'places':[{'name':p,'place_id':p,'navigation_ready':True} for p in self.lookup]}
  raise AssertionError(f'Unexpected mock tool {name}')
def replay_history(agent):
 """Reconstruct actual two-task tool/result history through the FAILED event."""
 for trace in TRACES[:4]:
  if trace['kind']=='event':
   e=trace['event_context'];agent.handle_event(e['type'],e['detail'],e['status']);continue
  agent.turn+=1;agent.guard.new_turn();agent._add({'role':'user','content':trace['user_text']})
  for j,c in enumerate(trace['calls']):
   ident=f'recorded-{agent.turn}-{j}';agent._add({'role':'assistant','content':'','tool_calls':[{'id':ident,'type':'function','function':{'name':c['name'],'arguments':json.dumps(c['args'],ensure_ascii=False)}}]})
   agent._add({'role':'tool','tool_call_id':ident,'content':json.dumps(c['result'],ensure_ascii=False),'_tool':c['name'],'_result':c['result']})
   agent.guard.record(c['name'],c['args'],c['result']);agent.memo.record(c['name'],c['args'],c['result'])
  agent._add({'role':'assistant','content':trace['reply']})
