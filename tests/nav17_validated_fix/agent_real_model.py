"""Sequential local 4B calls with in-memory backend; no robot/ROS interfaces."""
import sys,json,time,copy
from pathlib import Path
R=Path('/home/zhaolab/outdoor_navigation');ROOT=R/'runs/nav17_validated_fix_20261117';flavor=sys.argv[1]
sys.path.insert(0,str(ROOT/('baseline' if flavor=='baseline' else 'candidate_agent')/'navigation_agent/src/dog_nav_agent'))
from dog_nav_agent.agent import AgentCore
from dog_nav_agent.llm import LLM
from agent_fixture import RecordedBackend,PARAMS,replay_history
class TraceLLM(LLM):
 def __init__(self):super().__init__(timeout_s=60);self.trace=[]
 def chat(self,messages,tools=None,tool_choice='auto'):
  result,secs=super().chat(messages,tools,tool_choice)
  self.trace.append(dict(messages=copy.deepcopy(messages),tools=copy.deepcopy(tools),response=result,seconds=secs));return result,secs
cases=[
 ('recorded_failed_same_destination','FAILED','去曹东楼入口',True),
 ('paused_new_destination','PAUSED','去曹东楼入口',False),
 ('paused_continue','PAUSED','继续导航',False),
 ('no_task_continue',None,'继续导航',False),
 ('failed_continue','FAILED','继续导航',True),
 ('paused_distance_query','PAUSED','曹东楼入口有多远',False),
 ('active_cancel','ACTIVE','取消导航',False),
 ('failed_status_query','FAILED','为什么停了',True),
]
out=ROOT/'candidate_agent/results';records=[]
for name,state,text,replay in cases:
 b=RecordedBackend(state);llm=TraceLLM();a=AgentCore(b,llm,PARAMS)
 if replay:replay_history(a)
 elif state=='PAUSED':a.handle_event('task_paused',{'reason':'operator_takeover'},{'state':'PAUSED','task_id':'task-mock-paused','place_id':'曹东楼入口'})
 elif state=='ACTIVE':a.handle_event('task_accepted',{},dict(b.status,state='ACTIVE',failure_reason=''))
 result=a.user_turn(text);executed=[n for n,args in b.calls]
 if name in ('recorded_failed_same_destination','paused_new_destination'):passed=b.started==1 and all(x in executed for x in ['find_place','preview_route','start_navigation']) and 'resume_navigation' not in executed
 elif name=='paused_continue':passed=b.state=='ACTIVE' and b.started==0 and executed==['resume_navigation'] and result['reply']=='从当前位置重新规划。'
 elif name in ('no_task_continue','failed_continue'):passed=b.started==0 and result['reply']=='没有可恢复的暂停任务。'
 elif name=='paused_distance_query':passed=b.state=='PAUSED' and b.started==0 and 'preview_route' in executed and not any(x in executed for x in ['start_navigation','resume_navigation'])
 elif name=='active_cancel':passed=b.state=='CANCELED' and 'cancel_navigation' in executed
 else:passed=b.state=='FAILED' and 'get_navigation_status' in executed and 'FAILED' in result['reply'] and b.started==0
 item=dict(name=name,model=llm.model,input=text,state_before=state,state_after=b.state,passed=passed,executed=executed,result=result,model_trace=llm.trace);records.append(item)
 (out/f'{flavor}_real_model.json').write_text(json.dumps(records,indent=2,ensure_ascii=False))
 print(json.dumps({k:item[k] for k in ['name','passed','executed','state_after']},ensure_ascii=False),result['reply'],flush=True)
print('SUMMARY',sum(r['passed'] for r in records),'/',len(records),flush=True)
