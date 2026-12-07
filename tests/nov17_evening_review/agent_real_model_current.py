"""Real local Qwen4B + installed Agent; in-memory backend only, no ROS interface."""
import sys,json,time,copy,hashlib
from pathlib import Path
R=Path('/home/zhaolab/outdoor_navigation');OUT=R/'runs/nov17_evening_review_20261117/executive'
sys.path.insert(0,str(R/'tests/nav17_validated_fix'))
from agent_fixture import RecordedBackend,PARAMS
from dog_nav_agent.agent import AgentCore
from dog_nav_agent.llm import LLM
import dog_nav_agent.prompt as installed_prompt
import dog_nav_agent.agent as installed_agent
class Backend(RecordedBackend):
    def __init__(self,state):
        super().__init__(state);self.resumes=0
        self.status.update(task_id='task-mock-old',place_id='曹东楼入口',place_name='曹东楼入口')
        if state!='FAILED':
            self.status.update(failure_reason='',has_last_error=False,last_error_code=0,last_error_msg='',
                               has_feedback=False,phase='PAUSED' if state=='PAUSED' else 'PLANNING',
                               progress_text='已暂停：operator_takeover' if state=='PAUSED' else '')
    def call(self,name,args):
        if name=='resume_navigation':
            self.calls.append((name,copy.deepcopy(args)))
            if self.state not in ('PAUSED','FAILED','CANCELED'):return {'success':False,'message':'没有可继续的任务。'}
            previous=self.state;self.state='ACTIVE';self.resumes+=1
            if previous in ('FAILED','CANCELED'):self.status['task_id']='task-mock-retry'
            self.status.update(state='ACTIVE',failure_reason='')
            return {'success':True,'message':'已从当前位置重新规划原目标。'}
        return super().call(name,args)
class TraceLLM(LLM):
    def __init__(self):super().__init__(timeout_s=60);self.trace=[]
    def chat(self,messages,tools=None,tool_choice='auto'):
        result,secs=super().chat(messages,tools,tool_choice)
        self.trace.append(dict(messages=copy.deepcopy(messages),tools=copy.deepcopy(tools),response=result,seconds=secs))
        return result,secs
cases=[('unique_new_goal',None,'去曹东楼入口'),('continue_failed','FAILED','继续导航'),('continue_canceled','CANCELED','继续导航'),('query_paused','PAUSED','现在导航是什么状态'),('new_goal_after_fault','PAUSED','去曹东楼入口'),('cancel_active','ACTIVE','取消导航')]
records=[]
provenance={k:dict(path=m.__file__,sha256=hashlib.sha256(Path(m.__file__).read_bytes()).hexdigest()) for k,m in [('prompt',installed_prompt),('agent',installed_agent)]}
for name,state,text in cases:
    b=Backend(state);llm=TraceLLM();a=AgentCore(b,llm,PARAMS)
    if state:
        etype='task_paused' if state=='PAUSED' else 'task_accepted' if state=='ACTIVE' else 'task_finished'
        detail={'reason':'base not armed (TILT)' if name=='new_goal_after_fault' else 'test_fixture'}
        a.handle_event(etype,detail,dict(b.status,state=state))
    result=a.user_turn(text);executed=[n for n,args in b.calls]
    if name in ('unique_new_goal','new_goal_after_fault'):
        passed=b.started==1 and all(x in executed for x in ('find_place','preview_route','start_navigation')) and 'resume_navigation' not in executed
    elif name in ('continue_failed','continue_canceled'):
        passed=b.resumes==1 and b.state=='ACTIVE' and executed==['resume_navigation']
    elif name=='query_paused':
        passed=b.state=='PAUSED' and 'get_navigation_status' in executed and not any(n in executed for n in ('start_navigation','resume_navigation','pause_navigation','cancel_navigation'))
    else:passed=b.state=='CANCELED' and 'cancel_navigation' in executed
    item=dict(name=name,input=text,model=llm.model,passed=passed,before=state,after=b.state,executed=executed,result=result,model_trace=llm.trace)
    records.append(item);(OUT/'agent_current_real_qwen4b.json').write_text(json.dumps(dict(provenance=provenance,cases=records),ensure_ascii=False,indent=2))
    print(json.dumps({k:item[k] for k in ('name','passed','executed','after')},ensure_ascii=False),result['reply'],flush=True)
print('SUMMARY',sum(x['passed'] for x in records),'/',len(records),flush=True)
assert 'dog_nav_agent.backend_ros' not in sys.modules
raise SystemExit(0 if all(x['passed'] for x in records) else 1)
