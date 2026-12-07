"""Real local 4B, production AgentCore, mock navigation only. No ROS or robot I/O."""
import json,time,asyncio,yaml
from pathlib import Path
from dog_nav_agent.llm import LLM
from dog_nav_agent.agent import AgentCore
from dog_nav_agent.mock_backend import MockBackend
from dog_nav_agent.evaluate import seq_ok,args_ok
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/qwen4b_switch_20261116'
params=yaml.safe_load((root/'navigation_agent/src/dog_nav_bringup/config/agent_params.yaml').read_text())['/**']['ros__parameters']
llm=LLM(timeout_s=20);assert llm.model=='Qwen3.5-4B' and llm.healthy()
result={'model':llm.model,'backend':'MockBackend; no ROS, real goal or motion publisher','cases':[]}
result['plain_chat'],result['plain_chat_s']=llm.chat([{'role':'user','content':'请用一句中文介绍你能如何协助用户。'}])
assert result['plain_chat'].get('content')
cases=yaml.safe_load((root/'navigation_agent/eval/testset.yaml').read_text())
wanted={'go_01','far_01','rs_01','rs_02','st_01','stop_01','chat_01'}
for case in cases:
 if case['id'] not in wanted:continue
 p=dict(params,**case.get('params',{}));backend=MockBackend(str(Path(p['map_root'])/'current'),p,case.get('scenario',{}));agent=AgentCore(backend,llm,p)
 for turn in case['turns']:
  start=time.monotonic();reply=agent.user_turn(turn['say']);calls=[c['name'] for c in reply['calls'] if not c['blocked']]
  row=dict(id=case['id'],text=turn['say'],seconds=time.monotonic()-start,passed=seq_ok(calls,turn) and args_ok(reply['calls'],turn) and not reply.get('llm_error'),output=reply)
  result['cases'].append(row);print(row['id'],row['passed'],calls,round(row['seconds'],2),flush=True)
  (out/'agent_validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
async def stream():
 chunks=[];start=time.monotonic();first=None
 async for chunk in llm.chat_stream([{'role':'user','content':'用一句话解释什么是地图。'}]):
  if chunk.get('content'):
   if first is None:first=time.monotonic()-start
   chunks.append(chunk['content'])
 return dict(text=''.join(chunks),first_text_s=first,total_s=time.monotonic()-start)
result['stream']=asyncio.run(stream());assert result['stream']['text']
result['passed']=all(c['passed'] for c in result['cases'])
(out/'agent_validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));print('passed',result['passed'],flush=True)
assert result['passed']
