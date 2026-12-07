import sys,json,asyncio,time
from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/qwen4b_switch_20261116'
sys.path.insert(0,str(root));sys.path.insert(0,str(root/'navigation_agent/src/dog_nav_agent'))
from application.voice.config import QWEN_MODEL,SYSTEM_PROMPT
from dog_nav_agent.llm import LLM
async def main():
 llm=LLM();assert llm.model==QWEN_MODEL=='Qwen3.5-4B';start=time.monotonic();first=None;chunks=[]
 async for item in llm.chat_stream([dict(role='system',content=SYSTEM_PROMPT),dict(role='user',content='你好，请简单介绍一下你能帮我做什么。')]):
  if item.get('content'):
   if first is None:first=time.monotonic()-start
   chunks.append(item['content'])
 result=dict(model=llm.model,text=''.join(chunks),first_text_s=first,total_s=time.monotonic()-start,scope='voice text client only; no microphone, ASR or TTS')
 (out/'stream.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));print(result);assert result['text']
asyncio.run(main())
