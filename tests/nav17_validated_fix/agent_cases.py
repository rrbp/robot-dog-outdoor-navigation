"""Specific recorded incident plus navigation interaction regressions."""
from dog_nav_agent.agent import AgentCore
from agent_fixture import ScriptedLLM,RecordedBackend,PARAMS,replay_history,BAD,FAILED,SUCCEEDED

def make(script,state='FAILED',recorded=True):
 b=RecordedBackend(state);llm=ScriptedLLM(script);a=AgentCore(b,llm,PARAMS)
 if recorded:replay_history(a)
 return a,b,llm

def test_recorded_blocked_resume_does_not_invent_paused():
 a,b,llm=make([[('resume_navigation',{})],BAD['reply']])
 r=a.user_turn(BAD['user_text'])
 assert b.state=='FAILED' and not b.calls
 assert '导航已暂停' not in r['reply'] and '恢复导航未执行' in r['reply']

def test_new_destination_does_not_offer_resume():
 a,b,llm=make(['请指定地点。']);a.user_turn('去曹东楼入口')
 assert 'resume_navigation' not in [t['function']['name'] for t in llm.seen[0][1]]

def test_query_does_not_offer_resume_or_change_task():
 a,b,llm=make([[('get_robot_state',{})],'位置已查询。'],state='PAUSED');r=a.user_turn('我们在哪里')
 assert [c[0] for c in b.calls]==['get_robot_state'] and b.state=='PAUSED'
 assert 'resume_navigation' not in [t['function']['name'] for t in llm.seen[0][1]]

def test_failed_same_destination_gets_fresh_preview_and_start_and_free_model_reply():
 expected='这次目标已接收，正在规划前往曹东楼入口的路线。'
 a,b,llm=make([[('find_place',{'query':'曹东楼入口'})],[('preview_route',{'place_id':'曹东楼入口'})],[('start_navigation',{'place_id':'曹东楼入口'})],expected])
 r=a.user_turn('去曹东楼入口')
 assert [c[0] for c in b.calls]==['find_place','preview_route','start_navigation'] and b.started==1
 assert r['reply']==expected and not any(c['blocked'] for c in r['calls'])

def test_paused_continue_calls_resume_and_reports_actual_result():
 a,b,llm=make([[('resume_navigation',{})],'已恢复导航。'],state='PAUSED',recorded=False)
 r=a.user_turn('继续导航');assert b.state=='ACTIVE' and b.started==0
 assert r['reply']=='从当前位置重新规划。'
 assert 'resume_navigation' in [t['function']['name'] for t in llm.seen[0][1]]

def test_no_task_continue_reports_actual_no_task():
 a,b,llm=make([[('resume_navigation',{})],'已恢复导航。'],state=None,recorded=False)
 r=a.user_turn('继续导航');assert r['reply']=='没有可恢复的暂停任务。' and b.state is None and b.started==0

def test_failed_continue_does_not_silently_restart():
 a,b,llm=make([[('resume_navigation',{})],'没有任务。'])
 r=a.user_turn('继续导航');assert r['reply']=='没有可恢复的暂停任务。' and b.started==0 and b.state=='FAILED'

def test_distance_query_never_starts_navigation():
 a,b,llm=make([[('find_place',{'query':'曹东楼入口'})],[('preview_route',{'place_id':'曹东楼入口'})],'路线143.5米。'])
 a.user_turn('曹东楼入口有多远');assert [c[0] for c in b.calls]==['find_place','preview_route'] and b.started==0

def test_cancel_and_pause_report_state_and_remain_interactive():
 a,b,llm=make([[('pause_navigation',{})],'已暂停。',[('get_robot_state',{})],'位置已查询。',[('resume_navigation',{})],'已恢复。',[('cancel_navigation',{})],'已停下了。'],state='ACTIVE',recorded=False)
 assert a.user_turn('暂停导航')['reply']=='已暂停，目标保留。';assert b.state=='PAUSED'
 a.user_turn('还有电吗');assert b.state=='PAUSED'
 a.user_turn('继续导航');assert b.state=='ACTIVE'
 a.user_turn('取消导航');assert b.state=='CANCELED'

def test_recorded_terminal_events_preserve_real_state_and_reason():
 a,b,llm=make([],recorded=False)
 for e in [SUCCEEDED,FAILED]:
  r=a.handle_event(e['type'],e['detail'],e['status']);assert e['status']['state'] in r['reply'];assert r['llm_calls']==0 and not r['calls']
  if e is FAILED:assert 'NAV2_ABORTED:FOLLOWING' in r['reply'] and 'PAUSED' not in r['reply']

def test_cancel_success_is_not_hidden_by_later_blocked_resume():
 a,b,llm=make([[('cancel_navigation',{})],[('resume_navigation',{})],'导航已取消。'],state='ACTIVE',recorded=False)
 r=a.user_turn('取消导航')
 assert b.state=='CANCELED' and [c[0] for c in b.calls]==['cancel_navigation']
 assert '导航已取消。' in r['reply'] and '恢复导航未执行' in r['reply']

def test_start_success_keeps_model_wording_and_reports_later_blocked_action():
 reply='目标已经接单，我正在规划去曹东楼入口的路线。'
 a,b,llm=make([[('find_place',{'query':'曹东楼入口'})],[('preview_route',{'place_id':'曹东楼入口'})],[('start_navigation',{'place_id':'曹东楼入口'})],[('resume_navigation',{})],reply])
 r=a.user_turn('去曹东楼入口')
 assert b.state=='ACTIVE' and b.started==1
 assert r['reply'].startswith(reply) and '恢复导航未执行' in r['reply']
