"""Actual field-chat PTY QA: status/places/logs/quit only, no Agent or arm."""
from pathlib import Path
import json,os,time,pexpect
ROOT=Path('/home/zhaolab/outdoor_navigation')
assert os.environ.get('ROS_DOMAIN_ID')=='0' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
run=Path((ROOT/'runs/outdoor_field/latest_run.txt').read_text().strip())
out=run/'readiness_probe';out.mkdir(exist_ok=True)
result={'scope':'real CLI /status /places /logs /quit only; quit disarms+cancels; no arm/goal/LLM',
        'run':str(run),'discovery_wait_s':3.0,'commands':[]}
child=None
with (out/'cli_screen.log').open('w') as screen:
    try:
        child=pexpect.spawn(str(ROOT/'.venv_cli/bin/python'),[str(ROOT/'application/scripts/field_chat.py')],
                            encoding='utf-8',timeout=30,dimensions=(45,160))
        child.logfile=screen
        child.expect('你 ›')
        time.sleep(3)
        child.sendline('/status');result['commands'].append('/status')
        child.expect_exact('日志目录：'+str(run))
        status=child.before+child.after;result['status_screen']=status
        child.sendline('/places');result['commands'].append('/places')
        child.expect_exact('小路入口2 | 停靠点已配置')
        result['places_screen']=child.before+child.after
        child.sendline('/logs');result['commands'].append('/logs')
        child.expect_exact('日志目录：'+str(run))
        child.sendline('/quit');result['commands'].append('/quit')
        child.expect(pexpect.EOF);result['exit_screen']=child.before
        child.close();result['exit_code']=child.exitstatus
        result['checks']={'status_robot_service_ready':'定位：' in status and '定位/地图/任务：' not in status,
                          'base_received':'BaseState：连接=' in status,
                          'all_lifecycle_services_ready':'等待/未确认' not in status,
                          'no_service_unavailable':'等待终端1启动' not in status and '未确认执行结果' not in status,
                          'six_places':'曹东楼入口 | 停靠点已配置' in result['places_screen'],
                          'clean_exit':child.exitstatus==0 and '停止结果：' in result['exit_screen']}
        result['passed']=all(result['checks'].values())
    except Exception as error:result.update(passed=False,error=repr(error))
    finally:
        if child is not None and child.isalive():
            child.sendline('/quit');child.expect(pexpect.EOF);child.close()
(out/'cli_verification.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
print(json.dumps({'passed':result['passed'],'checks':result.get('checks'),'error':result.get('error'),
                  'report':str(out/'cli_verification.json')},ensure_ascii=False))
raise SystemExit(0 if result['passed'] else 1)
