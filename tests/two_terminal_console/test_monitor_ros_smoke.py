"""Real ROS diagnostic-context smoke; isolated domain82, no hardware or model."""
from pathlib import Path
import importlib.util,json,os,tempfile,threading,time

assert os.environ.get('ROS_DOMAIN_ID')=='82'
assert os.environ.get('ROS_LOCALHOST_ONLY')=='1'
ROOT=Path('/home/zhaolab/outdoor_navigation')
spec=importlib.util.spec_from_file_location('field_session',ROOT/'application/scripts/outdoor_field_session.py')
session=importlib.util.module_from_spec(spec);spec.loader.exec_module(session)
stopping=threading.Event();errors=[];lines=[]
with tempfile.TemporaryDirectory(prefix='field_monitor_domain82_') as folder:
    directory=Path(folder)
    def monitor():
        try:session.monitor_inputs(stopping,lines.append,directory)
        except BaseException as error:errors.append(repr(error))
    thread=threading.Thread(target=monitor);thread.start()
    try:
        time.sleep(3)
        assert thread.is_alive(),errors
        report=json.loads((directory/'runtime_status.json').read_text())
        assert report['phase']=='waiting_inputs',report
        assert len(report['inputs_missing_or_stale'])==9,report
        assert report['localization']['state']=='UNKNOWN',report
        assert all(value=='waiting_service' for value in report['lifecycle_not_active'].values()),report
        assert not (directory/'runtime_status.json.tmp').exists()
    finally:
        stopping.set();thread.join(timeout=5)
    assert not thread.is_alive() and not errors,errors
    result={'passed':True,'domain':82,'scope':'diagnostic node only; no hardware/model/control',
                      'phase':report['phase'],'missing_topics':report['inputs_missing_or_stale'],
                      'clean_thread_exit':True,'errors':errors}
    output=ROOT/'runs/two_terminal_console';output.mkdir(parents=True,exist_ok=True)
    (output/'monitor_ros_smoke_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps(result,ensure_ascii=False))
