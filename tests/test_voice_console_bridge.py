"""Exercise the real HTTP/WS bridge with a fake Agent; no ROS or audio devices."""
import ast
import asyncio
from collections import deque
from functools import partial
import importlib.util
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
import uuid
from unittest.mock import patch

from aiohttp import ClientSession, WSMsgType, web

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'application/web_console'))
spec = importlib.util.spec_from_file_location('navigation_console_http', ROOT / 'application/web_console/server.py')
console = importlib.util.module_from_spec(spec)
spec.loader.exec_module(console)
from voice_bridge import proxy_websocket


def field_class():
    # Execute the actual methods with a fake ROS transport, rather than importing
    # a ROS runtime or duplicating the reply association implementation.
    tree = ast.parse((ROOT / 'application/web_console/field_agent.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'FieldAgent')
    cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in ('send','_trace','_event')]
    module = ast.Module(body=[cls], type_ignores=[])
    space = {'String':lambda **kw:SimpleNamespace(**kw), 'json':json, 'time':time, 'uuid':uuid}
    exec(compile(ast.fix_missing_locations(module), '<actual FieldAgent methods>', 'exec'), space)
    return space['FieldAgent']


class FieldReplyChecks(unittest.TestCase):
    def make_field(self):
        f = field_class()()
        f.lock = threading.Lock()
        f.session = 's1'; f.revoked = False; f.pending = None; f.pending_user_seq = None
        f.events = deque(maxlen=100); f.responses = deque(maxlen=100); f.seq = 0
        f.node = SimpleNamespace(get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100)))
        f.sent=[]
        f.publisher=SimpleNamespace(get_subscription_count=lambda:1, publish=lambda msg:f.sent.append(msg.data))
        f.pause_order=f.pause_inflight=0; f.mode_request=None
        f.voice_publisher=SimpleNamespace(get_subscription_count=lambda:1, publish=lambda m:f.sent.append(json.loads(m.data)["text"]))
        return f

    def test_only_matching_completed_user_trace_is_associated(self):
        f=self.make_field()
        receipt=f.send('去东门', source='voice')
        self.assertEqual(f.sent,['去东门'])
        self.assertEqual(f.events[-1]['source'],'voice')
        def trace(kind, text, stamp, reply):
            f._trace(SimpleNamespace(data=json.dumps({'kind':kind,'user_text':text,'request_id':f.pending_request_id,
                'stamp':{'sec':0,'nanosec':stamp},'reply':reply,'llm_error':None})))
        trace('event','去东门',101,'另一任务结束')
        trace('user','其他请求',101,'无关回复')
        trace('user','去东门',99,'旧回复')
        self.assertEqual(list(f.responses),[])
        trace('user','去东门',101,'目标已经接受')
        self.assertEqual(f.responses[-1],{'user_seq':receipt['user_seq'],'text':'目标已经接受','llm_error':None})
        self.assertIsNone(f.pending)
        second=f.send('现在在哪里')
        self.assertGreater(second['user_seq'],receipt['user_seq'])


class BridgeChecks(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.received=[]
        self.upstream_closed=asyncio.Event()
        async def websocket(request):
            self.assertEqual(request.headers['Origin'],f'http://{request.host}')
            ws=web.WebSocketResponse()
            await ws.prepare(request)
            try:
                async for message in ws:
                    if message.type==WSMsgType.TEXT:
                        data=message.json(); self.received.append(data)
                        await ws.send_json({'type':'echo','value':data})
            finally:
                self.upstream_closed.set()
            return ws
        app=web.Application(); app.router.add_get('/ws',websocket)
        self.runner=web.AppRunner(app); await self.runner.setup()
        self.site=web.TCPSite(self.runner,'127.0.0.1',0); await self.site.start()
        port=self.site._server.sockets[0].getsockname()[1]
        self.proxy=patch.object(console,'proxy_websocket',partial(proxy_websocket,address=('127.0.0.1',port)))
        self.proxy.start()
        self.server=console.ThreadingHTTPServer(('127.0.0.1',0),console.Handler)
        s=self.server
        s.hosts={'127.0.0.1'}; s.local_control=True; s.control=threading.Lock(); s.closing=threading.Event()
        self.live={'phase':'field_navigating','session_id':'s1','map_version':'m1','inputs':{'phase':'running'}}
        s.workflow=SimpleNamespace(snapshot=lambda:dict(self.live), closing=threading.Event())
        s.field=FieldReplyChecks().make_field(); s.field_owner='owner-1234567890123456'; s.field_deadline=time.monotonic()+100
        s.model=SimpleNamespace(snapshot=lambda:{'phase':'ready'})
        s.voice=SimpleNamespace(ensure=lambda:{'success':True,'websocket':'/api/v1/voice/ws'})
        self.base=f'http://127.0.0.1:{s.server_address[1]}'
        self.thread=threading.Thread(target=s.serve_forever,daemon=True);self.thread.start()
        self.client=ClientSession()

    async def asyncTearDown(self):
        self.server.closing.set()
        await self.client.close()
        await asyncio.to_thread(self.server.shutdown)
        self.server.server_close(); self.thread.join()
        self.proxy.stop()
        await self.runner.cleanup()

    async def test_8770_http_and_websocket_share_context_and_transport(self):
        headers={'X-Console-Client':self.server.field_owner,'Origin':self.base}
        async with self.client.post(self.base+'/api/v1/voice/start',json={'session_id':'s1','map_version':'m1'},headers=headers) as r:
            self.assertEqual(r.status,202)
        url=self.base+'/api/v1/voice/ws?session_id=s1&map_version=m1&client_id='+self.server.field_owner
        async with self.client.ws_connect(url,headers={'Origin':self.base}) as ws:
            await ws.send_json({'type':'start','response_mode':'navigation'})
            self.assertEqual((await ws.receive_json())['value']['response_mode'],'navigation')
            async with self.client.post(self.base+'/api/v1/field/chat',headers=headers,
                json={'session_id':'s1','map_version':'m1','text':'去东门','source':'voice'}) as r:
                receipt=await r.json(); self.assertEqual(r.status,200)
            self.assertEqual(self.server.field.sent,['去东门'])
            self.assertEqual(receipt['user_seq'],1)
            await ws.send_json({'type':'reply','turn':1,'text':'已收到目标'})
            self.assertEqual((await ws.receive_json())['value']['text'],'已收到目标')
        await asyncio.wait_for(self.upstream_closed.wait(),3)

    async def test_wrong_owner_and_stale_map_are_rejected_before_voice_start(self):
        for client,version,status in [('other-1234567890123456','m1',403),(self.server.field_owner,'old',409)]:
            async with self.client.post(self.base+'/api/v1/voice/start',headers={'X-Console-Client':client},
                json={'session_id':'s1','map_version':version}) as r:
                self.assertEqual(r.status,status)

    async def test_lost_lease_closes_ws_without_renewing_it(self):
        url=self.base+'/api/v1/voice/ws?session_id=s1&map_version=m1&client_id='+self.server.field_owner
        async with self.client.ws_connect(url,headers={'Origin':self.base}) as ws:
            self.server.field_deadline=time.monotonic()-1
            message=await asyncio.wait_for(ws.receive(),3)
            self.assertIn(message.type,(WSMsgType.CLOSED,WSMsgType.CLOSE,WSMsgType.ERROR))
        self.assertLess(self.server.field_deadline,time.monotonic())

    async def test_model_ready_chat_without_workflow_sensors_or_field(self):
        self.server.workflow=self.server.field=None
        headers={'X-Console-Client':'chat-only-1234567890','Origin':self.base}
        async with self.client.post(self.base+'/api/v1/voice/start',headers=headers,
                json={'response_mode':'chat'}) as response:
            self.assertEqual(response.status,202)
        url=self.base+'/api/v1/voice/ws?response_mode=chat&client_id=chat-only-1234567890'
        async with self.client.ws_connect(url,headers={'Origin':self.base}) as ws:
            await ws.send_json({'type':'start','response_mode':'chat','volume':.4})
            self.assertEqual((await ws.receive_json())['value']['volume'],.4)
            await ws.send_json({'type':'volume','volume':0})
            self.assertEqual((await ws.receive_json())['value'],{'type':'volume','volume':0})
            self.server.model.snapshot=lambda:{'phase':'stopping'}
            message=await asyncio.wait_for(ws.receive(),3)
            self.assertIn(message.type,(WSMsgType.CLOSED,WSMsgType.CLOSE,WSMsgType.ERROR))

    async def test_chat_requires_model_and_cannot_survive_transition_to_field(self):
        headers={'X-Console-Client':'chat-only-1234567890'}
        self.live['phase']='idle'
        self.server.model.snapshot=lambda:{'phase':'loading'}
        async with self.client.post(self.base+'/api/v1/voice/start',headers=headers,
                json={'response_mode':'chat'}) as response:
            self.assertEqual(response.status,409)
        self.server.model.snapshot=lambda:{'phase':'ready'}
        url=self.base+'/api/v1/voice/ws?response_mode=chat&client_id=chat-only-1234567890'
        async with self.client.ws_connect(url,headers={'Origin':self.base}) as ws:
            self.live['phase']='field_starting'
            message=await asyncio.wait_for(ws.receive(),3)
            self.assertIn(message.type,(WSMsgType.CLOSED,WSMsgType.CLOSE,WSMsgType.ERROR))


if __name__=='__main__':
    unittest.main()
