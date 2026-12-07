'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');
const code = fs.readFileSync(path.join(__dirname, '../application/web_console/static/voice.js'), 'utf8');

function fixture() {
  const nodes = Object.fromEntries(['voice-start','voice-stop','voice-interrupt','voice-status','voice-error','voice-asr',
    'field-result','field-prompt','voice-ptt-mode','voice-ptt','voice-pause','voice-model-status','voice-unload','voice-reply','voice-mode','voice-volume','voice-volume-value','voice-record']
    .map(k => [k, {disabled:false, textContent:'',value:'100'}]));
  const storage = new Map();
  const posts = [], sockets = [];
  class Socket {
    static OPEN = 1;
    constructor(url) {this.url=String(url); this.readyState=1; this.sent=[]; sockets.push(this);}
    send(text) {this.sent.push(JSON.parse(text));}
    close() {this.readyState=3;}
  }
  const runtime = vm.createContext({
    $:key => nodes[key], online:true, fieldStopping:false,
    state:{phase:'field_navigating',session_id:'s1',map_version:'m1',model:{phase:'ready'},
      field:{owner:true,pending:false,responses:[]}},
    lastStateAt:0, performance:{now:()=>1}, clientId:'browser-owner-123456',
    URL, URLSearchParams, WebSocket:Socket, location:{href:'http://localhost:8770/',protocol:'http:'},
    window:{addEventListener() {}},
    streamAgentMessage:()=>{throw Error("Browser must never forward spoken replies");},
    interruptAgentRequest() {},
    localStorage:{getItem:k=>storage.get(k)??null,setItem:(k,v)=>storage.set(k,String(v))},
    api:async (url, method, body) => {
      posts.push({url, method, body});
      return url==='/voice/start' ? {websocket:'/api/v1/voice/ws'} : {success:true,user_seq:7};
    },
  });
  vm.runInContext(`
    const context=()=>({session_id:state.session_id,map_version:state.map_version});
    const currentContext=c=>c.session_id===state.session_id&&c.map_version===state.map_version;
    let order=0; const nextFieldOrder=()=>++order;
    
    const refresh=()=>window.navigationVoice?.refresh();
  `, runtime);
  vm.runInContext(code, runtime);
  const flush=async()=>{for(let i=0;i<8;i++)await Promise.resolve();};
  const receive=async frame=>{sockets.at(-1).onmessage({data:JSON.stringify(frame)});await flush();};
  const start=async()=>{await nodes['voice-start'].onclick(); sockets.at(-1).onopen(); await receive({type:'ready'});};
  return {nodes,posts,sockets,runtime,receive,start,flush,storage};
}

test('same-origin voice submits once to the current Agent and matches the actual reply', async()=>{
  const f=fixture(); await f.start(); const ws=f.sockets[0];
  assert.match(ws.url,/^ws:\/\/localhost:8770\/api\/v1\/voice\/ws/);
  assert.equal(ws.sent[0].response_mode,'agent');
  await f.receive({type:'asr',text:'去东门',final:false});
  assert.equal(f.posts.length,1);
  await f.receive({type:'turn',text:'去东门',turn:1});
  await f.receive({type:'tool_notice',turn:1});
  assert.equal(f.nodes['voice-status'].textContent,'请稍后，正在查询地图信息');
  await f.receive({type:'delta',turn:1,text:'东门'});
  await f.receive({type:'done',turn:1,text:'东门导航已接单。'});
  assert.equal(f.nodes['voice-reply'].textContent,'东门导航已接单。');
  assert.deepEqual(f.posts.map(p=>p.url),['/voice/start']);
  assert.equal(ws.sent.filter(v=>v.type==='reply').length,0);
});
test('replay is opt-in and records only confirmed navigation submissions', async()=>{
  const off=fixture(); await off.start();
  assert.equal(off.sockets[0].sent[0].review,undefined);
  const f=fixture();
  f.nodes['voice-record'].checked=true;
  await f.start();
  assert.deepEqual(f.sockets[0].sent[0].review,{session_id:'s1',map_version:'m1'});
  assert.equal(f.nodes['voice-record'].disabled,true);
  await f.receive({type:'turn',text:'去东门',turn:1});
  assert.equal(f.sockets[0].sent[0].agent_map.map_version,'m1');
  assert.equal(f.sockets[0].sent[0].agent_client,'browser-owner-123456');
  f.nodes['voice-stop'].onclick();
  assert.equal(f.nodes['voice-record'].disabled,false);
});

test('interrupt and close voice never send a navigation cancellation', async()=>{
  const f=fixture(); await f.start(); await f.receive({type:'turn',text:'去东门',turn:1});
  f.nodes['voice-interrupt'].onclick();
  f.runtime.state.field.responses=[{user_seq:7,text:'late'}];
  vm.runInContext('refresh()',f.runtime);
  assert.equal(f.sockets[0].sent.filter(x=>x.type==='reply').length,0);
  f.nodes['voice-stop'].onclick();
  assert.equal(f.sockets[0].readyState,3);
  assert.deepEqual(f.posts.map(x=>x.url),['/voice/start']);
});
test('map change keeps microphone, updates its map context and drops stale recognition', async()=>{
  const f=fixture(); await f.start(); f.runtime.state.map_version='m2'; f.runtime.state.map_id='new';
  f.runtime.map={id:'new',version:'m2',annotations:[{name:'东门'}]};
  vm.runInContext('refresh()',f.runtime);
  const ws=f.sockets[0]; assert.equal(ws.readyState,1);
  assert.equal(ws.sent.at(-1).review.map_version,'m2');
  assert.equal(ws.sent.at(-1).context_revision,1);
  await f.receive({type:'turn',text:'去旧地点',turn:1,context_revision:0});
  assert.equal(f.posts.length,1);
  await f.receive({type:'turn',text:'去东门',turn:2,context_revision:1});
  assert.equal(f.nodes['voice-asr'].textContent,'识别结果：去东门');
});
test('API rejection is displayed and spoken without retry or false acceptance', async()=>{
  const f=fixture(); await f.start();
  await f.receive({type:'turn',text:'去东门',turn:1});
  await f.receive({type:'agent_error',turn:1,message:'现场 Agent 尚未连接。'});
  assert.match(f.nodes['voice-error'].textContent,/尚未连接/);
  assert.equal(f.sockets[0].readyState,1);
});

test('same Agent receives speech without a map, sensors, or an active field session', async()=>{
  const f=fixture();
  f.runtime.state={phase:'idle',session_id:null,map_version:null,model:{phase:'ready'},field:{enabled:false}};
  vm.runInContext('refresh()',f.runtime);
  assert.equal(f.nodes['voice-start'].disabled,false);
  await f.start();
  assert.equal(f.posts[0].body.response_mode,'agent');
  assert.equal(f.sockets[0].sent[0].response_mode,'agent');
  await f.receive({type:'turn',turn:1,text:'你好'});
  await f.receive({type:'delta',turn:1,text:'你好，'});
  await f.receive({type:'delta',turn:1,text:'有什么想聊的？'});
  assert.equal(f.nodes['voice-reply'].textContent,'你好，有什么想聊的？');
  assert.deepEqual(f.posts.map(p=>p.url),['/voice/start']);
  f.runtime.state.map_version='browse-another-map';
  vm.runInContext('refresh()',f.runtime);
  assert.equal(f.sockets[0].readyState,1);
  f.runtime.state.model.phase='stopping';
  vm.runInContext('refresh()',f.runtime);
  assert.equal(f.sockets[0].readyState,3);
  assert.equal(f.nodes['voice-start'].disabled,true);
});

test('localization preview and Nav2 startup keep the same socket; typed input reaches TTS', async()=>{
  const f=fixture(); f.runtime.state.phase='idle'; await f.start();
  for(const phase of ['loading','localizing','field_starting','field_navigating']) {
    f.runtime.state.phase=phase;
    vm.runInContext('refresh()',f.runtime);
    assert.equal(f.sockets[0].readyState,1);
  }
  assert.equal(f.sockets.length,1);
  assert.equal(f.posts.length,1);
  const input=f.runtime.window.navigationVoice.sendTyped('你好',23);
  assert.equal(input,true);
  assert.equal(f.sockets[0].sent.at(-1).type,'text');
  await f.receive({type:'turn',source:'typed',turn:1,text:'你好',order:23,operator_revision:1});
  await f.receive({type:'delta',turn:1,text:'你好。'});
  await f.receive({type:'delta',turn:1,text:'我是小浙。'});
  assert.equal(f.nodes['field-result'].textContent,'你好。我是小浙。');
  assert.equal(f.sockets[0].sent.filter(v=>v.type==='reply').length,0);
});

test('volume applies on start, during playback and mute, and survives reconnect preference', async()=>{
  const f=fixture();
  f.nodes['voice-volume'].value='40'; f.nodes['voice-volume'].oninput();
  await f.start();
  const ws=f.sockets[0];
  assert.equal(ws.sent[0].volume,.4);
  f.nodes['voice-volume'].value='0'; f.nodes['voice-volume'].oninput();
  assert.deepEqual(ws.sent.at(-1),{type:'volume',volume:0});
  assert.equal(f.nodes['voice-volume-value'].textContent,'0%');
  assert.equal(f.nodes['voice-volume'].value, '0');
  f.nodes['voice-stop'].onclick(); await f.start();
  assert.equal(f.sockets[1].sent[0].volume,0);
  assert.equal(f.posts.length,2);
});

test('pause and resume keep the same voice connection without stopping playback', async()=>{
  const f=fixture(); await f.start();
  f.nodes['voice-pause'].onclick();
  assert.deepEqual(f.sockets[0].sent.at(-1),{type:'input_pause'});
  await f.receive({type:'input_state',paused:true});
  assert.equal(f.nodes['voice-pause'].textContent,'恢复收音');
  f.nodes['voice-pause'].onclick();
  assert.deepEqual(f.sockets[0].sent.at(-1),{type:'input_resume'});
  assert.equal(f.sockets.length,1);
  assert.equal(f.posts.length,1);
});


test('an ASR takeover is submitted outside the busy check and a repeated final is deduplicated', async()=>{
  const f=fixture(); await f.start();
  f.runtime.chatPending=true; f.runtime.state.field.pending=true;
  await f.receive({type:'turn',text:'我要遥控',turn:3});
  await f.receive({type:'turn',text:'我要遥控',turn:3});
  assert.equal(f.posts.length,1);
  assert.equal(f.nodes['voice-asr'].textContent,'识别结果：我要遥控');
});

test('press release commits once; losing focus cancels', async()=>{
  const f=fixture(); f.nodes['voice-ptt-mode'].checked=true;
  await f.start(); const ws=f.sockets[0];
  assert.equal(ws.sent[0].push_to_talk,true);
  const hold=f.nodes['voice-ptt'];
  hold.setPointerCapture=()=>{};
  const down=()=>hold.onpointerdown({type:'pointerdown',button:0,pointerId:1,preventDefault(){}});
  down(); hold.onpointerup(); hold.onlostpointercapture();
  down(); hold.onblur(); hold.onpointerup();
  assert.deepEqual(ws.sent.filter(v=>v.type.startsWith('ptt_')).map(v=>v.type),
                   ['ptt_begin','ptt_end','ptt_begin','ptt_cancel']);
});

test('local pause invalidates queued voice messages', async()=>{
  const f=fixture(); await f.start();
  f.runtime.window.navigationVoice.invalidateForOperator();
  assert.equal(f.sockets[0].sent.at(-1).type,'operator_input');
  await f.receive({type:'turn',turn:4,text:'导航去旧目标'});
  assert.equal(f.posts.filter(p=>p.url==='/agent/chat').length,0);
  await f.receive({type:'turn',turn:5,text:'导航去东门',operator_revision:1});
  assert.equal(f.nodes['voice-asr'].textContent,'识别结果：导航去东门');
});

test('web Agent accepts chat with no map and decodes cumulative NDJSON across UTF-8 chunks', async()=>{
  const source=fs.readFileSync(path.join(__dirname,'../application/web_console/static/console.js'),'utf8');
  const routes=[];
  const actual=[
    {type:'accepted',order:1},
    {type:'progress',text:'小浙'},
    {type:'progress',text:'小浙在这里'},
    {type:'final',text:'小浙在这里。'}
  ];
  let truncate=false;
  const runtime=vm.createContext({TextDecoder,AbortController,clientId:'client-a',activeAgentRequest:null,
    context:()=>({session_id:null,map_version:null}),
    api:async()=>({order:1}),
    fetch:async(url,options)=>{
      routes.push([url,options]);
      const data=new TextEncoder().encode(actual.slice(0,truncate?2:4).map(f=>JSON.stringify(f)).join('\n'));
      let offset=0;
      return {ok:true,body:new ReadableStream({pull(c){
        if(offset>=data.length){c.close();return;}
        c.enqueue(data.slice(offset,offset+2)); offset+=2;
      }})};
    }});
  vm.runInContext(source.slice(source.indexOf('function interruptAgentRequest('),
    source.indexOf("for (const [button, high_speed]")),runtime);
  const seen=[];
  runtime.observe=e=>seen.push([e.type,e.text]);
  await vm.runInContext("streamAgentMessage('你好','voice',1,observe)",runtime);
  assert.equal(routes[0][0],'/api/v1/agent/chat');
  assert.equal(routes[0][1].headers['X-Console-Client'],'client-a');
  assert.deepEqual(JSON.parse(routes[0][1].body),{session_id:null,map_version:null,text:'你好',source:'voice',order:1});
  assert.deepEqual(seen,[['progress','小浙'],['progress','小浙在这里'],['final','小浙在这里。']]);
  truncate=true;
  await assert.rejects(vm.runInContext("streamAgentMessage('继续','text',2,observe)",runtime),/尚未收到完整回复/);
});

test('an interrupted request ignores its late progress before the next turn speaks',async()=>{
  const f=fixture(); await f.start();
  await f.receive({type:'turn',turn:1,text:'去东门'});
  await f.receive({type:'interrupted',turn:1});
  await f.receive({type:'delta',turn:1,text:'旧回复'});
  await f.receive({type:'turn',turn:2,text:'暂停导航'});
  await f.receive({type:'done',turn:1,text:'旧回复'});
  await f.receive({type:'delta',turn:2,text:'已暂停'});
  assert.equal(f.nodes['voice-reply'].textContent,'已暂停');
  assert.equal(f.sockets[0].sent.filter(x=>x.type==='reply').length,0);
});

test('voice opens directly in an existing localization preview with Qwen ready', async()=>{
  const f=fixture();
  f.runtime.state.phase='localizing'; f.runtime.state.field={enabled:true,active:false,owner:false};
  vm.runInContext('refresh()',f.runtime);
  assert.equal(f.nodes['voice-start'].disabled,false);
  await f.start();
  assert.equal(f.posts.length,1);
  assert.equal(f.posts[0].url,'/voice/start');
  assert.equal(f.sockets[0].sent[0].response_mode,'agent');
});
