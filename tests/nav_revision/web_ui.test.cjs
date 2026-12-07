'use strict';

// Run with node --test; the console runs against fake HTTP and DOM only.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const staticDir = path.join(__dirname, '../../application/web_console/static');
const html = fs.readFileSync(path.join(staticDir, 'index.html'), 'utf8');
const script = fs.readFileSync(path.join(staticDir, 'console.js'), 'utf8');
const initial = {phase:'idle', mode:'idle', mapping_active:false, operation_enabled:true,
  model:{phase:'idle', unloaded:true, can_stop:false, enabled:true}};

test('gates model and mapping against authoritative state and pending requests', async () => {
  const element = () => ({value:'', classList:{toggle() {}}, replaceChildren() {}, addEventListener() {},
    getContext:() => ({clearRect() {}})});
  const nodes = Object.fromEntries([...html.matchAll(/\bid="([^"]+)"/g)].map(([, id]) => [id, element()]));
  const posts = [];
  let now = 10, response = initial, release, rejectPost = false;
  const reply = (data, ok = true) => ({ok, json:async () => data});
  const runtime = vm.createContext({
    document:{getElementById:id => nodes[id]},
    crypto:{randomUUID:() => 'test-tab'},
    performance:{now:() => now}, ResizeObserver:class {observe() {}}, Option:class {},
    setTimeout() {},
    fetch:async (url, options) => {
      if (url === '/api/v1/state') return reply(response);
      if (url === '/api/v1/maps') return reply({maps:[]});
      posts.push([url, options.method, JSON.parse(options.body)]);
      await new Promise(resolve => {release = resolve;});
      return rejectPost ? reply({message:'板端拒绝：模型尚未卸载'}, false) : reply({});
    },
  });
  const snapshot = async next => {
    response = next;
    now++;
    await vm.runInContext('poll()', runtime);
  };
  const controls = (mapping, load, stop) => assert.deepEqual(
    ['mapping','model-start','model-stop'].map(id => !nodes[id].disabled), [mapping,load,stop]);

  nodes['map-name'].value = 'test';
  await vm.runInContext(script, runtime);
  controls(true, true, false);
  const loading = nodes['model-start'].onclick();
  assert.equal(posts.at(-1)[0], '/api/v1/model/start');
  controls(false, false, false);
  await snapshot(initial); // A poll during the mutation is not proof of its result.
  now++;
  release();
  await loading;
  controls(false, false, false);

  const model = (phase, unloaded, can_stop) => ({...initial,
    model:{...initial.model, phase, unloaded, can_stop}});
  await snapshot(model('checking', false, true));
  controls(false, false, true);
  assert.equal(nodes['model-stop'].textContent, '取消加载');
  await snapshot(model('loading', false, true));
  controls(false, false, true);
  const stopping = nodes['model-stop'].onclick();
  assert.equal(posts.at(-1)[0], '/api/v1/model/stop');
  controls(false, false, false);
  release();
  await stopping;
  await snapshot(model('stopping', false, false));
  controls(false, false, false);
  await snapshot(model('ready', false, true));
  controls(false, false, true);
  assert.equal(nodes['model-stop'].textContent, '卸载模型');
  await snapshot(model('error', false, true)); // Runtime error does not imply released GPU.
  controls(false, true, true);
  await nodes.mapping.onclick();
  assert.equal(posts.length, 2);
  await snapshot(model('idle', undefined, false));
  controls(false, true, false);
  await snapshot(initial);
  controls(true, true, false);

  const mapping = nodes.mapping.onclick();
  assert.deepEqual(posts.at(-1), ['/api/v1/session/mapping','POST',{name:'test',reference_map_id:null}]);
  controls(false, false, false);
  now++;
  release();
  await mapping;
  controls(false, false, false);
  for (const phase of ['mapping_starting','mapping','finalizing','loading','error']) {
    await snapshot({...initial, phase, mapping_active:true});
    assert.equal(nodes['model-start'].disabled, true, phase);
    await nodes['model-start'].onclick();
    assert.equal(posts.length, 3);
  }
  await snapshot(initial);
  controls(true, true, false);
  rejectPost = true;
  const rejected = nodes.mapping.onclick();
  release();
  await rejected;
  assert.match(nodes.message.textContent, /板端拒绝/);
  now += 3000;
  await nodes['model-start'].onclick();
  assert.equal(posts.length, 4);
  controls(false, false, false);
  await snapshot({...initial,phase:'field_navigating',session_id:'s',map_version:'v',
    model:{phase:'ready'},field:{enabled:true,owner:true,active:true,ready:false,armed:false,events:[]}});
  nodes['field-prompt'].value='现在是什么状态';
  vm.runInContext('refresh()',runtime);
  assert.equal(nodes['field-send'].disabled,false,'chat must survive a disarmed base');
  assert.equal(nodes['field-pause'].disabled,false);
  assert.equal(nodes['field-resume'].disabled,false);
});
