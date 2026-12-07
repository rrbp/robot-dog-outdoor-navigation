'use strict';

// Unified voice controller: connects directly to the console's WebSocket proxy without ever reloading the map.
let voiceSession = null;

const voiceStatus = text => { const el = $('voice-status'); if (el) el.textContent = text; };
const voiceAllowed = () => online && ['ready', 'loading'].includes(state.model?.phase);

function agentMapContext() {
  return {
    session_id: state.session_id || null,
    map_version: state.map_version || null,
    field_bag: state.field_recording?.bag,
  };
}

function updateVoiceMap(s) {
  if (!s?.ready) return;
  const review = agentMapContext();
  if (s.review.session_id !== review.session_id || s.review.map_version !== review.map_version) {
    ++s.contextRevision;
  }
  const payload = {context_revision: s.contextRevision, review};
  const signature = JSON.stringify(payload);
  if (signature === s.contextSignature) return;
  s.contextSignature = signature;
  s.review = review;
  voiceSend(s, {type: 'agent_context', ...payload});
}

if ($('voice-volume')) $('voice-volume').value = 100;
const voiceVolume = () => Number($('voice-volume')?.value ?? 100) / 100;
const volumeLabel = () => {
  if ($('voice-volume-value') && $('voice-volume')) {
    $('voice-volume-value').textContent = `${$('voice-volume').value}%`;
  }
};
volumeLabel();

function voiceSend(s, frame) {
  if (voiceSession === s && s.ws?.readyState === WebSocket.OPEN) {
    s.ws.send(JSON.stringify(frame));
  }
}

function closeVoice(text = '语音已关闭') {
  const s = voiceSession;
  voiceSession = null;
  if (s?.typedWaiting) {
    $('field-result').textContent = '语音连接在提交前关闭，请重新发送。';
    if (!$('field-prompt').value) $('field-prompt').value = s.typedWaiting.text;
  }
  s?.ws?.close();
  voiceStatus(text);
  refreshVoice();
}

function interruptVoice() {
  const s = voiceSession;
  if (s?.ready) {
    voiceSend(s, {type: 'interrupt'});
    voiceStatus('已停止播报；继续听取下一句');
  }
}

function invalidateForOperator() {
  const s = voiceSession;
  if (!s?.ready) return;
  s.operatorRevision = (s.operatorRevision || 0) + 1;
  s.typedWaiting = null;
  s.holding = false;
  voiceSend(s, {type: 'operator_input', revision: s.operatorRevision});
}

function sendTyped(text, order) {
  const s = voiceSession;
  if (!s?.ready || s.ws?.readyState !== WebSocket.OPEN) return false;
  updateVoiceMap(s);
  invalidateForOperator();
  s.typedWaiting = {text, order};
  voiceSend(s, {
    type: 'text', text, order,
    operator_revision: s.operatorRevision,
    context_revision: s.contextRevision,
  });
  return true;
}

function refreshVoice() {
  const s = voiceSession;
  if (s && (!online || ['stopping', 'error', 'idle'].includes(state.model?.phase))) {
    closeVoice('语音连接已断开或语言模型已卸载');
    return;
  }
  updateVoiceMap(s);
  const push = !!$('voice-ptt-mode')?.checked;
  if ($('voice-ptt-mode')) $('voice-ptt-mode').disabled = !!s && !s.ready;
  if ($('voice-ptt')) {
    $('voice-ptt').hidden = !push;
    $('voice-ptt').disabled = !push || !s?.ready;
  }
  if ($('voice-pause')) {
    $('voice-pause').disabled = push || !s?.ready || s?.inputChanging;
    $('voice-pause').textContent = s?.paused ? '恢复收音' : '暂停收音';
  }
  if ($('voice-start')) $('voice-start').disabled = !!s || !voiceAllowed();
  if ($('voice-stop')) $('voice-stop').disabled = !s;
  if ($('voice-record')) $('voice-record').disabled = !!s;
  if ($('voice-interrupt')) $('voice-interrupt').disabled = !s?.ready;
}

function receiveVoice(s, raw) {
  if (voiceSession !== s) return;
  const data = JSON.parse(raw);
  switch (data.type) {
    case 'status': voiceStatus(data.text); break;
    case 'ready':
      s.ready = true;
      voiceStatus($('voice-record')?.checked ? '录音诊断已开启，请讲话' : '语音已开启，请对黑盒麦克风讲话');
      voiceSend(s, {type: 'volume', volume: voiceVolume()});
      refreshVoice();
      break;
    case 'asr':
      $('voice-asr').textContent = `${data.final ? '识别' : '识别中'}：${data.text}`;
      break;
    case 'turn':
      updateVoiceMap(s);
      if ((data.context_revision || 0) !== s.contextRevision) {
        if (s.typedWaiting?.order === data.order && data.source === 'typed') {
          $('field-result').textContent = '提交前活动地图发生变化，请重新发送。';
          if (!$('field-prompt').value) $('field-prompt').value = s.typedWaiting.text;
          s.typedWaiting = null;
        }
        break;
      }
      if ((data.operator_revision || 0) !== (s.operatorRevision || 0)) break;
      $('voice-asr').textContent = data.source === 'announce' ? `系统播报：${data.text}` : `识别：${data.text}`;
      if (Number.isInteger(s.turn) && data.turn <= s.turn) break;
      s.turn = data.turn;
      if (data.source === 'typed') s.typedWaiting = null;
      $('voice-reply').textContent = '';
      $('voice-error').textContent = '';
      voiceStatus('小浙正在回复…');
      s.typedTurn = data.source === 'typed' ? data.turn : null;
      break;
    case 'interrupted':
      if (s.turn === data.turn) {
        s.turn = null;
        voiceStatus('播报已打断，等待下一句');
      }
      break;
    case 'ptt_state':
      voiceStatus(data.enabled ? (data.holding ? '正在收音，松开发送。' : '按住说话，松开发送。') : '已切回自动收音。');
      break;
    case 'input_state':
      s.paused = data.paused;
      s.inputChanging = false;
      voiceStatus(s.paused ? '已暂停收音。' : '收音已恢复。');
      refreshVoice();
      break;
    case 'delta':
      if (data.turn === s.turn) {
        $('voice-reply').textContent += data.text;
        if (s.typedTurn === data.turn) $('field-result').textContent = $('voice-reply').textContent;
      }
      break;
    case 'tool_notice':
      if (data.turn === s.turn) voiceStatus('正在查询地图或下发导航…');
      break;
    case 'agent_error':
      if (data.turn === s.turn) {
        $('voice-error').textContent = data.message;
        if (s.typedTurn === data.turn) $('field-result').textContent = data.message;
      }
      break;
    case 'done':
      if (data.turn !== s.turn) break;
      if (data.text) $('voice-reply').textContent = data.text;
      voiceStatus('回复已生成，正在播放…');
      break;
    case 'device_done':
      voiceStatus('播放完成，等待下一句');
      break;
    case 'error':
      closeVoice(`语音错误：${data.message}`);
      break;
    case 'interrupt_ack':
    case 'operator_input_ack':
    case 'volume':
    case 'audio':
    case 'device_status':
    case 'reply_discarded':
      break;
    default:
      break;
  }
}

$('voice-start').onclick = async () => {
  if (voiceSession || !voiceAllowed()) return;
  const s = {
    context: {response_mode: 'agent'},
    ws: null, ready: false, turn: null,
    contextRevision: 0, review: agentMapContext(),
  };
  s.record = !!$('voice-record')?.checked;
  voiceSession = s;
  $('voice-error').textContent = '';
  voiceStatus('正在连接黑盒语音服务…');
  refreshVoice();
  try {
    const result = await api('/voice/start', 'POST', s.context);
    if (voiceSession !== s) return;
    const url = new URL(result.websocket, location.href);
    url.protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
    url.search = new URLSearchParams({...s.context, client_id: clientId});
    s.ws = new WebSocket(url);
    s.ws.onopen = () => voiceSend(s, {
      type: 'start',
      response_mode: 'agent',
      agent_client: clientId,
      agent_map: s.review,
      volume: voiceVolume(),
      push_to_talk: $('voice-ptt-mode')?.checked === true,
      ...(s.record ? {review: s.review} : {}),
    });
    s.ws.onmessage = event => {
      try { receiveVoice(s, event.data); }
      catch (error) { if (voiceSession === s) closeVoice(`语音错误：${error.message}`); }
    };
    s.ws.onerror = () => { if (voiceSession === s) closeVoice('语音连接失败，请检查语音服务日志'); };
    s.ws.onclose = () => { if (voiceSession === s) closeVoice('语音连接已关闭'); };
  } catch (error) {
    if (voiceSession === s) closeVoice(error.message);
  }
};

$('voice-stop').onclick = () => closeVoice('语音已关闭；地图与导航保持原状态');

$('voice-pause').onclick = () => {
  const s = voiceSession;
  if (!s?.ready || s.inputChanging) return;
  s.inputChanging = true;
  voiceSend(s, {type: s.paused ? 'input_resume' : 'input_pause'});
  refreshVoice();
};

const holdButton = $('voice-ptt');
function endPress(cancel) {
  const s = voiceSession;
  if (!s?.holding) return;
  s.holding = false;
  voiceSend(s, {type: cancel ? 'ptt_cancel' : 'ptt_end'});
}
function beginPress(event) {
  const s = voiceSession;
  if (!s?.ready || s.holding || holdButton.disabled) return;
  if (event.type === 'pointerdown' && event.button !== 0) return;
  event.preventDefault();
  if (event.pointerId !== undefined) holdButton.setPointerCapture(event.pointerId);
  s.holding = true;
  voiceSend(s, {type: 'ptt_begin'});
}
holdButton.oncontextmenu = event => event.preventDefault();
holdButton.onpointerdown = beginPress;
holdButton.onpointerup = () => endPress(false);
holdButton.onpointercancel = holdButton.onlostpointercapture = holdButton.onblur = () => endPress(true);
window.addEventListener('blur', () => endPress(true));

$('voice-ptt-mode').onchange = () => {
  endPress(true);
  const s = voiceSession;
  if (s?.ready) {
    s.paused = false;
    voiceSend(s, {type: 'ptt_mode', enabled: $('voice-ptt-mode').checked});
  }
  refreshVoice();
};
$('voice-interrupt').onclick = interruptVoice;
$('voice-volume').oninput = () => {
  volumeLabel();
  if (voiceSession) voiceSend(voiceSession, {type: 'volume', volume: voiceVolume()});
};

window.addEventListener('pagehide', () => closeVoice());
window.navigationVoice = {refresh: refreshVoice, interrupt: interruptVoice, invalidateForOperator, sendTyped};
refreshVoice();
