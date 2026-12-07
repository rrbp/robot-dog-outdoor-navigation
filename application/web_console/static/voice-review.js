'use strict';

(() => {
  const el = id => document.getElementById('review-' + id);
  const tracks = ['asr', 'alternate', 'speaker'];
  let data, selectedStart = 0, selectedLength = 0, request = 0;

  function clearAudio() {
    for (const track of tracks) {
      const player = el(track);
      player.pause();
      player.removeAttribute('src');
      player.load();
    }
    el('controls').hidden = true;
  }

  function describe(e) {
    switch (e.kind) {
      case 'asr': return (e.final ? '识别结束 ' : '识别中 ') + (e.text || '（无文字）');
      case 'vad': return e.speaking ? '检测到人声' : '检测到安静';
      case 'interrupt': return '取消旧回复 ' + e.turn + ' · ' + e.reason;
      case 'device_started': return '扬声器开始播放回复 ' + e.turn;
      case 'turn_cancelled': return '清空播放队列 ' + e.turn + ' · ' + e.reason;
      case 'ended': return '播报结束 ' + e.turn;
      case 'volume': return '网页播报音量 ' + Math.round(e.volume*100) + '%';
      case 'turn': return '第 ' + e.turn + ' 轮 · ' + e.text;
      case 'reply': return '交给播报的回复 · ' + e.text;
      case 'navigation_submitted': return '导航 Agent 已收到第 '+e.turn+' 轮文字 · 消息 '+e.user_seq;
      case 'navigation_submit_error': return '第 '+e.turn+' 轮提交出错 · '+e.reason;
      default: return e.kind;
    }
  }

  function loadClip(start, length = 20) {
    if (!data || !Number.isFinite(start) || !data.duration) return;
    selectedStart = Math.max(0, Math.min(start, Math.max(0, data.duration-.02)));
    selectedLength = Math.max(.01, Math.min(length, data.duration-selectedStart, 60));
    el('start').value = selectedStart.toFixed(2);
    const end = selectedStart+selectedLength;
    el('range').textContent = selectedStart.toFixed(2)+' ～ '+end.toFixed(2)+' 秒';
    el('next').disabled = end >= data.duration-.01;
    for (const track of tracks) {
      const player = el(track);
      player.pause();
      const q = new URLSearchParams({track, start:selectedStart, seconds:selectedLength});
      player.src = '/api/v1/voice-review/'+data.id+'/clip.wav?'+q;
    }
    el('events').textContent = data.events.filter(e => {
      const t = e.audio_time ?? e.time;
      return t >= selectedStart && t <= end;
    }).map(e => (e.audio_time ?? e.time).toFixed(2)+' 秒  '+describe(e)).join('\n') || '本段没有识别或播报事件。';
  }

  async function inspect(id) {
    const epoch = ++request;
    data = null;
    clearAudio();
    if (!id) return;
    try {
      const result = await api('/voice-review/'+id);
      if (epoch !== request) return;
      data = result;
      el('info').textContent = [result.mode === 'navigation' ? '导航语音' : '语音聊天',
        result.nav_session && ('导航会话 '+result.nav_session.slice(0,8)), result.map_version,
        result.duration.toFixed(1)+' 秒',
        result.finished ? '已结束' : '未封存', ...result.errors].filter(Boolean).join(' · ');
      el('controls').hidden = !data.duration;
      const select = el('turn');
      select.replaceChildren(new Option('选择一句话，或从指定时间回听',''));
      let previousEnd = 0, firstEvidence = null;
      for (const event of data.events) {
        if (event.kind === 'vad' && event.onset || event.kind === 'asr' && !event.final && event.text)
          firstEvidence ??= event.audio_time;
        if (event.kind !== 'asr' || !event.final) continue;
        const end = event.audio_time;
        if (event.text) {
          const start = Math.max(0, previousEnd-1, Math.min(firstEvidence ?? end-12, end-3)-2);
          const option = new Option(end.toFixed(1)+' 秒 · '+event.text, String(start));
          option.dataset.length = Math.max(3, end-start+2);
          select.add(option);
        }
        previousEnd = end;
        firstEvidence = null;
      }
      loadClip(0);
    } catch (error) {if (epoch === request) el('info').textContent = error.message;}
  }

  async function refresh() {
    const epoch = ++request;
    const select = el('session'), prior = select.value;
    try {
      const {sessions} = await api('/voice-review');
      if (epoch !== request) return;
      select.replaceChildren(...sessions.map(s => new Option(
        new Date(s.started).toLocaleString('zh-CN', {hour12:false})+' · '+
        (s.mode==='navigation'?'导航':'聊天')+' · '+s.id.slice(0,8), s.id)));
      if (sessions.some(s => s.id===prior)) select.value = prior;
      if (!sessions.length) el('info').textContent = '还没有保存录音。请在开启语音前勾选保存。';
      await inspect(select.value);
    } catch (error) {if (epoch===request) el('info').textContent=error.message;}
  }
  el('refresh').onclick = refresh;
  el('session').onchange = () => inspect(el('session').value);
  el('turn').onchange = () => {
    const o = el('turn').selectedOptions[0];
    if (o && o.value) loadClip(Number(o.value), Number(o.dataset.length));
  };
  el('load').onclick = () => {el('turn').value=''; loadClip(el('start').valueAsNumber);};
  el('next').onclick = () => {el('turn').value=''; loadClip(selectedStart+selectedLength);};
  document.getElementById('voice-review').ontoggle = function () {
    if (this.open) refresh();
    else tracks.forEach(t=>el(t).pause());
  };
})();

