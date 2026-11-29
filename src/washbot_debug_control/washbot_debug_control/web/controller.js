(() => {
  'use strict';
  const $ = (selector) => document.querySelector(selector);
  const reasonLabels = {
    "direction_conflict": "方向输入冲突，请松开全部方向后重按",
    "release_all_inputs": "请松开全部方向后重按",
    "direction_change_requires_stop": "正在等待本次停止事件",
    "waiting_for_fresh_stop": "正在等待本次停止事件",
    "identity_changed": "底盘身份变化，手控已结束",
    "feedback_unavailable": "底盘反馈失效，手控已结束",
    "heading_input_latched_stop": "航向输入或安全条件失效，手控已结束",
    "stop_not_confirmed": "无法确认停稳，手控已结束",
    "component_failed": "控制组件异常，手控已结束",
    "ownership_conflict": "控制权冲突，手控已结束",
    "lease_timeout": "连接失联，手控已结束",
    "input_timeout": "输入失联，手控已结束",
    "input_timeout_recoverable": "输入超时，正在停车并等待确认",
    "input_timeout_release_all": "已确认停稳，请松开全部方向",
    "input_timeout_rearming": "正在确认底盘已解除本次输入锁定",
    "input_timeout_press_again": "可重新按下方向键",
    "recovery_focus_lost": "恢复期间页面失焦，手控已结束",
    "sequence_exhausted": "控制输入序号已用尽，手控已结束",
    "controller_disconnected": "操作页断开，手控已结束",
    "operator_requested_exit": "操作人员已请求结束驾驶",
    "terminal_requested_exit": "终端已请求结束驾驶",
    "terminal_closed": "终端连接已关闭",
    "invalid_monotonic_time": "控制计时异常，手控已结束"
  };
  const readableReason = (reason) => reasonLabels[reason] || reason;
  const phaseLabels = {
    initializing: '初始化', idle: '空闲', active: '方向已请求',
    conflict: '方向冲突', waiting_stop: '等待停稳',
    neutral_required: '等待松开', failed: '已终止', stopping: '正在停止',
    stopped_wait_release: '停稳，等待松开', rearming: '等待底盘准入',
  };
  const directions = [...document.querySelectorAll('[data-key]')];
  const keyboard = new Set();
  const pointers = new Map();
  // Physical state survives clearing the commanded state during a timeout.
  const downKeys = new Set();
  const downPointers = new Set();
  const observerInputs = new Set();
  const pending = new Map();
  let socket = null;
  let role = '';
  let sequence = 0;
  let requestId = 0;
  let ready = false;
  let acceptingInput = false;
  let ended = false;
  let ending = false;
  let offline = false;
  let renewalTimer = null;
  let lastInputId = 0;
  let recoveryStage = '';
  let recoveryEpoch = 0;
  let newPressRequired = false;
  const inputTrace = [];
  function traceInput(event, data) {
    if (inputTrace.length === 96) inputTrace.shift();
    inputTrace.push({event, client_ms: Math.round(performance.now()), ...data});
  }
  // Keep timing on the page even when a frame never reaches the server.
  window.washbotInputTrace = () => inputTrace.map((entry) => ({...entry}));

  function mouseKeys() { return new Set(pointers.values()); }
  function held() { return new Set([...keyboard, ...mouseKeys()]); }
  function renderKeys() {
    const keys = role === 'observer' ? observerInputs : held();
    directions.forEach((button) => {
      const active = keys.has(button.dataset.key);
      button.classList.toggle('active', active);
      button.setAttribute('aria-pressed', String(active));
    });
  }
  function clearInputs() {
    keyboard.clear();
    pointers.clear();
    observerInputs.clear();
    renderKeys();
  }
  function usable() { return role === 'controller' && acceptingInput && !ending && !ended && !offline; }
  function setControls() {
    directions.forEach((button) => { button.disabled = !usable(); });
    $('#finish').disabled = role !== 'controller' || ended || ending || offline;
  }
  function loseConnection() {
    if (offline || ended) return;
    offline = true;
    ready = false;
    acceptingInput = false;
    clearInputs();
    if (renewalTimer !== null) clearInterval(renewalTimer);
    $('#connection').classList.remove('online');
    $('#connection').lastChild.textContent = '连接中断';
    $('#notice').textContent = '连接中断，本次驾驶将结束。请回到终端重新启动。';
    if (socket && socket.readyState < WebSocket.CLOSING) socket.close();
    for (const resolve of pending.values()) resolve({ok: false, reason: 'disconnected'});
    pending.clear();
    setControls();
  }
  function sendAction(type, data = {}, waitForResult = false) {
    if (!socket || socket.readyState !== WebSocket.OPEN || offline || ended) {
      if (type === 'input') traceInput('send_skipped', {sequence: data.sequence, reason: 'disconnected'});
      return Promise.resolve({ok: false, reason: 'disconnected'});
    }
    if (socket.bufferedAmount > 8192 || pending.size >= 16) {
      if (type === 'input') traceInput('send_skipped', {sequence: data.sequence, reason: 'backpressure'});
      loseConnection();
      return Promise.resolve({ok: false, reason: 'backpressure'});
    }
    const id = ++requestId;
    const result = waitForResult ? new Promise((resolve) => {
      pending.set(id, resolve);
      setTimeout(() => {
        if (pending.delete(id)) { resolve({ok: false, reason: 'timeout'}); loseConnection(); }
      }, 2000);
    }) : Promise.resolve({ok: true});
    socket.send(JSON.stringify({type, id, ...data}));
    if (type === 'input') {
      lastInputId = id;
      traceInput('sent', {id, sequence: data.sequence, trigger: data.trigger,
        recovery_epoch: data.recovery_epoch, held: Boolean(data.keyboard.length || data.mouse.length)});
    }
    return result;
  }
  function sendInput(trigger) {
    if (role !== 'controller' || ending || ended || offline) return;
    if (recoveryStage) {
      if (recoveryStage !== 'stopped_wait_release' || downKeys.size || downPointers.size) return;
      trigger = 'recovery_release';
    }
    sendAction('input', {
      sequence: ++sequence,
      keyboard: recoveryStage ? [] : [...keyboard],
      mouse: recoveryStage ? [] : [...mouseKeys()],
      recovery_epoch: recoveryEpoch, trigger, client_ms: Math.round(performance.now()),
    });
  }
  function releaseForFocus() {
    if (role !== 'controller' || ended || offline || !socket) return;
    downKeys.clear();
    downPointers.clear();
    clearInputs();
    setControls();
    sendAction('focus', {sequence: ++sequence});
  }
  function setNumber(selector, value, suffix, digits = 2) {
    $(selector).textContent = typeof value === 'number' && Number.isFinite(value)
      ? value.toFixed(digits) + suffix : '—';
  }
  function updateStatus(data) {
    const status = data.status || {};
    $('#simulation-badge').hidden = status.simulated !== true;
    if (role === 'observer') {
      observerInputs.clear();
      for (const input of [...(Array.isArray(data.keyboard) ? data.keyboard : []),
                           ...(Array.isArray(data.mouse) ? data.mouse : [])]) {
        if (['w', 'a', 's', 'd'].includes(input)) observerInputs.add(input);
      }
      renderKeys();
    }
    const wasAccepting = acceptingInput;
    const priorStage = recoveryStage;
    recoveryStage = status.recovery_stage || '';
    recoveryEpoch = status.recovery_epoch || 0;
    newPressRequired = status.new_press_required === true;
    if (recoveryStage && !priorStage && role === 'controller') clearInputs();
    ready = status.ready === true && data.session_status === 'open';
    acceptingInput = data.session_status === 'open' &&
      (status.accepting_input === true || (!('accepting_input' in status) && ready));
    if (offline) {
      $('#notice').textContent = '连接中断，本次驾驶将结束。请回到终端重新启动。';
    } else if (data.session_status !== 'open') {
      ended = true;
      ready = false;
      acceptingInput = false;
      clearInputs();
      if (renewalTimer !== null) clearInterval(renewalTimer);
      $('#notice').textContent = '本次驾驶已结束：' + readableReason(data.session_reason || status.reason || '查看终端');
    } else if (role === 'observer') {
      $('#notice').textContent = '已有人员控制，本页面只读。';
    } else {
      $('#notice').textContent = readableReason(status.reason) || (ready ? '控制已就绪。' : '正在初始化或等待安全准入。');
    }
    if (wasAccepting && !acceptingInput && held().size && !recoveryStage) releaseForFocus();
    if (data.session_status === 'open' && recoveryStage === 'stopped_wait_release'
        && priorStage !== recoveryStage) sendInput('recovery_release');
    $('#motion-badge').textContent = phaseLabels[status.phase] || '等待反馈';
    $('#reason').textContent = readableReason(status.reason) || '状态以底盘反馈为准。';
    setNumber('#actual-heading', typeof status.actual_heading_rad === 'number' ? status.actual_heading_rad * 180 / Math.PI : null, '°', 1);
    const unit = status.unit === 1 ? ' mm' : status.unit === 2 ? ' mrad' : '';
    setNumber('#target', status.goal_accepted ? status.target : null, unit, 0);
    setNumber('#progress', status.goal_accepted ? status.progress : null, unit, 0);
    setNumber('#actual-vx', status.actual_vx_mps, ' m/s', 3);
    setNumber('#actual-wz', status.actual_wz_rad_s, ' rad/s', 3);
    $('#stopped').textContent = status.stopped_confirmed === true ? 'MCU 已报告' :
      status.stopped_confirmed === false ? '未确认' : '未知';
    setControls();
  }

  directions.forEach((button) => {
    button.addEventListener('pointerdown', (event) => {
      const alreadyDown = downKeys.size || downPointers.size;
      downPointers.add(event.pointerId);
      if (!usable() || (newPressRequired && alreadyDown)) return;
      event.preventDefault();
      button.setPointerCapture(event.pointerId);
      pointers.set(event.pointerId, button.dataset.key);
      renderKeys(); setControls(); sendInput('pointerdown');
    });
    button.addEventListener('lostpointercapture', (event) => {
      if (pointers.delete(event.pointerId)) {
        renderKeys(); setControls(); sendInput('pointerup');
      }
    });
  });
  const releasePointer = (event) => {
    const released = downPointers.delete(event.pointerId);
    if (pointers.delete(event.pointerId) || (released && recoveryStage)) {
      renderKeys(); setControls(); sendInput('pointerup');
    }
  };
  window.addEventListener('pointerup', releasePointer);
  window.addEventListener('pointercancel', releasePointer);
  window.addEventListener('keydown', (event) => {
    const key = event.key.toLowerCase();
    if (key.length !== 1 || !'wasd'.includes(key)) return;
    const alreadyDown = downKeys.size || downPointers.size;
    downKeys.add(key);
    if (event.repeat) return;
    const canSend = usable() && !(newPressRequired && alreadyDown)
      && !/^(INPUT|TEXTAREA|SELECT)$/.test(document.activeElement.tagName);
    traceInput('keydown', {eligible: canSend});
    if (!canSend) return;
    event.preventDefault();
    if (!keyboard.has(key)) { keyboard.add(key); renderKeys(); setControls(); sendInput('keydown'); }
  });
  window.addEventListener('keyup', (event) => {
    const key = event.key.toLowerCase();
    const released = downKeys.delete(key);
    if (keyboard.delete(key) || (released && recoveryStage)) {
      event.preventDefault(); renderKeys(); setControls(); sendInput('keyup');
    }
  });
  window.addEventListener('blur', releaseForFocus);
  document.addEventListener('visibilitychange', () => { if (document.hidden) releaseForFocus(); });
  window.addEventListener('pagehide', () => {
    if (socket && socket.readyState < WebSocket.CLOSING) socket.close();
  });
  $('#finish').addEventListener('click', async () => {
    if (role !== 'controller' || ended || ending || offline) return;
    clearInputs();
    ready = false;
    ending = true;
    $('#notice').textContent = '正在请求停止并结束驾驶，等待终端反馈。';
    setControls();
    const result = await sendAction('stop', {}, true);
    if (!result.ok) { ending = false; loseConnection(); return; }
    ended = true;
    if (renewalTimer !== null) clearInterval(renewalTimer);
    $('#notice').textContent = '已请求结束驾驶，停车结果请查看终端反馈。';
    setControls();
  });
  function start() {
    let accessToken;
    try { accessToken = decodeURIComponent(location.hash.slice(1)); }
    catch (_) { accessToken = ''; }
    history.replaceState(null, '', location.pathname);
    if (!accessToken) { $('#notice').textContent = '缺少本次会话访问凭据，请使用终端给出的网址。'; return; }
    socket = new WebSocket('ws://' + location.host + '/ws');
    socket.addEventListener('open', () => {
      socket.send(JSON.stringify({type: 'claim', access_token: accessToken}));
      accessToken = '';
    });
    socket.addEventListener('message', (event) => {
      let message;
      try { message = JSON.parse(event.data); } catch (_) { loseConnection(); return; }
      if (message.type === 'claimed') {
        role = message.role;
        $('#role').textContent = role === 'controller' ? '操作者' : '只读旁观';
        $('#connection').classList.add('online');
        $('#connection').lastChild.textContent = '已连接';
        if (role === 'controller') {
          sendInput('claim');
          renewalTimer = setInterval(() => sendInput('renew'), message.renewal_ms);
        }
      } else if (message.type === 'state') {
        updateStatus(message);
      } else if (message.type === 'result') {
        const sent = inputTrace.find((entry) => entry.event === 'sent' && entry.id === message.id);
        if (sent) traceInput('result', {sequence: sent.sequence, accepted: message.ok === true});
        const resolve = pending.get(message.id);
        if (resolve) { pending.delete(message.id); resolve(message); }
        if (message.id === lastInputId && !recoveryStage && !newPressRequired && !message.ok
            && (message.reason === 'not_ready' || message.reason === 'input_rejected')) {
          clearInputs(); setControls();
        }
      }
    });
    socket.addEventListener('error', loseConnection);
    socket.addEventListener('close', () => { if (!ending && !ended) loseConnection(); });
  }
  start();
})();
