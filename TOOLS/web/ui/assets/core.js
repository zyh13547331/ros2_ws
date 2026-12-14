/* ==========================================================================
   core.js — 基础设施：DOM 工具、API、状态总线、ACK、Toast、页签
   不依赖任何框架，桌面端与手机端共用。
   ========================================================================== */
(function (global) {
  'use strict';

  /* ------------------------------------------------------------- DOM */
  const $ = (sel, root) => (root || document).querySelector(sel);
  const $$ = (sel, root) => Array.from((root || document).querySelectorAll(sel));

  const esc = (s) => String(s == null ? '' : s).replace(/[&<>"']/g, (c) => (
    { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]
  ));

  /** 数字格式化：null / 非有限 -> '—' */
  function num(v, digits) {
    if (v == null || v === '' || !isFinite(Number(v))) return '—';
    const d = digits == null ? 0 : digits;
    return Number(v).toFixed(d);
  }

  function clamp(v, lo, hi) { return Math.min(hi, Math.max(lo, v)); }

  /* ------------------------------------------------------------ Toast */
  let toastHost = null;
  function toast(msg, kind, ms) {
    if (!msg) return;
    if (!toastHost) {
      toastHost = document.createElement('div');
      toastHost.id = 'toasts';
      document.body.appendChild(toastHost);
    }
    const el = document.createElement('div');
    el.className = 'toast' + (kind ? ' ' + kind : '');
    el.textContent = String(msg);
    toastHost.appendChild(el);
    const life = ms || (kind === 'bad' ? 5200 : 3000);
    setTimeout(() => {
      el.classList.add('out');
      setTimeout(() => el.remove(), 200);
    }, life);
  }

  /* ------------------------------------------------------------- HTTP */
  async function request(method, url, body) {
    const opt = { method, cache: 'no-store', headers: {} };
    if (body !== undefined) {
      opt.headers['content-type'] = 'application/json';
      opt.body = JSON.stringify(body);
    }
    const res = await fetch(url, opt);
    let json = {};
    try { json = await res.json(); } catch (e) { /* 非 JSON 响应 */ }
    if (!res.ok && json.ok !== false) {
      json = Object.assign({ ok: false, message: 'HTTP ' + res.status }, json);
    }
    return json;
  }

  const api = {
    get: (p) => request('GET', p),
    post: (p, b) => request('POST', p, b || {}),
    /** /probe/* 反代到车上探针 */
    probe: (p) => request('GET', '/probe' + p),
    probePost: (p, b) => request('POST', '/probe' + p, b || {}),
    /** 探针请求失败时返回 null，不抛异常（页面上的次要数据不该刷屏报错） */
    async probeSafe(p) {
      try { return await request('GET', '/probe' + p); } catch (e) { return null; }
    },
  };

  /* ------------------------------------------------------------- 事件总线 */
  const subs = Object.create(null);
  const bus = {
    on(evt, fn) {
      (subs[evt] || (subs[evt] = [])).push(fn);
      return () => {
        const a = subs[evt];
        if (!a) return;
        const i = a.indexOf(fn);
        if (i >= 0) a.splice(i, 1);
      };
    },
    emit(evt, data) {
      const a = subs[evt];
      if (!a) return;
      for (const fn of a.slice()) {
        try { fn(data); } catch (e) { console.error('[bus]', evt, e); }
      }
    },
  };

  /* ------------------------------------------------------------- 应用状态 */
  const App = {
    /** /api/state 原始快照 */
    state: null,
    /** 上一次 telemetry */
    tele: {},
    /** 底盘硬件急停是否锁存 */
    hardwareEstop: false,
    /** 模式中文名 */
    MODE_LABEL: {
      idle: '空闲', follow: '跟随', waypoint: '目标点',
      teleop: '人工接管', estop: '软急停',
    },
    /** 8 方向中文名（索引 0 = 正前，逆时针） */
    DIR8: ['前', '左前', '左', '左后', '后', '右后', '右', '右前'],
    bus,
  };

  /* -------------------------------------------------------- 状态轮询 */
  let pollTimer = null;
  let pollBusy = false;
  let pollFails = 0;

  function applyState(s) {
    const prev = App.state;
    App.state = s;
    const t = s.telemetry || {};
    App.tele = t;
    const ch = t.chassis || {};
    App.hardwareEstop = !!t.estop
      || String(ch.state || '').toUpperCase() === 'ESTOP'
      || String(ch.flags || '').split(',').some((x) => x.trim().toUpperCase() === 'ESTOP');

    bus.emit('state', s);
    if (!prev || prev.connected !== s.connected) bus.emit('link', !!s.connected);
    if (!prev || (prev.telemetry || {}).mode !== t.mode) bus.emit('mode', t.mode || '');
    if (!prev || App.hardwareEstop !== !!prev._estop) {
      prev && (prev._estop = App.hardwareEstop);
      bus.emit('estop', App.hardwareEstop);
    }
    if (s.last_error && s.last_error !== (prev && prev.last_error)) {
      bus.emit('panel-error', s.last_error);
    }
    // 车端主动结束接管 / 被拒
    const newestEvt = (s.events || [])[0];
    if (newestEvt && (!prev || (prev.events || [])[0] !== newestEvt)) {
      if (newestEvt.kind === 'teleop_stopped') bus.emit('teleop-stopped', newestEvt);
      bus.emit('event', newestEvt);
    }
    const newestAck = (s.acks || [])[0];
    if (newestAck && (!prev || (prev.acks || [])[0] !== newestAck)) {
      if (newestAck.code === 'NEED_ENABLE') bus.emit('teleop-stopped', newestAck);
      bus.emit('ack', newestAck);
    }
  }

  async function pollOnce() {
    if (pollBusy) return;
    pollBusy = true;
    try {
      const s = await api.get('/api/state');
      pollFails = 0;
      applyState(s);
    } catch (e) {
      pollFails += 1;
      if (pollFails === 1) bus.emit('link', false);
    } finally {
      pollBusy = false;
    }
  }

  function startPoll(intervalMs) {
    if (pollTimer) return;
    pollOnce();
    pollTimer = setInterval(pollOnce, intervalMs || 500);
  }

  /** 立刻刷新一次（切换可见性 / 重连后调用） */
  function pollNow() { if (!pollBusy) pollOnce(); }

  /* ------------------------------------------------------------- 命令 */
  /**
   * 发一条 MQTT 命令。返回 {ok, message, msg_id}。
   * 底盘硬件急停锁存时，除急停类命令外一律拒绝。
   */
  async function command(commandType, payload) {
    const estopOnly = commandType === 'safety.estop'
      || commandType === 'safety.clear_estop';
    if (App.hardwareEstop && !estopOnly) {
      const m = '底盘硬件急停仍锁存，解除前不发送运动命令';
      bus.emit('panel-error', m);
      return { ok: false, message: m };
    }
    let j;
    try {
      j = await api.post('/api/command', {
        command_type: commandType, payload: payload || {},
      });
    } catch (e) {
      j = { ok: false, message: '面板未响应' };
    }
    if (!j.ok) bus.emit('panel-error', j.message || '发送失败');
    return j;
  }

  /** 等车端对某个 msg_id 的回执。返回 ack 或 null。 */
  async function waitAck(msgId, timeoutMs) {
    const t0 = Date.now();
    const budget = timeoutMs || 3000;
    while (Date.now() - t0 < budget) {
      try {
        const s = await api.get('/api/state');
        const a = (s.acks || []).find((x) => x && x.msg_id === msgId);
        if (a) return a;
      } catch (e) { /* 继续重试 */ }
      await new Promise((r) => setTimeout(r, 90));
    }
    return null;
  }

  /* ------------------------------------------------------------- 页签 */
  /** 绑定 .tabs > button[data-tab] 与 .panel[data-panel] */
  function tabs(root) {
    const host = root || document;
    const btns = $$('.tabs > button[data-tab]', host);
    const panels = $$('.panel[data-panel]', host);
    const activate = (name) => {
      btns.forEach((b) => b.classList.toggle('on', b.dataset.tab === name));
      panels.forEach((p) => p.classList.toggle('on', p.dataset.panel === name));
      App.bus.emit('tab', name);
    };
    btns.forEach((b) => b.addEventListener('click', () => activate(b.dataset.tab)));
    App.bus.on('goto-tab', activate);
    const first = btns.find((b) => b.classList.contains('on')) || btns[0];
    if (first) activate(first.dataset.tab);
    return activate;
  }

  /* ------------------------------------------------------ 滑块的填充色 */
  function bindRange(el, onChange) {
    if (!el) return;
    const sync = () => {
      const lo = Number(el.min || 0), hi = Number(el.max || 100);
      const v = Number(el.value);
      const pct = hi > lo ? ((v - lo) / (hi - lo)) * 100 : 50;
      el.style.setProperty('--fill', pct.toFixed(1) + '%');
      if (onChange) onChange(v);
    };
    el.addEventListener('input', sync);
    sync();
  }

  /* --------------------------------------------------- 时间/状态小工具 */
  function clockText(ts) {
    const d = new Date((ts || 0) * 1000);
    const p = (n) => String(n).padStart(2, '0');
    return p(d.getHours()) + ':' + p(d.getMinutes()) + ':' + p(d.getSeconds());
  }

  function dateText(ts) {
    if (!ts) return '—';
    return new Date(ts * 1000).toLocaleString('zh-CN', {
      month: '2-digit', day: '2-digit', hour: '2-digit', minute: '2-digit',
    });
  }

  /* ------------------------------------------------ 后台/前台自愈 */
  document.addEventListener('visibilitychange', () => {
    if (!document.hidden) {
      pollNow();
      bus.emit('resume');
    } else {
      bus.emit('pause');
    }
  });

  global.Core = {
    $, $$, esc, num, clamp, toast, api, bus, App,
    command, waitAck, startPoll, pollNow, tabs, bindRange,
    clockText, dateText,
  };
})(window);