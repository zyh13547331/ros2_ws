/* ==========================================================================
   teleop.js — 人工接管（键盘 / 八方向 pad / 速度滑块 / 急停）
   关键约定（都是踩过坑后的结论，不要"优化"掉）：
     1) enable 必须在同一条 MQTT 连接里紧跟 teleop.cmd 发（后端 /api/teleop
        的 ensure 参数）。浏览器分两次 HTTP 会多一个往返，超过车端 0.5s
        看门狗后第一帧就被判 NEED_ENABLE —— 表现是"按了没反应"。
     2) 同一时刻只允许一个 /api/teleop 请求在飞，只保留最新一帧。
     3) 松手必须发 (0,0) 再 teleop.disable，否则车会保持最后速度。
   ========================================================================== */
(function (global) {
  'use strict';
  const { $, $$, bus, App, api } = Core;

  const SPEED_PRESETS = {
    slow: { v: 0.10, w: 0.45, label: '慢' },
    mid: { v: 0.18, w: 0.70, label: '中' },
    fast: { v: 0.26, w: 0.85, label: '快' },
  };

  // 「点一下」的脉冲思路已废弃：旧前端在真机上验证过的约定就是
  // 「按住走、松手停」。脉冲会让点一下车自己冲出去近 1 秒，手感不可控。

  class Teleop {
    constructor() {
      this.v = 0.18;
      this.w = 0.80;
      this.held = new Set();
      this.timer = null;
      this.on = false;
      this.sending = false;
      this.pending = null;

      // WebSocket 优先：一条长连接 20Hz 推帧，避免 HTTP 每帧一个往返。
      // 走 4G/Tailscale 时单程 100~300ms，HTTP 串行只能到 3Hz，
      // 而车端看门狗 0.5s —— 3Hz 会让车一顿一顿甚至停。
      this.ws = null;
      this.wsReady = false;
      this.wsRetry = null;
      this.wsFailures = 0;

      bus.on('teleop-stopped', () => {
        this.on = false;
        this.releaseAll(false);
      });
      bus.on('estop', (on) => { if (on) { this.on = false; this.releaseAll(false); } });
      bus.on('pause', () => this.releaseAll(true));

      this._connectWs();
    }

    /* -------------------------------------------------- WebSocket 通道 */
    _connectWs() {
      if (this.wsRetry) { clearTimeout(this.wsRetry); this.wsRetry = null; }
      if (typeof WebSocket === 'undefined') return;
      let url;
      try {
        const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
        url = `${proto}//${location.host}/ws/teleop`;
      } catch (e) { return; }

      let ws;
      try { ws = new WebSocket(url); } catch (e) { this._scheduleWsRetry(); return; }
      this.ws = ws;

      ws.onopen = () => {
        this.wsReady = true;
        this.wsFailures = 0;
        bus.emit('teleop-transport', 'ws');
      };
      ws.onmessage = (ev) => {
        let j = null;
        try { j = JSON.parse(ev.data); } catch (e) { return; }
        if (!j) return;
        if (j.live && !this._liveHinted) {
          this._liveHinted = true;
          bus.emit('teleop-live', true);
        }
        if (j.ok === false && j.message) {
          bus.emit('panel-error', j.message);
        }
      };
      ws.onerror = () => { /* onclose 会跟进 */ };
      ws.onclose = () => {
        const wasReady = this.wsReady;
        this.wsReady = false;
        if (this.ws === ws) this.ws = null;
        if (wasReady) bus.emit('teleop-transport', 'http');
        this._scheduleWsRetry();
      };
    }

    _scheduleWsRetry() {
      if (this.wsRetry) return;
      this.wsFailures += 1;
      // 1s 起指数退避到 15s；服务重启/切网后能自愈
      const delay = Math.min(15000, 1000 * Math.pow(1.6, this.wsFailures - 1));
      this.wsRetry = setTimeout(() => {
        this.wsRetry = null;
        this._connectWs();
      }, delay);
    }

    _wsSend(obj) {
      if (!this.ws || this.ws.readyState !== 1) return false;
      try { this.ws.send(JSON.stringify(obj)); return true; } catch (e) { return false; }
    }

    /* ------------------------------------------------------ 键盘 */
    bindKeyboard(keymap) {
      const map = keymap || {
        KeyW: 'f', KeyS: 'b', KeyA: 'l', KeyD: 'r',
        ArrowUp: 'f', ArrowDown: 'b', ArrowLeft: 'l', ArrowRight: 'r', Space: 's',
      };
      document.addEventListener('keydown', (e) => {
        const act = map[e.code];
        if (!act) return;
        if (e.target && /^(INPUT|TEXTAREA|SELECT)$/.test(e.target.tagName)) return;
        e.preventDefault();
        if (e.repeat) return;
        this.press(act);
      });
      document.addEventListener('keyup', (e) => {
        const act = map[e.code];
        if (act) this.release(act);
      });
      window.addEventListener('blur', () => this.releaseAll(true));
    }

    /* ------------------------------------------------ 八方向 pad */
    bindPad(container) {
      if (!container) return;
      const DVEC = {
        fl: [1, 1], f: [1, 0], fr: [1, -1],
        l: [0, 1], r: [0, -1], b: [-1, 0],
        // 倒车斜角必须与键盘 S+A / S+D 完全等价：DVEC 里的 wz 是
        // 「相对前进方向的打舵方向」（正 = 左），driveAxis 里倒车时
        // 会自动取反，所以这里 bl 的 wz 必须是 +1、br 是 -1。
        // 写成 -1/+1 的话「按左后却往右后走」。
        bl: [-1, 1], br: [-1, -1],
      };
      // 按下的方向集合。手机支持多点触控（如「前进」+「左转」），
      // 所以不能只记最后一个，必须维护集合再合成速度。
      const pressed = new Map();      // btn -> [vxSign, wzSign]
      let padTimer = null;

      const tick = () => {
        if (!pressed.size) return;
        let vxSign = 0, wzSign = 0;
        for (const [vx, wz] of pressed.values()) {
          if (Math.abs(vx) > Math.abs(vxSign)) vxSign = vx;
          if (Math.abs(wz) > Math.abs(wzSign)) wzSign = wz;
        }
        if (vxSign && wzSign) { vxSign *= 0.707; wzSign *= 0.707; }
        this.driveAxis(vxSign, wzSign);
      };

      const startLoop = () => {
        if (padTimer) return;
        tick();                          // 立刻发第一帧
        // 50ms = 20Hz：车端看门狗 0.5s，20Hz 有 10 倍余量。
        padTimer = setInterval(tick, 50);
      };
      const stopLoop = () => {
        if (padTimer) { clearInterval(padTimer); padTimer = null; }
      };

      // 统一收尾：只有一个入口，避免 btn 的 pointerup 与 window 的
      // pointerup 各走一遍，把状态打乱。
      const finish = () => {
        if (!pressed.size) return;
        pressed.clear();
        $$('[data-dir].on', container).forEach((b) => b.classList.remove('on'));
        stopLoop();
        this.releaseAll(true);
      };

      $$('[data-dir]', container).forEach((btn) => {
        const vec = DVEC[btn.dataset.dir] || [0, 0];
        const start = (e) => {
          e.preventDefault();
          if (btn.setPointerCapture && e.pointerId != null) {
            try { btn.setPointerCapture(e.pointerId); } catch (err) {}
          }
          btn.classList.add('on');
          pressed.set(btn, vec);
          startLoop();
        };
        const stop = () => {
          btn.classList.remove('on');
          if (pressed.has(btn)) pressed.delete(btn);
          // 还有别的方向按着（多点触控）就继续，不结束
          if (!pressed.size) {
            stopLoop();
            this.releaseAll(true);
          }
        };
        btn.addEventListener('pointerdown', start);
        ['pointerup', 'pointercancel', 'lostpointercapture']
          .forEach((ev) => btn.addEventListener(ev, stop));
      });

      /* ---------------------------------------------- 滑动换向
         旧版现场最顺手的一点：按住不放，手指滑到相邻按钮就直接换向，
         不用抬起手指重按。中心「停」按钮滑上去也是立刻停。
         实现用 pointermove + elementFromPoint：按钮都设了 setPointerCapture，
         移动事件仍回到原按钮，所以要自己按坐标找当前落在哪个方向键上。 */
      let ptrId = null;
      const BTNS = $$('[data-dir]', container);
      const dirAt = (x, y) => {
        for (const b of BTNS) {
          const r = b.getBoundingClientRect();
          if (x >= r.left && x <= r.right && y >= r.top && y <= r.bottom) {
            return b;
          }
        }
        return null;
      };
      const switchTo = (next) => {
        // 只处理「单个手指」的情况：多点触控时 pressed 里会有多个方向，
        // 那时不抢，避免把用户刻意按的组合键拆掉。
        if (ptrId === null || pressed.size > 1) return;
        const cur = Array.from(pressed.keys())[0] || null;
        if (next === cur) return;
        if (cur) { cur.classList.remove('on'); pressed.delete(cur); }
        if (next) {
          next.classList.add('on');
          pressed.set(next, DVEC[next.dataset.dir] || [0, 0]);
          startLoop();
        } else {
          // 滑到空白处：维持「按住」但速度归零，松手才 disable
          stopLoop();
          this.send(0, 0);
        }
      };
      container.addEventListener('pointerdown', (e) => {
        if (ptrId === null) ptrId = e.pointerId;
      }, true);
      container.addEventListener('pointermove', (e) => {
        if (e.pointerId !== ptrId) return;
        if (!e.buttons && e.pointerType === 'mouse') return;   // 鼠标已松开
        switchTo(dirAt(e.clientX, e.clientY));
      });
      const relPtr = (e) => { if (e.pointerId === ptrId) ptrId = null; };
      window.addEventListener('pointerup', relPtr);
      window.addEventListener('pointercancel', relPtr);

      // 兜底：手指滑出按钮后松开，button 收不到 pointerup
      window.addEventListener('pointerup', finish);
      window.addEventListener('pointercancel', finish);

      bus.on('pause', () => {
        pressed.clear();
        $$('[data-dir].on', container).forEach((b) => b.classList.remove('on'));
        stopLoop();
        this.releaseAll(true);
      });
    }

    /** vx 方向 [ -0.5..1 ]，wz 方向 [ -1..1 ]，斜向乘 0.707 */
    driveAxis(vxSign, wzSign) {
      if (App.hardwareEstop) {
        bus.emit('panel-error', '底盘硬件急停仍锁存，解除前不发送运动命令');
        return;
      }
      let vx = vxSign * this.v;
      let wz = wzSign * this.w;
      if (vxSign && wzSign) { vx *= 0.707; wz *= 0.707; }
      if (vx < 0) wz = -wz;   // 倒车时方向盘反打，否则车尾摆动方向与直觉相反
      this.send(vx, wz);
    }

    /* -------------------------------------------------- 键盘方向 */
    press(act) {
      if (this.held.has(act)) return;
      this.held.add(act);
      this._paint();
      this._startTimer();
    }

    release(act) {
      if (!this.held.has(act)) return;
      this.held.delete(act);
      this._paint();
      if (!this.held.size) this._stopTimer();
    }

    releaseAll(disable) {
      this.held.clear();
      this._paint();
      this._stopTimer(disable !== false);
    }

    _paint() {
      $$('[data-key]').forEach((b) => {
        b.classList.toggle('on', this.held.has(b.dataset.key));
      });
    }

    _startTimer() {
      if (this.timer) return;
      this._tick();
      // 50ms = 20Hz。走 WS 时没有往返开销，这个频率才对得上车端手感；
      // 降级到 HTTP 时 send() 内部会串行合并，不会把请求打爆。
      this.timer = setInterval(() => this._tick(), 50);
    }

    _stopTimer(disable) {
      if (this.timer) { clearInterval(this.timer); this.timer = null; }
      this._paint();
      bus.emit('teleop-indicator', { vx: 0, wz: 0, state: 'idle' });
      if (App.hardwareEstop) { this.on = false; return; }
      if (!this.on && !this.pending) return;
      // 松手先发 (0,0)，再退出接管
      this.send(0, 0).then(() => {
        if (disable) this.disable();
      });
    }

    _tick() {
      const h = this.held;
      let vx = 0, wz = 0;
      if (h.has('s')) {
        vx = 0; wz = 0;
      } else {
        if (h.has('f')) vx += this.v;
        if (h.has('b')) vx -= this.v * 0.5;
        if (h.has('l')) wz += this.w;
        if (h.has('r')) wz -= this.w;
        if (vx < 0) wz = -wz;
      }
      bus.emit('teleop-indicator', { vx, wz, state: this.on ? 'active' : 'pending' });
      this.send(vx, wz);
    }

    /* ------------------------------------------------------ 发送 */
    async send(vx, wz) {
      if (App.hardwareEstop) {
        bus.emit('panel-error', '底盘硬件急停仍锁存，解除前不发送运动命令');
        return;
      }
      this.on = true;

      // 首选 WebSocket：一条长连接 20Hz 推，不受往返延迟串行拖累。
      // 注意不要 await 任何东西 —— WS 是即发即忘，主线程不被网络阻塞，
      // 这样 100ms 的定时器才能真正跑到 10Hz。
      if (this.wsReady && this._wsSend({ vx, wz, ensure: true })) {
        return;
      }

      // 降级：HTTP。串行合并只保留最新一帧（老逻辑）。
      this.pending = { vx, wz, ensure: true };
      if (this.sending) return;
      this.sending = true;
      let fails = 0;
      try {
        while (this.pending) {
          const p = this.pending;
          this.pending = null;
          let j = null;
          try {
            j = await api.post('/api/teleop', p);
          } catch (e) {
            j = { ok: false, message: '面板未响应' };
          }
          if (this.wsReady) break;      // WS 已恢复，剩下的交给它
          if (!j || !j.ok) {
            bus.emit('panel-error', (j && j.message) || '遥控命令发送失败');
            this.on = false;
            fails += 1;
            if (fails >= 2) break;
          } else {
            fails = 0;
            if (!this._liveHinted) {
              this._liveHinted = true;
              bus.emit('teleop-live', true);
            }
          }
        }
      } finally {
        this.sending = false;
      }
    }

    /** 退出接管：优先走 WS，否则 HTTP */
    disable() {
      if (!this._wsSend({ type: 'disable' })) {
        Core.command('teleop.disable', {}).catch(() => {});
      }
      this.on = false;
    }

    setSpeed(v, w) {
      // 【注意】不能用 isFinite(v) 判空：isFinite(null) === true
      // （Number(null) === 0）。桌面端绑定转向滑块时传的是 setSpeed(null, 0.8)，
      // 会把前进速度 this.v 覆写成 null，于是 tick() 算出 vx = null，
      // 车端收到 vx=0 —— 表现就是「按前进车不动」。
      if (typeof v === 'number' && Number.isFinite(v)) this.v = v;
      if (typeof w === 'number' && Number.isFinite(w)) this.w = w;
    }
  }

  /* ----------------------------------------------- 急停按钮（长按解除） */
  function bindEstop(btn, opts) {
    const o = opts || {};
    let holdTimer = null;
    let raf = null;
    let holding = false;

    const paint = () => {
      const on = App.hardwareEstop;
      btn.classList.toggle('armed', on);
      btn.dataset.state = on ? 'estop' : 'normal';
      if (on) {
        btn.textContent = holding ? '继续按住解除…' : (o.estopText || '急停已锁存 · 长按解除');
      } else {
        btn.textContent = o.normalText || '急停';
      }
    };

    btn.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      if (!App.hardwareEstop) {
        Core.command('safety.estop', {});
        Core.toast('已发送急停', 'bad');
        return;
      }
      // 已锁存：必须长按 1 秒才解除，防误触
      holding = true;
      paint();
      const t0 = Date.now();
      const step = () => {
        if (!holding) return;
        const p = Math.min(1, (Date.now() - t0) / 1000);
        btn.style.setProperty('--hold', (p * 100).toFixed(0) + '%');
        if (p >= 1) {
          holding = false;
          Core.command('safety.clear_estop', {});
          Core.toast('已发送解除急停', 'warn');
          paint();
          return;
        }
        raf = requestAnimationFrame(step);
      };
      raf = requestAnimationFrame(step);
    });

    const abort = () => {
      holding = false;
      btn.style.setProperty('--hold', '0%');
      if (raf) { cancelAnimationFrame(raf); raf = null; }
      paint();
    };
    ['pointerup', 'pointercancel', 'pointerleave'].forEach((ev) =>
      btn.addEventListener(ev, abort));

    bus.on('estop', paint);
    paint();
  }

  global.Teleop = { Teleop, SPEED_PRESETS, bindEstop };
})(window);