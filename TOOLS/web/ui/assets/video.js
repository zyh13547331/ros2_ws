/* ==========================================================================
   video.js — MJPEG 视频 + 360° 激光距离环 + 三路超声波
   要点：
     1) 必须走同源 /cam（面板反代到 :8090）。直连 :8090 在 HTTPS/PWA 下
        会被判混合内容，表现为永久黑屏。
     2) 自己 fetch 流并只解「最新一帧」：<img src=mjpeg> 会持续缓冲，
        流断后还停在最后一帧，看起来像「车都开过去了画面还没到」。
     3) 距离环叠加在独立 canvas 上，数据来自 /probe/scan.json（不走 MQTT）。
        视频卡住时环照常更新 —— 遥控最需要的正是「周围有没有东西」。
   ========================================================================== */
(function (global) {
  'use strict';
  const { $, $$, clamp, api, bus, App } = Core;

  const PRESETS = {
    // 与旧前端真机验证过的参数保持一致（320x240@8 / 480x360@12）。
    // 弱链路上视频是唯一的大流量源，实测 480x360@12 会把 RTT 从
    // ~100ms 推到 ~200ms，遥控明显发卡，所以默认必须是 low。
    low: { q: 45, w: 320, h: 240, fps: 8, label: '省流' },
    mid: { q: 55, w: 480, h: 360, fps: 12, label: '标准' },
    high: { q: 70, w: 640, h: 480, fps: 20, label: '高清' },
  };
  const TOPIC = '/camera/color/image_raw';
  const urlFor = (k) => {
    const p = PRESETS[k] || PRESETS.low;
    return `/cam?type=mjpeg&topic=${TOPIC}&quality=${p.q}&width=${p.w}&height=${p.h}&fps=${p.fps}`;
  };

  const RING = {
    warn: 0.6,      // 警戒距离 (m)
    danger: 0.3,    // 危险距离 (m)
    maxView: 2.0,   // 环上量程 (m)
  };

  class VideoPanel {
    /** @param {HTMLElement} root 包含 [data-video-canvas] [data-ring-canvas] 等 */
    constructor(root) {
      this.root = root;
      this.canvas = $('[data-video-canvas]', root);
      this.ringCanvas = $('[data-ring-canvas]', root);
      this.statusEl = $('[data-video-status]', root);
      this.placeholder = $('[data-video-placeholder]', root);
      this.qualityBtns = $$('[data-video-quality]', root);
      this.snapshotBtn = $('[data-video-snapshot]', root);

      this.quality = 'low';
      this.abort = null;
      this.retryTimer = null;
      this.lastFrameAt = 0;
      this.decoding = false;
      this.pendingBuffer = null;

      this.scan = null;
      this.scanAt = 0;
      this.scanTimer = null;
      this.scanBusy = false;
      this.ringW = 0;
      this.ringH = 0;

      this._bind();
      bus.on('pause', () => this.stopStream());
      bus.on('resume', () => { if (!this.isVisible()) return; this.startStream(); });
    }

    /* ----------------------------------------------------- 可见性 */
    isVisible() {
      const el = this.root;
      if (!el || !document.contains(el)) return false;
      const r = el.getBoundingClientRect();
      return r.width > 1 && r.height > 1;
    }

    /* --------------------------------------------------------- 绑定 */
    _bind() {
      this.qualityBtns.forEach((b) => {
        b.addEventListener('click', () => this.setQuality(b.dataset.videoQuality));
      });
      if (this.snapshotBtn) {
        this.snapshotBtn.addEventListener('click', () => this.snapshot());
      }
      // 视频看门狗：4 秒没新帧就重连（服务重启/切网后自愈）
      setInterval(() => {
        if (!this.abort) return;
        if (Date.now() - this.lastFrameAt > 4200) {
          this._status('无新帧，重连…');
          this.startStream();
        }
      }, 2200);
      // canvas 尺寸变化时重画环（旋转屏幕、窗口拖动）
      if (typeof ResizeObserver !== 'undefined' && this.canvas) {
        new ResizeObserver(() => this._paintRing()).observe(this.canvas);
      }
    }

    _status(text) {
      if (this.statusEl) this.statusEl.textContent = text;
    }

    /* --------------------------------------------------------- 视频流 */
    setQuality(k) {
      if (!PRESETS[k]) return;
      this.quality = k;
      this.qualityBtns.forEach((b) => b.classList.toggle('on', b.dataset.videoQuality === k));
      this.startStream();
    }

    stopStream() {
      if (this.abort) { try { this.abort.abort(); } catch (e) {} this.abort = null; }
      if (this.retryTimer) { clearTimeout(this.retryTimer); this.retryTimer = null; }
    }

    async startStream() {
      if (!this.canvas) return;
      this.stopStream();
      const ac = new AbortController();
      this.abort = ac;
      this.lastFrameAt = Date.now();
      this._status('连接中…');
      if (this.placeholder) this.placeholder.hidden = true;

      try {
        const res = await fetch(urlFor(this.quality) + '&_=' + Date.now(), {
          signal: ac.signal, cache: 'no-store',
        });
        if (!res.ok || !res.body) throw new Error('HTTP ' + res.status);
        this._status('已连接');

        const reader = res.body.getReader();
        let buf = new Uint8Array(0);
        for (;;) {
          const { done, value } = await reader.read();
          if (done) break;
          buf = concat(buf, value);
          const eoi = findLast(buf, [0xff, 0xd9]);
          if (eoi < 0) {
            if (buf.length > 4 * 1024 * 1024) buf = new Uint8Array(0);
            continue;
          }
          const soi = findLast(buf, [0xff, 0xd8, 0xff], eoi);
          if (soi >= 0) this._draw(buf.slice(soi, eoi + 2));
          buf = eoi + 2 < buf.length ? buf.slice(eoi + 2) : new Uint8Array(0);
        }
      } catch (e) {
        if (e && e.name === 'AbortError') return;
        this._status('断开：' + ((e && e.message) || e));
      }

      if (this.abort === ac) {
        this.abort = null;
        this._status('重连中…');
        this.retryTimer = setTimeout(() => this.startStream(), 900);
      }
    }

    /** 解码只保留最新帧：解码期间新帧覆盖旧帧，避免积压导致延迟无限增长 */
    _draw(bytes) {
      this.pendingBuffer = bytes;
      if (this.decoding) return;
      this.decoding = true;
      (async () => {
        while (this.pendingBuffer) {
          const b = this.pendingBuffer;
          this.pendingBuffer = null;
          try {
            const bmp = await createImageBitmap(new Blob([b], { type: 'image/jpeg' }));
            const cv = this.canvas;
            if (!cv) return;
            if (cv.width !== bmp.width || cv.height !== bmp.height) {
              cv.width = bmp.width;
              cv.height = bmp.height;
            }
            cv.getContext('2d').drawImage(bmp, 0, 0);
            this.lastFrameAt = Date.now();
            if (this.ringW !== bmp.width || this.ringH !== bmp.height) {
              this._paintRing();
            }
            if (bmp.close) bmp.close();
          } catch (e) { /* 坏帧直接丢 */ }
        }
        this.decoding = false;
      })();
    }

    snapshot() {
      try {
        const a = document.createElement('a');
        a.href = this.canvas.toDataURL('image/jpeg', 0.9);
        const d = new Date();
        const p = (n) => String(n).padStart(2, '0');
        a.download = `cerberus_${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}.jpg`;
        a.click();
      } catch (e) { Core.toast('截图失败：' + e, 'bad'); }
    }

    /* ------------------------------------------------------ 激光环 */
    startScan(intervalMs) {
      if (this.scanTimer) return;
      this._scanTick();
      this.scanTimer = setInterval(() => this._scanTick(), intervalMs || 320);
    }

    async _scanTick() {
      if (this.scanBusy) return;
      this.scanBusy = true;
      try {
        const j = await api.probe('/scan.json?sectors=96');
        if (j && j.ok !== false) {
          this.scan = j;
          this.scanAt = Date.now();
          this._paintRing();
          bus.emit('scan', j);
        }
      } catch (e) { /* 探针没起时静默，环保持最后一帧 */ }
      finally { this.scanBusy = false; }
    }

    /** 把 bins 折成 8 个方向的最小距离 */
    static sectors(bins, angleMin, angleMax) {
      const n = bins.length;
      const out = new Array(8).fill(null);
      if (!n) return out;
      const span = (angleMax - angleMin) || (Math.PI * 2);
      for (let i = 0; i < n; i++) {
        const v = bins[i];
        if (v == null) continue;
        // ROS 约定：0 = 正前，逆时针为正。本雷达 angle_min = -pi，
        // 所以必须直接用绝对角归一化，不能减去 angle_min（否则整体转 180°）。
        let a = angleMin + ((i + 0.5) / n) * span;
        a = ((a % (Math.PI * 2)) + Math.PI * 2) % (Math.PI * 2);
        const k = Math.round((a / (Math.PI * 2)) * 8) % 8;
        if (out[k] == null || v < out[k]) out[k] = v;
      }
      return out;
    }

    _ringColor(d) {
      if (d == null) return 'rgba(125,138,162,.22)';
      if (d < RING.danger) return '#fb6d6d';
      if (d < RING.warn) return '#f5b83d';
      if (d < 1.0) return '#e8cf5a';
      return 'rgba(125,138,162,.5)';
    }

    _paintRing() {
      const cv = this.canvas, ov = this.ringCanvas;
      if (!cv || !ov) return;
      if (ov.width !== cv.width || ov.height !== cv.height) {
        ov.width = cv.width || 320;
        ov.height = cv.height || 240;
      }
      this.ringW = cv.width;
      this.ringH = cv.height;
      const g = ov.getContext('2d');
      const W = ov.width, H = ov.height;
      g.clearRect(0, 0, W, H);
      if (!this.scan) return;

      const cx = W / 2, cy = H / 2;
      const R = Math.min(W, H) / 2 - 6;
      const rin = R * 0.76;
      const bins = this.scan.bins || [];
      const n = bins.length;
      if (n) {
        const span = (this.scan.angle_max - this.scan.angle_min) || (Math.PI * 2);
        for (let i = 0; i < n; i++) {
          const v = bins[i];
          const a0 = this.scan.angle_min + (i / n) * span;
          const a1 = a0 + span / n;
          g.beginPath();
          // canvas 角度顺时针为正，ROS 逆时针为正 => 取负；
          // -90° 让 0 角（正前）朝上。
          g.arc(cx, cy, rin, -Math.PI / 2 - a1, -Math.PI / 2 - a0);
          g.arc(cx, cy, R, -Math.PI / 2 - a0, -Math.PI / 2 - a1, true);
          g.closePath();
          if (v == null) {
            g.fillStyle = 'rgba(125,138,162,.08)';
          } else {
            const d = Math.min(v, RING.maxView);
            g.globalAlpha = clamp(0.24 + 0.72 * (1 - d / RING.maxView), 0.18, 0.95);
            g.fillStyle = this._ringColor(v);
          }
          g.fill();
          g.globalAlpha = 1;
        }
      }

      // 车体：朝上的三角
      const bw = R * 0.15, bl = R * 0.25;
      g.beginPath();
      g.moveTo(cx, cy - bl);
      g.lineTo(cx - bw, cy + bl);
      g.lineTo(cx + bw, cy + bl);
      g.closePath();
      g.fillStyle = 'rgba(87,190,255,.9)';
      g.fill();
      g.strokeStyle = 'rgba(255,255,255,.82)';
      g.lineWidth = Math.max(1, W / 320);
      g.stroke();

      // 8 个方向的距离文字
      const secs = VideoPanel.sectors(bins, this.scan.angle_min, this.scan.angle_max);
      g.font = `600 ${Math.max(9, Math.round(W / 34))}px ${getComputedStyle(document.body).getPropertyValue('--mono') || 'monospace'}`;
      g.textAlign = 'center';
      g.textBaseline = 'middle';
      for (let k = 0; k < 8; k++) {
        const d = secs[k];
        if (d == null || d > RING.maxView * 1.6) continue;
        const ang = -Math.PI / 2 - (k / 8) * Math.PI * 2;
        const rr = R * 0.5;
        const x = cx + Math.cos(ang) * rr;
        const y = cy + Math.sin(ang) * rr;
        g.fillStyle = 'rgba(0,0,0,.6)';
        g.fillText(d.toFixed(1), x, y + 0.5);
        g.fillStyle = this._ringColor(d);
        g.fillText(d.toFixed(1), x, y);
      }
    }
  }

  /* --------------------------------------------------------- 工具函数 */
  function concat(a, b) {
    const out = new Uint8Array(a.length + b.length);
    out.set(a, 0);
    out.set(b, a.length);
    return out;
  }

  function findLast(arr, pat, from) {
    const end = from === undefined ? arr.length : from;
    for (let i = end - pat.length; i >= 0; i--) {
      let ok = true;
      for (let j = 0; j < pat.length; j++) {
        if (arr[i + j] !== pat[j]) { ok = false; break; }
      }
      if (ok) return i;
    }
    return -1;
  }

  /* ------------------------------------------------- 四周盲区文字条 */
  /** 把扫描数据渲染成一行自然语言，挂在视频下方 */
  function mountBlindBar(el, baseClass) {
    if (!el) return;
    const cls = baseClass || 'blindbar';
    const render = (scan) => {
      const secs = VideoPanel.sectors(scan.bins || [], scan.angle_min, scan.angle_max);
      const valid = secs.map((d, k) => [k, d]).filter((x) => x[1] != null);
      if (!scan.fresh) {
        el.className = cls;
        el.innerHTML = '四周 <b>雷达无数据</b>' +
          (scan.age_s == null ? '（从未收到）' : `（${scan.age_s}s 前）`);
        return;
      }
      if (!valid.length) {
        el.className = cls;
        el.innerHTML = '四周 2m 内无遮挡';
        return;
      }
      valid.sort((a, b) => a[1] - b[1]);
      const worst = valid[0][1];
      const txt = valid.slice(0, 3)
        .map(([k, d]) => `${App.DIR8[k]} ${d.toFixed(2)}m`).join('  ');
      el.className = cls + (worst < RING.danger ? ' danger'
        : worst < RING.warn ? ' warn' : '');
      el.innerHTML = '四周最近：<b>' + txt + '</b>';
    };
    bus.on('scan', render);
  }

  global.Video = { VideoPanel, PRESETS, RING, mountBlindBar };
})(window);