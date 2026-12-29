/* ==========================================================================
   map.js — 2D 栅格地图组件
     · 图层分离：底层 PNG 很少变，车标/点位/初始位姿各是独立 canvas 高频跟随
       （原来车标烤进 PNG，定位模式下地图静态 → 车标不动）
     · 坐标换算用 imgDrawnRect 还原 object-fit:contain 的真实绘制区，
       否则元素框比图大，标记会整体偏移
     · 提供：点击选点 → map 系米制坐标、双指缩放（手机）、POI 增删、
       初始位姿（位置 + 朝向箭头可拖）
   ========================================================================== */
(function (global) {
  'use strict';
  const { $, $$, esc, api, bus, App, clamp } = Core;

  // 车体占地（m），与 URDF 及 nav2 footprint 对齐：car_v3 0.400 × 0.384。
  const ROBOT_FOOTPRINT = { length: 0.400, width: 0.384 };

  function imgDrawnRect(img) {
    const r = img.getBoundingClientRect();
    const bx = img.clientLeft, by = img.clientTop;
    const cw = Math.max(1, r.width - bx * 2);
    const ch = Math.max(1, r.height - by * 2);
    const nw = img.naturalWidth || 1;
    const nh = img.naturalHeight || 1;
    const k = Math.min(cw / nw, ch / nh);
    const dw = nw * k, dh = nh * k;
    return {
      left: r.left + bx + (cw - dw) / 2,
      top: r.top + by + (ch - dh) / 2,
      width: dw, height: dh,
    };
  }

  class MapView {
    /**
     * @param {object} opt
     *   img        <img data-map-img>
     *   robotCv    <canvas data-map-robot>
     *   poiCv      <canvas data-map-poi>
     *   ipCv       <canvas data-map-ip>
     *   wrap       <div data-map-wrap>（接收点击）
     *   zone       <div data-map-zone>（缩放/平移容器）
     */
    constructor(opt) {
      this.img = opt.img;
      this.robotCv = opt.robotCv;
      this.poiCv = opt.poiCv;
      this.ipCv = opt.ipCv;
      this.pickCv = opt.pickCv || null;   // 选点标记层
      this.wrap = opt.wrap;
      this.zone = opt.zone;           // 尺寸随缩放变化的那层（含 img + canvas）
      this.box = opt.box || null;     // 承载滚动平移的父容器
      this.pickEl = opt.pickEl;       // 显示选点坐标
      this.onPick = opt.onPick || null;
      this.follow = opt.follow !== false;  // 是否自己跟随位姿去刷 meta

      this.meta = null;
      this.poi = [];
      this.poiSelected = null;
      this.scale = 1;
      this.tx = 0;
      this.ty = 0;
      this.imgKey = '';
      this.busy = false;
      this.metaAt = 0;

      // 初始位姿
      this.ip = { x: null, y: null, yaw: 0 };
      this.ipArmed = false;
      this.ipDrag = null;

      // 当前选点（map 系米制）。kind: 'pick' 普通选点 / 'goal' 已下发目标
      this.pick = null;
      this.pickKind = 'pick';
      this.pickAt = 0;
      this._pickRaf = null;

      this._bind();
    }

    /* ---------------------------------------------------------- 绑定 */
    _bind() {
      if (this.wrap) {
        // 调试用：从 DOM 就能拿到实例（__mapView），排查「点了没反应」
        // 这类问题时先看 meta 是不是 null、pick 有没有被写进去。
        this.wrap.__mapView = this;
        this.wrap.addEventListener('click', (e) => this._onClick(e));
        this.wrap.addEventListener('mousemove', (e) => this._onHover(e));
      }
      if (this.zone) this._bindPinch();
      if (this.follow) bus.on('state', () => this._followRobot());
    }

    /* ------------------------------------------------------ 元数据 */
    async refreshMeta(minMs) {
      const now = Date.now();
      if (minMs && now - this.metaAt < minMs) return this.meta;
      if (this.busy) return this.meta;
      this.busy = true;
      try {
        const j = await api.probe('/map/meta');
        this.meta = j && j.has_map ? j : (j || { has_map: false });
        this.metaAt = Date.now();
      } catch (e) { this.meta = { has_map: false }; }
      finally { this.busy = false; }
      return this.meta;
    }

    /* ------------------------------------------------------ 图片 */
    loadImage(force) {
      if (!this.img) return;
      if (!force && this.imgKey === 'static' && this.img.getAttribute('src')) return;
      this.img.onload = () => {
        if (this.wrap) this.wrap.classList.remove('map-down');
        this._paintRobot();
        this._paintPoi();
        this._paintIp();
        this._paintPick();
      };
      this.img.onerror = () => {
        // 探针没起时 /probe/map.png 回 502，img 会是个破图，
        // 不如显式说「不可用」，省得人以为地图是黑的
        this.img.removeAttribute('src');
        if (this.wrap) this.wrap.classList.add('map-down');
        this._clearOverlays();
      };
      this.img.src = '/probe/map.png?scale=1&robot=0&t=' + Date.now();
      if (!force) this.imgKey = 'static';
    }

    /** /map/meta 的 map_seq 变化时才重拉 PNG；返回是否重新加载。
     *  兼容旧探针（无 map_seq）：退化为比较宽高与原点。 */
    reloadIfMapChanged(meta) {
      if (!meta || !meta.has_map) {
        this._mapSeq = null;
        return false;
      }
      let key;
      if (meta.map_seq != null) {
        key = String(meta.map_seq);
      } else {
        key = [meta.width, meta.height, meta.origin_x, meta.origin_y].join(',');
      }
      if (this._mapSeq === key) return false;
      this._mapSeq = key;
      this.loadImage(true);
      return true;
    }

    _clearOverlays() {
      [this.robotCv, this.poiCv, this.ipCv, this.pickCv].forEach((cv) => {
        if (!cv) return;
        const g = cv.getContext('2d');
        g.clearRect(0, 0, cv.width, cv.height);
      });
    }

    /** 建图中地图会增长，需要按间隔刷新（以 map_seq 判断是否真有新帧） */
    autoRefresh(intervalMs) {
      const tick = async () => {
        if (!this.isVisible()) return;
        const m = await this.refreshMeta(0);
        this.reloadIfMapChanged(m);
        this._paintRobot();
      };
      setInterval(tick, intervalMs || 1000);
    }

    isVisible() {
      if (!this.wrap || !document.contains(this.wrap)) return false;
      const r = this.wrap.getBoundingClientRect();
      return r.width > 2 && r.height > 2;
    }

    /* ------------------------------------------------ 位姿 -> 屏幕 */
    /** map 系米制 -> canvas 像素 */
    _worldToPx(w) {
      const m = this.meta;
      if (!m || !m.has_map) return null;
      const fx = (w.x - m.origin_x) / m.resolution / m.width;
      const fy = 1 - (w.y - m.origin_y) / m.resolution / ((m.height - 1) || 1);
      return { fx, fy };
    }

    /** 屏幕点击 -> map 系米制（取整到像素中心，与探针渲染互逆） */
    clientToWorld(ev) {
      const m = this.meta;
      const img = this.img;
      if (!m || !m.has_map || !img || !img.naturalWidth) return null;
      const d = imgDrawnRect(img);
      const fx = (ev.clientX - d.left) / d.width;
      const fy = (ev.clientY - d.top) / d.height;
      if (fx < 0 || fx > 1 || fy < 0 || fy > 1) return null;
      const px = clamp(Math.floor(fx * m.width), 0, m.width - 1);
      const py = clamp(Math.floor(fy * m.height), 0, m.height - 1);
      return {
        x: m.origin_x + px * m.resolution,
        y: m.origin_y + (m.height - 1 - py) * m.resolution,
        lx: ev.clientX, ly: ev.clientY,
      };
    }

    /* ------------------------------------------------------- 车标 */
    _followRobot() {
      const rb = this.meta && this.meta.robot;
      const s = App.state && App.state.pose && App.state.pose.pose;
      const changed = (s && (!this._lastPose
        || this._lastPose.x !== s.x || this._lastPose.y !== s.y
        || this._lastPose.yaw_deg !== s.yaw_deg));
      if (changed) {
        this._lastPose = s;
        this.refreshMeta(350).then(() => this._paintRobot());
      } else if (rb) {
        this._paintRobot();
      }
    }

    _paintRobot() {
      const cv = this.robotCv, img = this.img;
      if (!cv || !img) return;
      const box = this.wrap ? this.wrap.getBoundingClientRect() : img.getBoundingClientRect();
      const W = Math.round(box.width), H = Math.round(box.height);
      if (W <= 0 || H <= 0) return;
      if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
      const g = cv.getContext('2d');
      g.clearRect(0, 0, W, H);
      const m = this.meta, rb = m && m.robot;
      if (!m || !m.has_map || !rb || !img.naturalWidth) return;
      const d = imgDrawnRect(img);
      const relX = d.left - box.left, relY = d.top - box.top;
      const p = this._worldToPx(rb);
      const x = relX + p.fx * d.width;
      const y = relY + p.fy * d.height;
      if (!isFinite(x) || !isFinite(y)) return;
      // 按地图比例画真实车身 footprint，而不是固定像素箭头
      const sx = d.width / (m.width * m.resolution);
      const sy = d.height / (((m.height - 1) || 1) * m.resolution);
      if (!(sx > 0) || !(sy > 0)) return;
      const hl = (ROBOT_FOOTPRINT.length / 2) * sx;
      const hw = (ROBOT_FOOTPRINT.width / 2) * sy;
      const yaw = (rb.yaw_deg || 0) * Math.PI / 180;
      g.save();
      g.translate(x, y);
      g.rotate(-yaw);
      roundRect(g, -hl, -hw, hl * 2, hw * 2, Math.min(hl, hw) * 0.35);
      g.fillStyle = 'rgba(87,190,255,.90)';
      g.fill();
      g.lineWidth = Math.max(1, Math.min(hl, hw) * 0.16);
      g.strokeStyle = 'rgba(6,10,18,.92)';
      g.stroke();
      // 车头朝向三角（车身接近方形，靠它辨认朝向）
      g.beginPath();
      g.moveTo(hl * 0.82, 0);
      g.lineTo(hl * 0.18, hw * 0.62);
      g.lineTo(hl * 0.18, -hw * 0.62);
      g.closePath();
      g.fillStyle = 'rgba(6,10,18,.78)';
      g.fill();
      g.restore();
    }

    /* ------------------------------------------------------- POI */
    async loadPoi() {
      try {
        const name = (this.meta && this.meta.map_name) || '';
        const j = await api.probe('/poi.json' + (name ? '?map=' + encodeURIComponent(name) : ''));
        if (j && j.ok) {
          this.poi = j.points || [];
          this.poiMap = j.map || '';
          if (this.poiSelected && !this.poi.some((p) => p.name === this.poiSelected.name)) {
            this.poiSelected = null;
          }
          this._paintPoi();
          bus.emit('poi', this.poi);
        }
      } catch (e) { /* 探针未起 */ }
    }

    _paintPoi() {
      const cv = this.poiCv, img = this.img;
      if (!cv || !img) return;
      const box = this.wrap ? this.wrap.getBoundingClientRect() : img.getBoundingClientRect();
      const W = Math.round(box.width), H = Math.round(box.height);
      if (W <= 0 || H <= 0) return;
      if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
      const g = cv.getContext('2d');
      g.clearRect(0, 0, W, H);
      const m = this.meta;
      if (!m || !m.has_map || !img.naturalWidth || !this.poi.length) return;
      const d = imgDrawnRect(img);
      const relX = d.left - box.left, relY = d.top - box.top;
      const minSide = Math.min(W, H);
      const fs = clamp(minSide * 0.040, 9, 12);
      const r = clamp(minSide * 0.018, 5, 9);
      g.font = `600 ${fs}px ui-monospace, monospace`;
      g.textBaseline = 'middle';

      for (const p of this.poi) {
        const pc = this._worldToPx(p);
        if (!pc) continue;
        const x = relX + pc.fx * d.width;
        const y = relY + pc.fy * d.height;
        if (!isFinite(x) || !isFinite(y)) continue;
        const sel = this.poiSelected && this.poiSelected.name === p.name;
        const main = sel ? '#ffc83c' : '#8fa4c8';

        // 图钉：尖朝下落点
        const tipY = y, headY = y - r * 2.1;
        g.beginPath();
        g.arc(x, headY, r, Math.PI * 0.82, Math.PI * 0.18, false);
        g.lineTo(x, tipY);
        g.closePath();
        g.fillStyle = sel ? 'rgba(255,200,60,.96)' : 'rgba(143,164,200,.94)';
        g.fill();
        g.lineWidth = Math.max(1.1, r * 0.26);
        g.strokeStyle = 'rgba(8,12,20,.95)';
        g.stroke();
        g.beginPath();
        g.arc(x, headY, r * 0.34, 0, Math.PI * 2);
        g.fillStyle = 'rgba(8,12,20,.85)';
        g.fill();

        // 落点十字
        g.beginPath();
        g.moveTo(x - r * 0.55, tipY); g.lineTo(x + r * 0.55, tipY);
        g.moveTo(x, tipY - r * 0.55); g.lineTo(x, tipY + r * 0.55);
        g.strokeStyle = sel ? 'rgba(255,200,60,.9)' : 'rgba(143,164,200,.8)';
        g.lineWidth = Math.max(1, r * 0.18);
        g.stroke();

        // 名称底衬
        const tw = g.measureText(p.name).width;
        const tx = x - tw / 2, ty = headY - r - fs * 0.9;
        const padX = fs * 0.36, padY = fs * 0.24;
        const bx = tx - padX, by = ty - fs * 0.62 - padY;
        const bw = tw + padX * 2, bh = fs * 1.24 + padY * 2;
        const rr = Math.min(4, fs * 0.3);
        roundRect(g, bx, by, bw, bh, rr);
        g.fillStyle = 'rgba(8,12,20,.8)';
        g.fill();
        if (sel) { g.strokeStyle = 'rgba(255,200,60,.75)'; g.lineWidth = 1; g.stroke(); }
        g.fillStyle = sel ? '#ffd97a' : '#c8d4e8';
        g.fillText(p.name, tx, ty);
      }
    }

    hitTestPoi(ev) {
      const img = this.img;
      const m = this.meta;
      if (!m || !m.has_map || !img || !img.naturalWidth || !this.poi.length) return null;
      const d = imgDrawnRect(img);
      const tol = clamp(Math.min(d.width, d.height) * 0.03, 14, 26);
      let best = null, bestD = Infinity;
      for (const p of this.poi) {
        const pc = this._worldToPx(p);
        if (!pc) continue;
        const px = d.left + pc.fx * d.width;
        const py = d.top + pc.fy * d.height;
        const dd = Math.hypot(ev.clientX - px, ev.clientY - py);
        if (dd < tol && dd < bestD) { best = p; bestD = dd; }
      }
      return best;
    }

    /* -------------------------------------------------- 初始位姿 */
    ipValid() {
      return this.ip.x != null && isFinite(this.ip.x) && isFinite(this.ip.y) && isFinite(this.ip.yaw);
    }

    setIpPosition(w) {
      this.ip.x = w.x;
      this.ip.y = w.y;
      this.ipArmed = false;
      this._paintIp();
      bus.emit('ip', this.ip);
    }

    setIp(x, y, yaw) {
      if (isFinite(x) && isFinite(y)) { this.ip.x = x; this.ip.y = y; }
      if (isFinite(yaw)) this.ip.yaw = yaw;
      this._paintIp();
      bus.emit('ip', this.ip);
    }

    nudgeIp(dxCells, dyCells, stepM) {
      if (!this.ipValid()) return false;
      this.ip.x += dxCells * stepM;
      this.ip.y -= dyCells * stepM;
      this._paintIp();
      bus.emit('ip', this.ip);
      return true;
    }

    rotateIp(deg) {
      this.ip.yaw = ((this.ip.yaw + deg) % 360 + 540) % 360 - 180;
      this._paintIp();
      bus.emit('ip', this.ip);
    }

    armIpPick() {
      this.ipArmed = true;
      if (this.pickEl) this.pickEl.textContent = '在地图上点一下 = 设为初始位置';
    }

    _paintIp() {
      const cv = this.ipCv, img = this.img;
      if (!cv || !img) return;
      const box = this.wrap ? this.wrap.getBoundingClientRect() : img.getBoundingClientRect();
      const W = Math.round(box.width), H = Math.round(box.height);
      if (W <= 0 || H <= 0) return;
      if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
      const g = cv.getContext('2d');
      g.clearRect(0, 0, W, H);
      if (!this.ipValid() || !this.meta || !this.meta.has_map || !img.naturalWidth) return;
      const d = imgDrawnRect(img);
      const relX = d.left - box.left, relY = d.top - box.top;
      const pc = this._worldToPx(this.ip);
      const x = relX + pc.fx * d.width;
      const y = relY + pc.fy * d.height;
      if (!isFinite(x) || !isFinite(y)) return;
      const r = clamp(Math.min(W, H) * 0.045, 9, 20);
      const yaw = this.ip.yaw * Math.PI / 180;
      g.save();
      g.translate(x, y);
      // 朝向箭头（黄）
      g.beginPath();
      g.moveTo(Math.cos(-yaw) * r * 2.2, Math.sin(-yaw) * r * 2.2);
      g.lineTo(Math.cos(-yaw + 2.5) * r * 0.5, Math.sin(-yaw + 2.5) * r * 0.5);
      g.lineTo(Math.cos(-yaw - 2.5) * r * 0.5, Math.sin(-yaw - 2.5) * r * 0.5);
      g.closePath();
      g.fillStyle = 'rgba(255,200,60,.95)';
      g.fill();
      g.lineWidth = Math.max(1, r * 0.18);
      g.strokeStyle = 'rgba(6,10,18,.9)';
      g.stroke();
      g.beginPath();
      g.arc(0, 0, r * 0.46, 0, Math.PI * 2);
      g.fillStyle = '#ffc83c';
      g.fill();
      g.stroke();
      g.restore();
    }

    /** 拖黄箭头改朝向：命中范围放宽到箭头长度，免得太难点 */
    _bindIpDrag() {
      if (!this.wrap) return;
      const begin = (e) => {
        if (!this.ipValid()) return;
        const box = this.wrap.getBoundingClientRect();
        const img = this.img;
        if (!img || !img.naturalWidth) return;
        const d = imgDrawnRect(img);
        const pc = this._worldToPx(this.ip);
        const cx = (d.left - box.left) + pc.fx * d.width;
        const cy = (d.top - box.top) + pc.fy * d.height;
        const px = e.clientX - box.left, py = e.clientY - box.top;
        if (Math.hypot(px - cx, py - cy) > 40) return;
        this.ipDrag = { cx, cy, box };
        e.preventDefault();
        e.stopPropagation();
      };
      this.wrap.addEventListener('pointerdown', begin);
      window.addEventListener('pointermove', (e) => {
        if (!this.ipDrag) return;
        const px = e.clientX - this.ipDrag.box.left;
        const py = e.clientY - this.ipDrag.box.top;
        this.ip.yaw = Math.atan2(-(py - this.ipDrag.cy), px - this.ipDrag.cx) * 180 / Math.PI;
        this._paintIp();
        bus.emit('ip', this.ip);
      });
      window.addEventListener('pointerup', () => { this.ipDrag = null; });
    }

    /* -------------------------------------------------- 点击处理 */
    _onClick(ev) {
      const w = this.clientToWorld(ev);
      if (!w) return;
      if (this.ipArmed) {
        this.clearPick();
        this.setIpPosition(w);
        if (this.pickEl) {
          this.pickEl.textContent = `初始位置 X ${w.x.toFixed(2)} Y ${w.y.toFixed(2)}（可微调）`;
        }
        return;
      }
      const hit = this.hitTestPoi(ev);
      if (hit) {
        this.clearPick();
        this.poiSelected = hit;
        this._paintPoi();
        bus.emit('poi-select', hit);
        return;
      }
      // 【必须有可见反馈】以前只改工具栏那行小字，地图上什么都不变，
      // 用户根本判断不了“到底点没点到”。现在落点处画脉冲准星。
      if (this.pickEl) this.pickEl.textContent = `已选 X ${w.x.toFixed(2)}  Y ${w.y.toFixed(2)}`;
      this.setPick(w, 'pick');
      if (this.onPick) this.onPick(w);
    }

    _onHover(ev) {
      if (!this.pickEl || this.ipArmed) return;
      const w = this.clientToWorld(ev);
      if (w) this.pickEl.textContent = `X ${w.x.toFixed(2)}  Y ${w.y.toFixed(2)}`;
    }

    /* ------------------------------------------- 双指缩放 / 单指平移
       缩放不用 CSS transform，而是直接改 zone 的布局尺寸、由父容器滚动平移。
       原因：transform 缩放会把 canvas 位图一起拉伸，车标和点位文字会糊；
       改布局尺寸时 canvas 的真实像素跟着变大，重绘后始终清晰。          */
    _bindPinch() {
      const zone = this.zone;
      const box = this.box || (zone && zone.parentElement);
      if (!zone || !box) return;
      const dist = (a, b) => Math.hypot(a.clientX - b.clientX, a.clientY - b.clientY);
      let last = null;
      let pinch = null;

      zone.addEventListener('touchstart', (e) => {
        if (e.touches.length === 2) {
          pinch = { d: dist(e.touches[0], e.touches[1]), s: this.scale };
          last = null;
        } else if (e.touches.length === 1) {
          last = { x: e.touches[0].clientX, y: e.touches[0].clientY };
        }
      }, { passive: true });

      zone.addEventListener('touchmove', (e) => {
        if (e.touches.length === 2 && pinch) {
          e.preventDefault();
          const d = dist(e.touches[0], e.touches[1]);
          this.setScale(pinch.s * (d / pinch.d));
        } else if (e.touches.length === 1 && last && !pinch) {
          const dx = e.touches[0].clientX - last.x;
          const dy = e.touches[0].clientY - last.y;
          if (Math.hypot(dx, dy) > 6) {
            e.preventDefault();
            box.scrollLeft -= dx;
            box.scrollTop -= dy;
            last = { x: e.touches[0].clientX, y: e.touches[0].clientY };
          }
        }
      }, { passive: false });

      zone.addEventListener('touchend', () => { pinch = null; last = null; }, { passive: true });

      // 双击复位
      let lastTap = 0;
      zone.addEventListener('touchend', (e) => {
        if (e.touches.length) return;
        const now = Date.now();
        if (now - lastTap < 320) this.resetView();
        lastTap = now;
      }, { passive: true });
    }

    setScale(s) {
      const next = clamp(s, 0.6, 8);
      if (Math.abs(next - this.scale) < 0.01) return;
      this.scale = next;
      this._applyScale();
    }

    _applyScale() {
      if (!this.zone) return;
      this.zone.style.width = (this.scale * 100) + '%';
      this.zone.style.height = (this.scale * 100) + '%';
      this._sized();
    }

    /** 尺寸变化后重绘三张 overlay */
    _sized() {
      this._paintRobot();
      this._paintPoi();
      this._paintIp();
      this._paintPick();
    }

    resetView() {
      this.scale = 1;
      this.zone && (this.zone.style.width = '100%', this.zone.style.height = '100%');
      const box = this.box || (this.zone && this.zone.parentElement);
      if (box) { box.scrollLeft = 0; box.scrollTop = 0; }
      this._sized();
    }

    /* ------------------------------------------------- 选点标记 */
    /** 设置选点并画脉冲准星。kind='goal' 用橙色表示已下发目标 */
    setPick(w, kind) {
      this.pick = w ? { x: w.x, y: w.y } : null;
      this.pickKind = kind || 'pick';
      this.pickAt = Date.now();
      this._startPickAnim();
    }

    clearPick() {
      this.pick = null;
      if (this._pickRaf) { cancelAnimationFrame(this._pickRaf); this._pickRaf = null; }
      this._paintPick();
    }

    /** 落点后 ~1.2s 内跑一次扩散脉冲，之后保持静止准星 */
    _startPickAnim() {
      if (this._pickRaf) { cancelAnimationFrame(this._pickRaf); this._pickRaf = null; }
      const DUR = 1200;
      const step = () => {
        this._pickRaf = null;
        if (!this.pick) return;
        const el = Date.now() - this.pickAt;
        this._paintPick(el);
        if (el < DUR) this._pickRaf = requestAnimationFrame(step);
      };
      step();
    }

    /**
     * @param {number} [animMs] 距离落点的毫秒数；>=1.2s 视为静止
     */
    _paintPick(animMs) {
      const cv = this.pickCv, img = this.img;
      if (!cv || !img) return;
      const box = this.wrap ? this.wrap.getBoundingClientRect() : img.getBoundingClientRect();
      const W = Math.round(box.width), H = Math.round(box.height);
      if (W <= 0 || H <= 0) return;
      if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
      const g = cv.getContext('2d');
      g.clearRect(0, 0, W, H);
      if (!this.pick) return;
      const m = this.meta;
      if (!m || !m.has_map || !img.naturalWidth) return;
      const d = imgDrawnRect(img);
      const relX = d.left - box.left, relY = d.top - box.top;
      const pc = this._worldToPx(this.pick);
      if (!pc) return;
      const x = relX + pc.fx * d.width;
      const y = relY + pc.fy * d.height;
      if (!isFinite(x) || !isFinite(y)) return;

      const isGoal = this.pickKind === 'goal';
      const main = isGoal ? '#ffb020' : '#4fe08c';
      const glow = isGoal ? 'rgba(255,176,32,' : 'rgba(79,224,140,';
      const minSide = Math.min(W, H);
      const r = clamp(minSide * 0.026, 7, 15);

      // 扩散脉冲（只在刚落点时，1.2s 内）
      const t = typeof animMs === 'number' ? animMs : 1e9;
      if (t < 1200) {
        const k = t / 1200;
        const rr = r * (1 + k * 3.2);
        g.beginPath();
        g.arc(x, y, rr, 0, Math.PI * 2);
        g.strokeStyle = glow + (0.75 * (1 - k)).toFixed(3) + ')';
        g.lineWidth = Math.max(1.5, r * 0.28 * (1 - k * 0.6));
        g.stroke();
      }

      // 外圈
      g.beginPath();
      g.arc(x, y, r, 0, Math.PI * 2);
      g.fillStyle = glow + '0.20)';
      g.fill();
      g.strokeStyle = main;
      g.lineWidth = Math.max(1.6, r * 0.22);
      g.stroke();

      // 十字准星
      const arm = r * 2.1;
      g.beginPath();
      g.moveTo(x - arm, y); g.lineTo(x - r * 1.15, y);
      g.moveTo(x + r * 1.15, y); g.lineTo(x + arm, y);
      g.moveTo(x, y - arm); g.lineTo(x, y - r * 1.15);
      g.moveTo(x, y + r * 1.15); g.lineTo(x, y + arm);
      g.strokeStyle = glow + '0.9)';
      g.lineWidth = Math.max(1.2, r * 0.16);
      g.stroke();

      // 中心点
      g.beginPath();
      g.arc(x, y, Math.max(1.6, r * 0.26), 0, Math.PI * 2);
      g.fillStyle = main;
      g.fill();

      // 坐标标签
      const fs = clamp(minSide * 0.038, 9, 12);
      g.font = `600 ${fs}px ui-monospace, monospace`;
      g.textBaseline = 'middle';
      const label = `${isGoal ? '目标' : ''}${this.pick.x.toFixed(2)}, ${this.pick.y.toFixed(2)}`;
      const tw = g.measureText(label).width;
      const tx = x - tw / 2;
      const ty = y + r * 3.4 + fs * 0.6;
      const padX = fs * 0.4, padY = fs * 0.22;
      roundRect(g, tx - padX, ty - fs * 0.62 - padY, tw + padX * 2, fs * 1.24 + padY * 2, 4);
      g.fillStyle = 'rgba(6,10,18,.86)';
      g.fill();
      g.strokeStyle = glow + '0.55)';
      g.lineWidth = 1;
      g.stroke();
      g.fillStyle = main;
      g.fillText(label, tx, ty);
    }

    /* -------------------------------------------------- 去点位 */
    gotoPoi(poi) {
      this.poiSelected = poi;
      this._paintPoi();
      return poi;
    }

    async savePoi(name, aliases, x, y, yawDeg) {
      const mapName = this.poiMap || (this.meta && this.meta.map_name) || '';
      if (!mapName) { Core.toast('还没有地图，先建图或载入地图', 'warn'); return null; }
      const j = await api.probePost('/poi/save', {
        map: mapName, name, aliases: aliases || [], x, y, yaw_deg: yawDeg || 0,
      });
      if (j.ok) await this.loadPoi();
      return j;
    }

    async deletePoi(name) {
      const mapName = this.poiMap || (this.meta && this.meta.map_name) || '';
      const j = await api.probePost('/poi/delete', { map: mapName, name });
      if (j.ok) await this.loadPoi();
      return j;
    }
  }

  function roundRect(g, x, y, w, h, r) {
    g.beginPath();
    g.moveTo(x + r, y);
    g.arcTo(x + w, y, x + w, y + h, r);
    g.arcTo(x + w, y + h, x, y + h, r);
    g.arcTo(x, y + h, x, y, r);
    g.arcTo(x, y, x + w, y, r);
    g.closePath();
  }

  global.MapView = MapView;
})(window);