/* ==========================================================================
   desktop.js — 桌面控制台装配
   只做「把 core/video/teleop/map 的组件接到 DOM 上」这件事。
   ========================================================================== */
(function () {
  'use strict';
  const { $, $$, esc, num, api, bus, App, command, toast } = Core;
  const MODE_LABEL = App.MODE_LABEL;

  document.body.classList.add('desktop');

  /* ============================================================ 全局错误提示 */
  bus.on('panel-error', (m) => {
    const el = $('#err-desktop');
    if (el) el.textContent = m || '';
  });
  bus.on('link', (ok) => {
    const pill = $('#link-pill');
    if (!pill) return;
    pill.className = 'pill' + (ok ? ' ok' : ' bad');
    pill.innerHTML = `<i class="dot ${ok ? 'ok' : 'bad'}"></i><span>${ok ? '已连接' : '未连接'}</span>`;
  });

  /* ============================================================ 顶栏状态条 */
  const TS = {};
  $$('#topstats .tstat').forEach((el) => { TS[el.dataset.ts] = el; });
  function setTs(key, text, cls) {
    const el = TS[key];
    if (!el) return;
    const v = el.querySelector('.v');
    if (v) v.textContent = text;
    el.classList.remove('ok', 'warn', 'bad');
    if (cls) el.classList.add(cls);
  }

  let healthCache = null;
  bus.on('health', (h) => { healthCache = h; renderTopStrip(); });

  function renderTopStrip() {
    const t = App.tele || {};
    const mode = t.mode || '';
    setTs('mode', MODE_LABEL[mode] || mode || '—',
      mode === 'estop' ? 'bad' : mode === 'idle' ? '' : 'ok');

    setTs('estop', App.hardwareEstop ? '锁存' : '解除', App.hardwareEstop ? 'bad' : 'ok');

    const pw = t.power || {};
    if (pw.batt_v != null) {
      setTs('batt', pw.batt_v.toFixed(2) + 'V', pw.batt_v < 7.2 ? 'bad' : '');
    } else if (pw.batt_pct != null) {
      setTs('batt', pw.batt_pct + '%', pw.batt_pct < 20 ? 'bad' : '');
    } else setTs('batt', '—', '');

    const vel = t.velocity || t.pose || {};
    setTs('vel', `${num(vel.vx, 2)} / ${num(vel.wz, 2)}`, '');

    const sen = t.sensors || {};
    const shz = t.scan_hz != null ? t.scan_hz : sen.scan_hz;
    const sage = t.scan_age_s != null ? t.scan_age_s : sen.scan_age_s;
    if (sage != null && Number(sage) > 5) {
      setTs('scan', '离线 ' + Math.round(sage) + 's', 'bad');
    } else if (shz != null) {
      setTs('scan', Number(shz).toFixed(1) + 'Hz', 'ok');
    } else setTs('scan', '—', '');

    if (healthCache && healthCache.counts) {
      const c = healthCache.counts;
      const n = (c.down || 0) + (c.stale || 0);
      setTs('health', n > 0 ? n + ' 项异常' : '全部正常', n > 0 ? 'bad' : 'ok');
    } else setTs('health', '—', '');

    const cpu = t.cpu || {};
    if (cpu.busy_pct != null) {
      setTs('cpu', Number(cpu.busy_pct).toFixed(0) + '%', cpu.busy_pct > 82 ? 'warn' : '');
    } else if (cpu.load1 != null) {
      setTs('cpu', 'load ' + Number(cpu.load1).toFixed(1), '');
    } else setTs('cpu', '—', '');

    setTs('temp', cpu.temp_c != null ? cpu.temp_c + '℃' : '—', cpu.temp_c > 75 ? 'warn' : '');
  }

  bus.on('state', () => { renderTopStrip(); renderViewValues(); });

  /* ============================================================ 遥控 */
  const teleop = new Teleop.Teleop();
  teleop.bindKeyboard();
  // 桌面 pad 用 data-key，与键盘完全同一套 press/release：
  // 按下走、松开停。**不做「点一下走一段」的脉冲** ——
  // 那会让点一下车自己冲出去近 1 秒，手感完全不可控。
  $$('.pad [data-key]').forEach((btn) => {
    const k = btn.dataset.key;
    const down = (e) => {
      e.preventDefault();
      if (btn.setPointerCapture && e.pointerId != null) {
        try { btn.setPointerCapture(e.pointerId); } catch (err) {}
      }
      teleop.press(k);
    };
    const up = () => teleop.release(k);
    btn.addEventListener('pointerdown', down);
    ['pointerup', 'pointercancel', 'lostpointercapture']
      .forEach((ev) => btn.addEventListener(ev, up));
  });

  Core.bindRange($('#rng-v'), (v) => {
    teleop.setSpeed(v, null);
    $('#v-out').textContent = v.toFixed(2);
  });
  Core.bindRange($('#rng-w'), (v) => {
    teleop.setSpeed(null, v);
    $('#w-out').textContent = v.toFixed(2);
  });

  bus.on('teleop-indicator', ({ vx, wz, state }) => {
    $('#tele-vx').textContent = Number(vx || 0).toFixed(2);
    $('#tele-wz').textContent = Number(wz || 0).toFixed(2);
    $('#tele-st').textContent = App.hardwareEstop ? '急停锁存'
      : state === 'active' ? '接管中' : state === 'pending' ? '待发送' : '就绪';
  });

  // 首次成功发帧时提示一次：区分「命令没发出去」和「发了但车不动」
  bus.on('teleop-live', () => {
    Core.toast('遥控命令已送达车端（MQTT 在线）', 'ok', 2200);
  });

  Teleop.bindEstop($('#estop-btn'), { normalText: '急停', estopText: '长按 1 秒解除急停' });

  /* ------------------------------------------------------ 安全判据 */
  function renderSafeChecks() {
    const t = App.tele || {};
    const ch = t.chassis || {};
    const flags = String(ch.flags || '');

    const chEl = $('#sk-chassis');
    if (ch.state === 'RUN' || flags.includes('MOTION_EN')) {
      chEl.className = 'sk ok'; chEl.querySelector('b').textContent = '就绪';
    } else if (ch.state === 'ESTOP' || flags.includes('ESTOP')) {
      chEl.className = 'sk bad'; chEl.querySelector('b').textContent = '急停锁存';
    } else if (ch.link_alive === false || flags.includes('LINK_LOST')) {
      chEl.className = 'sk bad'; chEl.querySelector('b').textContent = '链路断开';
    } else if (ch.state) {
      chEl.className = 'sk warn'; chEl.querySelector('b').textContent = ch.state;
    } else {
      chEl.className = 'sk'; chEl.querySelector('b').textContent = '—';
    }

    const sen = t.sensors || {};
    const age = t.scan_age_s != null ? t.scan_age_s : sen.scan_age_s;
    const lidEl = $('#sk-lidar');
    if (age == null) {
      lidEl.className = 'sk warn'; lidEl.querySelector('b').textContent = '无数据';
    } else if (Number(age) > 5) {
      lidEl.className = 'sk bad'; lidEl.querySelector('b').textContent = '失流 ' + Math.round(age) + 's';
    } else {
      lidEl.className = 'sk ok'; lidEl.querySelector('b').textContent = '正常';
    }

    const v = t.velocity || t.pose || {};
    const mode = t.mode || '';
    const cmdEl = $('#sk-cmd');
    if (mode === 'idle' || mode === 'estop') {
      cmdEl.className = 'sk'; cmdEl.querySelector('b').textContent = '不适用';
    } else if (v.vx != null && Math.abs(v.vx) > 0.001) {
      cmdEl.className = 'sk ok'; cmdEl.querySelector('b').textContent = '有输出';
    } else if (mode) {
      cmdEl.className = 'sk warn'; cmdEl.querySelector('b').textContent = '待命';
    } else {
      cmdEl.className = 'sk'; cmdEl.querySelector('b').textContent = '—';
    }
  }
  bus.on('state', renderSafeChecks);

  /* ============================================================ 任务模式 */
  function paintModes(mode) {
    $$('#mode-grid button').forEach((b) => b.classList.toggle('on', b.dataset.mode === mode));
  }
  bus.on('mode', paintModes);
  bus.on('state', () => paintModes((App.tele || {}).mode || ''));

  $$('#mode-grid button').forEach((btn) => {
    btn.addEventListener('click', () => {
      const m = btn.dataset.mode;
      if (App.hardwareEstop && m !== 'estop') {
        bus.emit('panel-error', '底盘硬件急停仍锁存，请先检查急停按钮与安全状态');
        return;
      }
      if (m === 'follow') command('follow.start', {});
      else command('mode.set', { mode: m });
      paintModes(m);
    });
  });

  /* ------------------------------------------------------ 导航目标 */
  $('#goal-send').addEventListener('click', () => {
    const x = parseFloat($('#goal-x').value);
    const y = parseFloat($('#goal-y').value);
    if (!isFinite(x) || !isFinite(y)) {
      bus.emit('panel-error', 'X / Y 必须是数字');
      return;
    }
    // 朝向留空 = 不传 yaw_deg，车端按行进方向推断。
    // 传 0 不等于「不要求」，那是硬要求朝正东，会逼车绕路。
    const raw = $('#goal-yaw').value.trim();
    const payload = { x, y, frame_id: 'map' };
    if (raw !== '') {
      const yaw = parseFloat(raw);
      if (isFinite(yaw)) payload.yaw_deg = yaw;
    }
    command('nav.goto_indoor', payload).then((j) => {
      if (j && j.ok) toast('导航目标已下发', 'ok');
    });
  });
  $('#nav-cancel').addEventListener('click', () => command('nav.cancel', {}));

  /* ============================================================ 视野值 */
  function renderViewValues() {
    const t = App.tele || {};
    const pose = App.state && App.state.pose;
    const pm = pose && pose.pose;
    const po = pose && pose.odom;

    $('#pose-xy').textContent = pm ? `${num(pm.x, 2)}, ${num(pm.y, 2)}` : '无定位';
    $('#pose-yaw').textContent = pm ? num(pm.yaw_deg, 0) + '°' : '—';
    $('#pose-odom').textContent = po ? `X ${num(po.x, 2)} Y ${num(po.y, 2)} · ${num(po.yaw_deg, 0)}°` : '—';
    $('#pose-goal').textContent = t.active_goal ? String(t.active_goal) : '无';

    const v = t.velocity || t.pose || {};
    $('#vel-vx').textContent = num(v.vx, 2);
    $('#vel-wz').textContent = num(v.wz, 2);

    // 状态卡
    const kv = $('#kv-status');
    if (kv) {
      const pw = t.power || {};
      const ch = t.chassis || {};
      const sen = t.sensors || {};
      kv.innerHTML = [
        ['模式', MODE_LABEL[t.mode] || t.mode || '—'],
        ['急停', App.hardwareEstop ? '锁存' : '解除'],
        ['人工接管', t.teleop ? '是' : '否'],
        ['MQTT', t.mqtt_connected ? '在线' : '离线'],
        ['电压', pw.batt_v != null ? pw.batt_v + ' V' : '—'],
        ['电量', pw.batt_pct != null ? pw.batt_pct + ' %' : '—'],
        ['底盘', ch.state || '—'],
        ['链路', ch.link_alive == null ? '—' : (ch.link_alive ? '正常' : '断开')],
        ['雷达', sen.scan_hz != null ? `${sen.scan_hz}Hz · ${num(sen.scan_min_m, 2)}m · ${sen.scan_points || 0}点` : '—'],
        ['网络', t.net ? `${t.net.iface} ${t.net.ip}` : '—'],
      ].map(([k, v2]) => `<b>${k}</b><span>${esc(v2 == null ? '—' : v2)}</span>`).join('');
    }

    // 资源
    const cpu = t.cpu || {}, mem = t.mem || {};
    $('#m-cpu').textContent = cpu.busy_pct != null ? num(cpu.busy_pct, 0) + '%'
      : cpu.load1 != null ? 'L' + num(cpu.load1, 1) : '—';
    $('#m-temp').textContent = cpu.temp_c != null ? num(cpu.temp_c, 0) + '℃' : '—';
    $('#m-mem').textContent = mem.used_pct != null ? num(mem.used_pct, 0) + '%' : '—';
    $('#m-disk').textContent = t.disk_used_pct != null ? num(t.disk_used_pct, 0) + '%' : '—';

    const memTxt = mem.used_pct != null ? `${num(mem.used_pct, 1)}%` : '—';
    $('#mem-txt').textContent = memTxt;
    $('#mem-bar').className = 'bar' + (mem.used_pct > 88 ? ' bad' : mem.used_pct > 72 ? ' warn' : '');
    $('#mem-bar').querySelector('i').style.width = (mem.used_pct || 0) + '%';

    const diskTxt = t.disk_used_pct != null ? `${num(t.disk_used_pct, 1)}%` : '—';
    $('#disk-txt').textContent = diskTxt;
    $('#disk-bar').className = 'bar' + (t.disk_used_pct > 92 ? ' bad' : t.disk_used_pct > 82 ? ' warn' : '');
    $('#disk-bar').querySelector('i').style.width = (t.disk_used_pct || 0) + '%';

    renderTelemetryPanels();
  }

  /** 状态页三个卡 */
  function renderTelemetryPanels() {
    const t = App.tele || {};
    const pose = App.state && App.state.pose;
    const pm = pose && pose.pose, po = pose && pose.odom;
    const pw = t.power || {}, ch = t.chassis || {}, net = t.net || {};
    const cpu = t.cpu || {}, mem = t.mem || {}, sen = t.sensors || {};

    const put = (sel, rows) => {
      const el = $(sel);
      if (!el) return;
      el.innerHTML = rows.map(([k, v]) =>
        `<b>${k}</b><span>${esc(v == null || v === '' ? '—' : v)}</span>`).join('');
    };

    put('#kv-telemetry', [
      ['设备', t.device_id],
      ['模式', MODE_LABEL[t.mode] || t.mode],
      ['急停', App.hardwareEstop ? '锁存' : '解除'],
      ['接管', t.teleop ? '是' : '否'],
      ['暂停', t.paused ? '是' : '否'],
      ['目标', t.active_goal || '无'],
      ['位置 map', pm ? `X ${pm.x} Y ${pm.y} 朝 ${pm.yaw_deg}°${pm.source === 'odom' ? '（近似）' : ''}` : null],
      ['位置 odom', po ? `X ${po.x} Y ${po.y} 朝 ${po.yaw_deg}°` : null],
      ['速度', t.velocity ? `${t.velocity.vx} m/s ${t.velocity.wz} rad/s` : null],
      ['雷达', sen.scan_hz != null ? `${sen.scan_hz}Hz 最近 ${sen.scan_min_m}m ${sen.scan_points}点` : null],
      ['雷达时间', sen.scan_age_s != null ? sen.scan_age_s + 's 前' : null],
    ]);

    put('#kv-chassis', [
      ['state', ch.state],
      ['flags', ch.flags],
      ['fault_code', ch.fault_code],
      ['reset_reason', ch.reset_reason],
      ['链路', ch.link_alive == null ? null : (ch.link_alive ? '正常' : '断开')],
      ['超声波延迟', ch.us_age_ms != null ? ch.us_age_ms + ' ms' : null],
      ['IMU 延迟', ch.imu_age_ms != null ? ch.imu_age_ms + ' ms' : null],
      ['GPS', ch.gps_fix != null ? `fix=${ch.gps_fix} sat=${ch.gps_sat}` : null],
      ['左轮速', ch.speed_left_mmps != null ? ch.speed_left_mmps + ' mm/s' : null],
      ['右轮速', ch.speed_right_mmps != null ? ch.speed_right_mmps + ' mm/s' : null],
      ['电压', pw.batt_v != null ? pw.batt_v + ' V' : null],
      ['电压原始', pw.batt_mv != null ? pw.batt_mv + ' mV' : null],
      ['电量', pw.batt_pct != null ? pw.batt_pct + ' %' : null],
      ['固件消息', ch.message],
    ]);

    put('#kv-sys', [
      ['MQTT', t.mqtt_connected ? '在线' : '离线'],
      ['网络', net.iface ? `${net.iface} · ${net.ip}` : null],
      ['蜂窝', net.cellular ? (net.cellular_ip || '已连接') : '否'],
      ['CPU 占用', cpu.busy_pct != null ? cpu.busy_pct + ' %' : null],
      ['load1', cpu.load1 != null ? `${cpu.load1} / ${cpu.cores || '?'} 核` : null],
      ['运行进程', cpu.procs_running],
      ['温度', cpu.temp_c != null ? cpu.temp_c + ' ℃' : null],
      ['内存', mem.used_pct != null ? `${mem.used_pct} % (${mem.total_mb} MB)` : null],
      ['磁盘', t.disk_used_pct != null ? t.disk_used_pct + ' %' : null],
    ]);
  }

  /* ============================================================ 视频 */
  const videoRoot = $('#video-desktop');
  const video = new Video.VideoPanel(videoRoot);
  video.setQuality('low');
  Video.mountBlindBar($('#blind-desktop'));

  bus.on('scan', (s) => {
    const us = s.ultrasonic || [];
    ['left', 'center', 'right'].forEach((k, i) => {
      const el = $('#us-' + k);
      if (!el) return;
      const v = us[i];
      const b = el.querySelector('b');
      if (!v) { b.textContent = '—'; el.className = 'uscell'; return; }
      b.textContent = v.range.toFixed(2) + 'm';
      el.className = 'uscell' + (v.range < 0.35 ? ' danger' : v.range < 0.8 ? ' warn' : '');
    });
  });

  // 只在视野页可见时拉视频
  let scanStarted = false;
  function ensureVideo() {
    const panel = $('.panel[data-panel=view]');
    if (!panel || !panel.classList.contains('on')) return;
    video.startStream();
    if (!scanStarted) { video.startScan(320); scanStarted = true; }
  }
  bus.on('tab', (name) => {
    if (name === 'view') ensureVideo();
    else video.stopStream();
    if (name === 'map') { mapMain.loadImage(true); mapMain.loadPoi(); }
    if (name === 'health') refreshHealth();
    if (name === 'config') { loadModules(); loadSystem(); refreshGd32Ota(); }
  });
  bus.on('pause', () => video.stopStream());
  bus.on('resume', () => ensureVideo());

  /* ============================================================ 地图 */
  const mapMain = new MapView({
    img: $('[data-map-img]', $('#map-main-zone')),
    zone: $('#map-main-zone'),
    box: $('#map-main-scroll'),
    wrap: $('#map-main-zone'),
    robotCv: $('[data-map-robot]', $('#map-main-zone')),
    poiCv: $('[data-map-poi]', $('#map-main-zone')),
    ipCv: $('[data-map-ip]', $('#map-main-zone')),
    pickCv: $('[data-map-pick]', $('#map-main-zone')),
    pickEl: $('#map-pos'),
    onPick: (w) => { lastPick = w; },
  });
  let lastPick = null;

  const mapFull = new MapView({
    img: $('[data-map-img]', $('#fullmap-zone')),
    zone: $('#fullmap-zone'),
    box: $('#fullmap-scroll'),
    wrap: $('#fullmap-zone'),
    robotCv: $('[data-map-robot]', $('#fullmap-zone')),
    poiCv: $('[data-map-poi]', $('#fullmap-zone')),
    ipCv: $('[data-map-ip]', $('#fullmap-zone')),
    pickCv: $('[data-map-pick]', $('#fullmap-zone')),
    pickEl: $('#fullmap-pos'),
    onPick: (w) => { lastPick = w; },
    follow: false,
  });

  // 缩放按钮：两个视图同步，缩放后重绘 overlay
  const zoom = (delta) => {
    mapMain.setScale(mapMain.scale * delta);
    mapFull.setScale(mapMain.scale);
  };
  $('#map-zoom-in').addEventListener('click', () => zoom(1.3));
  $('#map-zoom-out').addEventListener('click', () => zoom(1 / 1.3));

  // 两个视图共享元数据
  async function refreshMapData() {
    const m = await mapMain.refreshMeta(0);
    mapFull.meta = m;
    mapFull.metaAt = mapMain.metaAt;
    const st = await api.probe('/status').catch(() => null);
    const run = !!(st && st.mapping_running);

    const pill = $('#map-status-pill');
    if (pill) {
      pill.className = 'pill ' + (run ? 'acc' : '');
      pill.textContent = run ? '建图运行中' : '未建图';
    }
    $('#map-start').disabled = run;
    $('#map-stop').disabled = !run;

    const detail = [];
    if (st) {
      detail.push(st.stack_active ? '整机栈运行' : '整机栈已停');
      if (st.map_age != null) {
        detail.push(st.map_age < 30 ? `/map ${Math.round(st.map_age)}s 前` : `/map 已停更 ${Math.round(st.map_age)}s`);
      } else detail.push('暂无 /map');
      if (st.save && st.save.running) detail.push('保存中…');
      else if (st.save && st.save.code != null) {
        detail.push(st.save.code === 0 ? '上次保存完成' : '上次保存失败');
      }
      const ex = st.explore;
      if (run && ex && ex.state) {
        const label = {
          wait_map: '等 /map', wait_map_ready: '等地图就绪', stale_map: '地图超时', no_tf: '等 TF', wait_nav: '等 Nav2',
          robot_off_map: '车不在地图上', paused_mode: '已暂停（非 waypoint）',
          exploring: '探索中', goal_sent: '已下目标', retry_wait: '等导航就绪',
          no_frontier: '暂无边界', finished: '探索完成',
        }[ex.state] || ex.state;
        let t2 = '探索：' + label;
        if (ex.clusters != null) t2 += ` 边界 ${ex.clusters}`;
        if (ex.blacklist) t2 += ` 黑名单 ${ex.blacklist}`;
        detail.push(t2);
      }
    }
    if (m && m.has_map) {
      detail.push(`res ${Number(m.resolution).toFixed(3)} m/px`);
    }
    const sd = $('#map-stat-detail');
    if (sd) sd.textContent = detail.join(' · ') || '—';

    renderMapList(st);
    return { meta: m, status: st };
  }

  function renderMapList(st) {
    const el = $('#map-list');
    if (!el) return;
    const maps = (st && st.maps) || [];
    if (!maps.length) { el.innerHTML = '<div class="poi-empty">暂无已保存地图</div>'; return; }
    el.innerHTML = maps.map((m) => `
      <div class="poi-row" style="cursor:default">
        <span class="nm"><b>${esc(m.name)}</b>
          <span>${m.has_posegraph ? '位姿图' : m.has_grid ? '栅格' : '—'} · ${Core.dateText(m.mtime)}</span>
        </span>
        <span class="acts"><button class="del" data-del-map="${esc(m.name)}">删</button></span>
      </div>`).join('');
    $$('[data-del-map]', el).forEach((b) => {
      b.addEventListener('click', async () => {
        const name = b.dataset.delMap;
        if (!confirm(`删除地图 ${name} 的全部文件？`)) return;
        const j = await api.probePost('/map/delete', { name });
        if (!j.ok) toast(j.message || '删除失败', 'bad');
        refreshMapData();
      });
    });
  }

  // 地图页定时刷新（建图中地图会增长）
  // 是否重拉 PNG 只看 /map/meta 的 map_seq，不看 mapping_running——
  // 仿真 full.launch / 整机栈是直接起 slam_toolbox，进程里没有
  // mapping.launch.py，老的判断会导致地图和车标永远不刷新。
  let mapTimer = null;
  function startMapTimer() {
    if (mapTimer) return;
    mapTimer = setInterval(async () => {
      const panel = $('.panel[data-panel=map]');
      if (!panel || !panel.classList.contains('on')) return;
      const { meta } = await refreshMapData();
      const changed = mapMain.reloadIfMapChanged(meta);
      if (changed && fullmapOpen) mapFull.loadImage(true);
      mapMain._paintRobot();
      if (fullmapOpen) mapFull._paintRobot();
    }, 1000);
  }

  /* ------------------------------------------------ 地图按钮接线 */
  $('#map-full').addEventListener('click', async () => {
    $('#fullmap').classList.add('on');
    fullmapOpen = true;
    await mapFull.refreshMeta(0);
    mapFull.loadImage(true);
    mapFull.loadPoi();
  });
  let fullmapOpen = false;
  $('#fullmap-close').addEventListener('click', () => {
    $('#fullmap').classList.remove('on');
    fullmapOpen = false;
  });
  document.addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && fullmapOpen) {
      $('#fullmap').classList.remove('on');
      fullmapOpen = false;
    }
  });

  $('#map-to-goal').addEventListener('click', () => {
    if (!lastPick) { toast('先在地图上点一下选点', 'warn'); return; }
    $('#goal-x').value = lastPick.x.toFixed(2);
    $('#goal-y').value = lastPick.y.toFixed(2);
    $('#goal-yaw').value = '';   // 留空 = 按行进方向
    // 标记转成橙色 = 这个点已经作为导航目标，与普通选点区分开
    mapMain.setPick(lastPick, 'goal');
    mapFull.setPick(lastPick, 'goal');
    toast(`已填入导航目标 X ${lastPick.x.toFixed(2)} Y ${lastPick.y.toFixed(2)}`, 'ok');
  });
  $('#fullmap-goal').addEventListener('click', () => $('#map-to-goal').click());

  const toInitPose = () => {
    if (!lastPick) { toast('先在地图上点一下选点', 'warn'); return; }
    mapMain.clearPick();
    mapFull.clearPick();
    mapMain.setIp(lastPick.x, lastPick.y, mapMain.ip.yaw);
    mapFull.setIp(lastPick.x, lastPick.y, mapMain.ip.yaw);
    syncIpInputs();
    toast('已设为初始位置（可微调朝向）', 'ok');
  };
  $('#map-to-ip').addEventListener('click', toInitPose);
  $('#fullmap-ip').addEventListener('click', toInitPose);

  /* ------------------------------------------------ 建图控制 */
  $('#map-start').addEventListener('click', async () => {
    const explore = $('#map-explore').checked;
    const backend = $('#map-backend').value;
    if (explore && backend !== 'slam_toolbox') {
      toast('自主探索只支持 slam_toolbox', 'warn');
      return;
    }
    if (explore && !confirm('自主探索会自己开动车辆（Nav2 规划、任务层 waypoint）。\n请确认场地无障碍、急停在手，继续？')) return;
    const j = await api.probePost('/mapping/start', {
      backend,
      // 【2026-12-30 修】跑任务层是网页遥控建图的必要条件（底盘要订
      // cmd_vel_mux、要起 mode_manager），默认就勾上；保留勾选框只是允许
      // 明确放弃遥控（纯手推建图）。
      use_task: explore || $('#map-task').checked,
      task_mode: explore ? 'waypoint' : 'teleop',
      explore,
      restore_stack: $('#map-restore').checked,
    });
    if (!j.ok) toast(j.message || '启动失败', 'bad');
    else toast(j.message || '建图已启动', 'ok');
    setTimeout(refreshMapData, 800);
  });

  $('#map-stop').addEventListener('click', async () => {
    const j = await api.probePost('/mapping/stop', { restore_stack: $('#map-restore').checked });
    if (!j.ok) toast(j.message || '停止失败', 'bad');
    else toast(j.message || '建图已停止', 'ok');
    setTimeout(refreshMapData, 500);
  });

  $('#map-save').addEventListener('click', async () => {
    let name = $('#map-save-name').value.trim();
    if (!name) {
      const d = new Date();
      const p = (n) => String(n).padStart(2, '0');
      name = `room_${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}`;
      $('#map-save-name').value = name;
    }
    const j = await api.probePost('/map/save', { name });
    if (!j.ok) toast(j.message || '保存失败', 'bad');
    else toast(j.message || '已保存', 'ok');
    refreshMapData();
  });

  /* ------------------------------------------------ POI */
  function renderPoiList(points) {
    const el = $('#poi-list');
    if (!el) return;
    if (!points || !points.length) {
      el.innerHTML = '<div class="poi-empty">还没有点位。先在地图上点一下位置，再点「＋ 加点」。</div>';
      return;
    }
    el.innerHTML = points.map((p) => `
      <div class="poi-row" data-poi="${esc(p.name)}">
        <span class="nm"><b>${esc(p.name)}</b>
          <span>${p.x.toFixed(2)}, ${p.y.toFixed(2)}${p.aliases && p.aliases.length ? ' · ' + p.aliases.map(esc).join('/') : ''}</span>
        </span>
        <span class="acts">
          <button data-poi-nav="${esc(p.name)}">导航</button>
          <button data-poi-edit="${esc(p.name)}">改</button>
          <button class="del" data-poi-del="${esc(p.name)}">删</button>
        </span>
      </div>`).join('');

    const findBy = (name) => (points || []).find((p) => p.name === name);
    $$('[data-poi-nav]', el).forEach((b) => b.addEventListener('click', () => {
      const p = findBy(b.dataset.poiNav);
      if (!p) return;
      $('#goal-x').value = p.x.toFixed(2);
      $('#goal-y').value = p.y.toFixed(2);
      $('#goal-yaw').value = p.yaw_deg != null ? p.yaw_deg.toFixed(1) : '';
      mapMain.gotoPoi(p);
      toast(`已填入「${p.name}」，点「下发目标」执行`, 'ok');
    }));
    $$('[data-poi-edit]', el).forEach((b) => b.addEventListener('click', () => {
      const p = findBy(b.dataset.poiEdit);
      if (p) openPoiModal(p);
    }));
    $$('[data-poi-del]', el).forEach((b) => b.addEventListener('click', async () => {
      const name = b.dataset.poiDel;
      if (!confirm(`删除点位「${name}」？`)) return;
      const j = await mapMain.deletePoi(name);
      if (!j.ok) toast(j.message || '删除失败', 'bad');
    }));
  }
  bus.on('poi', renderPoiList);
  bus.on('poi-select', (p) => {
    $('#goal-x').value = p.x.toFixed(2);
    $('#goal-y').value = p.y.toFixed(2);
    $('#goal-yaw').value = p.yaw_deg != null ? p.yaw_deg.toFixed(1) : '';
    toast(`已选「${p.name}」`, 'ok');
  });

  let poiEditing = null;
  function openPoiModal(p) {
    poiEditing = p || null;
    $('#poi-modal-title').textContent = p ? `编辑「${p.name}」` : '新增点位';
    $('#poi-name').value = p ? p.name : '';
    $('#poi-alias').value = p && p.aliases ? p.aliases.join(' ') : '';
    const src = p || lastPick;
    if (!src) { toast('先在地图上点一下要放点位的位置', 'warn'); return; }
    $('#poi-coord').textContent = `X ${Number(src.x).toFixed(2)}  Y ${Number(src.y).toFixed(2)}  朝向 ${Number(src.yaw_deg || 0).toFixed(0)}°`;
    $('#poi-modal').classList.add('on');
    setTimeout(() => $('#poi-name').focus(), 60);
  }
  $('#poi-add').addEventListener('click', () => {
    if (!lastPick) { toast('先在地图上点一下要放点位的位置', 'warn'); return; }
    openPoiModal(null);
  });
  $('#poi-cancel').addEventListener('click', () => {
    $('#poi-modal').classList.remove('on');
    poiEditing = null;
  });
  $('#poi-ok').addEventListener('click', async () => {
    const name = ($('#poi-name').value || '').trim();
    if (!name) { toast('点位名称不能为空', 'warn'); return; }
    const aliases = ($('#poi-alias').value || '').split(/[,，、;；\s]+/).filter(Boolean);
    const src = poiEditing || lastPick;
    if (!src) { toast('缺少坐标', 'bad'); return; }
    const j = await mapMain.savePoi(name, aliases, src.x, src.y, src.yaw_deg || 0);
    if (j && j.ok) {
      $('#poi-modal').classList.remove('on');
      poiEditing = null;
      toast(j.message || '已保存', 'ok');
    } else if (j) toast(j.message || '保存失败', 'bad');
  });

  /* ------------------------------------------------ 初始位姿 */
  function syncIpInputs() {
    const ip = mapMain.ip;
    $('#ip-x').value = ip.x != null ? ip.x.toFixed(3) : '';
    $('#ip-y').value = ip.y != null ? ip.y.toFixed(3) : '';
    $('#ip-yaw').value = isFinite(ip.yaw) ? (((ip.yaw % 360) + 540) % 360 - 180).toFixed(1) : '0';
  }
  bus.on('ip', () => {
    const ip = mapMain.ip;
    $('#ip-x').value = ip.x != null ? ip.x.toFixed(3) : '';
    $('#ip-y').value = ip.y != null ? ip.y.toFixed(3) : '';
    $('#ip-yaw').value = (((ip.yaw % 360) + 540) % 360 - 180).toFixed(1);
  });

  function readIpInputs() {
    const x = parseFloat($('#ip-x').value);
    const y = parseFloat($('#ip-y').value);
    const yaw = parseFloat($('#ip-yaw').value);
    if (isFinite(x) && isFinite(y)) {
      mapMain.setIp(x, y, isFinite(yaw) ? yaw : mapMain.ip.yaw);
    } else if (isFinite(yaw)) {
      mapMain.setIp(mapMain.ip.x, mapMain.ip.y, yaw);
    }
  }
  ['#ip-x', '#ip-y', '#ip-yaw'].forEach((s) =>
    $(s).addEventListener('change', readIpInputs));

  $('#ip-arm').addEventListener('click', () => mapMain.armIpPick());

  $$('[data-ip-nudge]').forEach((b) => b.addEventListener('click', () => {
    const [dx, dy] = b.dataset.ipNudge.split(',').map(Number);
    const stepCells = parseFloat(($('#ip-step') && $('#ip-step').value) || '2');
    const res = (mapMain.meta && mapMain.meta.resolution) || 0.05;
    if (!mapMain.nudgeIp(dx, dy, stepCells * res)) {
      toast('先取位置（图上选点或填 X/Y）', 'warn');
    }
  }));

  $$('[data-ip-yaw]').forEach((b) => b.addEventListener('click', () => {
    mapMain.rotateIp(parseFloat(b.dataset.ipYaw));
  }));

  $('#ip-toward').addEventListener('click', () => {
    const rb = mapMain.meta && mapMain.meta.robot;
    if (!rb || !mapMain.ipValid()) { toast('先取位置，且需要当前位姿', 'warn'); return; }
    const yaw = Math.atan2(rb.y - mapMain.ip.y, rb.x - mapMain.ip.x) * 180 / Math.PI;
    mapMain.setIp(mapMain.ip.x, mapMain.ip.y, yaw);
  });

  $('#ip-odom').addEventListener('click', async () => {
    const s = App.state;
    const od = s && s.pose && s.pose.odom;
    if (!od || od.yaw_deg == null) { toast('拿不到里程计朝向', 'warn'); return; }
    mapMain.setIp(mapMain.ip.x, mapMain.ip.y, od.yaw_deg);
  });

  $('#ip-current').addEventListener('click', () => {
    const s = App.state;
    const p = s && s.pose && s.pose.pose;
    if (!p) { toast('还没有 map 位姿（定位没在跑？）', 'warn'); return; }
    mapMain.setIp(p.x, p.y, p.yaw_deg || 0);
  });

  $('#ip-send').addEventListener('click', async () => {
    readIpInputs();
    if (!mapMain.ipValid()) { toast('请先取位置或手填 X / Y', 'warn'); return; }
    const btn = $('#ip-send');
    btn.disabled = true;
    $('#ip-hint').textContent = '下发中…';
    const j = await command('localization.relocalize', {
      x: mapMain.ip.x, y: mapMain.ip.y, yaw_deg: mapMain.ip.yaw, frame_id: 'map',
    });
    if (!j.ok) {
      $('#ip-hint').textContent = '下发失败：' + (j.message || '面板未响应');
    } else if (!j.msg_id) {
      $('#ip-hint').textContent = '已发送（无回执编号）';
    } else {
      const a = await Core.waitAck(j.msg_id, 3000);
      $('#ip-hint').textContent = !a ? '已发送，但 3 秒内没收到回执'
        : a.ok ? '车端已接受重定位' : ('被拒绝：' + (a.message || a.code || '?'));
    }
    btn.disabled = false;
  });

  /* ============================================================ 健康 */
  const HSTATE = { ok: '正常', stale: '已停止', down: '未启动', idle: '未启用' };
  async function refreshHealth() {
    const j = await api.probeSafe('/health');
    const pill = $('#health-pill');
    const hint = $('#health-hint');
    const grid = $('#health-grid');
    if (!j || !j.ok) {
      if (pill) { pill.className = 'pill bad'; pill.textContent = '探针异常'; }
      if (hint) hint.textContent = (j && j.message) || '探针未连接';
      return;
    }
    bus.emit('health', j);
    if (pill) {
      pill.className = 'pill ' + ({ ok: 'ok', stale: 'warn', down: 'bad' }[j.overall] || '');
      pill.textContent = HSTATE[j.overall] || j.overall || '未知';
    }
    const c = j.counts || {};
    const bad = [];
    if (c.down > 0) bad.push(c.down + ' 项未启动');
    if (c.stale > 0) bad.push(c.stale + ' 项已停止');
    if (hint) {
      hint.textContent = bad.length ? bad.join(' · ')
        : j.stack_active ? '各功能均在出数据' : '整机栈未运行';
    }
    if (grid) {
      grid.innerHTML = (j.modules || []).map((m) => {
        const st = m.state || 'idle';
        const age = m.age != null ? (m.age < 1 ? '刚刚' : m.age.toFixed(1) + 's 前') : '';
        const act = m.key === 'voice'
          ? `<button class="btn sm ${m.node_present ? '' : 'ok'}" style="margin-top:7px;width:100%"
               data-voice="${m.node_present ? 0 : 1}">${m.node_present ? '关闭语音' : '开启语音'}</button>`
          : '';
        return `<div class="hitem ${st}">
          <div class="hd"><i class="dot ${st === 'ok' ? 'ok' : st === 'stale' ? 'warn' : st === 'down' ? 'bad' : ''}"></i>
            ${esc(m.name || m.key)}
            <span class="st">${HSTATE[st] || st}</span></div>
          <div class="det">${esc(m.detail || '')}${m.value ? ' · ' + esc(m.value) : ''}</div>
          <div class="det" style="opacity:.6">${esc(age)}</div>${act}
        </div>`;
      }).join('') || '<div class="det">暂无数据</div>';
      $$('[data-voice]', grid).forEach((b) => b.addEventListener('click', async () => {
        const on = b.dataset.voice === '1';
        b.disabled = true;
        b.textContent = on ? '启动中…' : '停止中…';
        const r = await api.probePost(on ? '/voice/start' : '/voice/stop', {});
        if (!r.ok) toast(r.message || '操作失败', 'bad');
        else toast(r.message || (on ? '语音已启动' : '语音已停止'), 'ok');
        refreshHealth();
      }));
    }
  }
  setInterval(() => {
    if ($('.panel[data-panel=health]') && $('.panel[data-panel=health]').classList.contains('on')) {
      refreshHealth();
    }
  }, 3000);

  /* ============================================================ 模块 */
  let moduleState = {};
  async function loadModules() {
    const s = await api.probeSafe('/modules');
    if (!s) {
      const el = $('#mod-stats');
      if (el) el.innerHTML = '<span class="pill">探针未连接</span>';
      return;
    }
    moduleState = s.modules || {};
    $('#mod-camera').checked = !!moduleState.use_camera;
    $('#mod-lidar').checked = !!moduleState.use_lidar;
    $('#mod-vision').checked = !!moduleState.use_vision;
    $('#mod-nav').checked = !!moduleState.use_navigation;
    $('#mod-boot').value = moduleState.task_mode || 'idle';
    $('#mod-follow').value = moduleState.follow_force_nav2 === false ? 'local' : 'global';
    $('#mod-apply').disabled = !!s.mapping_running;
    const el = $('#mod-stats');
    if (el) {
      el.innerHTML =
        `<span class="pill ${s.stack_active ? 'ok' : ''}">整机栈 ${s.stack_active ? '运行中' : '已停止'}</span>` +
        `<span class="pill ${s.mapping_running ? 'acc' : ''}">建图 ${s.mapping_running ? '运行中' : '未运行'}</span>`;
    }
  }
  $('#mod-apply').addEventListener('click', async () => {
    if (!confirm('应用模块设置将重启整机栈。\n请先确保机器人已停稳。继续？')) return;
    const modules = {
      use_camera: $('#mod-camera').checked,
      use_lidar: $('#mod-lidar').checked,
      use_vision: $('#mod-vision').checked,
      use_navigation: $('#mod-nav').checked,
      task_mode: $('#mod-boot').value,
      follow_force_nav2: $('#mod-follow').value !== 'local',
    };
    const j = await api.probePost('/modules', { modules });
    if (!j.ok) toast(j.message || '应用失败', 'bad');
    else toast(j.message || '已应用', 'ok');
    loadModules();
  });

  $('#mod-lowload').addEventListener('click', () => {
    $('#mod-camera').checked = true;
    $('#mod-lidar').checked = true;
    $('#mod-vision').checked = false;
    $('#mod-nav').checked = false;
    $('#mod-boot').value = 'idle';
    $('#mod-apply').click();
  });

  $('#stack-start').addEventListener('click', async () => {
    if (!confirm('启动整机栈？车辆将按当前上电模式启动。')) return;
    const j = await api.probePost('/stack/start', {});
    if (!j.ok) toast(j.message || '启动失败', 'bad');
    else toast(j.message || '正在启动（约 60s）', 'ok');
    loadModules();
  });

  $('#stack-stop').addEventListener('click', async () => {
    if (!confirm('先触发急停，再停止整机栈。\n停止后网页遥控不可用，继续？')) return;
    const j = await command('safety.estop', {});
    if (!j.ok) { toast(j.message || '急停失败', 'bad'); return; }
    await new Promise((r) => setTimeout(r, 600));
    const r2 = await api.probePost('/stack/stop', {});
    if (!r2.ok) toast(r2.message || '停止失败', 'bad');
    else toast(r2.message || '整机已停止', 'ok');
    loadModules();
  });

  /* ------------------------------------------------------ 系统总览 */
  async function loadSystem() {
    const s = await api.probeSafe('/system');
    const kv = $('#kv-system');
    const list = $('#sys-list');
    if (!s) {
      if (kv) kv.innerHTML = '<b>探针</b><span>未连接</span>';
      if (list) list.textContent = '';
      return;
    }
    if (kv) {
      const rates = s.rates || {};
      kv.innerHTML = [
        ['节点', s.node_count],
        ['话题', s.topic_count],
        ['服务', s.service_count],
        ['模式', MODE_LABEL[s.mode] || s.mode],
        ['雷达频率', rates.scan_hz != null ? rates.scan_hz + ' Hz' : null],
        ['里程计频率', rates.odom_hz != null ? rates.odom_hz + ' Hz' : null],
        ['相机频率', rates.camera_hz != null ? rates.camera_hz + ' Hz' : null],
        ['电池', s.battery ? `${s.battery.voltage} V / ${s.battery.percentage}%` : null],
      ].map(([k, v]) => `<b>${k}</b><span>${esc(v == null ? '—' : v)}</span>`).join('');
    }
    if (list) {
      list.textContent =
        '节点（' + s.node_count + '）:\n  ' + (s.nodes || []).join(', ') +
        '\n\n话题（' + s.topic_count + '）:\n' +
        (s.topics || []).map((t) => '  ' + t.name + '  [' + (t.types || []).join(', ') + ']').join('\n') +
        '\n\n服务（' + s.service_count + '）:\n  ' + (s.services || []).join('\n  ');
    }
  }
  $('#sys-refresh').addEventListener('click', loadSystem);

  /* ------------------------------------------------------ GD32 固件升级 */
  const GD32_STATUS_LABEL = {
    idle: '空闲', queued: '排队', checking: '校验中', stopping: '停整机栈',
    entering: '进入 Bootloader', erasing: '擦除槽位', transferring: '传输中',
    verifying: '校验镜像', activating: '切换槽位', waiting_app: '等待新 App',
    settling: '稳定确认', restarting: '恢复整机栈',
    health_checking: '健康检查', success: '升级成功', failed: '升级失败',
  };

  function gd32VersionText(v) {
    if (v == null) return '—';
    const n = Number(v);
    return isFinite(n) ? `${n} (0x${(n >>> 0).toString(16).toUpperCase()})` : String(v);
  }

  function renderGd32Uploaded(list) {
    const sel = $('#gd32-ota-uploaded');
    if (!sel) return;
    const cur = sel.value;
    const items = list || [];
    if (!items.length) {
      sel.innerHTML = '<option value="">（没有已上传镜像）</option>';
      return;
    }
    sel.innerHTML = items.map((it) =>
      `<option value="${esc(it.filename)}">${esc(it.filename)} · ${(it.size / 1024).toFixed(1)} KB</option>`
    ).join('');
    if (cur && items.some((it) => it.filename === cur)) sel.value = cur;
  }

  async function refreshGd32Ota() {
    const pill = $('#gd32-ota-pill');
    const kv = $('#gd32-ota-kv');
    const msg = $('#gd32-ota-msg');
    const bar = $('#gd32-ota-bar');
    if (!pill || !kv) return;
    let s;
    try {
      s = await api.get('/api/ota/gd32/status');
    } catch (e) {
      s = null;
    }
    if (!s || (s.ok === false)) {
      pill.className = 'pill bad';
      pill.textContent = '接口不可用';
      if (msg) msg.textContent = (s && s.message) || '读取固件升级状态失败';
      return;
    }
    const st = s.status || 'idle';
    const label = GD32_STATUS_LABEL[st] || st;
    pill.className = 'pill ' + (st === 'success' ? 'ok'
      : st === 'failed' ? 'bad'
        : (s.running ? 'acc' : ''));
    pill.textContent = label;
    const pct = Math.max(0, Math.min(100, Number(s.progress || 0)));
    if (bar) bar.style.width = pct + '%';
    const rows = [
      ['状态', label + (s.running ? ' · 运行中' : '')],
      ['进度', `${pct}%`],
      ['消息', s.message || '—'],
      ['当前槽', s.current_slot != null ? (Number(s.current_slot) === 0 ? 'A' : 'B') : '—'],
      ['当前版本', gd32VersionText(s.current_version)],
      ['目标槽', s.target_slot || '—'],
      ['候选镜像', s.image_name || '—'],
      ['候选版本', gd32VersionText(s.version)],
      ['新版确认', s.new_confirmed ? '已确认稳定' : '—'],
      ['错误', s.error || '—'],
    ];
    kv.innerHTML = rows.map(([k, v]) =>
      `<b>${esc(k)}</b><span>${esc(v == null ? '—' : v)}</span>`).join('');
    if (msg) msg.textContent = s.error || s.message || '—';
    renderGd32Uploaded(s.incoming);
    const running = !!s.running;
    const btns = ['#gd32-ota-upload-btn', '#gd32-ota-start'].map((x) => $(x));
    for (const b of btns) if (b) b.disabled = running;
  }

  async function uploadGd32Image() {
    const fileEl = $('#gd32-ota-file');
    const file = fileEl && fileEl.files && fileEl.files[0];
    if (!file) { toast('先选择 .hex 或 .bin 固件镜像', 'warn'); return false; }
    const name = file.name || '';
    if (!/\.(hex|bin)$/i.test(name)) { toast('只支持 .hex / .bin 镜像', 'warn'); return false; }
    const msg = $('#gd32-ota-msg');
    if (msg) msg.textContent = `正在上传 ${name}…`;
    try {
      const res = await fetch('/api/ota/gd32/upload?filename=' + encodeURIComponent(name), {
        method: 'POST',
        headers: { 'Content-Type': 'application/octet-stream' },
        body: file,
      });
      const j = await res.json().catch(() => ({}));
      if (!j.ok) {
        toast(j.message || '上传失败', 'bad');
        return false;
      }
      const sel = $('#gd32-ota-uploaded');
      await refreshGd32Ota();
      if (sel && j.filename) sel.value = j.filename;
      if (fileEl) fileEl.value = '';
      toast('固件镜像上传完成', 'ok');
      return true;
    } catch (e) {
      toast('上传失败：' + (e && e.message ? e.message : e), 'bad');
      return false;
    }
  }

  const gd32UploadBtn = $('#gd32-ota-upload-btn');
  if (gd32UploadBtn) {
    gd32UploadBtn.addEventListener('click', uploadGd32Image);
  }
  const gd32RefreshBtn = $('#gd32-ota-refresh');
  if (gd32RefreshBtn) {
    gd32RefreshBtn.addEventListener('click', refreshGd32Ota);
  }
  const gd32StartBtn = $('#gd32-ota-start');
  if (gd32StartBtn) {
    gd32StartBtn.addEventListener('click', async () => {
      let image = ($('#gd32-ota-uploaded') && $('#gd32-ota-uploaded').value) || '';
      const fileEl = $('#gd32-ota-file');
      if (fileEl && fileEl.files && fileEl.files[0]) {
        // 用户选了新文件但没点上传：先上传再接续升级
        const ok = await uploadGd32Image();
        if (!ok) return;
        image = ($('#gd32-ota-uploaded') && $('#gd32-ota-uploaded').value) || '';
      }
      if (!image) { toast('请选择已上传镜像或先上传固件', 'warn'); return; }
      const versionRaw = ($('#gd32-ota-version') && $('#gd32-ota-version').value || '').trim();
      const slot = ($('#gd32-ota-slot') && $('#gd32-ota-slot').value) || 'auto';
      if (!confirm(`将升级 GD32 固件：${image}\n升级前会停止整机栈，完成后自动恢复。\n确认车辆已停稳、周围无障碍，继续？`)) return;
      const body = { image, slot };
      if (versionRaw) {
        const v = Number(versionRaw);
        if (Number.isFinite(v) && v > 0) body.version = Math.trunc(v);
      }
      const j = await api.post('/api/ota/gd32/start', body);
      if (!j.ok) toast(j.message || '启动固件升级失败', 'bad');
      else toast(j.message || '固件升级已启动', 'ok');
      setTimeout(refreshGd32Ota, 800);
    });
  }
  setInterval(() => {
    const panel = $('.panel[data-panel=config]');
    if (panel && panel.classList.contains('on')) refreshGd32Ota();
  }, 1500);

  /* ============================================================ 语音 */
  const MODE_LABEL2 = MODE_LABEL;
  let lastVoiceStateTs = 0, lastVoiceCmdTs = 0, voiceCdEnd = 0, voiceCdTimer = null;
  let voiceBannerTimer = null;

  bus.on('state', (s) => renderVoice(s.events || []));

  function renderVoice(events) {
    // 顶部横幅：最新的 voice_cmd（「听到什么 → 执行什么」）
    // 这是旧版最直观的反馈，不能只剩右栏卡片里的记录。
    const vc = events.filter((e) => e && e.kind === 'voice_cmd')
      .sort((a, b) => (b.ts || 0) - (a.ts || 0))[0];
    if (vc && (vc.ts || 0) > lastVoiceCmdTs) {
      lastVoiceCmdTs = vc.ts || 0;
      const bar = $('#voice-banner');
      if (bar) {
        $('#vb-said').textContent = vc.message || '（无文本）';
        $('#vb-act').textContent = MODE_LABEL2[vc.mode] || vc.mode || '已执行';
        bar.hidden = false;
        if (voiceBannerTimer) clearTimeout(voiceBannerTimer);
        voiceBannerTimer = setTimeout(() => { bar.hidden = true; }, 5000);
      }
    }

    // 顶部横幅状态
    const vs = events.filter((e) => e && e.kind === 'voice_state')
      .sort((a, b) => (b.ts || 0) - (a.ts || 0))[0];
    if (vs && (vs.ts || 0) > lastVoiceStateTs) {
      lastVoiceStateTs = vs.ts || 0;
      const pill = $('#voice-state-pill');
      if (pill) {
        if (vs.state === 'awake') {
          pill.className = 'pill warn'; pill.textContent = '聆听中';
          voiceCdEnd = Date.now() + (vs.window || 6) * 1000;
          startVoiceCd();
        } else if (vs.state === 'thinking') {
          pill.className = 'pill acc'; pill.textContent = '思考中';
          stopVoiceCd();
        } else if (vs.state === 'speaking') {
          pill.className = 'pill warn'; pill.textContent = '播报中';
          stopVoiceCd();
        } else if (vs.state === 'cmd') {
          pill.className = 'pill ok';
          pill.textContent = '已执行 ' + (MODE_LABEL2[vs.mode] || vs.mode || '');
          stopVoiceCd();
        } else {
          pill.className = 'pill'; pill.textContent = '待唤醒';
          stopVoiceCd();
        }
      }
    }

    const log = $('#voice-log');
    if (!log) return;
    const rows = events
      .filter((e) => e && /^voice/.test(e.kind || ''))
      .sort((a, b) => (a.ts || 0) - (b.ts || 0))
      .slice(-14);
    if (!rows.length) {
      log.innerHTML = '<div class="voice-row"><span class="t">—</span><span>说「乐乐」唤醒后下指令</span></div>';
      return;
    }
    log.innerHTML = rows.map((e) => {
      const t = Core.clockText(e.ts);
      if (e.kind === 'voice_cmd') {
        return `<div class="voice-row cmd"><span class="t">${t}</span>
          <span>${esc(e.message)}</span></div>`;
      }
      if (e.kind === 'voice_reply') {
        const tag = e.source === 'offline' ? '⚠ 离线' : e.source === 'web' ? '🖐 手动' : '☁ 乐乐';
        return `<div class="voice-row reply"><span class="t">${t}</span>
          <span>${tag} · ${esc(e.message)}</span></div>`;
      }
      return `<div class="voice-row"><span class="t">${t}</span><span>${esc(e.message)}</span></div>`;
    }).join('');
  }
  function startVoiceCd() {
    stopVoiceCd();
    const pill = $('#voice-state-pill');
    voiceCdTimer = setInterval(() => {
      const left = (voiceCdEnd - Date.now()) / 1000;
      if (left <= 0) {
        if (pill) { pill.className = 'pill'; pill.textContent = '待唤醒'; }
        stopVoiceCd();
        return;
      }
      if (pill) pill.textContent = `聆听 ${left.toFixed(1)}s`;
    }, 120);
  }
  function stopVoiceCd() {
    if (voiceCdTimer) { clearInterval(voiceCdTimer); voiceCdTimer = null; }
  }

  // 麦克风电平
  bus.on('state', () => {
    const v = (App.tele || {}).voice_level;
    const fill = $('#mic-fill'), peak = $('#mic-peak'), info = $('#mic-info');
    if (!fill) return;
    if (!v) {
      fill.style.width = '0%';
      peak.style.left = '0%';
      if (info) info.textContent = '语音节点未上报（可在「功能健康」里开启）';
      return;
    }
    const db = v.dbfs != null ? v.dbfs : -120;
    const pct = Math.max(0, Math.min(100, ((db + 60) / 54) * 100));
    const pkDb = 20 * Math.log10(Math.max(v.peak || 0, 1e-6));
    const pkPct = Math.max(0, Math.min(100, ((pkDb + 60) / 54) * 100));
    fill.style.width = pct.toFixed(1) + '%';
    fill.className = db > -12 ? 'hot' : db > -30 ? 'mid' : '';
    peak.style.left = Math.min(99.5, pkPct).toFixed(1) + '%';
    if (info) {
      info.textContent = (db > -45 ? '有声音' : '太安静') +
        ' · 增益 ' + (v.gain != null ? v.gain.toFixed(1) : '?') +
        ' · VAD ' + (v.vad != null ? v.vad.toFixed(2) : '?');
    }
  });

  // 人工播报
  const sayInput = $('#say-text');
  const sayBtn = $('#say-btn');
  sayInput.addEventListener('input', () => {
    const n = sayInput.value.length;
    const c = $('#say-count');
    c.textContent = n + '/200';
    c.style.color = n > 180 ? 'var(--warn)' : 'var(--dim)';
  });
  sayBtn.addEventListener('click', async () => {
    const text = (sayInput.value || '').trim();
    if (!text) return;
    sayBtn.disabled = true;
    sayBtn.textContent = '发送中…';
    const j = await command('voice.say', { text });
    if (j.ok) {
      sayInput.value = '';
      $('#say-count').textContent = '0/200';
      toast('已发送播报', 'ok');
    }
    sayBtn.disabled = false;
    sayBtn.textContent = '播报';
  });

  /* ============================================================ 日志 */
  bus.on('state', (s) => {
    const acks = $('#log-acks');
    const evts = $('#log-events');
    const task = $('#log-task');
    if (acks) {
      acks.textContent = (s.acks || []).map((a) => {
        const code = String(a.code || '');
        // a.code 本身就是 ACCEPTED / REJECTED 时不要重复打一遍
        const verdict = a.ok ? 'ACCEPTED' : 'REJECTED';
        const extra = code && code !== verdict ? '  ' + code : '';
        return `${Core.clockText(a.ts)}  ${a.msg_id ? a.msg_id.slice(0, 8) : '—'}  ` +
          `${verdict}${extra}  ${a.message || ''}`;
      }).join('\n');
    }
    if (evts) {
      evts.textContent = (s.events || []).map((e) =>
        `${Core.clockText(e.ts)}  ${e.kind || '?'}  ${e.message || ''}`).join('\n');
    }
    if (task) {
      task.textContent = JSON.stringify(s.task_status || {}, null, 2);
    }
  });

  /* ============================================================ 启动 */
  Core.tabs();
  Core.startPoll(500);
  ensureVideo();
  startMapTimer();
  refreshMapData();
  mapMain.loadImage(true);
  mapMain.loadPoi();
  refreshHealth();
  loadModules();
  loadSystem();
  refreshGd32Ota();
  $('.panel[data-panel=view]') && $('.panel[data-panel=view]').classList.add('on');
  syncIpInputs();
})();