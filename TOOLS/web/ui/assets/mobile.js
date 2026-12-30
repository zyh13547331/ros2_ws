/* ==========================================================================
   mobile.js — 手机单屏遥控
   两页互斥：驾驶页拉视频流（MJPEG，流量大头），建图页拉地图（便宜）。
   切页时必须停掉另一个的流，否则 4G 下流量翻倍。
   ========================================================================== */
(function () {
  'use strict';
  const { $, $$, esc, num, api, bus, App, command, toast } = Core;
  const MODE_LABEL = App.MODE_LABEL;

  document.body.classList.add('mobile');

  /* ============================================================ 顶栏 */
  bus.on('link', (ok) => {
    const d = $('#link-dot');
    if (d) d.className = 'dot ' + (ok ? 'ok' : 'bad');
  });

  function paintMode(mode) {
    const p = $('#mode-pill');
    if (!p) return;
    p.className = 'pill' + (mode === 'estop' ? ' bad' : mode === 'idle' ? '' : ' ok');
    p.textContent = '模式 ' + (MODE_LABEL[mode] || mode || '—');
    $$('#d-mode button').forEach((b) => b.classList.toggle('on', b.dataset.mode === mode));
  }
  bus.on('mode', paintMode);
  bus.on('state', () => {
    paintMode((App.tele || {}).mode || '');
    const pw = (App.tele || {}).power || {};
    const el = $('#batt-pill');
    if (el) {
      if (pw.batt_v != null) {
        el.className = 'pill' + (pw.batt_v < 7.2 ? ' bad' : '');
        el.textContent = pw.batt_v.toFixed(2) + ' V';
      } else if (pw.batt_pct != null) {
        el.className = 'pill' + (pw.batt_pct < 20 ? ' bad' : '');
        el.textContent = pw.batt_pct + ' %';
      } else {
        el.className = 'pill';
        el.textContent = '— V';
      }
    }
  });

  /* ------------------------------------------------------------ RTT
     面板往返延迟。旧手机端一直显示这个：4G / 隧道链路上它是判断
     「遥控为什么不跟手」的唯一现场依据，缺了就没法排查。 */
  (function trackRtt() {
    const of = window.fetch;
    window.fetch = function (...a) {
      const url = String(a[0]);
      const t0 = performance.now();
      const p = of.apply(this, a);
      if (url.includes('/api/state') && !url.includes('/cam')) {
        p.then(() => {
          const el = document.querySelector('#rtt-pill');
          if (!el) return;
          const ms = Math.round(performance.now() - t0);
          el.textContent = ms + ' ms';
          el.className = 'pill' + (ms > 400 ? ' bad' : ms > 200 ? ' warn' : '');
        }).catch(() => {});
      }
      return p;
    };
  })();

  /* ============================================================ 遥控 */
  const tp = new Teleop.Teleop();
  tp.bindPad($('#m-pad'));

  let speedKey = 'mid';
  function applySpeed(k) {
    speedKey = k;
    const p = Teleop.SPEED_PRESETS[k] || Teleop.SPEED_PRESETS.mid;
    tp.setSpeed(p.v, p.w);
    $$('#speed-seg button').forEach((b) => b.classList.toggle('on', b.dataset.speed === k));
    const st = $('#tele-st');
    if (st) st.innerHTML = `就绪 · <b>${p.v.toFixed(2)}</b> m/s`;
  }
  $$('#speed-seg button').forEach((b) =>
    b.addEventListener('click', () => applySpeed(b.dataset.speed)));
  applySpeed('mid');

  bus.on('teleop-indicator', ({ vx, wz, state }) => {
    const st = $('#tele-st');
    if (!st) return;
    const p = Teleop.SPEED_PRESETS[speedKey] || Teleop.SPEED_PRESETS.mid;
    if (App.hardwareEstop) { st.textContent = '急停锁存'; return; }
    if (state === 'active') {
      st.innerHTML = `接管中 · <b>${Math.abs(vx).toFixed(2)}</b> / ${Math.abs(wz).toFixed(2)}`;
    } else {
      st.innerHTML = `就绪 · <b>${p.v.toFixed(2)}</b> m/s`;
    }
  });

  // 三处急停共用一套逻辑
  Teleop.bindEstop($('#estop-mini'), { normalText: '急停', estopText: '长按解除' });
  Teleop.bindEstop($('#estop-drawer'), { normalText: '急停', estopText: '长按 1 秒解除' });

  /* ------------------------------------------------------------ 全屏
     手机竖屏看画面太小，横屏全屏是现场最常用的操作。旧版有这个按钮，
     新版不能少。用标准 Fullscreen API，失败就静默（iOS Safari 旧版
     不支持元素全屏，只能退回普通模式）。 */
  (function bindFullscreen() {
    const btn = $('#m-fs');
    const target = $('#m-video');
    if (!btn || !target) return;
    btn.addEventListener('click', async () => {
      try {
        if (!document.fullscreenElement) {
          await (target.requestFullscreen
            ? target.requestFullscreen()
            : target.webkitRequestFullscreen && target.webkitRequestFullscreen());
          btn.textContent = '⛶';
        } else {
          await (document.exitFullscreen
            ? document.exitFullscreen()
            : document.webkitExitFullscreen && document.webkitExitFullscreen());
        }
      } catch (e) { /* 不支持全屏：忽略即可 */ }
    });
  })();

  /* ------------------------------------------------------------ 防息屏
     手机遥控时屏幕一黑，Safari/Chrome 会冻结页面，松手指令发不出去 ——
     车会保持最后速度一直跑。这是安全问题，必须申请 Wake Lock。
     切后台会自动释放，回到前台要重新申请（浏览器规范要求）。 */
  (function bindWakeLock() {
    let lock = null;
    const request = async () => {
      try {
        if (!('wakeLock' in navigator) || document.hidden || lock) return;
        lock = await navigator.wakeLock.request('screen');
        lock.addEventListener('release', () => { lock = null; });
      } catch (e) { /* 不支持或被拒绝：不影响遥控 */ }
    };
    request();
    document.addEventListener('visibilitychange', () => {
      if (!document.hidden) request();
    });
    // 首次触摸也补一次：部分浏览器要求用户手势后才允许
    window.addEventListener('pointerdown', request, { once: true });
  })();

  /* -------------------------------------------------------- 探针状态
     抽屉底部照旧版显示「探针 正常/未连接 · 整机 运行中/已停止 · 建图 …」。
     这是手机上唯一能判断「点不动是不是因为栈没起」的地方。 */
  async function refreshProbeInfo() {
    const el = $('#m-probe-info');
    if (!el) return;
    let j = null;
    try { j = await api.probe('/modules'); } catch (e) { j = null; }
    if (!j || !j.ok === undefined && !('stack_active' in (j || {}))) {
      // 探针不可用
    }
    if (!j) {
      el.textContent = '探针 未连接 · 起栈/系统状态不可用';
      el.className = 'hint bad';
      return;
    }
    const stack = j.stack_active ? '运行中' : '已停止';
    const mapping = j.mapping_running ? '运行中' : '未运行';
    el.textContent = `探针 正常 · 整机 ${stack} · 建图 ${mapping}`;
    el.className = 'hint';
  }
  refreshProbeInfo();
  setInterval(refreshProbeInfo, 5000);

  /* ============================================================ 页签 */
  let currentTab = 'drive';
  function switchTab(name) {
    currentTab = name;
    $$('.m-tabs > button').forEach((b) => b.classList.toggle('on', b.dataset.tab === name));
    $$('.m-page').forEach((p) => p.classList.toggle('on', p.dataset.panel === name));
    if (name === 'drive') {
      video.startStream();
      mapMobile.stopAutoRefresh && mapMobile.stopAutoRefresh();
    } else {
      video.stopStream();
      // 进入建图页立刻拉一次，别让统计条空着（用户会以为坏了）
      mapMobile.refreshMeta(0).then(async () => {
        mapMobile.loadImage(true);
        mapMobile.loadPoi();
        mapMobile.startAutoRefresh();
        const st = await api.probeSafe('/status');
        renderMapStats(st);
        applyMapButtons(st);
      });
    }
  }
  $$('.m-tabs > button').forEach((b) =>
    b.addEventListener('click', () => switchTab(b.dataset.tab)));

  /* ============================================================ 视频 */
  const video = new Video.VideoPanel($('#m-video'));
  Video.mountBlindBar($('#blind-mobile'), 'm-blind');
  video.startScan(340);

  /* ============================================================ 地图 */
  const mapMobile = new MapView({
    img: $('[data-map-img]', $('#m-map-zone')),
    zone: $('#m-map-zone'),
    box: $('#m-map-scroll'),
    wrap: $('#m-map-zone'),
    robotCv: $('[data-map-robot]', $('#m-map-zone')),
    poiCv: $('[data-map-poi]', $('#m-map-zone')),
    ipCv: $('[data-map-ip]', $('#m-map-zone')),
    pickCv: $('[data-map-pick]', $('#m-map-zone')),
    pickEl: null,
    follow: true,
  });
  let mapTimer = null;
  mapMobile.startAutoRefresh = function () {
    if (mapTimer) return;
    mapTimer = setInterval(async () => {
      if (currentTab !== 'map') return;
      const meta = await mapMobile.refreshMeta(0);
      const st = await api.probe('/status').catch(() => null);
      // 以 map_seq 是否有新帧为准，不依赖 mapping_running
      mapMobile.reloadIfMapChanged(meta);
      mapMobile._paintRobot();
      renderMapStats(st);
    }, 1000);
  };
  mapMobile.stopAutoRefresh = function () {
    if (mapTimer) { clearInterval(mapTimer); mapTimer = null; }
  };

  $('#m-map-zoom-in').addEventListener('click', () => mapMobile.setScale(mapMobile.scale * 1.35));
  $('#m-map-zoom-out').addEventListener('click', () => mapMobile.setScale(mapMobile.scale / 1.35));
  $('#m-map-reset').addEventListener('click', () => mapMobile.resetView());

  /* ------------------------------------------------------ 地图选点
     手机没有鼠标，手指点完如果什么都不变就完全不知道有没有命中。
     所以点一下做两件事：地图上画脉冲准星 + 底部浮出「设为目标」操作条。 */
  let mobilePick = null;
  mapMobile.onPick = (w) => {
    mobilePick = w;
    const bar = $('#m-pick-bar');
    const xy = $('#m-pick-xy');
    if (xy) xy.textContent = `X ${w.x.toFixed(2)}  Y ${w.y.toFixed(2)}`;
    if (bar) bar.hidden = false;
  };

  $('#m-pick-close').addEventListener('click', () => {
    mobilePick = null;
    $('#m-pick-bar').hidden = true;
    mapMobile.clearPick();
  });

  $('#m-pick-goal').addEventListener('click', async () => {
    if (!mobilePick) return;
    const btn = $('#m-pick-goal');
    btn.disabled = true;
    try {
      const j = await command('nav.goto_indoor', {
        x: mobilePick.x, y: mobilePick.y, frame_id: 'map',
      });
      if (j && j.ok) {
        // 标记转橙 = 已作为目标下发，与普通选点区分
        mapMobile.setPick(mobilePick, 'goal');
        toast(`已下发目标 ${mobilePick.x.toFixed(2)}, ${mobilePick.y.toFixed(2)}`, 'ok');
        $('#m-pick-bar').hidden = true;
      }
    } finally {
      btn.disabled = false;
    }
  });

  /* ------------------------------------------------------ 地图状态条 */
  const EXP_LABEL = {
    wait_map: '等地图', wait_map_ready: '等地图就绪', stale_map: '地图超时', no_tf: '等 TF', wait_nav: '等 Nav2',
    robot_off_map: '车不在图上', paused_mode: '已暂停', exploring: '探索中',
    goal_sent: '已下目标', retry_wait: '等导航', no_frontier: '无边界', finished: '已完成',
  };
  function renderMapStats(st) {
    const m = mapMobile.meta;
    const sizeEl = $('#m-st-size .v');
    if (sizeEl) {
      sizeEl.textContent = m && m.has_map
        ? `${m.width}×${m.height}` : '—';
    }
    const knownEl = $('#m-st-known .v');
    const knownBox = $('#m-st-known');
    if (knownEl) {
      if (m && m.has_map) {
        // 地图覆盖范围（含未探索区）：探针没暴露「已知占比」，
        // 这里如实叫「范围」，不要拿全图面积冒充已知面积。
        const area = m.width * m.height * m.resolution * m.resolution;
        knownEl.textContent = `${area.toFixed(1)} m²`;
        knownBox.className = 'm-stat';
      } else {
        knownEl.textContent = '—';
        knownBox.className = 'm-stat';
      }
    }
    const expEl = $('#m-st-exp .v');
    const expBox = $('#m-st-exp');
    if (expEl) {
      if (st && st.mapping_running && st.explore && st.explore.state) {
        expEl.textContent = EXP_LABEL[st.explore.state] || st.explore.state;
        expBox.className = 'm-stat' + (st.explore.state === 'finished' ? ' ok' : '');
      } else if (st && st.mapping_running) {
        expEl.textContent = '建图中';
        expBox.className = 'm-stat';
      } else {
        expEl.textContent = '未建图';
        expBox.className = 'm-stat';
      }
    }
    // 内存：建图最怕吃爆内存
    const memEl = $('#m-st-mem .v');
    const memBox = $('#m-st-mem');
    const mem = (App.tele || {}).mem || {};
    if (memEl) {
      if (mem.used_pct != null) {
        memEl.textContent = num(mem.used_pct, 0) + '%';
        memBox.className = 'm-stat' + (mem.used_pct > 88 ? ' bad' : mem.used_pct > 72 ? ' warn' : '');
      } else {
        memEl.textContent = '—';
        memBox.className = 'm-stat';
      }
    }
  }
  bus.on('state', () => {
    if (currentTab === 'map') {
      const mem = (App.tele || {}).mem || {};
      const el = $('#m-st-mem .v');
      if (el && mem.used_pct != null) {
        el.textContent = num(mem.used_pct, 0) + '%';
        $('#m-st-mem').className = 'm-stat' +
          (mem.used_pct > 88 ? ' bad' : mem.used_pct > 72 ? ' warn' : '');
      }
    }
  });

  /* ------------------------------------------------------ 建图按钮 */
  const $start = $('#m-map-start');
  const $stop = $('#m-map-stop');
  const $mapDrive = $('#m-map-drive');
  function applyMapButtons(st) {
    const run = !!(st && st.mapping_running);
    if ($start) $start.disabled = run;
    if ($stop) $stop.disabled = !run;
    // 建图中才浮出手动遥控：手动扫必须能一边看地图一边推车
    if ($mapDrive) $mapDrive.hidden = !run;
  }
  async function refreshMapButtons() {
    applyMapButtons(await api.probeSafe('/status'));
  }

  // 建图页的遥控 pad：与驾驶页共用同一套 Teleop 逻辑（同一实例，
  // 所以速度档、急停锁存、WS/HTTP 降级全部自动一致）。
  tp.bindPad($('#m-map-pad'));
  Teleop.bindEstop($('#m-map-estop'), { normalText: '急停', estopText: '长按解除' });

  $start.addEventListener('click', async () => {
    const explore = !!($('#m-map-explore') && $('#m-map-explore').checked);
    if (explore && !confirm('自主探索会自己开动车辆（Nav2 规划、任务层 waypoint）。\n请确认场地无障碍、急停在手，继续？')) return;
    $start.disabled = true;
    const j = await api.probePost('/mapping/start', {
      // 【2026-12-30 修】use_task 必须恒为 true：mapping.launch 里底盘只有在
      // use_task（或 explore）为真时才订 cmd_vel_mux、并起 mode_manager。
      // 之前这里传 use_task: explore（手动建图=false）→ mode_manager 没起，
      // 网页遥控链路（remote_bridge -> cmd_vel_teleop -> mode_manager ->
      // cmd_vel_mux -> 底盘）断掉，表现为“建图中控不了车”。
      backend: 'slam_toolbox', use_task: true, task_mode: explore ? 'waypoint' : 'teleop',
      explore, restore_stack: false,
    });
    if (!j.ok) toast(j.message || '启动失败', 'bad');
    else toast(j.message || '建图已启动', 'ok');
    refreshMapButtons();
  });

  $stop.addEventListener('click', async () => {
    $stop.disabled = true;
    const j = await api.probePost('/mapping/stop', { restore_stack: false });
    if (!j.ok) toast(j.message || '停止失败', 'bad');
    else toast(j.message || '建图已停止', 'ok');
    refreshMapButtons();
  });

  $('#m-map-save').addEventListener('click', async () => {
    const d = new Date();
    const p = (n) => String(n).padStart(2, '0');
    const name = `room_${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}`;
    if (!confirm(`保存为 ${name}？`)) return;
    const j = await api.probePost('/map/save', { name });
    if (!j.ok) toast(j.message || '保存失败', 'bad');
    else toast(j.message || '已保存', 'ok');
  });

  $('#m-map-full').addEventListener('click', () => {
    // 手机全屏用浏览器全屏 API，失败就放大到最大
    const el = $('#m-map-scroll');
    if (document.fullscreenElement) {
      document.exitFullscreen && document.exitFullscreen();
    } else if (el.requestFullscreen) {
      el.requestFullscreen().catch(() => mapMobile.setScale(2.4));
    } else {
      mapMobile.setScale(mapMobile.scale > 1.5 ? 1 : 2.4);
    }
  });

  /* ============================================================ 抽屉 */
  const drawer = $('#drawer'), scrim = $('#drawer-scrim');
  const openDrawer = () => { drawer.classList.add('on'); scrim.classList.add('on'); };
  const closeDrawer = () => { drawer.classList.remove('on'); scrim.classList.remove('on'); };
  $('#drawer-open').addEventListener('click', openDrawer);
  $('#drawer-close').addEventListener('click', closeDrawer);
  scrim.addEventListener('click', closeDrawer);

  /* ------------------------------------------------------ 抽屉内功能 */
  $$('#d-mode button').forEach((b) => b.addEventListener('click', () => {
    const m = b.dataset.mode;
    if (App.hardwareEstop && m !== 'estop') {
      toast('底盘硬件急停仍锁存，请先解除', 'bad');
      return;
    }
    if (m === 'follow') command('follow.start', {});
    else command('mode.set', { mode: m });
    paintMode(m);
    closeDrawer();
  }));

  $('#d-goal-send').addEventListener('click', async () => {
    const x = parseFloat($('#d-goal-x').value);
    const y = parseFloat($('#d-goal-y').value);
    if (!isFinite(x) || !isFinite(y)) { toast('X / Y 必须是数字', 'bad'); return; }
    const raw = ($('#d-goal-yaw').value || '').trim();
    const payload = { x, y, frame_id: 'map' };
    if (raw !== '') {
      const yaw = parseFloat(raw);
      if (isFinite(yaw)) payload.yaw_deg = yaw;
    }
    const j = await command('nav.goto_indoor', payload);
    if (j.ok) { toast('导航目标已下发', 'ok'); closeDrawer(); }
  });
  $('#d-nav-cancel').addEventListener('click', async () => {
    const j = await command('nav.cancel', {});
    if (j.ok) toast('已取消导航', 'ok');
  });

  $$('#d-quality button').forEach((b) => b.addEventListener('click', () => {
    video.setQuality(b.dataset.quality);
    $$('#d-quality button').forEach((x) => x.classList.toggle('on', x === b));
    closeDrawer();
  }));

  const sayInput = $('#d-say');
  $('#d-say-btn').addEventListener('click', async () => {
    const text = (sayInput.value || '').trim();
    if (!text) return;
    const j = await command('voice.say', { text });
    if (j.ok) { sayInput.value = ''; toast('已发送播报', 'ok'); }
  });

  $('#d-stack-start').addEventListener('click', async () => {
    if (!confirm('启动整机栈？车辆将按当前上电模式启动。')) return;
    const j = await api.probePost('/stack/start', {});
    if (!j.ok) toast(j.message || '启动失败', 'bad');
    else toast(j.message || '正在启动（约 60s）', 'ok');
    closeDrawer();
  });

  $('#d-stack-stop').addEventListener('click', async () => {
    if (!confirm('先急停，再停止整机栈。停止后网页遥控不可用，继续？')) return;
    const j = await command('safety.estop', {});
    if (!j.ok) return;
    await new Promise((r) => setTimeout(r, 600));
    const r2 = await api.probePost('/stack/stop', {});
    if (!r2.ok) toast(r2.message || '停止失败', 'bad');
    else toast(r2.message || '整机已停止', 'ok');
    closeDrawer();
  });

  /* ============================================================ 启动遮罩 */
  let bootDismissed = false;
  async function checkBoot() {
    if (bootDismissed) return;
    const st = await api.probeSafe('/status');
    if (!st) return;                    // 探针不在，不做判断
    if (!st.stack_active && !st.mapping_running) {
      $('#boot').classList.add('on');
    } else {
      $('#boot').classList.remove('on');
    }
  }
  $('#boot-start').addEventListener('click', async () => {
    const b = $('#boot-start');
    b.disabled = true;
    b.textContent = '启动中…';
    const j = await api.probePost('/stack/start', {});
    b.disabled = false;
    b.textContent = '一键启动整机';
    if (!j.ok) { toast(j.message || '启动失败', 'bad'); return; }
    toast(j.message || '正在启动，约 60 秒', 'ok');
    $('#boot').classList.remove('on');
  });
  $('#boot-dismiss').addEventListener('click', () => {
    bootDismissed = true;
    $('#boot').classList.remove('on');
  });

  /* ============================================================ 横竖屏 */
  bus.on('resume', () => {
    if (currentTab === 'drive') video.startStream();
  });
  bus.on('pause', () => video.stopStream());

  // 切到后台时停机（浏览器会冻结定时器，留着只会让车保持最后速度）
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) { tp.releaseAll(true); }
  });

  /* ============================================================ 启动 */
  Core.startPoll(500);
  video.setQuality('low');
  video.startStream();
  mapMobile.refreshMeta(0);

  // 首次进入检查整机是否启动（延迟一点，让第一次 poll 拿到状态）
  setTimeout(checkBoot, 1600);
  setInterval(checkBoot, 12000);

  /* ------------------------------------------------------ PWA 注册
     装成 App（全屏、常亮）需要 HTTPS。这里只在安全上下文注册，
     局域网的 http:// 访问跳过（注册会失败并刷 console 错误）。 */
  if ('serviceWorker' in navigator && window.isSecureContext) {
    window.addEventListener('load', () => {
      navigator.serviceWorker.register('/ui/sw.js', { scope: '/' })
        .catch(() => { /* 注册失败不影响使用 */ });
    });
  }
})();