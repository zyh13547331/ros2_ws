/* Cerberus Service Worker
   只缓存页面外壳（HTML/CSS/JS/图标），接口一律走网络。
   目的不是离线可用（遥控必须联网），而是：
     1) 装成 PWA 后秒开，不用等 JS/CSS 从 4G 下载；
     2) 断网时至少看到一个「离线」提示，而不是浏览器错误页。
   注意：/api/ 和 /probe 绝不缓存 —— 状态数据必须实时。

   【VERSION 只用于强制清掉旧外壳缓存】
   资源更新靠服务端给 <script src> 加的 ?v=<指纹>（见 panel.py 的
   stamp_html）：文件一改 URL 就变，网络优先策略必然拿到新文件。
   所以改前端**不需要**动这里；只有想主动清理所有旧缓存时才升版本号。 */
const VERSION = 'cerb-v3';
const SHELL = [
  '/m',
  '/ui/mobile.html',
  '/ui/index.html',
  '/ui/assets/app.css',
  '/ui/assets/mobile.css',
  '/ui/assets/desktop.css',
  '/ui/assets/core.js',
  '/ui/assets/video.js',
  '/ui/assets/teleop.js',
  '/ui/assets/map.js',
  '/ui/assets/mobile.js',
  '/ui/assets/desktop.js',
  '/ui/icon.svg',
  '/ui/icon-maskable.svg',
  '/m.webmanifest',
];

self.addEventListener('install', (e) => {
  e.waitUntil(
    caches.open(VERSION)
      .then((c) => c.addAll(SHELL).catch(() => {}))
      .then(() => self.skipWaiting())
  );
});

self.addEventListener('activate', (e) => {
  e.waitUntil(
    caches.keys()
      .then((keys) => Promise.all(
        keys.filter((k) => k !== VERSION).map((k) => caches.delete(k))
      ))
      .then(() => self.clients.claim())
  );
});

self.addEventListener('fetch', (e) => {
  const url = new URL(e.request.url);
  if (e.request.method !== 'GET') return;
  if (url.origin !== self.location.origin) return;
  // 实时数据、视频流、地图 PNG 一律走网络
  if (url.pathname.startsWith('/api/') ||
      url.pathname.startsWith('/probe') ||
      url.pathname.startsWith('/cam') ||
      url.pathname.startsWith('/stream')) return;
  if (SHELL.indexOf(url.pathname) < 0) return;

  // 网络优先，失败回退缓存（改了前端能立刻生效，不必等 SW 更新）
  e.respondWith(
    fetch(e.request)
      .then((res) => {
        const copy = res.clone();
        caches.open(VERSION).then((c) => c.put(e.request, copy)).catch(() => {});
        return res;
      })
      .catch(() => caches.match(e.request).then((r) => r || offlinePage()))
  );
});

function offlinePage() {
  return new Response(
    '<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">' +
    '<body style="margin:0;display:flex;align-items:center;justify-content:center;height:100vh;' +
    'background:#080b11;color:#e9eef7;font:15px system-ui,sans-serif;text-align:center">' +
    '<div><div style="font-size:34px;margin-bottom:12px">⚠</div>' +
    '<div>离线：无法连接车上服务</div>' +
    '<div style="color:#8692a7;font-size:12px;margin-top:8px">请检查网络或车内 WiFi</div></div>',
    { headers: { 'content-type': 'text/html; charset=utf-8' } }
  );
}