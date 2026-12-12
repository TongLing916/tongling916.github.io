---
layout: null
permalink: /sw.js
---
/* Service worker for Tong's Blog.
   Cache version is injected at build time, so a new deploy invalidates the old cache.
   Same-origin only; navigations are network-first with an offline fallback. */

const VERSION = '{{ site.time | date: "%Y%m%d%H%M%S" }}';
const SHELL = 'shell-' + VERSION;
const RUNTIME = 'runtime-' + VERSION;

const PRECACHE = [
  '{{ "/" | prepend: site.baseurl }}',
  '{{ "/en/" | prepend: site.baseurl }}',
  '{{ "/archive/" | prepend: site.baseurl }}',
  '{{ "/en/archive/" | prepend: site.baseurl }}',
  '{{ "/legacy/" | prepend: site.baseurl }}',
  '{{ "/offline.html" | prepend: site.baseurl }}',
  '{{ "/assets/css/main.css" | prepend: site.baseurl }}?v={{ site.time | date: "%s" }}',
  '{{ "/assets/css/syntax.css" | prepend: site.baseurl }}?v={{ site.time | date: "%s" }}',
  '{{ "/assets/js/site.js" | prepend: site.baseurl }}?v={{ site.time | date: "%s" }}'
];

self.addEventListener('install', (event) => {
  event.waitUntil(
    caches.open(SHELL).then((cache) => cache.addAll(PRECACHE)).then(() => self.skipWaiting())
  );
});

self.addEventListener('activate', (event) => {
  event.waitUntil(
    caches.keys().then((keys) =>
      Promise.all(keys.filter((key) => key !== SHELL && key !== RUNTIME).map((key) => caches.delete(key)))
    ).then(() => self.clients.claim())
  );
});

function isSameOrigin(request) {
  return new URL(request.url).origin === self.location.origin;
}

self.addEventListener('fetch', (event) => {
  const request = event.request;
  if (request.method !== 'GET' || !isSameOrigin(request)) return;

  const url = new URL(request.url);

  if (request.mode === 'navigate' || (request.headers.get('accept') || '').includes('text/html')) {
    event.respondWith(
      fetch(request)
        .then((response) => {
          const copy = response.clone();
          caches.open(RUNTIME).then((cache) => cache.put(request, copy));
          return response;
        })
        .catch(() => caches.match(request).then((hit) => hit || caches.match('{{ "/offline.html" | prepend: site.baseurl }}')))
    );
    return;
  }

  if (url.pathname.startsWith('/assets/') || /\.(css|js|woff2|png|jpg|jpeg|svg|webp|ico)$/.test(url.pathname)) {
    event.respondWith(
      caches.match(request).then((hit) => {
        const network = fetch(request)
          .then((response) => {
            const copy = response.clone();
            caches.open(RUNTIME).then((cache) => cache.put(request, copy));
            return response;
          })
          .catch(() => hit);
        return hit || network;
      })
    );
  }
});