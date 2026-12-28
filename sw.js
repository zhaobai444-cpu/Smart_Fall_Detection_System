const CACHE_NAME = 'smart-fall-static-v7';
const APP_SHELL = [
  './',
  './index.html',
  './manifest.json',
  './icons/app-icon.svg'
];

self.addEventListener('install', event => {
  event.waitUntil(
    caches.open(CACHE_NAME)
      .then(cache => cache.addAll(APP_SHELL))
      .then(() => self.skipWaiting())
  );
});

self.addEventListener('activate', event => {
  event.waitUntil(
    caches.keys()
      .then(cacheNames => Promise.all(
        cacheNames
          .filter(name => name.startsWith('smart-fall-static-') && name !== CACHE_NAME)
          .map(name => caches.delete(name))
      ))
      .then(() => self.clients.claim())
  );
});

self.addEventListener('fetch', event => {
  const request = event.request;
  if (request.method !== 'GET' ||
      new URL(request.url).origin !== self.location.origin ||
      request.mode !== 'navigate') {
    return;
  }

  event.respondWith((async () => {
    const cache = await caches.open(CACHE_NAME);
    try {
      const response = await fetch(request);
      if (response.ok) await cache.put(request, response.clone());
      return response;
    } catch (error) {
      const cachedPage = await cache.match(request);
      if (cachedPage) return cachedPage;
      const appShell = await cache.match('./index.html');
      if (appShell) return appShell;
      throw error;
    }
  })());
});

self.addEventListener('notificationclick', event => {
  const notificationData = event.notification.data || {};
  const notificationKind = notificationData.type || 'fall';
  event.notification.close();
  event.waitUntil((async () => {
    const appUrl = notificationData.url || self.registration.scope;
    const clients = await self.clients.matchAll({
      type: 'window',
      includeUncontrolled: true
    });
    const appClient = clients.find(client =>
      client.url.startsWith(self.registration.scope)
    );
    if (appClient) {
      await appClient.focus();
      appClient.postMessage({
        type: 'fall-alert-notification-click',
        notificationKind,
        message: notificationData.message,
        gpsValid: notificationData.gpsValid === true,
        lat: notificationData.lat,
        lng: notificationData.lng
      });
      return;
    }
    const alertUrl = new URL(appUrl);
    alertUrl.searchParams.set(
      notificationKind === 'device-error' ? 'device-alert' : 'fall-alert',
      '1'
    );
    await self.clients.openWindow(alertUrl.href);
  })());
});
