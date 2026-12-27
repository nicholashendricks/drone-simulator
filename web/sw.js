const CACHE_NAME = "drone-simulator-shell-v20";
const APP_SHELL = [
  "./",
  "./index.html",
  "./favicon.svg",
  "./style.css",
  "./app.js",
  "./renderer.js",
  "./manifest.webmanifest",
  "./sim.wasm",
  "./assets/hill-course.gltf",
  "./assets/wind-tunnel.gltf",
  "./assets/quadcopter.gltf",
  "./assets/quadcopter.glb",
  "./assets/quadcopter-preview.html",
  "./assets/tracked-vehicle.gltf",
];

self.addEventListener("install", (event) => {
  event.waitUntil(
    caches.open(CACHE_NAME)
      .then((cache) => cache.addAll(APP_SHELL))
      .then(() => self.skipWaiting()),
  );
});

self.addEventListener("activate", (event) => {
  event.waitUntil((async () => {
    const cacheNames = await caches.keys();
    await Promise.all(cacheNames
      .filter((key) => key !== CACHE_NAME)
      .map((key) => caches.delete(key)));
    await self.clients.claim();
  })());
});

self.addEventListener("fetch", (event) => {
  if (event.request.method !== "GET" || new URL(event.request.url).origin !== self.location.origin) return;
  event.respondWith(
    fetch(new Request(event.request, { cache: "no-cache" }))
      .then((response) => {
        if (response.ok) {
          const copy = response.clone();
          event.waitUntil(caches.open(CACHE_NAME).then((cache) => cache.put(event.request, copy)));
        }
        return response;
      })
      .catch(async () => {
        const cached = await caches.match(event.request);
        if (cached) return cached;
        if (event.request.mode === "navigate") {
          const appShell = await caches.match("./index.html");
          if (appShell) return appShell;
        }
        throw new Error(`Offline resource unavailable: ${event.request.url}`);
      }),
  );
});
