/* Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
(() => {
  "use strict";
  const byId = id => document.getElementById(id);
  const button = byId("preview-action"), select = byId("action"), play = byId("start-action");
  const dialog = byId("action-preview"), video = dialog.querySelector("video");
  const note = dialog.querySelector('[role="status"]');
  const label = Array.from(play.childNodes).find(n => n.nodeType === Node.TEXT_NODE && n.textContent.trim());
  const original = label.textContent;
  const sources = {trace:"仿真轨迹回放", reference:"运动学预览", simulation:"仿真预览"};
  let session, detail, playing, url, database;
  const loading = new Map();

  // IndexedDB also works on the robot's plain HTTP hotspot. Storage is optional.
  async function cache(mode, operation) {
    try {
      database ??= new Promise((resolve, reject) => {
        const request = indexedDB.open("operator-action-previews", 1);
        request.onupgradeneeded = () => request.result.createObjectStore("clips");
        request.onsuccess = () => resolve(request.result);
        request.onerror = request.onblocked = reject;
      });
      const db = await database;
      return await new Promise((resolve, reject) => {
        const tx = db.transaction("clips", mode);
        const request = operation(tx.objectStore("clips"));
        tx.oncomplete = () => resolve(request?.result);
        tx.onabort = tx.onerror = reject;
      });
    } catch (_) { return undefined; }
  }

  async function fetchAsset(path, size, digest) {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), 8000);
    try {
      const options = {cache:"no-store", credentials:"omit", redirect:"error", signal:controller.signal};
      if (digest) {
        const bytes = digest.match(/../g).map(pair => parseInt(pair, 16));
        options.integrity = "sha256-" + btoa(String.fromCharCode(...bytes));
      }
      const response = await fetch("/action-previews/" + path, options);
      if (!response.ok || Number(response.headers.get("Content-Length")) > size) throw Error("Unavailable");
      const data = await response.arrayBuffer();
      if (data.byteLength > size || (digest && data.byteLength !== size)) throw Error("Wrong size");
      return data;
    } finally { clearTimeout(timer); }
  }

  function clip(item) {
    const hash = item.sha256;
    if (!loading.has(hash)) {
      const load = async () => {
        const existing = await cache("readonly", store => store.get(hash));
        if (existing?.byteLength === item.bytes) return existing;
        const data = await fetchAsset("clips/" + hash + ".mp4", item.bytes, hash);
        await cache("readwrite", store => store.put(data, hash));
        return data;
      };
      loading.set(hash, load().finally(() => loading.delete(hash)));
    }
    return loading.get(hash);
  }

  // Fill gaps serially while powered off. Foreground requests may join the same download.
  async function prefetch(current) {
    if (current.busy || !current.queue.length) return;
    current.busy = true;
    try {
      while (current === session && current.queue.length && detail.online &&
          detail.status.state === "POWER_OFF" && !document.hidden && !dialog.open) {
        const item = current.queue.shift();
        try { await clip(item); } catch (_) { break; }
      }
    } finally { current.busy = false; }
  }

  async function sync(current) {
    try {
      const data = await fetchAsset("manifest.json", 256 * 1024);
      const manifest = JSON.parse(new TextDecoder().decode(data));
      if (session !== current || manifest.version !== 1 || manifest.robot !== current.catalog.robot) return;
      const unique = new Map();
      const groups = current.catalog.trajectory_enabled
        ? [{name:"", actions:current.catalog.actions}] : current.catalog.policies;
      for (const group of groups) {
        const clips = new Map();
        for (const action of group.actions || []) {
          const key = group.name ? group.name + "." + action.key : action.key;
          const item = manifest.actions?.[key];
          if (!item || typeof item.sha256 !== "string" || !/^[0-9a-f]{64}$/.test(item.sha256) ||
              !Number.isInteger(item.bytes) || item.bytes < 1 || item.bytes > 8388608) continue;
          clips.set(action.key, item);
          unique.set(item.sha256, item);
        }
        if (clips.size) current.groups.set(group.name, {label:group.display_name || group.name, clips});
      }
      refresh();
      const keys = await cache("readonly", store => store.getAllKeys());
      if (session !== current || !keys) return; // Without storage, fetch only the selected clip.
      const stale = keys.filter(key => !unique.has(key));
      if (stale.length) await cache("readwrite", store => stale.forEach(key => store.delete(key)));
      for (const key of keys) unique.delete(key);
      current.queue = [...unique.values()];
      prefetch(current);
    } catch (_) { /* Older robot services have no preview catalog. */ }
  }

  function close() {
    if (!dialog.open) return false;
    playing = null;
    video.pause();
    video.removeAttribute("src");
    video.load();
    if (url) URL.revokeObjectURL(url);
    url = null;
    dialog.close();
    return true;
  }
  window.closeActionPreview = close;
  byId("close-action-preview").onclick = close;
  dialog.oncancel = event => { event.preventDefault(); close(); };
  dialog.onclick = event => {
    if (event.target !== dialog) return;
    const box = dialog.getBoundingClientRect();
    if (event.clientX < box.left || event.clientX > box.right ||
        event.clientY < box.top || event.clientY > box.bottom) close();
  };
  document.addEventListener("visibilitychange", () => { if (document.hidden) close(); });

  function refresh() {
    const s = detail?.status;
    const group = session && s && session.groups.get(session.catalog.trajectory_enabled ? "" : s.policy);
    const visible = !!(group && select.options.length);
    button.hidden = !visible;
    select.parentElement.classList.toggle("with-preview", visible);
    const text = visible && s.environment === "real" ? "实机播放" : original;
    if (label.textContent !== text) label.textContent = text;
    const item = visible && group.clips.get(select.value);
    button.disabled = !item || !detail.online || !!s.fault?.active || !!s.fault?.latched ||
      ["BLEND_IN","PLAYING","HOLDING","BLEND_OUT"].includes(s.interaction?.phase);
    if (playing && (button.disabled || item !== playing.item)) close();
    return {item, label:group?.label};
  }
  select.addEventListener("change", refresh);
  window.addEventListener("operator-status", event => {
    detail = event.detail;
    const catalog = detail.catalog;
    // The startup catalog may precede the first environment-filtered action menu.
    if (!detail.authenticated || !catalog?.action_previews || !catalog.robot || catalog.environment === "unknown") {
      session = null;
    } else if (session?.catalog !== catalog) {
      session = {catalog, groups:new Map(), queue:[]};
      sync(session);
    }
    refresh();
    if (session?.queue.length && !session.busy) prefetch(session);
  });

  function failed() {
    video.hidden = true;
    note.textContent = "预览加载失败，请关闭后重试";
  }
  video.onerror = () => { if (playing && video.hasAttribute("src")) failed(); };
  button.onclick = async () => {
    const {item, label} = refresh();
    if (button.disabled || dialog.open || hasMotionInput()) return;
    const request = {item};
    playing = request;
    byId("action-preview-title").textContent = select.selectedOptions[0].textContent;
    byId("action-preview-source").textContent = [label, sources[item.source] || "动作预览"].filter(Boolean).join(" · ");
    note.textContent = "正在读取预览…";
    video.hidden = true;
    dialog.showModal();
    try {
      const bytes = await clip(item);
      if (playing !== request || !dialog.open) return;
      url = URL.createObjectURL(new Blob([bytes], {type:"video/mp4"}));
      video.src = url;
      video.hidden = false;
      await video.play();
    } catch (_) { if (playing === request) failed(); }
  };
})();
