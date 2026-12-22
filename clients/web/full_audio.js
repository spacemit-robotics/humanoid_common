// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
"use strict";
window.OperatorFullAudio = {mount(get, send) {
  let enabled = false, busy = false, epoch = 0, failed = null, devices = [];
  const note = get("audio-note"), select = get("audio-device");
  const volume = get("audio-volume"), value = get("audio-value");
  let current = "", confirmedVolume = null, draftVolume = null;
  function updateControls() {
    const device = devices[select.selectedIndex];
    const active = device && device.name === current;
    get("audio-refresh").disabled = busy;
    get("audio-speak").disabled = get("audio-retry").disabled = busy;
    select.disabled = busy || !devices.length;
    get("audio-select").disabled = busy || !device || active;
    volume.disabled = busy || !active;
    get("audio-set").disabled = volume.disabled || draftVolume === confirmedVolume;
    // 设备的实际音量可能超过滑条允许写入的 100%。
    volume.value = active ? draftVolume : 0;
    value.textContent = active ? draftVolume + "%" : "—";
  }
  select.onchange = () => { draftVolume = confirmedVolume; updateControls(); };
  volume.oninput = () => { draftVolume = Number(volume.value); updateControls(); };
  async function run(kind, payload) {
    if (!enabled || busy) return;
    busy = true;
    updateControls();
    const turn = epoch;
    try {
      const r = await send(kind, payload);
      if (turn !== epoch) return;
      if (kind === "device") {
        devices = r.devices;
        current = r.default;
        draftVolume = confirmedVolume = r.volume_percent;
        select.replaceChildren(...devices.map((d, i) =>
          new Option(d.label || d.description || d.name, i, false, d.name === current)));
      } else { failed = null; get("audio-retry").hidden = true; }
      note.textContent = kind === "device" ? "输出设备状态已更新。" : "朗读已结束。";
    } catch (e) {
      if (turn !== epoch) return;
      note.textContent = e.message;
      if (kind === "tts") { failed = payload.text; get("audio-retry").hidden = false; }
    } finally {
      if (turn === epoch) { busy = false; updateControls(); }
    }
  }
  function device(action) {
    const d = devices[select.selectedIndex];
    if (!d) return;
    const data = {action, device:d.name, serial:d.serial};
    if (action === "set_volume") data.volume_percent = Number(volume.value);
    run("device", data);
  }
  get("audio-refresh").onclick = () => run("device", {action:"status"});
  get("audio-select").onclick = () => device("set_default");
  get("audio-set").onclick = () => device("set_volume");
  get("audio-speak").onclick = () => run("tts", {text:get("audio-text").value});
  get("audio-retry").onclick = () => { if (failed) run("tts", {text:failed}); };
  return ok => {
    if (enabled && !ok) {
      epoch++; devices = []; failed = null; get("audio-retry").hidden = true;
      busy = false; current = ""; draftVolume = confirmedVolume = null;
      select.replaceChildren(new Option("请先刷新设备"));
      note.textContent = ""; get("audio-text").value = "";
      updateControls();
    }
    enabled = !!ok; get("full-audio").hidden = !enabled;
  };
}};
