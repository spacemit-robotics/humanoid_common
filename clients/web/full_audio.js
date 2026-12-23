// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
"use strict";
window.OperatorFullAudio = {mount(get, send) {
  let enabled = false, busy = false, epoch = 0, failed = null, devices = [];
  const note = get("audio-note"), select = get("audio-device");
  const volume = get("audio-volume"), value = get("audio-value");
  const apply = get("audio-set");
  let current = "", confirmedVolume = null;
  function updateControls() {
    const device = devices[select.selectedIndex];
    const active = device && device.name === current;
    get("audio-refresh").disabled = busy;
    get("audio-speak").disabled = get("audio-retry").disabled = busy;
    select.disabled = busy || !devices.length;
    get("audio-select").disabled = busy || !device || active;
    volume.disabled = busy || !active;
    if (!active) volume.value = 0;
    // 滑条会自动限幅；保留设备读数，让用户显式确认降到上限。
    const draft = volume.valueAsNumber;
    const capped = active && draft === Number(volume.max) && confirmedVolume > draft;
    apply.disabled = volume.disabled || draft === confirmedVolume;
    apply.textContent = capped ? `应用 ${draft}%` : "应用音量";
    value.textContent = active ? (capped ? confirmedVolume : draft) + "%" : "—";
  }
  select.onchange = () => { volume.value = confirmedVolume; updateControls(); };
  volume.oninput = updateControls;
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
        confirmedVolume = r.volume_percent;
        volume.value = confirmedVolume;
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
    if (action === "set_volume") data.volume_percent = volume.valueAsNumber;
    run("device", data);
  }
  get("audio-refresh").onclick = () => run("device", {action:"status"});
  get("audio-select").onclick = () => device("set_default");
  apply.onclick = () => device("set_volume");
  get("audio-speak").onclick = () => run("tts", {text:get("audio-text").value});
  get("audio-retry").onclick = () => { if (failed) run("tts", {text:failed}); };
  return ok => {
    if (enabled && !ok) {
      epoch++; devices = []; failed = null; get("audio-retry").hidden = true;
      busy = false; current = ""; confirmedVolume = null;
      select.replaceChildren(new Option("请先刷新设备"));
      note.textContent = ""; get("audio-text").value = "";
      updateControls();
    }
    enabled = !!ok; get("full-audio").hidden = !enabled;
  };
}};
