/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file test_web_connection.js
 * @brief Offline connection recovery tests using the production web application
 */
"use strict";
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const root = path.resolve(__dirname, "../../clients/web");
const catalog = {robot: "offline-test", policies: [{name: "walk", actions: [],
    minimum: {vx: -1, vy: -1, wz: -1}, maximum: {vx: 1, vy: 1, wz: 1}}]};
const initialStatus = {state: "RL", policy: "walk", online: true, owns_control: false,
    owner: "", age_ms: 0, request: {}, interaction: {}, velocity: {vx: 0, vy: 0, wz: 0}};
async function flush() { for (let i = 0; i < 8; ++i) await Promise.resolve(); }

function harness() {
    let now = 100, timerId = 0;
    const timers = new Map(), elements = new Map(), events = new Map(), documentEvents = new Map(), sockets = [];
    function element(key) {
        if (!elements.has(key)) {
            const attributes = new Map();
            elements.set(key, {value: "", dataset: {}, style: {setProperty() {}},
                classList: {toggle() {}, remove() {}, add() {}},
                querySelector: part => element(`${key} ${part}`), replaceChildren(...nodes) { this.children = nodes; },
                setAttribute: (name, value) => attributes.set(name, value), getAttribute: name => attributes.get(name),
                removeAttribute: name => attributes.delete(name),
                hasPointerCapture: () => false, setPointerCapture() {}, focus() {},
                getBoundingClientRect: () => ({left: 0, top: 0, width: 146, height: 146})});
        }
        return elements.get(key);
    }
    class Socket {
        static CONNECTING = 0;
        static OPEN = 1;
        readyState = 0;
        bufferedAmount = 0;
        sent = [];
        sentAt = [];
        constructor() { sockets.push(this); }
        send(text) {
            assert.equal(this.readyState, Socket.OPEN);
            const request = JSON.parse(text);
            this.sent.push(request); this.sentAt.push(now);
            if (this.ackDelay !== undefined && !this.dropReplies?.has(request.op))
                addTimer(() => this.reply(request), request.op === "teleop" ? this.ackDelay : 0, false);
        }
        close() { this.readyState = 3; this.onclose?.({code: 1000}); }
        receive(packet) { this.onmessage({data: JSON.stringify(packet)}); }
        reply(request, data = {}, code = "ok") {
            this.receive({v: 1, id: request.id, ok: code === "ok", code, message: "", data});
        }
    }
    const addTimer = (fn, ms, repeat) => {
        const id = ++timerId;
        timers.set(id, {fn, due: now + ms, repeat: repeat ? ms : 0});
        return id;
    };
    const context = vm.createContext({
        document: {createElement: () => ({dataset: {}, append(...nodes) { this.nodes = nodes; }}),
            body: element("body"), getElementById: element, hidden: false,
            querySelector: element, querySelectorAll: selector => {
            if (selector === '[data-state]') {
                return ["POWER_OFF", "DAMP", "HOME", "ZERO"].map(state => {
                    const button = element(`[data-state="${state}"]`);
                    button.dataset.state = state;
                    return button;
                });
            }
            if (selector === '[data-motion]') return [...'wsadjl'].map(key => {
                const button = element('direction-' + key); button.dataset.motion = key; return button;
            });
            if (selector === '[data-speed-mode]') return ['slow','fast'].map(mode => {
                const button = element('mode-' + mode); button.dataset.speedMode = mode; return button;
            });
            return [];
        },
            addEventListener: (name, fn) => documentEvents.set(name, fn)},
        window: {addEventListener: (name, fn) => events.set(name, fn), dispatchEvent() {}},
        CustomEvent: class { constructor(type, init) { this.type = type; this.detail = init.detail; } },
        navigator: {userAgent: "offline-test"},
        location: {hash: "#token=offline-test", pathname: "/", protocol: "http:", host: "offline.invalid"},
        history: {replaceState() {}}, sessionStorage: {getItem() { return ""; }, setItem() {}},
        URLSearchParams, URL, WebSocket: Socket, performance: {now: () => now},
        setTimeout: (fn, ms) => addTimer(fn, ms, false), clearTimeout: id => timers.delete(id),
        setInterval: (fn, ms) => addTimer(fn, ms, true),
        fetch: async () => ({ok: false}), Option: function() {}
    });
    for (const file of ["teleop.js", "app.js"])
        vm.runInContext(fs.readFileSync(path.join(root, file), "utf8"), context);
    const run = source => vm.runInContext(source, context);
    async function advance(ms) {
        const end = now + ms;
        while (true) {
            const next = [...timers].filter(([, t]) => t.due <= end).sort((a, b) => a[1].due - b[1].due)[0];
            if (!next) break;
            const [id, timer] = next;
            now = timer.due;
            if (timer.repeat) timer.due += timer.repeat;
            else timers.delete(id);
            timer.fn(); await flush();
        }
        now = end; await flush();
    }
    async function ready(socket = sockets.at(-1), code = "ok") {
        socket.readyState = Socket.OPEN; socket.onopen();
        socket.reply(socket.sent[0], {catalog, status: initialStatus}, code);
        await flush();
        return socket;
    }
    function status(changes = {}) {
        sockets.at(-1).receive({v: 1, event: "status", data: {...initialStatus, ...changes}});
    }
    function push() {
        element("direction-w").onpointerdown({pointerId: 1, button: 0, clientX: 73, clientY: 23, preventDefault() {}});
    }
    async function stall(ms) {
        now += ms;
        for (const timer of timers.values()) timer.due = Math.max(timer.due, now);
        await advance(0);
    }
    return {run, advance, stall, ready, sockets, status, push, element, events, documentEvents};
}

async function main() {
    {
        const h = harness(), socket = await h.ready();
        assert.equal(socket.sent[0].args.voice_monitor, true);
        const panel = h.element("voice-monitor"), rows = h.element("voice-history");
        assert.equal(panel.hidden, true);
        const automation = {source: "none", voice: "chat", voice_activity: []};
        h.status({state: "POWER_OFF", admin: true, automation});
        assert.equal(panel.hidden, false);
        assert.equal(h.element("voice-latest").textContent, "等待唤醒");
        panel.open = true;
        automation.voice_activity.push({kind:"heard", text:"<img onerror=alert(1)>"},
            {kind:"intent", text:"慢脑"}, {kind:"reply", text:"请再说一次"});
        h.status({state: "POWER_OFF", admin: true, automation});
        assert.equal(rows.children[2].nodes[1], "<img onerror=alert(1)>");
        assert.equal(rows.children[0].nodes[1], "请再说一次");
        assert.equal(h.element("voice-latest").textContent, "「<img onerror=alert(1)>」 · 请再说一次");
        assert.equal(socket.sent.length, 1);
        h.status({automation: {voice:"offline"}});
        assert.equal(panel.hidden, true);
        assert.equal(panel.open, false);
        assert.equal(rows.children.length, 0);
        h.status({automation});
        socket.close();
        assert.equal(h.element("voice-latest").textContent, "");
    }
    {
        const h = harness(), socket = await h.ready();
        assert.equal(h.element("automation").hidden, true);
        assert.equal(h.element("takeover").hidden, true);
        const send = async (id, op, revision) => {
            assert.equal(h.element(id).hidden, false);
            assert.equal(h.element(id).disabled, false);
            h.element(id).onclick();
            const request = socket.sent.at(-1);
            assert.equal(request.op, op);
            assert.equal(request.args.revision, revision);
            socket.reply(request);
            await flush();
        };
        h.status({automation: {source: "none", voice: "chat", revision: 2, can_grant: true}});
        await send("grant-voice", "voice_grant", 2);
        h.status({owner: "voice#3", automation: {source: "voice", voice: "armed", revision: 4}});
        assert.equal(h.element("acquire").hidden, true);
        await send("takeover", "takeover", 4);
        h.status({owner: "web#1", owns_control: true,
            automation: {source: "manual", voice: "chat", revision: 6, returning: true}});
        assert.equal(h.element("takeover").hidden, true);
        assert.equal(h.element('[data-state="POWER_OFF"]').disabled, false);
        assert.equal(h.element('[data-state="DAMP"]').disabled, false);
        assert.equal(h.run("motionAllowed()"), false);
        h.push();
        await h.advance(160);
        assert.ok(!socket.sent.some(req => req.op === "teleop"));
        h.status({owner: "g1_ros_cmd_vel#4", automation: {source: "navigation", voice: "chat", revision: 9}});
        await send("takeover", "takeover", 9);
        h.status({automation: {source: "none", voice: "chat", revision: 12,
            navigation_paused: true, can_resume: true}});
        await send("resume-navigation", "navigation_resume", 12);
    }
    {
        const h = harness();
        await h.ready();
        const power = {state: "POWER_OFF", environment: "sim", startup: "suspended", startup_switchable: true};
        h.status(power);
        assert.equal(h.element("startup-seated").disabled, true);
        h.status({...power, owns_control: true});
        assert.equal(h.element("startup-suspended").disabled, true);
        assert.equal(h.element("startup-seated").disabled, false);
        h.element("startup-seated").onclick();
        const selection = h.sockets.at(-1).sent.at(-1);
        assert.equal(selection.op, "startup");
        assert.equal(selection.args.mode, "seated");
        const seat = {...power, startup: "seated", owns_control: true, policy: "stand"};
        const fault = {latched: true, source: "safety_monitor", code: "limit_exceeded",
            detail: "body attitude exceeded limit: roll=2.61, pitch=1.21"};
        h.status({...seat, fault});
        assert.match(h.element("fault-detail").textContent, /roll=2.61.*Backspace/);
        assert.doesNotMatch(h.element("fsm-note").textContent, /等待阻尼/);
        h.status({...seat, environment: "real", fault});
        assert.equal(h.element("fault-detail").textContent, fault.detail);
        const damp = h.element('[data-state="DAMP"]');
        assert.equal(damp.disabled, true);
        const sent = h.sockets.at(-1).sent.length;
        h.status({...seat, environment: "real", seat_ready: false});
        assert.equal(damp.disabled, true);
        assert.match(h.element("fsm-note").textContent, /掉电.*扶正/);
        assert.equal(h.element("fault").hidden, true);
        h.status({...seat, environment: "real", seat_ready: true});
        assert.equal(damp.disabled, false);
        assert.match(h.element("startup-hint").textContent, /手动调整坐姿/);
        assert.equal(h.sockets.at(-1).sent.length, sent);
        h.status({...seat, seat_ready: false});
        assert.match(h.element("fsm-note").textContent, /Backspace/);
        h.status({...seat, seat_ready: true});
        assert.match(h.element("fsm-note").textContent, /等待阻尼/);
        const home = h.element('[data-state="HOME"]');
        h.status({...seat, state: "DAMP", seat_ready: false, request: {operation: "policy", phase: "accepted"}});
        assert.equal(home.disabled, true);
        assert.match(h.element("fsm-note").textContent, /等待策略/);
        h.status({...seat, state: "DAMP", seat_ready: false});
        assert.equal(home.disabled, true);
        assert.equal(h.element("startup-suspended").disabled, true);
        assert.match(h.element("fsm-note").textContent, /Backspace/);
        h.status({...seat, environment: "real", state: "DAMP", seat_ready: false});
        assert.equal(home.disabled, true);
        assert.match(h.element("fsm-note").textContent, /手动调整.*屈膝/);
        h.status({...seat, state: "DAMP", seat_ready: true});
        assert.match(h.element("fsm-note").textContent, /坐姿复位/);
        assert.equal(home.disabled, false);
        home.onclick();
        const recovery = h.sockets.at(-1).sent.at(-1);
        assert.equal(recovery.op, "state");
        assert.equal(recovery.args.state, "HOME");
        assert.equal(recovery.args.sit_down, undefined);
        const zero = h.element('[data-state="ZERO"]');
        const holding = {...seat, state: "HOME", interaction: {progress: 1}};
        h.status({...holding, seat_ready: false});
        assert.equal(damp.disabled, false);
        assert.equal(zero.disabled, true);
        assert.match(h.element("fsm-note").textContent, /等待常规运控/);
        h.status({...holding, seat_ready: true});
        assert.equal(zero.disabled, false);
        zero.onclick();
        assert.equal(h.sockets.at(-1).sent.at(-1).args.state, "ZERO");
        const stand = {...seat, state: "RL", policy: "stand"};
        h.status({...stand, interaction: {phase: "IDLE", progress: 0}});
        assert.equal(home.disabled, true);
        assert.match(h.element("fsm-note").textContent, /松开摇杆/);
        h.status({...stand, seat_ready: true, interaction: {phase: "IDLE", progress: 0}});
        assert.equal(home.disabled, false);
        home.onclick();
        assert.equal(h.sockets.at(-1).sent.at(-1).args.sit_down, true);
        assert.match(h.element("fsm-note").textContent, /确认凳子位置/);
        assert.doesNotMatch(h.element("fsm-note").textContent, /已对位/);
        h.status({...stand, fault, seat_ready: true, interaction: {phase: "IDLE", progress: 1}});
        assert.equal(home.disabled, true);
    }
    {
        const h = harness(), socket = await h.ready();
        const initialRequests = socket.sent.length;
        assert.equal(h.element("owner").textContent, "无人持有");
        for (const [owner, label] of [["gamepad#7", "手柄"], ["web#8", "其他网页"],
                                     ["android#9", "手机 App"], ["terminal#10", "终端"]]) {
            h.status({owner});
            assert.equal(h.element("owner").textContent, `${label}已接管控制权`);
            assert.equal(h.element("motion-state").textContent, `${label}已接管控制权`);
            assert.equal(h.element("acquire").disabled, true);
            assert.equal(h.element("release").disabled, true);
        }
        h.status({owner: "gamepad#7", online: false});
        assert.equal(h.element("owner").textContent, "等待状态确认");
        h.status({owner: "gamepad#7"});
        await h.advance(1050);
        h.run("render()");
        assert.equal(h.element("owner").textContent, "等待状态确认", "stale status is not current ownership");
        h.status({owner: "<custom>#11"});
        assert.equal(h.element("owner").textContent, "<custom>#11");
        h.status({owner: "web#12", owns_control: true});
        assert.equal(h.element("owner").textContent, "本客户端已接管");
        h.status({owner: ""});
        assert.equal(h.element("owner").textContent, "无人持有");
        assert.equal(h.element("acquire").disabled, false);
        assert.equal(h.element("motion-state").textContent, "等待接管");
        assert.equal(socket.sent.length, initialRequests, "ownership display must not send commands");
    }
    {
        const h = harness(), socket = await h.ready();
        h.status({owns_control: true});
        const presets = () => socket.sent.filter(r => r.op === "preset");
        assert.equal(presets().length, 0, "connection/acquire do not announce a default speed");
        h.element("mode-fast").onclick();
        assert.equal(presets().length, 1);
        assert.equal(presets()[0].args.name, "fast");
        h.status({owns_control:true, teleop_preset:{name:'fast'}});
        h.element("mode-fast").onclick();
        assert.equal(presets().length, 1, "clicking the current preset is silent");
        h.element("mode-slow").onclick();
        assert.equal(presets().length, 2);
        h.status({owns_control: false});
        h.element("mode-fast").onclick();
        assert.equal(presets().length, 2, "spectators cannot announce robot speed changes");
    }
    {
        const h = harness(), socket = await h.ready();
        h.status({owns_control: true});
        h.run(`catalog.policies[0].display_name = '走跑运控'; render();`);
        assert.equal(h.element("active-policy").textContent, "走跑运控");
        assert.equal(h.element("select-policy").disabled, true, "legacy policies cannot switch in RL");
        h.run(`catalog.policies[0].switch_group = 'locomotion';
            catalog.policies.push({...catalog.policies[0], name:'peer'});
            catalog.policies.push({...catalog.policies[0], name:'other', switch_group:''}); render();`);
        h.element("policy").value = "other"; h.element("policy").onchange();
        assert.equal(h.element("select-policy").disabled, true, "different groups remain locked");
        h.element("policy").value = "peer"; h.element("policy").onchange();
        assert.equal(h.element("select-policy").disabled, false, "compatible RL handoff is selectable");
        h.push(); await h.advance(50);
        h.element("select-policy").onclick();
        assert.equal(h.run("motion.value.vx"), 0, "policy selection clears the old held speed");
        assert(socket.sent.some(r => r.op === "policy" && r.args.policy === "peer"));
    }
    {
        const h = harness(), socket = await h.ready();
        h.status({owns_control: true}); h.push(); await h.advance(50);
        h.run('render = () => { throw new Error("test render failure"); }');
        h.status({owns_control: true});
        assert.equal(socket.readyState, 1, "a rendering error must not close the connection");
        assert.equal(h.run("authenticated"), true);
        assert.equal(h.run("motion.value.vx"), 0, "stop old input after a rendering failure");
        assert(socket.sent.some(r => r.op === "client_event" && r.args.event === "ui_error"));
        assert(!socket.sent.some(r => r.op === "release"));
    }
    for (const delay of [20, 80, 180, 280]) {
        const h = harness(), socket = await h.ready();
        socket.ackDelay = delay;
        h.run(`catalog.policies[0].client_smoothing = false;
            catalog.teleop = {slow_limits:{vx:.6,vy:.6,wz:1}}; render();`);
        h.element("speed-vx").value = "0.6";
        h.status({owns_control: true}); h.push(); await h.advance(50);
        assert.equal(socket.sent.filter(r => r.op === "teleop").at(-1).args.vx, 1);
        h.element("direction-w").onpointerup({pointerId:1, preventDefault() {}});
        await h.advance(50);
        assert.equal(socket.sent.filter(r => r.op === "teleop").at(-1).args.vx, 0);
        assert.equal(socket.sent.filter(r => r.op === "teleop").length, 2);
        console.log(`Policy-side smoothing, ACK ${delay} ms: target and release each sent on the next 50 ms tick`);
    }
    for (const delay of [20, 80, 180, 280]) {
        const h = harness(), socket = await h.ready();
        socket.ackDelay = delay;
        h.run(`catalog.teleop = {slow_limits:{vx:.6,vy:.6,wz:1},
            acceleration:{vx:1,vy:1,wz:2}, deceleration:{vx:2.5,vy:.5,wz:2.5}}; render();`);
        h.element("speed-vx").value = "0.6";
        h.status({owns_control: true}); h.push();
        for (let i = 0; i < 12; ++i) {
            h.status({owns_control: true}); await h.advance(50);
        }
        assert(Math.abs(h.run("motion.value.vx") - .6) < 1e-9, `${delay} ms replies must not slow acceleration`);
        h.element("direction-w").onpointerup({pointerId:1, preventDefault() {}});
        for (let i = 0; i < 5; ++i) {
            h.status({owns_control: true}); await h.advance(50);
        }
        assert.equal(h.run("motion.value.vx"), 0, `${delay} ms replies must not slow braking`);
        const velocities = socket.sent.filter(r => r.op === "teleop");
        assert(velocities.length >= 13);
        assert.equal(velocities.at(-1).args.vx, 0, "final zero is sent before older replies arrive");
        const times = socket.sentAt.filter((_, i) => socket.sent[i].op === "teleop");
        assert(times.slice(1).every((time, i) => time - times[i] === 50), "send cadence is independent of RTT");
        await h.advance(350);
        assert.equal(h.run("pending.size"), 0);
        console.log(`ACK ${delay} ms: normalized target/release sent at 20 Hz without waiting for replies`);
    }
    {
        const h = harness(), socket = await h.ready();
        socket.bufferedAmount = 1024;
        h.status({owns_control: true}); h.push(); await h.advance(500);
        assert(h.run("motion.value.vx") > 0, "transport backlog must not freeze smoothing");
        h.element("direction-w").onpointerup({pointerId:1, preventDefault() {}});
        await h.advance(250);
        assert.equal(h.run("motion.value.vx"), 0);
        assert(!socket.sent.some(r => r.op === "teleop"), "do not queue intermediate velocities");
        socket.bufferedAmount = 0;
        await h.advance(50);
        const velocities = socket.sent.filter(r => r.op === "teleop");
        assert.equal(velocities.length, 1);
        assert.equal(velocities[0].args.vx, 0, "retain final zero while the transport is busy");
    }
    {
        const h = harness(), socket = await h.ready();
        h.status({owns_control: true}); h.push(); await h.advance(50);
        const previous = socket.sent.find(r => r.op === "teleop");
        h.events.get("blur")(); h.push(); await h.advance(50);
        socket.reply(previous, {}, "not_ready"); await flush();
        assert(h.run("motion.value.vx") > 0, "a stale rejection must not clear a new gesture");
    }
    for (const delay of [1500, 2500, Infinity]) {
        const h = harness(), socket = await h.ready();
        socket.ackDelay = Number.isFinite(delay) ? delay : 0;
        if (!Number.isFinite(delay)) socket.dropReplies = new Set(["teleop", "renew"]);
        h.status({owns_control: true}); h.push();
        for (let i = 0; i < 80; ++i) {
            h.status({owns_control: true}); await h.advance(50);
        }
        assert.equal(h.run("motion.value.vx"), 0.4);
        assert.equal(h.run("pointers.size"), 1);
        assert(h.run("pending.size") <= 50, "timed-out request records are discarded without pausing input");
        assert.equal(socket.readyState, 1);
        h.element("direction-w").onpointerup({pointerId:1, preventDefault() {}});
        for (let i = 0; i < 8; ++i) {
            h.status({owns_control: true}); await h.advance(50);
        }
        assert.equal(socket.sent.filter(r => r.op === "teleop").at(-1).args.vx, 0);
    }
    {
        const h = harness(), socket = await h.ready();
        socket.ackDelay = 20;
        h.status({owns_control: true}); h.push(); await h.advance(100);
        const before = h.run("motion.value.vx");
        await h.stall(500);
        assert.equal(h.run("pointers.size"), 1);
        assert(h.run("motion.value.vx") >= before);
        assert(h.run("motion.value.vx") <= before + 0.1);
        h.events.get("resize")?.();
        assert.equal(h.run("pointers.size"), 1);
        assert.equal(socket.readyState, 1);
    }
    {
        const h = harness(), socket = await h.ready();
        h.status({owns_control: true}); h.push(); await h.advance(50);
        socket.reply(socket.sent.find(r => r.op === "teleop"), {}, "not_ready");
        await flush();
        assert.equal(h.run("motion.value.vx"), 0, "an explicit rejection still clears rejected input");
        assert.equal(h.run("pointers.size"), 0);
    }
    {
        const h = harness(), socket = await h.ready();
        h.status({owns_control: true}); h.push();
        await h.advance(50);
        const velocity = socket.sent.find(r => r.op === "teleop");
        assert(velocity.args.vx > 0);
        await h.advance(300);
        assert.equal(socket.readyState, 1, "300 ms acknowledgement delay must not close the connection");
        socket.reply(velocity);
        await flush();
        h.status({owns_control: true}); await h.advance(50);
        assert(h.run("motion.value.vx") > 0);
        assert(!socket.sent.some(r => r.op === "release"));
    }
    {
        const h = harness(), socket = await h.ready();
        h.status({owns_control: true}); h.push(); await h.advance(50);
        await h.advance(1250);
        assert.equal(socket.readyState, 1, "a brief status gap pauses input without closing the page");
        assert.equal(h.run("motion.value.vx"), 0);
        assert.equal(h.run("pointers.size"), 0);
        h.status(); await h.advance(100);
        assert.equal(h.sockets.length, 1);
        assert.equal(h.run("motion.value.vx"), 0, "status recovery does not revive the old gesture");
    }
    {
        const h = harness(), old = await h.ready();
        h.status({owns_control: true}); h.push(); await h.advance(50);
        old.close(); await h.advance(500);
        const fresh = await h.ready();
        assert.equal(h.sockets.length, 2);
        old.onclose(); old.receive({v: 1, event: "status", data: {...initialStatus, owns_control: true}});
        await h.advance(100);
        assert.equal(h.run("authenticated"), true);
        assert.equal(h.run("status.owns_control"), false);
        assert.equal(h.run("motion.value.vx"), 0);
        assert(fresh.sent.every(r => r.op === "hello"), "reconnection must not replay commands or reacquire control");
    }
    {
        const h = harness();
        for (const delay of [500, 1000, 2000, 4000, 5000, 5000]) {
            h.sockets.at(-1).close();
            const before = h.sockets.length;
            await h.advance(delay - 1); assert.equal(h.sockets.length, before);
            await h.advance(1); assert.equal(h.sockets.length, before + 1);
        }
        await h.ready(); assert.equal(h.run("authenticated"), true);
    }
    {
        const h = harness();
        await h.advance(5500);
        assert.equal(h.sockets.length, 2, "a stuck connection handshake is retried");
        const socket = await h.ready();
        await h.advance(6000);
        assert.equal(socket.readyState, 3, "a silent half-open connection is eventually replaced");
        assert(h.sockets.length > 2);
    }
    {
        const h = harness(), socket = await h.ready();
        h.status({owns_control: true});
        h.run("document.hidden = true"); h.documentEvents.get("visibilitychange")();
        assert(socket.sent.some(r => r.op === "client_event" && r.args.event === "page_hidden"));
        assert(socket.sent.some(r => r.op === "release"));
        assert.equal(socket.readyState, 1, "backgrounding does not itself tear down a healthy web connection");
        socket.close(); await h.advance(30000); assert.equal(h.sockets.length, 1);
        h.run("document.hidden = false"); h.documentEvents.get("visibilitychange")();
        await h.ready(); assert.equal(h.sockets.length, 2);
        assert.equal(h.run("status.owns_control"), false);
    }
    {
        const h = harness(); await h.ready();
        h.run("window.operatorDisconnect()");
        assert(h.sockets[0].sent.some(r => r.op === "client_event" && r.args.event === "manual_disconnect"));
        h.events.get("online")(); h.events.get("pageshow")();
        await h.advance(30000);
        assert.equal(h.sockets.length, 1, "explicit disconnect suppresses automatic retries");
        // The existing Android onResume bridge also uses this entry point.
        h.run("window.operatorReconnect()"); await h.ready();
        assert.equal(h.sockets.length, 2);
    }
    {
        const h = harness(); await h.ready(h.sockets[0], "unauthorized");
        await h.advance(30000);
        assert.equal(h.sockets.length, 1, "invalid pairing must not cause an authentication retry loop");
        assert.equal(h.element("login").hidden, false);
    }
    {
        // The service resends the catalog once the driver reports its environment.
        const h = harness(), socket = await h.ready();
        h.status({environment: "real"});
        assert.equal(h.element("connection").textContent, "控制链路在线 · 实机");
        socket.receive({v: 1, event: "catalog", data: {...catalog, policies: [...catalog.policies,
            {name: "show", actions: [], minimum: {vx: 0, vy: 0, wz: 0}, maximum: {vx: 0, vy: 0, wz: 0}}]}});
        assert.equal(h.run("catalog.policies.length"), 2, "catalog event replaces the hello catalog");
        h.status({environment: "sim"});
        assert.equal(h.element("connection").textContent, "控制链路在线 · 仿真");
        h.status({environment: "unknown"});
        assert.equal(h.element("connection").textContent, "控制链路在线");
    }
    {
        // Planner panel: listed planners, start/stop requests, the lock shared with actions
        // and the velocity range of a running planner.
        const h = harness(), socket = await h.ready();
        h.status({owns_control: true});
        assert.equal(h.element("planner-panel").hidden, true, "policies without planners hide the panel");
        const planners = [
            {name: "walker", display_name: "行走规划", category: "realtime",
                minimum: {vx: -0.3, vy: -0.5, wz: -1}, maximum: {vx: 0.8, vy: 0.5, wz: 1},
                teleop: {slow_limits: {vx: 0.4, vy: 0.2, wz: 0.5}, fast_limits: {vx: 0.8, vy: 0.5, wz: 1}}},
            {name: "writer", display_name: "文本生成", category: "offline",
                minimum: {vx: 0, vy: 0, wz: 0}, maximum: {vx: 0, vy: 0, wz: 0}}];
        const tracker = {...catalog.policies[0], actions: [{key: "wave", display_name: "挥手"}], planners,
            auto_planner: ""};
        socket.receive({v: 1, event: "catalog", data: {...catalog, policies: [tracker]}});
        const planner = (phase, extra = {}, owns = true) => h.status({owns_control: owns,
            planner: {name: "walker", phase, progress: 0, plan_count: 0, plan_rate_hz: 0, last_plan_ms: 0,
                reference_remaining_s: 0, detail: "", ...extra}});
        const sent = op => socket.sent.filter(r => r.op === op);
        assert.equal(h.element("planner-panel").hidden, false);
        assert.equal(h.element("planner").value, "walker", "the first planner is preselected");
        assert.equal(h.element("planner-state").textContent, "未启动");
        assert.equal(h.element("planner-argument").hidden, true);
        assert.equal(h.element("start-planner").disabled, false);
        assert.equal(h.element("stop-planner").disabled, true);
        assert.equal(h.element("start-action").disabled, false);
        assert.equal(h.run("motion.maximum.vx"), 1);

        h.push(); await h.advance(50);
        assert(h.run("motion.value.vx") > 0);
        h.element("start-planner").onclick();
        assert.equal(h.run("motion.value.vx"), 0, "starting a planner clears the held speed");
        assert.deepEqual(sent("planner").at(-1).args, {name: "walker", argument: ""});
        assert.equal(h.element("planner-progress-row").hidden, true);
        for (const [phase, label, hint] of [["LOADING", "加载中", "正在加载规划器，机器人保持待命"],
                                            ["WARMING", "预热中", "正在预热规划器，机器人保持待命"]]) {
            // Without an estimate the bar is indeterminate; with one it shows the fraction.
            h.element("planner-progress").value = 0.7;
            planner(phase);
            assert.equal(h.element("planner-progress-row").hidden, false);
            assert.equal(h.element("planner-progress").value, 0.7, "an indeterminate bar is given no value");
            assert.equal(h.element("planner-progress-label").textContent, "");
            planner(phase, {progress: 0.42});
            assert.equal(h.element("planner-progress").value, 0.42);
            assert.equal(h.element("planner-progress-label").textContent, "42%");
            assert.equal(h.element("planner-state").textContent, label);
            assert.equal(h.element("planner-state").dataset.phase, phase);
            assert.equal(h.element("planner-detail").textContent, hint);
            assert.equal(h.element("planner").disabled, true);
            assert.equal(h.element("start-planner").disabled, true);
            assert.equal(h.element("stop-planner").disabled, false, "a start in progress can be stopped");
            assert.equal(h.element("start-action").disabled, true, "actions wait while a planner is engaged");
            assert.equal(h.run("motion.maximum.vx"), 1, "the policy receives velocity until the planner runs");
        }
        planner("RUNNING", {plan_count: 12, plan_rate_hz: 9.5, last_plan_ms: 104.2, reference_remaining_s: 1.25});
        assert.equal(h.element("planner-state").textContent, "运行中");
        assert.equal(h.element("planner-detail").textContent,
            "行走规划 · 已规划 12 次 · 单次 104 ms · 9.5 次/秒 · 参考余量 1.25 s");
        assert.equal(h.element("start-planner").disabled, true);
        assert.equal(h.element("stop-planner").disabled, false);
        assert.equal(h.element("start-action").disabled, true);
        assert.equal(h.run("motion.maximum.vx"), 0.8, "a running planner supplies the velocity range");
        assert.equal(h.run("motion.minimum.vx"), -0.3);
        assert.equal(h.run("motion.limits('vx').max"), 0.4, "and its slow preset");
        assert.equal(h.run("motion.hasSpeedModes"), true);
        assert.equal(h.element("motion-state").textContent, "可操作");
        assert.equal(h.element("planner-progress-row").hidden, true, "a continuous reference has no progress");
        planner("RUNNING", {}, false);
        assert.equal(h.element("start-planner").disabled, true, "spectators cannot start planners");
        assert.equal(h.element("stop-planner").disabled, true, "or stop them");

        planner("RUNNING");
        h.push(); await h.advance(50);
        assert.equal(h.run("motion.value.vx"), 0.4);
        h.element("stop-planner").onclick();
        assert.equal(h.run("motion.value.vx"), 0, "stopping a planner clears the held speed");
        assert.equal(sent("planner_stop").length, 1);
        assert.deepEqual(sent("planner_stop")[0].args, {});
        planner("STOPPING");
        assert.equal(h.element("planner-detail").textContent, "正在停止并回到待命");
        assert.equal(h.element("start-action").disabled, true);
        assert.equal(h.run("motion.maximum.vx"), 1, "velocity returns to the policy once the planner stops");
        planner("READY");
        assert.equal(h.element("planner-state").textContent, "已加载");
        assert.equal(h.element("planner").disabled, false);
        assert.equal(h.element("start-planner").disabled, false);
        assert.equal(h.element("stop-planner").disabled, true);
        assert.equal(h.element("start-action").disabled, false);

        // An offline planner takes a text argument.
        h.element("planner").value = "writer"; h.element("planner").onchange();
        assert.equal(h.element("planner-argument").hidden, false);
        h.element("planner-argument").value = "  挥挥手  ";
        h.element("start-planner").onclick();
        assert.deepEqual(sent("planner").at(-1).args, {name: "writer", argument: "挥挥手"});
        planner("GENERATING", {name: "writer"});
        assert.equal(h.element("planner-progress-row").hidden, false);
        assert.equal(h.element("planner-progress-label").textContent, "");
        planner("GENERATING", {name: "writer", progress: 0.3});
        assert.equal(h.element("planner-progress").value, 0.3);
        assert.equal(h.element("planner-progress-label").textContent, "30%");
        assert.equal(h.element("planner-state").textContent, "生成中");
        assert.equal(h.element("planner-argument").disabled, true);
        assert.equal(h.element("start-action").disabled, true);
        planner("RUNNING", {name: "writer", progress: 0.5});
        assert.equal(h.element("planner-detail").textContent, "文本生成");
        assert.equal(h.element("planner-progress-row").hidden, false, "a generated motion shows its playback");
        assert.equal(h.element("planner-progress").value, 0.5);
        assert.equal(h.element("planner-progress-label").textContent, "50%");
        planner("RUNNING", {name: "writer", progress: 7});
        assert.equal(h.element("planner-progress").value, 1, "out-of-range progress is clamped");
        assert.equal(h.element("motion-state").textContent, "定点站立", "a generated motion takes no velocity");

        // A failure is shown with control's reason, can be cleared, and does not block a new start.
        planner("FAILED", {detail: "model file not found"});
        assert.equal(h.element("planner-progress-row").hidden, true);
        assert.equal(h.element("planner").value, "walker", "the reported planner is shown");
        assert.equal(h.element("planner-state").textContent, "失败");
        assert.equal(h.element("planner-detail").textContent, "model file not found");
        assert.equal(h.element("start-planner").disabled, false);
        assert.equal(h.element("stop-planner").disabled, false);
        assert.equal(h.element("start-action").disabled, false);

        // A playing action and a pending request both lock the start button.
        h.status({owns_control: true, interaction: {phase: "PLAYING"}});
        assert.equal(h.element("start-planner").disabled, true, "a planner cannot start while an action plays");
        h.status({owns_control: true, request: {phase: "accepted"}});
        assert.equal(h.element("start-planner").disabled, true);
        h.status({owns_control: true, state: "ZERO"});
        assert.equal(h.element("start-planner").disabled, true, "planners run inside RL");

        // The policy's auto-started planner is preselected.
        socket.receive({v: 1, event: "catalog", data: {...catalog, policies: [{...tracker, auto_planner: "writer"}]}});
        assert.equal(h.element("planner").value, "writer");
    }
    console.log("Web connection regressions passed: latency, stale status, retry/backoff, foreground, manual disconnect, auth, no command replay, catalog refresh and planners");
}
main().catch(error => { console.error(error); process.exitCode = 1; });
