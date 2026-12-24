/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file test_web_browser.js
 * @brief Local-only Chromium touch regressions with synthetic operator status
 */
"use strict";
const assert = require("node:assert/strict");
const fs = require("node:fs/promises");
const http = require("node:http");
const path = require("node:path");
const {chromium} = require("playwright");
const root = path.resolve(process.env.OPERATOR_WEB_TEST_ROOT ||
    path.join(__dirname, "../../build/operator_web"));
const output = process.env.OPERATOR_WEB_TEST_OUTPUT;
const assets = new Map([
    ["/", ["index.html", "text/html"]], ["/app.js", ["app.js", "text/javascript"]],
    ...["voice_wav.js","booth_recorder.js","booth_scenes.js","forum.js","full_audio.js","action_previews.js"]
        .map(file => ["/" + file, [file, "text/javascript"]]),
    ["/teleop.js", ["teleop.js", "text/javascript"]], ["/style.css", ["style.css", "text/css"]],
    ["/voice/panel.js", ["voice/panel.js", "text/javascript"]],
    ["/voice/panel.css", ["voice/panel.css", "text/css"]],
    ["/vendor/lucide.min.js", ["vendor/lucide.min.js", "text/javascript"]],
    ["/assets/spacemit-logo.svg", ["assets/spacemit-logo.svg", "image/svg+xml"]]
]);
const server = http.createServer(async (req, res) => {
    const asset = assets.get(req.url);
    if (!asset) { res.writeHead(404); res.end(); return; }
    res.writeHead(200, {"Content-Type": asset[1], "Cache-Control": "no-store",
        "Content-Security-Policy": "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src 'self' data:; media-src 'self' blob:; frame-ancestors 'none'"});
    res.end(await fs.readFile(path.join(root, asset[0])));
});
const catalog = {robot: "Robot · 离线界面测试", policies: [
    {name: "walk", minimum: {vx: -2, vy: -0.6, wz: -1}, maximum: {vx: 2, vy: 0.6, wz: 1}, actions: []}
], teleop: {slow_limits: {vx: 0.6, vy: 0.6, wz: 1},
    fast_limits: {vx: 1.5, vy: 0.6, wz: 1}, acceleration: {vx: 1, vy: 1, wz: 2},
    deceleration: {vx: 2.5, vy: 0.5, wz: 2.5}}};

async function checkFullAudio(page, status, emit, name, width) {
    const panel = page.locator("#full-audio");
    const devices = [
        {name: "internal", label: "内置扬声器", serial: "1"},
        {name: "usb", label: "会议室 USB 扬声器", serial: "2"}
    ];
    let speechFailed = false;
    const volumeWrites = [];
    await page.route("**/voice/api/full-audio?*", route => {
        const {kind, payload} = route.request().postDataJSON();
        if (payload.action === "set_volume") volumeWrites.push(payload);
        if (kind === "tts") {
            if (speechFailed) return route.fulfill({json: {played: true, voice: "test"}});
            speechFailed = true;
            return route.fulfill({status: 503, json: {error: "朗读暂不可用"}});
        }
        return route.fulfill({json: {devices, default: payload.device || "internal",
            volume_percent: payload.volume_percent ?? (payload.device === "usb" ? 105 : 35), muted: false}});
    });
    Object.assign(status, {admin: true, environment: "real", state: "POWER_OFF"});
    emit();
    await panel.waitFor({state: "visible"});
    await page.locator("#audio-refresh").click();
    await page.waitForFunction(() => document.getElementById("audio-device").options.length === 2);
    const apply = page.locator("#audio-set");
    assert(await apply.isDisabled(), "unchanged volume needs no write");
    for (const size of [width, 320, 1200]) {
        await page.setViewportSize({width: size, height: 844});
        if (output) {
            await fs.mkdir(output, {recursive: true});
            await panel.screenshot({path: path.join(output, `${name}-audio-${size}.png`)});
        }
        assert(await panel.evaluate(el => el.scrollWidth <= el.clientWidth), "audio fits the console");
        for (const [field, action] of [["device", "select"], ["volume", "set"], ["text", "speak"]]) {
            const input = await page.locator("#audio-" + field).boundingBox();
            const button = await page.locator("#audio-" + action).boundingBox();
            assert(input && button && Math.abs(input.y - button.y) < 4 && input.x + input.width < button.x,
                `audio ${field} and its action share a row at ${size}px`);
        }
    }
    await page.setViewportSize({width, height: 844});
    status.environment = "sim"; emit();
    await page.waitForFunction(() => document.getElementById("connection").textContent.includes("仿真"));
    assert(!await panel.isVisible(), "a FULL owner must not see hardware audio in simulation");
    status.environment = "real"; emit();
    await panel.waitFor({state: "visible"});
    assert(await apply.isDisabled(), "discard stale device state on return");
    assert.equal(await panel.locator("output").textContent(), "—");
    await page.locator("#audio-refresh").click();
    await page.locator("#audio-device").selectOption({label: "会议室 USB 扬声器"});
    assert(await apply.isDisabled(), "switch before changing another output");
    assert.equal(await page.locator("#audio-volume").inputValue(), "0", "no stale level for a different output");
    await page.locator("#audio-select").click();
    const slider = page.getByRole("slider", {name: "音量"});
    await page.waitForFunction(() => !document.getElementById("audio-volume").disabled);
    assert.equal(await panel.locator("output").textContent(), "105%", "show the actual output above the write limit");
    assert.equal(await slider.inputValue(), "100");
    assert(await apply.isEnabled(), "the limit can be applied without touching the slider");
    await slider.press("End");
    assert(await apply.isEnabled(), "allow 105% to 100% without moving the slider away from its maximum");
    assert.equal(await apply.textContent(), "应用 100%");
    assert.deepEqual(volumeWrites, [], "reading or selecting the limit must not write volume");
    await apply.click();
    await page.waitForFunction(() => !document.getElementById("audio-volume").disabled);
    assert.deepEqual(volumeWrites, [{action: "set_volume", device: "usb", serial: "2", volume_percent: 100}]);
    assert.equal(await panel.locator("output").textContent(), "100%");
    assert(await apply.isDisabled(), "the confirmed maximum needs no further write");
    await slider.fill("63");
    assert.equal(await panel.locator("output").textContent(), "63%");
    await apply.click();
    await page.waitForFunction(() => !document.getElementById("audio-volume").disabled);
    assert.deepEqual(volumeWrites[1], {action: "set_volume", device: "usb", serial: "2", volume_percent: 63});
    assert(await apply.isDisabled(), "volume change acknowledged");
    await page.locator("#audio-text").fill("欢迎");
    await page.locator("#audio-speak").click();
    await page.locator("#audio-retry").waitFor({state: "visible"});
    await page.locator("#audio-text").fill("新的文本");
    const retry = page.waitForRequest(req => req.url().includes("/voice/api/full-audio"));
    await page.locator("#audio-retry").click();
    assert.equal((await retry).postDataJSON().payload.text, "欢迎");
    await page.locator("#audio-retry").waitFor({state: "hidden"});
    status.environment = "unknown"; emit();
    await panel.waitFor({state: "hidden"});
    Object.assign(status, {admin: false, state: "RL"});
    delete status.environment;
    emit();
    await page.waitForFunction(() => document.getElementById("state").textContent === "RL");
}

async function exercise(browser, name, width, app, direct = false) {
    const clientCatalog = {...catalog, full_audio: true,
        policies: catalog.policies.map(policy => ({...policy, client_smoothing: !direct}))};
    const context = await browser.newContext({viewport: {width, height: 844},
        hasTouch: true, isMobile: true, ...(app ? {userAgent: "Android SpaceMITOperatorApp"} : {})});
    const page = await context.newPage();
    const errors = [], sent = [];
    page.on("pageerror", error => errors.push(error.message));
    page.on("console", message => { if (message.text().includes("Content Security Policy")) errors.push(message.text()); });
    let socket, emit = () => {}, acknowledgementDelay = 0, publish = true, connections = 0;
    const statusTimers = new Set();
    const status = {state: "RL", policy: "walk", online: true, owns_control: false, owner: "",
        age_ms: 0, rl_hz: 50, zero_ready: true, request: {}, interaction: {}, velocity: {vx: 0, vy: 0, wz: 0}};
    await page.routeWebSocket("**/api/v1/ws", route => {
        socket = route; connections++;
        const replies = new Set();
        emit = () => { if (publish) route.send(JSON.stringify({v: 1, event: "status", data: status})); };
        route.onMessage(message => {
            const r = JSON.parse(message);
            sent.push(r);
            if (r.op === "acquire") { status.owns_control = true; status.owner = name; }
            if (r.op === "preset") status.teleop_preset = {name:r.args.name};
            if (r.op === "teleop" && !status.fault?.latched && status.owns_control) {
                const limits = catalog.teleop[(status.teleop_preset?.name || 'slow') + '_limits'];
                status.velocity = Object.fromEntries(['vx','vy','wz'].map(axis => [axis, r.args[axis] * limits[axis]]));
                status.command_velocity = status.velocity;
            }
            if (r.op === "release") {
                status.owns_control = false; status.owner = ""; status.velocity = {vx: 0, vy: 0, wz: 0};
                status.command_velocity = status.velocity;
            }
            const reply = JSON.stringify({v: 1, id: r.id, ok: true, code: "ok", message: "",
                data: r.op === "hello" ? {catalog: clientCatalog, status} : {}});
            if (r.op === "teleop" && acknowledgementDelay) {
                const timer = setTimeout(() => { replies.delete(timer); route.send(reply); }, acknowledgementDelay);
                replies.add(timer);
            } else route.send(reply);
            emit();
        });
        const statusTimer = setInterval(emit, 50);
        statusTimers.add(statusTimer);
        route.onClose(() => {
            clearInterval(statusTimer); statusTimers.delete(statusTimer);
            for (const timer of replies) clearTimeout(timer);
        });
    });
    const waitVelocity = async (axis, value) => {
        await page.waitForFunction(({axis, value}) => {
            const axes = {vx: 0, vy: 1, wz: 2};
            return Math.abs(Number(document.getElementById("command-velocity").textContent.split(" / ")[axes[axis]]) - value) < 0.015;
        }, {axis, value});
    };
    try {
        await page.goto(`http://127.0.0.1:${server.address().port}/#token=offline-test`);
        await page.waitForFunction(() => document.querySelectorAll("svg.lucide").length > 0);
        await page.waitForFunction(() => document.getElementById("connection").textContent === "控制链路在线");
        assert(!await page.locator("#admin-exit").isVisible());
        assert.equal(sent[0].args.voice_monitor, true);
        const monitor = page.locator("#voice-monitor");
        const phrase = "<img src=x onerror=alert(1)>" + "握手".repeat(40);
        status.automation = {source:"none", voice:"chat", voice_activity:[
            {kind:"stage", text:"已唤醒"}, {kind:"heard", text:phrase}, {kind:"intent", text:"快脑 · 握手"}]};
        emit();
        await monitor.locator("summary").tap();
        assert.equal(await monitor.locator("li").count(), 3);
        assert.equal(await monitor.locator("img").count(), 0);
        assert((await monitor.innerText()).includes(phrase));
        assert(await monitor.evaluate(e => e.scrollWidth <= e.clientWidth), "voice history fits mobile");
        assert(!sent.some(r => r.op === "acquire" || r.op === "voice_grant"));
        if (output && !direct) {
            await fs.mkdir(output, {recursive:true});
            status.automation.voice_activity.splice(1, 1, {kind:"stage", text:"正在听"},
                {kind:"stage", text:"识别中"}, {kind:"heard", text:"握手。"});
            status.automation.voice_activity.push({kind:"reply", text:"请先在控制台授权语音动作。"});
            emit();
            await monitor.getByText("请先在控制台授权语音动作。", {exact:false}).last().waitFor();
            await page.screenshot({path: path.join(output, name + "-voice.png")});
        }
        delete status.automation;
        status.owner = "gamepad#7"; emit();
        await monitor.waitFor({state:"hidden"});
        await page.waitForFunction(() => document.getElementById("owner").textContent === "手柄已接管控制权");
        assert(await page.locator("#acquire").isDisabled());
        await page.locator('[data-view="motion"]').click();
        await page.setViewportSize({width: 844, height: width});
        assert(await page.locator("#motion-state").isVisible());
        assert.equal(await page.locator("#motion-state").textContent(), "手柄已接管控制权");
        assert(await page.locator("#direction-w").isDisabled());
        assert(!sent.some(r => r.op === "acquire"), "spectator page does not acquire automatically");
        await page.setViewportSize({width, height: 844});
        await page.locator('[data-view="control"]').click();
        status.owner = ""; emit();
        await page.waitForFunction(() => document.getElementById("owner").textContent === "无人持有");
        await page.locator("#acquire").click();
        await checkFullAudio(page, status, emit, name, width);
        await page.locator('[data-view="motion"]').click();
        await page.waitForFunction(() => !document.getElementById("direction-w").disabled);
        assert.equal(sent.find(r => r.op === "hello").args.name, app ? "android" : "web");
        assert(await page.locator("#speed-limits").textContent().then(text => text.includes("0.60")));
        assert.equal(await page.locator(".speed-settings, .direction-pad").count(), 2);
        assert.equal(await page.locator(".joystick").count(), 2);
        assert(!await page.locator(".dual-sticks").isVisible());
        assert.equal(await page.locator("#stop, #stop-label, .stop-bar").count(), 0);
        assert.equal(await page.getByRole("button", {name: /^停止(移动|动作)$/}).count(), 0);
        assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
        await page.locator("#speed-vx").fill("0.3");
        await page.locator("#speed-wz").fill("0.5");
        await page.locator(".direction-pad").scrollIntoViewIfNeeded();
        let left = await page.locator("#direction-w").boundingBox();
        const right = await page.locator("#direction-j").boundingBox();
        const touchPoint = (box, id) => ({id, x: box.x + box.width / 2, y: box.y + box.height / 2});
        const cdp = await context.newCDPSession(page);
        const touch = (type, points) => cdp.send("Input.dispatchTouchEvent", {type, touchPoints: points});
        await touch("touchStart", [touchPoint(left, 1), touchPoint(right, 2)]);
        await waitVelocity("vx", 0.3); await waitVelocity("wz", 0.5);
        assert(sent.some(r => r.op === "teleop" && r.args.vx > 0.2 && r.args.wz > 0.2));
        const releaseAt = sent.length;
        await touch("touchEnd", []);
        await waitVelocity("vx", 0); await waitVelocity("wz", 0);
        const release = sent.slice(releaseAt).filter(r => r.op === "teleop");
        assert(release.every(r => r.args.vx === 0.5 || r.args.vx === 0), "release must not add a client ramp");
        assert.equal(release.at(-1).args.vx, 0);
        await page.locator('[data-speed-mode="fast"]').click();
        left = await page.locator("#direction-w").boundingBox();
        await touch("touchStart", [touchPoint(left, 3)]);
        await waitVelocity("vx", 1.5);
        await page.locator('[data-speed-mode="slow"]').click();
        await waitVelocity("vx", 0.6);
        const reverseAt = sent.length;
        await touch("touchEnd", []);
        await page.locator('#direction-s').evaluate(button => button.scrollIntoView({block: "center"}));
        const back = await page.locator("#direction-s").boundingBox();
        await touch("touchStart", [touchPoint(back, 3)]);
        await waitVelocity("vx", -0.6);
        const reversal = sent.slice(reverseAt).filter(r => r.op === "teleop").map(r => r.args.vx);
        assert(reversal.every(v => [1, 0, -1].includes(v)), "reversal is smoothed by the service or policy");
        await page.keyboard.press("Space");
        await waitVelocity("vx", 0);
        await touch("touchEnd", []);
        assert(!sent.some(r => r.op === "stop"));
        assert(status.owns_control);
        await page.waitForFunction(() => !document.getElementById("direction-w").disabled);
        await page.locator('#direction-w').evaluate(button => button.scrollIntoView({block: "center"}));
        left = await page.locator("#direction-w").boundingBox();
        await touch("touchStart", [touchPoint(left, 4)]);
        await waitVelocity("vx", 0.6);
        status.fault = {source: "test", code: "offline_fault", latched: true};
        status.command_velocity = status.velocity = {vx: 0, vy: 0, wz: 0};
        emit();
        await waitVelocity("vx", 0);
        await touch("touchEnd", []);
        assert(await page.locator("#direction-w").isDisabled());
        const resumeAt = sent.length;
        delete status.fault; emit();
        // No previous finger gesture resumes when the fault indication disappears.
        await page.waitForTimeout(200);
        assert(!sent.slice(resumeAt).some(r => r.op === "teleop" && r.args.vx !== 0));
        assert.equal(status.velocity.vx, 0, "the previous gesture must not resume after a fault");
        assert(status.owns_control);
        await page.waitForFunction(() => !document.getElementById("direction-w").disabled);
        const originalConnections = connections;
        acknowledgementDelay = 2500;
        await touch("touchStart", [touchPoint(left, 5)]);
        await page.waitForTimeout(3000);
        assert.equal(connections, originalConnections);
        assert.equal(await page.locator("#connection").textContent(), "控制链路在线");
        assert.equal(Number((await page.locator("#command-velocity").textContent()).split(" / ")[0]), 0.6);
        await page.evaluate(() => {
            const until = performance.now() + 500;
            while (performance.now() < until) { /* Simulate a delayed browser refresh. */ }
            window.dispatchEvent(new Event("resize"));
        });
        await page.waitForTimeout(100);
        assert.equal(Number((await page.locator("#command-velocity").textContent()).split(" / ")[0]), 0.6);
        assert(!await page.locator("#message").textContent().then(text => text.includes("遥控刷新中断")));
        await touch("touchEnd", []);
        await page.waitForTimeout(350);
        assert.equal(Number((await page.locator("#command-velocity").textContent()).split(" / ")[0]), 0);
        assert.equal(sent.filter(r => r.op === "teleop").at(-1).args.vx, 0);
        acknowledgementDelay = 0;
        publish = false;
        await page.waitForTimeout(1400);
        assert.equal(connections, originalConnections);
        assert.equal(await page.locator("#connection").textContent(), "网络延迟，等待恢复");
        status.owns_control = false; status.owner = "";
        publish = true; emit();
        await page.waitForFunction(() => !document.getElementById("acquire").disabled);
        const disconnectedAt = sent.length;
        await socket.close();
        await page.waitForFunction(() => document.getElementById("connection").textContent === "控制链路在线");
        assert.equal(connections, originalConnections + 1);
        assert(!sent.slice(disconnectedAt).some(r => ["acquire", "teleop", "state", "interaction"].includes(r.op)),
            "automatic reconnect must not replay robot commands");
        await page.locator("#acquire").click();
        await page.waitForFunction(() => !document.getElementById("direction-w").disabled);
        if (output) {
            await fs.mkdir(output, {recursive: true});
            await page.screenshot({path: path.join(output, `${name}.png`), fullPage: true});
        }
        for (const viewport of [{width: 320, height: 844}, {width: 1200, height: 900}, {width: 844, height: 390}]) {
            await page.setViewportSize(viewport);
            await page.evaluate(() => scrollTo(0, 0));
            assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
            const box = await page.locator(".direction-pad").boundingBox();
            const footer = await page.locator(".command-bar").boundingBox();
            assert(box && box.width > 80);
            if (viewport.height === 390) assert(box.y + box.height <= footer.y, "landscape buttons must stay above status bar");
            if (output) await page.screenshot({path: path.join(output, `${name}-${viewport.width}.png`), fullPage: true});
        }
        await page.locator('button[data-input-mode="sticks"]').click();
        assert(!await page.locator('.direction-pad').isVisible());
        assert(!await page.locator('.speed-settings').isVisible());
        const move = await page.locator('[data-stick="move"]').boundingBox();
        const turn = await page.locator('[data-stick="turn"]').boundingBox();
        const footer = await page.locator('.command-bar').boundingBox();
        assert(move.y + move.height <= footer.y && turn.y + turn.height <= footer.y,
            'both landscape sticks must stay above status bar');
        assert(move.x + move.width < turn.x, 'left and right thumbs have separate controls');
        const moveTouch = {...touchPoint(move, 20), y: move.y + move.height * (0.5 - 0.34 * 0.53)};
        const turnTouch = {...touchPoint(turn, 21), x: turn.x + turn.width * (0.5 - 0.34 * 0.53)};
        acknowledgementDelay = 2500;
        const sticksAt = sent.length;
        await touch('touchStart', [moveTouch, turnTouch]);
        await waitVelocity('vx', 0.3); await waitVelocity('wz', 0.5);
        if (direct) {
            const first = sent.slice(sticksAt).find(r => r.op === 'teleop' && r.args.vx > 0);
            assert(Math.abs(first.args.vx - 0.5) < 0.015, 'stick input is normalized and not ramped in the webpage');
        }
        await page.waitForTimeout(2600);
        await waitVelocity('vx', 0.3); await waitVelocity('wz', 0.5);
        assert.equal(connections, originalConnections + 1, 'slow stick ACKs do not reconnect');
        if (output) await page.screenshot({path: path.join(output, `${name}-dual-sticks.png`), fullPage: true});
        await touch('touchEnd', [moveTouch]);
        await waitVelocity('vx', 0); await waitVelocity('wz', 0.5);
        await touch('touchEnd', []);
        await waitVelocity('wz', 0);
        acknowledgementDelay = 0;
        // Full left strafe; changing the view clears the held stick instead of replaying it.
        await touch('touchStart', [{...touchPoint(move, 22), x: move.x + move.width * 0.16}]);
        await waitVelocity('vy', 0.6);
        await page.locator('button[data-input-mode="buttons"]').click();
        await waitVelocity('vy', 0);
        await touch('touchEnd', []);
        assert(await page.locator('.direction-pad').isVisible());
        assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
        await page.evaluate(() => window.dispatchEvent(new Event("pagehide")));
        await page.waitForTimeout(100);
        assert(sent.some(r => r.op === "release"));
        assert.deepEqual(errors, []);
        console.log(`${name}: buttons and dual sticks, independent fingers, immediate policy targets, 2500 ms replies, layout, fault and reconnect passed`);
    } catch (error) {
        if (output) {
            await fs.mkdir(output, {recursive: true});
            await page.screenshot({path: path.join(output, `${name}-failure.png`), fullPage: true});
        }
        console.error('browser test state', await page.evaluate(() => ({
            scrollY, height: innerHeight, text: document.getElementById('command-velocity').textContent,
            motion: document.getElementById('motion-state').textContent,
            back: document.getElementById('direction-s').getBoundingClientRect().toJSON()
        })), errors);
        throw error;
    } finally {
        for (const timer of statusTimers) clearInterval(timer);
        await socket?.close();
        await context.close();
    }
}

async function checkPreviews(browser, app) {
    const page = await browser.newPage({viewport:{width:360,height:800}, isMobile:true, hasTouch:true,
        userAgent:app ? "Android SpaceMITOperatorApp" : "Android Chrome"});
    const sent = [], errors = [], fetched = [];
    page.on("pageerror", error => errors.push(error.message));
    const state = {policy:"poses", state:"POWER_OFF", environment:"real", online:true, owns_control:false,
        age_ms:0, rl_hz:50, request:{}, interaction:{}, velocity:{vx:0,vy:0,wz:0}};
    const robot = {...catalog, robot:"test_robot", policies:[
        {...catalog.policies[0], name:"poses", display_name:"定点动作", actions:[{key:"pose", display_name:"举手"},
            {key:"extend", display_name:"右臂前伸"}, {key:"other", display_name:"其他"}]},
        {...catalog.policies[0], name:"no_clips", actions:[{key:"pose", display_name:"举手"}]},
        {...catalog.policies[0], name:"greeting", actions:[{key:"wave", display_name:"挥手"}]}
    ]};
    const files = new Map();
    function movie(color) {
        const bytes = require("node:child_process").execFileSync("ffmpeg", ["-v","error","-f","lavfi",
            "-i","color=c="+color+":s=96x96:d=1","-an","-c:v","libx264","-pix_fmt","yuv420p",
            "-movflags","frag_keyframe+empty_moov","-f","mp4","pipe:1"]);
        const sha256 = require("node:crypto").createHash("sha256").update(bytes).digest("hex");
        files.set(sha256, bytes);
        return {sha256,bytes:bytes.length,source:"reference"};
    }
    const shared = movie("blue");
    const actions = {"poses.pose":shared, "poses.extend":movie("green"), "greeting.wave":shared};
    let manifestRobot = "another_robot", manifestReads = 0;
    await page.route("**/action-previews/manifest.json", route => {
        manifestReads++;
        return route.fulfill({json:{robot:manifestRobot, version:1, actions}});
    });
    await page.route("**/action-previews/clips/*.mp4", route => {
        const hash = path.basename(route.request().url(), ".mp4");
        fetched.push(hash);
        return route.fulfill({body:files.get(hash), contentType:"video/mp4"});
    });
    let emit, sendCatalog;
    await page.routeWebSocket("**/api/v1/ws", ws => {
        emit = () => ws.send(JSON.stringify({v:1, event:"status", data:state}));
        sendCatalog = () => ws.send(JSON.stringify({v:1, event:"catalog", data:robot}));
        ws.onMessage(raw => {
            const request = JSON.parse(raw);
            sent.push(request.op === "client_event" ? request.args.event : request.op);
            if (request.op === "hello") {
                ws.send(JSON.stringify({v:1, id:request.id, ok:true, data:{catalog:robot, status:state}}));
                emit();
            }
        });
    });
    const ticker = setInterval(() => emit?.(), 250);
    try {
        await page.goto(`http://127.0.0.1:${server.address().port}/#token=hotspot`);
        const preview = page.locator("#preview-action");
        const dialog = page.locator("#action-preview");
        async function show(title) {
            await preview.tap();
            await dialog.waitFor({state:"visible", timeout:3000});
            assert.equal(await page.locator("#action-preview-title").textContent(), title);
            assert.equal(await dialog.evaluate(el => getComputedStyle(el, "::backdrop").backdropFilter), "blur(5px)");
            assert(await dialog.locator("video").evaluate(v => v.muted && v.loop && v.playsInline && !v.controls));
            await page.waitForFunction(() => document.querySelector("#action-preview video").currentTime > 0,
                null, {timeout:4000});
        }
        await page.waitForFunction(() => authenticated);
        assert.equal(manifestReads, 0);
        assert(!await preview.isVisible());
        Object.assign(robot, {action_previews:true, environment:"unknown"});
        sendCatalog();
        await page.waitForFunction(() => catalog.environment === "unknown");
        assert.equal(manifestReads, 0);
        robot.environment = "real";
        const wrong = page.waitForResponse("**/action-previews/manifest.json");
        sendCatalog();
        await (await wrong).finished();
        await page.evaluate(() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve))));
        assert(!await preview.isVisible());
        assert.equal(fetched.length, 0);
        manifestRobot = robot.robot;
        sendCatalog();
        await preview.waitFor({state:"visible"});
        assert(!await page.locator("#pair").isVisible());
        assert(await page.locator("#start-action").isDisabled());
        assert.equal(await page.locator("#start-action").textContent(), "实机播放");
        await show("举手");
        assert.equal(await page.locator("#action-preview-source").textContent(), "定点动作 · 运动学预览");
        // The fixture is one second long. It must wrap without another tap.
        await page.waitForFunction(() => {
            const v = document.querySelector("#action-preview video");
            const previous = v.lastTime;
            v.lastTime = v.currentTime;
            return previous > v.currentTime && !v.paused;
        }, null, {timeout:3000});
        await page.touchscreen.tap(10, 10);
        await dialog.waitFor({state:"hidden"});
        await page.locator("#action").selectOption("extend");
        await show("右臂前伸");
        await page.locator("#close-action-preview").tap();
        assert.equal(await page.locator("#action").inputValue(), "extend");
        await page.locator("#action").selectOption("other");
        assert(await preview.isDisabled());
        state.policy = "no_clips";
        emit();
        await preview.waitFor({state:"hidden"});
        assert.equal(await page.locator("#start-action").textContent(), "播放");
        state.policy = "greeting";
        state.state = "RL";
        state.owns_control = true;
        emit();
        await page.waitForFunction(() => document.getElementById("action").value === "wave" &&
            !document.getElementById("start-action").disabled);
        await show("挥手");
        await page.keyboard.press("w");
        state.interaction.phase = "PLAYING";
        emit();
        await dialog.waitFor({state:"hidden"});
        assert(await preview.isDisabled());
        assert.equal(fetched.length, 2);
        assert(sent.every(op => ["hello", "renew"].includes(op)), JSON.stringify(sent));
        state.state = "POWER_OFF";
        state.owns_control = false;
        state.interaction.phase = "IDLE";
        await page.reload();
        await show("挥手");
        assert.equal(fetched.length, 2);
        actions["greeting.wave"] = movie("red");
        await page.reload();
        await show("挥手");
        assert.equal(fetched.length, 3);
        assert.equal(fetched[2], actions["greeting.wave"].sha256);
        assert(await page.evaluate(() => window.closeActionPreview()));
        assert(!await dialog.isVisible());
        // Machines with a standalone action menu have no active policy.
        Object.assign(state, {policy:"", environment:"sim", trajectory_enabled:true});
        Object.assign(robot, {environment:"sim", trajectory_enabled:true, policies:[], actions:[{key:"wave", display_name:"问好"}]});
        actions.wave = shared;
        await page.reload();
        await show("问好");
        assert.equal(await page.locator("#start-action").textContent(), "播放");
        assert.equal(await page.locator("#action-preview-source").textContent(), "运动学预览");
        assert.equal(fetched.length, 3);
        assert(await page.evaluate(() => window.closeActionPreview()));
        // Reloading the page also triggers the standard release-on-hide handlers.
        assert(sent.every(op => ["hello", "renew", "release", "pagehide", "page_hidden"].includes(op)), JSON.stringify(sent));
        assert.deepEqual(errors, []);
        assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
        console.log((app ? "App" : "Mobile") + ": preview playback, modal, dedup, incremental cache, no command passed");
    } finally { clearInterval(ticker); await page.close(); }
}

async function main() {
    await new Promise(resolve => server.listen(0, "127.0.0.1", resolve));
    const browser = await chromium.launch({headless: true, executablePath: process.env.OPERATOR_BROWSER});
    try {
        await checkPreviews(browser, false);
        await checkPreviews(browser, true);
        await exercise(browser, "mobile_web", 390, false);
        await exercise(browser, "android_webview_page", 360, true);
        await exercise(browser, "mobile_web_policy_smoothing", 390, false, true);
        await exercise(browser, "android_webview_policy_smoothing", 360, true, true);
    } finally { await browser.close(); }
}
main().catch(error => { console.error(error); process.exitCode = 1; }).finally(() => server.close());
