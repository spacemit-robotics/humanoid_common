"use strict";
(() => {
// A profile is an ordered list of manually triggered steps. Correlate the
// controller's status with this click; never retry motion after a voice error.
const normalize = s => String(s || "").normalize("NFKC").toLowerCase().replace(/\s+/gu, "").replace(/[。.!！?？]+$/u, "");
function matchStep(steps, text) {
    const command = normalize(text);
    if (!command) return null;
    const matches = steps.filter(step => (step.aliases || []).some(alias => normalize(alias) === command));
    return matches.length === 1 ? matches[0] : null;
}
function mount(get, createButton, submit, narrate, retryTicket) {
    const panel = get("booth-scenes"), group = get("booth-actions"), note = get("booth-status");
    let generation = 0;
    let profile, buttons = [], active, visible, ready, result, retrySequence;
    function refresh() { for (const b of [...buttons, get("booth-send"), get("booth-record")]) b.disabled = !visible || !ready || !!active; }
    function finish(run, message) {
        if (run !== active) return;
        clearTimeout(run.timer);
        active = null;
        note.textContent = message;
        refresh();
    }
    function retryable(run, error) {
        if (run !== active) return;
        retrySequence = run.sequence; get("booth-retry").hidden = false;
        finish(run, "动作已确认，讲解未发送：" + error.message);
    }
    get("booth-retry").onclick = async () => {
        if (active || !visible || !retryTicket || retrySequence !== result?.sequence) return;
        const run = active = {sequence:retrySequence, speaking:true};
        get("booth-retry").hidden = true;
        refresh();
        try {
            const ticket = await retryTicket(run.sequence);
            if (run !== active) return;
            await narrate(ticket);
            finish(run, "讲解已发送。");
        } catch (e) { retryable(run, e); }
    };
    async function confirm() {
        const run = active;
        if (!run || !run.sequence || run.speaking || !Number.isInteger(result?.sequence) || result.sequence < run.sequence) return;
        if (result.sequence !== run.sequence || ["rejected","expired","cancelled","failed"].includes(result.phase))
            return finish(run, "动作未确认，未发送讲解。");
        if (result.phase !== "completed") return;
        if (!run.ticket) return finish(run, "动作已确认。");
        run.speaking = true; clearTimeout(run.timer);
        try {
            await narrate(run.ticket);
            finish(run, "动作已确认，讲解已发送。");
        } catch (e) { retryable(run, e); }
    }
    async function start(step) {
        if (active || !visible || !ready) return;
        retrySequence = null; get("booth-retry").hidden = true;
        const run = active = {};
        run.timer = setTimeout(() => finish(run, run.speaking ? "动作已确认，讲解结果未知。" : "未收到动作确认。"), 20000);
        note.textContent = "等待控制器确认：" + step.label;
        refresh();
        try {
            const reply = await submit(step);
            if (run !== active) return;
            if (!reply?.data?.request?.sequence) return finish(run, "动作未受理，未发送讲解。");
            run.sequence = reply.data.request.sequence;
            run.ticket = reply.data.booth_ticket;
            confirm();
        } catch (e) { finish(run, "动作未受理：" + e.message); }
    }
    function grant() { return visible && ready && !active ? generation : null; }
    function route(text, expected = grant()) {
        if (expected === null || grant() !== expected) return false;
        const step = matchStep(profile?.steps || [], text);
        if (!step) { note.textContent = "未匹配到唯一的展台口令，未执行动作。"; return false; }
        start(step); return true;
    }
    get("booth-send").onclick = () => route(get("booth-command").value);
    return {grant, route, update(next, allowed, canStart, request) {
        if (profile !== next || (visible && !allowed) || (ready && !canStart)) generation++;
        if (profile !== next) {
            if (active) finish(active, "展台目录已更换。");
            profile = next;
            buttons = (next?.steps || []).map((step, index) => {
                const b = createButton(); b.type = "button"; b.textContent = (index + 1) + ". " + step.label;
                b.onclick = () => start(step); return b;
            });
            group.replaceChildren(...buttons);
            get("booth-title").textContent = next?.title || "";
        }
        visible = allowed && !!buttons.length; ready = canStart; result = request;
        if (!visible || request?.sequence !== retrySequence || request?.phase !== "completed") {
            retrySequence = null; get("booth-retry").hidden = true;
        }
        panel.hidden = !visible;
        if (!visible && active) finish(active, "已退出展台控制。");
        refresh(); confirm();
    }};
}
if (typeof module !== "undefined" && module.exports) module.exports = {mount, matchStep};
else window.OperatorBooth = {mount, matchStep};
})();
