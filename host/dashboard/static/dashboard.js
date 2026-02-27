/**
 * Dual Motor Controller Dashboard
 *
 * WebSocket client with uPlot charting, per-motor ring-buffer telemetry,
 * sync mode controls, and reconnection with exponential back-off.
 */

"use strict";

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

const RING_SIZE     = 6000;   // 2 min @ 50 Hz
const RECONNECT_MS  = [1000, 2000, 4000, 8000, 15000];
const ENCODER_CPR   = 2231;

// Chart IDs per motor + sync
const M1_CHART_IDS = ["chart-m1-speed", "chart-m1-position", "chart-m1-pwm", "chart-m1-error"];
const M2_CHART_IDS = ["chart-m2-speed", "chart-m2-position", "chart-m2-pwm", "chart-m2-error"];
const SYNC_CHART_ID = "chart-sync";

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

let ws          = null;
let reconnIdx   = 0;
let reconnTimer = null;
let connected   = false;
let recording   = false;
let streaming   = false;
let charts      = {};   // id -> { plot, el }
let rafPending  = false;

// Per-motor ring buffers
function makeRing() {
    return {
        time:     new Float64Array(RING_SIZE),
        speed:    new Float64Array(RING_SIZE),
        target:   new Float64Array(RING_SIZE),
        position: new Float64Array(RING_SIZE),
        pwm:      new Float64Array(RING_SIZE),
        error:    new Float64Array(RING_SIZE),
        len:      0,
    };
}

const rings = [makeRing(), makeRing()]; // index 0 = motor 1, index 1 = motor 2

// Sync ring buffer
const syncRing = {
    time:    new Float64Array(RING_SIZE),
    m1:      new Float64Array(RING_SIZE),
    m2:      new Float64Array(RING_SIZE),
    error:   new Float64Array(RING_SIZE),
    len:     0,
};

// ---------------------------------------------------------------------------
// DOM references
// ---------------------------------------------------------------------------

const $  = (sel) => document.querySelector(sel);
const $$ = (sel) => document.querySelectorAll(sel);

const dom = {
    statusDot:     $("#status-dot"),
    statusText:    $("#status-text"),
    logBar:        $("#log-bar"),
    portSelect:    $("#port-select"),
    baudInput:     $("#baud-input"),
    btnConnect:    $("#btn-connect"),
    btnDisconnect: $("#btn-disconnect"),
    btnRefresh:    $("#btn-refresh-ports"),
    btnRecord:     $("#btn-record"),
    btnStream:     $("#btn-stream"),
    motorSelect:   $("#motor-select"),
    modeSelect:    $("#mode-select"),
    targetInput:   $("#target-input"),
    btnStart:      $("#btn-start"),
    btnStop:       $("#btn-stop"),
    gainKp:        $("#gain-kp"),
    gainKi:        $("#gain-ki"),
    gainKd:        $("#gain-kd"),
    btnApplyGains: $("#btn-apply-gains"),
    btnAutotune:   $("#btn-autotune"),
    // Sync controls
    syncModeSelect:  $("#sync-mode-select"),
    syncTargetInput: $("#sync-target-input"),
    syncRatioInput:  $("#sync-ratio-input"),
    syncRatioGroup:  $("#sync-ratio-group"),
    btnSyncStart:    $("#btn-sync-start"),
    btnSyncStop:     $("#btn-sync-stop"),
    recBadge:      $("#recording-badge"),
    recSamples:    $("#rec-samples"),
    unitSelect:    $("#unit-select"),
    speedUnitLabel:    $("#speed-unit-label"),
    positionUnitLabel: $("#position-unit-label"),
};

// ---------------------------------------------------------------------------
// Logging
// ---------------------------------------------------------------------------

function log(msg) {
    dom.logBar.textContent = msg;
    console.log("[dashboard]", msg);
}

// ---------------------------------------------------------------------------
// REST helpers
// ---------------------------------------------------------------------------

async function api(method, path, body) {
    const opts = {
        method,
        headers: { "Content-Type": "application/json" },
    };
    if (body !== undefined) {
        opts.body = JSON.stringify(body);
    }
    const res = await fetch(path, opts);
    return res.json();
}

// ---------------------------------------------------------------------------
// Serial port list
// ---------------------------------------------------------------------------

async function refreshPorts() {
    try {
        const data = await api("GET", "/api/ports");
        const sel  = dom.portSelect;
        const cur  = sel.value;
        sel.innerHTML = '<option value="">-- select --</option>';
        (data.ports || []).forEach((p) => {
            const opt  = document.createElement("option");
            opt.value  = p.device;
            opt.text   = p.device + (p.description ? " (" + p.description + ")" : "");
            sel.appendChild(opt);
        });
        if (cur) sel.value = cur;
        log("Ports refreshed: " + (data.ports || []).length + " found");
    } catch (e) {
        log("Failed to list ports: " + e.message);
    }
}

// ---------------------------------------------------------------------------
// Connect / disconnect
// ---------------------------------------------------------------------------

async function doConnect() {
    const port = dom.portSelect.value;
    const baud = parseInt(dom.baudInput.value, 10) || 115200;
    if (!port) {
        log("Select a serial port first");
        return;
    }
    try {
        const data = await api("POST", "/api/connect", { port, baud });
        if (data.ok) {
            log("Connected to " + port + " @ " + baud);
            setConnected(true);
            openWebSocket();
        } else {
            log("Connect failed: " + (data.error || "unknown"));
        }
    } catch (e) {
        log("Connect error: " + e.message);
    }
}

async function doDisconnect() {
    closeWebSocket();
    try {
        await api("POST", "/api/disconnect");
    } catch (_) {}
    setConnected(false);
    log("Disconnected");
}

function setConnected(flag) {
    connected = flag;
    dom.statusDot.classList.toggle("connected", flag);
    dom.statusDot.classList.remove("connecting");
    dom.statusText.textContent = flag ? "Connected" : "Disconnected";
    dom.btnConnect.disabled    = flag;
    dom.btnDisconnect.disabled = !flag;
    dom.btnStart.disabled      = !flag;
    dom.btnStop.disabled       = !flag;
    dom.btnRecord.disabled     = !flag;
    dom.btnStream.disabled     = !flag;
    dom.btnApplyGains.disabled = !flag;
    dom.btnAutotune.disabled   = !flag;
    dom.btnSyncStart.disabled  = !flag;
    dom.btnSyncStop.disabled   = !flag;
}

// ---------------------------------------------------------------------------
// WebSocket
// ---------------------------------------------------------------------------

function wsUrl() {
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    return proto + "//" + location.host + "/ws";
}

function openWebSocket() {
    closeWebSocket();
    reconnIdx = 0;

    dom.statusDot.classList.add("connecting");
    dom.statusText.textContent = "Connecting WS...";

    ws = new WebSocket(wsUrl());

    ws.onopen = () => {
        reconnIdx = 0;
        dom.statusDot.classList.remove("connecting");
        dom.statusDot.classList.add("connected");
        dom.statusText.textContent = "Connected";
        log("WebSocket connected");
    };

    ws.onmessage = (evt) => {
        try {
            const frame = JSON.parse(evt.data);
            onFrame(frame);
        } catch (_) {}
    };

    ws.onclose = () => {
        ws = null;
        if (connected) {
            scheduleReconnect();
        }
    };

    ws.onerror = () => {};
}

function closeWebSocket() {
    if (reconnTimer) {
        clearTimeout(reconnTimer);
        reconnTimer = null;
    }
    if (ws) {
        ws.onclose = null;
        ws.close();
        ws = null;
    }
}

function scheduleReconnect() {
    const delay = RECONNECT_MS[Math.min(reconnIdx, RECONNECT_MS.length - 1)];
    reconnIdx++;
    dom.statusDot.classList.remove("connected");
    dom.statusDot.classList.add("connecting");
    dom.statusText.textContent = "Reconnecting in " + (delay / 1000) + "s...";
    log("WebSocket closed, reconnecting in " + delay + " ms");
    reconnTimer = setTimeout(openWebSocket, delay);
}

function wsSend(obj) {
    if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify(obj));
    }
}

// ---------------------------------------------------------------------------
// Telemetry frame handling
// ---------------------------------------------------------------------------

function onFrame(frame) {
    if (frame.type === "tel") {
        const idx = (frame.motor_id || 1) - 1;
        if (idx === 0 || idx === 1) {
            pushMotorSample(rings[idx], frame);
            scheduleRender();
        }
    } else if (frame.type === "syn") {
        pushSyncSample(frame);
        scheduleRender();
    } else if (frame.type === "gains") {
        onGainsFrame(frame);
    } else if (frame.type === "status") {
        onStatusFrame(frame);
    } else if (frame.type === "ok" || frame.type === "error") {
        log(frame.message);
    }
}

function pushMotorSample(ring, f) {
    const i = ring.len < RING_SIZE ? ring.len : RING_SIZE - 1;

    if (ring.len >= RING_SIZE) {
        ring.time.copyWithin(0, 1);
        ring.speed.copyWithin(0, 1);
        ring.target.copyWithin(0, 1);
        ring.position.copyWithin(0, 1);
        ring.pwm.copyWithin(0, 1);
        ring.error.copyWithin(0, 1);
    }

    ring.time[i]     = f.timestamp_ms / 1000;
    ring.speed[i]    = f.speed_cps;
    ring.target[i]   = f.target;
    ring.position[i] = f.count;
    ring.pwm[i]      = f.pwm;
    ring.error[i]    = f.error;

    if (ring.len < RING_SIZE) ring.len++;
}

function pushSyncSample(f) {
    const i = syncRing.len < RING_SIZE ? syncRing.len : RING_SIZE - 1;

    if (syncRing.len >= RING_SIZE) {
        syncRing.time.copyWithin(0, 1);
        syncRing.m1.copyWithin(0, 1);
        syncRing.m2.copyWithin(0, 1);
        syncRing.error.copyWithin(0, 1);
    }

    syncRing.time[i]  = f.timestamp_ms / 1000;
    syncRing.m1[i]    = f.m1_actual;
    syncRing.m2[i]    = f.m2_actual;
    syncRing.error[i] = f.error;

    if (syncRing.len < RING_SIZE) syncRing.len++;
}

function onGainsFrame(f) {
    if (f.speed_kp !== undefined) {
        dom.gainKp.value = Math.round(f.speed_kp * 1000);
        dom.gainKi.value = Math.round((f.ki || 0) * 1000);
        dom.gainKd.value = Math.round((f.kd || 0) * 1000);
    } else if (f.pos_kp !== undefined) {
        dom.gainKp.value = Math.round(f.pos_kp * 1000);
        dom.gainKi.value = Math.round((f.ki || 0) * 1000);
        dom.gainKd.value = Math.round((f.kd || 0) * 1000);
    }
    log("Gains updated from firmware");
}

function onStatusFrame(f) {
    log("M" + (f.motor_id || "?") + " Status: mode=" + f.mode +
        " speed_target=" + f.speed_target +
        " pos_target=" + f.pos_target + " fault=" + f.fault);
}

// ---------------------------------------------------------------------------
// Chart rendering
// ---------------------------------------------------------------------------

function scheduleRender() {
    if (!rafPending) {
        rafPending = true;
        requestAnimationFrame(renderCharts);
    }
}

function renderCharts() {
    rafPending = false;
    const unit = dom.unitSelect.value;

    // Render each motor's charts
    for (let m = 0; m < 2; m++) {
        const ring = rings[m];
        const prefix = m === 0 ? "chart-m1" : "chart-m2";
        const n = ring.len;
        if (n === 0) continue;

        const time = ring.time.subarray(0, n);

        // Speed chart
        if (unit === "rpm") {
            const spd = new Float64Array(n);
            const tgt = new Float64Array(n);
            const factor = 60 / ENCODER_CPR;
            for (let i = 0; i < n; i++) {
                spd[i] = ring.speed[i] * factor;
                tgt[i] = ring.target[i] * factor;
            }
            updateChart(prefix + "-speed", [time, spd, tgt]);
        } else {
            updateChart(prefix + "-speed", [time, ring.speed.subarray(0, n),
                                                  ring.target.subarray(0, n)]);
        }

        // Position chart
        if (unit === "degrees") {
            const pos = new Float64Array(n);
            const factor = 360 / ENCODER_CPR;
            for (let i = 0; i < n; i++) {
                pos[i] = ring.position[i] * factor;
            }
            updateChart(prefix + "-position", [time, pos]);
        } else {
            updateChart(prefix + "-position", [time, ring.position.subarray(0, n)]);
        }

        updateChart(prefix + "-pwm",   [time, ring.pwm.subarray(0, n)]);
        updateChart(prefix + "-error", [time, ring.error.subarray(0, n)]);
    }

    // Sync chart
    if (syncRing.len > 0) {
        const n = syncRing.len;
        const time = syncRing.time.subarray(0, n);
        updateChart(SYNC_CHART_ID, [
            time,
            syncRing.m1.subarray(0, n),
            syncRing.m2.subarray(0, n),
            syncRing.error.subarray(0, n),
        ]);
    }
}

function updateChart(id, data) {
    const c = charts[id];
    if (!c) return;
    const plain = data.map((arr) => Array.from(arr));
    c.plot.setData(plain);
}

function createCharts() {
    const baseOpts = (containerId, seriesDefs) => {
        const el = document.getElementById(containerId);
        return {
            width:  el.clientWidth,
            height: el.clientHeight || 160,
            cursor: { show: true, drag: { x: true, y: false } },
            scales: { x: { time: false } },
            axes: [
                {
                    stroke: "#5c6478",
                    grid: { stroke: "rgba(46,51,72,0.6)", width: 1 },
                    ticks: { stroke: "rgba(46,51,72,0.6)", width: 1 },
                    font: "10px -apple-system, sans-serif",
                },
                {
                    stroke: "#5c6478",
                    grid: { stroke: "rgba(46,51,72,0.6)", width: 1 },
                    ticks: { stroke: "rgba(46,51,72,0.6)", width: 1 },
                    font: "10px -apple-system, sans-serif",
                },
            ],
            series: [
                { label: "Time (s)" },
                ...seriesDefs,
            ],
        };
    };

    // Motor 1 charts
    charts["chart-m1-speed"] = makePlot("chart-m1-speed", baseOpts("chart-m1-speed", [
        { label: "Actual", stroke: "rgb(79,125,247)", width: 1.5 },
        { label: "Target", stroke: "rgba(79,125,247,0.4)", width: 1, dash: [4, 4] },
    ]), 3);

    charts["chart-m1-position"] = makePlot("chart-m1-position", baseOpts("chart-m1-position", [
        { label: "Count", stroke: "rgb(52,211,153)", width: 1.5 },
    ]), 2);

    charts["chart-m1-pwm"] = makePlot("chart-m1-pwm", baseOpts("chart-m1-pwm", [
        { label: "PWM", stroke: "rgb(251,191,36)", width: 1.5 },
    ]), 2);

    charts["chart-m1-error"] = makePlot("chart-m1-error", baseOpts("chart-m1-error", [
        { label: "Error", stroke: "rgb(248,113,113)", width: 1.5 },
    ]), 2);

    // Motor 2 charts
    charts["chart-m2-speed"] = makePlot("chart-m2-speed", baseOpts("chart-m2-speed", [
        { label: "Actual", stroke: "rgb(139,92,246)", width: 1.5 },
        { label: "Target", stroke: "rgba(139,92,246,0.4)", width: 1, dash: [4, 4] },
    ]), 3);

    charts["chart-m2-position"] = makePlot("chart-m2-position", baseOpts("chart-m2-position", [
        { label: "Count", stroke: "rgb(45,212,191)", width: 1.5 },
    ]), 2);

    charts["chart-m2-pwm"] = makePlot("chart-m2-pwm", baseOpts("chart-m2-pwm", [
        { label: "PWM", stroke: "rgb(253,186,116)", width: 1.5 },
    ]), 2);

    charts["chart-m2-error"] = makePlot("chart-m2-error", baseOpts("chart-m2-error", [
        { label: "Error", stroke: "rgb(252,165,165)", width: 1.5 },
    ]), 2);

    // Sync chart
    charts[SYNC_CHART_ID] = makePlot(SYNC_CHART_ID, baseOpts(SYNC_CHART_ID, [
        { label: "M1", stroke: "rgb(79,125,247)", width: 1.5 },
        { label: "M2", stroke: "rgb(139,92,246)", width: 1.5 },
        { label: "Sync Err", stroke: "rgb(248,113,113)", width: 1.5, dash: [3, 3] },
    ]), 4);
}

function makePlot(containerId, opts, numSeries) {
    const el = document.getElementById(containerId);
    const emptyData = [];
    for (let i = 0; i < numSeries; i++) emptyData.push([]);
    const plot = new uPlot(opts, emptyData, el);
    return { plot, el };
}

function resizeCharts() {
    Object.values(charts).forEach(({ plot, el }) => {
        const w = el.clientWidth;
        const h = el.clientHeight || 160;
        plot.setSize({ width: w, height: h });
    });
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

async function sendCommand(cmd) {
    try {
        const data = await api("POST", "/api/command", { command: cmd });
        if (data.ok) {
            log("Sent: " + cmd);
        } else {
            log("Command failed: " + (data.error || ""));
        }
    } catch (e) {
        log("Command error: " + e.message);
    }
}

function getMotorId() {
    return dom.motorSelect.value;
}

function doStart() {
    const mid  = getMotorId();
    const mode = dom.modeSelect.value;
    const raw  = parseFloat(dom.targetInput.value) || 0;
    const unit = dom.unitSelect.value;
    if (mode === "speed") {
        const cps = unit === "rpm" ? Math.round(raw * ENCODER_CPR / 60) : Math.round(raw);
        sendCommand("CTRL " + mid + " SPEED " + cps);
    } else {
        const counts = unit === "degrees" ? Math.round(raw * ENCODER_CPR / 360) : Math.round(raw);
        sendCommand("CTRL " + mid + " POSITION " + counts);
    }
}

function doStop() {
    const mid = getMotorId();
    sendCommand("CTRL " + mid + " STOP");
}

function doApplyGains() {
    const mid  = getMotorId();
    const mode = dom.modeSelect.value;
    const kp   = parseInt(dom.gainKp.value, 10) || 0;
    const ki   = parseInt(dom.gainKi.value, 10) || 0;
    const kd   = parseInt(dom.gainKd.value, 10) || 0;
    if (mode === "speed") {
        sendCommand("CTRL " + mid + " GAINS SPEED " + kp + " " + ki + " " + kd);
    } else {
        sendCommand("CTRL " + mid + " GAINS POSITION " + kp + " " + ki + " " + kd);
    }
}

function doAutotune() {
    const mid  = getMotorId();
    const mode = dom.modeSelect.value;
    if (mode === "speed") {
        sendCommand("AUTOTUNE " + mid + " SPEED");
    } else {
        log("Autotune is only supported for speed mode");
    }
}

// ---------------------------------------------------------------------------
// Sync commands
// ---------------------------------------------------------------------------

function onSyncModeChange() {
    const mode = dom.syncModeSelect.value;
    dom.syncRatioGroup.style.display = mode === "ratio" ? "flex" : "none";
}

function doSyncStart() {
    const mode   = dom.syncModeSelect.value;
    const target = parseInt(dom.syncTargetInput.value, 10) || 0;
    if (mode === "speed") {
        sendCommand("SYNC SPEED " + target);
    } else if (mode === "position") {
        sendCommand("SYNC POSITION " + target);
    } else if (mode === "ratio") {
        const ratio = parseFloat(dom.syncRatioInput.value) || 1.0;
        sendCommand("SYNC RATIO " + ratio + " " + target);
    }
}

function doSyncStop() {
    sendCommand("SYNC STOP");
}

// ---------------------------------------------------------------------------
// Recording / streaming
// ---------------------------------------------------------------------------

async function toggleRecord() {
    if (!recording) {
        try {
            const data = await api("POST", "/api/record/start", { label: "" });
            if (data.ok) {
                recording = true;
                dom.btnRecord.textContent = "Stop Recording";
                dom.btnRecord.classList.remove("btn-outline");
                dom.btnRecord.classList.add("btn-danger");
                dom.recBadge.classList.add("active");
                log("Recording started: " + data.filename);
            }
        } catch (e) {
            log("Record start error: " + e.message);
        }
    } else {
        try {
            const data = await api("POST", "/api/record/stop");
            recording = false;
            dom.btnRecord.textContent = "Start Recording";
            dom.btnRecord.classList.remove("btn-danger");
            dom.btnRecord.classList.add("btn-outline");
            dom.recBadge.classList.remove("active");
            log("Recording stopped: " + (data.filename || "") + " (" + (data.samples || 0) + " samples)");
        } catch (e) {
            log("Record stop error: " + e.message);
        }
    }
}

// ---------------------------------------------------------------------------
// Unit helpers
// ---------------------------------------------------------------------------

function onModeChange() {
    const mode = dom.modeSelect.value;
    const sel  = dom.unitSelect;
    sel.innerHTML = "";
    if (mode === "speed") {
        sel.add(new Option("counts/s", "cps"));
        sel.add(new Option("RPM", "rpm"));
    } else {
        sel.add(new Option("counts", "counts"));
        sel.add(new Option("degrees", "degrees"));
    }
    onUnitChange();
}

function onUnitChange() {
    const unit = dom.unitSelect.value;
    if (unit === "rpm") {
        dom.speedUnitLabel.textContent = "RPM";
    } else if (unit === "cps") {
        dom.speedUnitLabel.textContent = "counts/s";
    }
    if (unit === "degrees") {
        dom.positionUnitLabel.textContent = "degrees";
    } else if (unit === "counts") {
        dom.positionUnitLabel.textContent = "counts";
    }
    if (rings[0].len > 0 || rings[1].len > 0) scheduleRender();
}

function toggleStream() {
    if (!streaming) {
        sendCommand("STREAM START 20");
        streaming = true;
        dom.btnStream.textContent = "Stop Stream";
        dom.btnStream.classList.remove("btn-outline");
        dom.btnStream.classList.add("btn-danger");
    } else {
        sendCommand("STREAM STOP");
        streaming = false;
        dom.btnStream.textContent = "Start Stream";
        dom.btnStream.classList.remove("btn-danger");
        dom.btnStream.classList.add("btn-outline");
    }
}

// ---------------------------------------------------------------------------
// Periodic status poll
// ---------------------------------------------------------------------------

async function pollStatus() {
    try {
        const data = await api("GET", "/api/status");
        if (data.recording) {
            dom.recSamples.textContent = data.recording_samples || 0;
        }
        if (data.connected && !connected) {
            setConnected(true);
            if (!ws) openWebSocket();
        }
    } catch (_) {}
}

// ---------------------------------------------------------------------------
// Initialisation
// ---------------------------------------------------------------------------

function init() {
    createCharts();
    window.addEventListener("resize", debounce(resizeCharts, 200));

    // Event listeners
    dom.btnRefresh.addEventListener("click", refreshPorts);
    dom.btnConnect.addEventListener("click", doConnect);
    dom.btnDisconnect.addEventListener("click", doDisconnect);
    dom.btnStart.addEventListener("click", doStart);
    dom.btnStop.addEventListener("click", doStop);
    dom.btnApplyGains.addEventListener("click", doApplyGains);
    dom.btnAutotune.addEventListener("click", doAutotune);
    dom.btnRecord.addEventListener("click", toggleRecord);
    dom.btnStream.addEventListener("click", toggleStream);
    dom.modeSelect.addEventListener("change", onModeChange);
    dom.unitSelect.addEventListener("change", onUnitChange);

    // Sync controls
    dom.syncModeSelect.addEventListener("change", onSyncModeChange);
    dom.btnSyncStart.addEventListener("click", doSyncStart);
    dom.btnSyncStop.addEventListener("click", doSyncStop);
    onSyncModeChange();

    onModeChange();
    refreshPorts();
    pollStatus();
    setInterval(pollStatus, 3000);

    log("Dashboard ready");
}

// ---------------------------------------------------------------------------
// Utilities
// ---------------------------------------------------------------------------

function debounce(fn, ms) {
    let timer;
    return function (...args) {
        clearTimeout(timer);
        timer = setTimeout(() => fn.apply(this, args), ms);
    };
}

// ---------------------------------------------------------------------------
// Boot
// ---------------------------------------------------------------------------

document.addEventListener("DOMContentLoaded", init);
