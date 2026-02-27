/**
 * Speed-Position Controller Dashboard
 *
 * WebSocket client with uPlot charting, ring-buffer telemetry storage,
 * and reconnection with exponential back-off.
 */

"use strict";

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

const RING_SIZE     = 6000;   // 2 min @ 50 Hz
const RECONNECT_MS  = [1000, 2000, 4000, 8000, 15000]; // exponential back-off
const CHART_IDS     = ["chart-speed", "chart-position", "chart-pwm", "chart-error"];
const ENCODER_CPR   = 2231;  // measured: 4x quadrature decoding

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

let ws          = null;
let reconnIdx   = 0;
let reconnTimer = null;
let connected   = false;
let recording   = false;
let streaming   = false;
let charts      = {};   // id -> { plot, data }
let ringLen     = 0;    // current valid length inside ring buffers
let rafPending  = false;

// Ring buffers: one time array + one value array per chart
const ring = {
    time:     new Float64Array(RING_SIZE),
    speed:    new Float64Array(RING_SIZE),
    target:   new Float64Array(RING_SIZE),
    position: new Float64Array(RING_SIZE),
    pwm:      new Float64Array(RING_SIZE),
    error:    new Float64Array(RING_SIZE),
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
    modeSelect:    $("#mode-select"),
    targetInput:   $("#target-input"),
    btnStart:      $("#btn-start"),
    btnStop:       $("#btn-stop"),
    gainKp:        $("#gain-kp"),
    gainKi:        $("#gain-ki"),
    gainKd:        $("#gain-kd"),
    btnApplyGains: $("#btn-apply-gains"),
    btnAutotune:   $("#btn-autotune"),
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

    ws.onerror = () => {
        // onclose will fire after this
    };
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
        pushSample(frame);
        scheduleRender();
    } else if (frame.type === "gains") {
        onGainsFrame(frame);
    } else if (frame.type === "status") {
        onStatusFrame(frame);
    } else if (frame.type === "ok" || frame.type === "error") {
        log(frame.message);
    }
}

function pushSample(f) {
    const i = ringLen < RING_SIZE ? ringLen : RING_SIZE - 1;

    // If buffer is full, shift everything left by one
    if (ringLen >= RING_SIZE) {
        ring.time.copyWithin(0, 1);
        ring.speed.copyWithin(0, 1);
        ring.target.copyWithin(0, 1);
        ring.position.copyWithin(0, 1);
        ring.pwm.copyWithin(0, 1);
        ring.error.copyWithin(0, 1);
    }

    ring.time[i]     = f.timestamp_ms / 1000;  // seconds
    ring.speed[i]    = f.speed_cps;
    ring.target[i]   = f.target;
    ring.position[i] = f.count;
    ring.pwm[i]      = f.pwm;
    ring.error[i]    = f.error;

    if (ringLen < RING_SIZE) ringLen++;
}

function onGainsFrame(f) {
    // Populate gain inputs (values from firmware are already /1000)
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
    log("Status: mode=" + f.mode + " speed_target=" + f.speed_target +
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
    if (ringLen === 0) return;

    const time = ring.time.subarray(0, ringLen);
    const unit = dom.unitSelect.value;

    // Speed chart: convert if RPM selected
    if (unit === "rpm") {
        const n = ringLen;
        const spd = new Float64Array(n);
        const tgt = new Float64Array(n);
        const factor = 60 / ENCODER_CPR;
        for (let i = 0; i < n; i++) {
            spd[i] = ring.speed[i] * factor;
            tgt[i] = ring.target[i] * factor;
        }
        updateChart("chart-speed", [time, spd, tgt]);
    } else {
        updateChart("chart-speed", [time, ring.speed.subarray(0, ringLen),
                                          ring.target.subarray(0, ringLen)]);
    }

    // Position chart: convert if degrees selected
    if (unit === "degrees") {
        const n = ringLen;
        const pos = new Float64Array(n);
        const factor = 360 / ENCODER_CPR;
        for (let i = 0; i < n; i++) {
            pos[i] = ring.position[i] * factor;
        }
        updateChart("chart-position", [time, pos]);
    } else {
        updateChart("chart-position", [time, ring.position.subarray(0, ringLen)]);
    }

    updateChart("chart-pwm",   [time, ring.pwm.subarray(0, ringLen)]);
    updateChart("chart-error", [time, ring.error.subarray(0, ringLen)]);
}

function updateChart(id, data) {
    const c = charts[id];
    if (!c) return;

    // Convert TypedArrays to regular arrays for uPlot setData
    const plain = data.map((arr) => Array.from(arr));
    c.plot.setData(plain);
}

function createCharts() {
    const containers = {};
    CHART_IDS.forEach((id) => {
        containers[id] = document.getElementById(id);
    });

    const baseOpts = (title, seriesDefs) => {
        return {
            width:  containers[title].clientWidth,
            height: containers[title].clientHeight || 180,
            cursor: { show: true, drag: { x: true, y: false } },
            scales: {
                x: { time: false },
            },
            axes: [
                {
                    stroke: "#5c6478",
                    grid: { stroke: "rgba(46,51,72,0.6)", width: 1 },
                    ticks: { stroke: "rgba(46,51,72,0.6)", width: 1 },
                    font: "11px -apple-system, sans-serif",
                },
                {
                    stroke: "#5c6478",
                    grid: { stroke: "rgba(46,51,72,0.6)", width: 1 },
                    ticks: { stroke: "rgba(46,51,72,0.6)", width: 1 },
                    font: "11px -apple-system, sans-serif",
                },
            ],
            series: [
                { label: "Time (s)" },
                ...seriesDefs,
            ],
        };
    };

    // Speed chart: actual + target
    charts["chart-speed"] = makePlot("chart-speed", baseOpts("chart-speed", [
        { label: "Actual", stroke: "rgb(79,125,247)", width: 1.5 },
        { label: "Target", stroke: "rgba(79,125,247,0.4)", width: 1, dash: [4, 4] },
    ]), 3);

    // Position chart
    charts["chart-position"] = makePlot("chart-position", baseOpts("chart-position", [
        { label: "Count", stroke: "rgb(52,211,153)", width: 1.5 },
    ]), 2);

    // PWM chart
    charts["chart-pwm"] = makePlot("chart-pwm", baseOpts("chart-pwm", [
        { label: "PWM", stroke: "rgb(251,191,36)", width: 1.5 },
    ]), 2);

    // Error chart
    charts["chart-error"] = makePlot("chart-error", baseOpts("chart-error", [
        { label: "Error", stroke: "rgb(248,113,113)", width: 1.5 },
    ]), 2);
}

function makePlot(containerId, opts, numSeries) {
    const el = document.getElementById(containerId);
    // Initial empty data
    const emptyData = [];
    for (let i = 0; i < numSeries; i++) emptyData.push([]);
    const plot = new uPlot(opts, emptyData, el);
    return { plot, el };
}

// Resize charts when window resizes
function resizeCharts() {
    Object.values(charts).forEach(({ plot, el }) => {
        const w = el.clientWidth;
        const h = el.clientHeight || 180;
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

function doStart() {
    const mode = dom.modeSelect.value;
    const raw  = parseFloat(dom.targetInput.value) || 0;
    const unit = dom.unitSelect.value;
    if (mode === "speed") {
        const cps = unit === "rpm" ? Math.round(raw * ENCODER_CPR / 60) : Math.round(raw);
        sendCommand("CTRL SPEED " + cps);
    } else {
        const counts = unit === "degrees" ? Math.round(raw * ENCODER_CPR / 360) : Math.round(raw);
        sendCommand("CTRL POSITION " + counts);
    }
}

function doStop() {
    sendCommand("CTRL STOP");
}

function doApplyGains() {
    const mode = dom.modeSelect.value;
    const kp   = parseInt(dom.gainKp.value, 10) || 0;
    const ki   = parseInt(dom.gainKi.value, 10) || 0;
    const kd   = parseInt(dom.gainKd.value, 10) || 0;
    if (mode === "speed") {
        sendCommand("CTRL GAINS SPEED " + kp + " " + ki + " " + kd);
    } else {
        sendCommand("CTRL GAINS POSITION " + kp + " " + ki + " " + kd);
    }
}

function doAutotune() {
    const mode = dom.modeSelect.value;
    if (mode === "speed") {
        sendCommand("AUTOTUNE SPEED");
    } else {
        log("Autotune is only supported for speed mode");
    }
}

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
    // Re-render charts with new unit scaling
    if (ringLen > 0) scheduleRender();
}

/** Convert raw speed (cps) to display unit */
function displaySpeed(cps) {
    return dom.unitSelect.value === "rpm" ? cps * 60 / ENCODER_CPR : cps;
}

/** Convert raw position (counts) to display unit */
function displayPosition(counts) {
    return dom.unitSelect.value === "degrees" ? counts * 360 / ENCODER_CPR : counts;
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
// Periodic status poll (update recording sample count)
// ---------------------------------------------------------------------------

async function pollStatus() {
    try {
        const data = await api("GET", "/api/status");
        if (data.recording) {
            dom.recSamples.textContent = data.recording_samples || 0;
        }
        // If server reports connected but we are not, sync up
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
    // Charts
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

    // Sync unit dropdown to initial mode
    onModeChange();

    // Initial port list
    refreshPorts();

    // Check if server already has a connection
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
