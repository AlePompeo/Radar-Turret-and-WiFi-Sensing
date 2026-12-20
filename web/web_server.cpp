#include "web_server.h"
#include <Arduino.h>
#include <stdarg.h>

static const char INDEX_HTML[] = R"rawhtml(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Radar Turret</title>
<style>
body{background:#111;color:#0f0;font-family:monospace;margin:0;padding:10px}
h2{margin:0 0 10px}
#conn{display:inline-block;width:10px;height:10px;border-radius:50%;background:#f00;margin-left:8px}
#conn.on{background:#0f0}
#rInfo{white-space:pre-line}
.ctl button{background:#222;color:#0f0;border:1px solid #0f0;padding:5px 10px;cursor:pointer;font-family:monospace;font-size:12px}
.ctl button.active{background:#0f0;color:#000}
.dim{opacity:.35;pointer-events:none}
.pad{display:flex;justify-content:center;gap:12px;margin-top:10px}
.pad.off{opacity:.3;pointer-events:none}
.pad button{width:72px;height:56px;font-size:24px;background:#222;color:#0f0;border:1px solid #0f0;
  cursor:pointer;touch-action:manipulation;user-select:none;-webkit-user-select:none}
.pad button:active{background:#0f0;color:#000}
nav{display:flex;flex-wrap:wrap;gap:6px;margin-bottom:12px}
nav button{background:#222;color:#0f0;border:1px solid #0f0;padding:6px 12px;cursor:pointer;font-family:monospace;font-size:12px}
nav button.active{background:#0f0;color:#000}
.page{display:none}.page.active{display:block}
canvas{border:1px solid #333;display:block;margin:0 auto}
.metric{margin:4px 0}.val{color:#fff}
#presenceCircle{width:70px;height:70px;border-radius:50%;background:#300;border:2px solid #0f0;margin:10px 0;transition:background .3s,box-shadow .3s}
#presenceCircle.on{background:#0f0;box-shadow:0 0 18px #0f0}
.bar-wrap{background:#222;height:8px;width:200px;border:1px solid #333;display:inline-block;vertical-align:middle;margin-left:6px}
.bar-fill{height:100%;background:#0f0;transition:width .2s}
.bar-fill.warn{background:#ff0}.bar-fill.crit{background:#f00}
</style>
</head>
<body>
<h2>Radar Turret <span id="conn" title="WebSocket"></span></h2>
<nav>
  <button class="active" onclick="show('radar',this)">Radar</button>
  <button onclick="show('presence',this)">Presence</button>
  <button onclick="show('telem',this)">Telemetry</button>
</nav>

<!-- RADAR -->
<div id="radar" class="page active">
  <canvas id="rc" width="300" height="280"></canvas>
  <div id="rInfo" style="margin-top:6px;font-size:12px">No targets</div>
  <div class="ctl" style="margin-top:8px;font-size:12px">
    Control:
    <button id="btnAuto" class="active" onclick="setCtl(0)">Auto</button>
    <button id="btnManual" onclick="setCtl(1)">Manual</button>
    &nbsp;<span id="servoAngle" style="color:#fff">90&deg;</span>
  </div>
  <div class="ctl" id="servoModes" style="margin-top:8px;font-size:12px">
    Track:
    <button id="btnThreat" class="active" onclick="setMode(0)">Threat</button>
    <button id="btnNearest" onclick="setMode(1)">Nearest</button>
    <button id="btnAvg" onclick="setMode(2)">Average</button>
  </div>
  <div id="pad" class="pad off">
    <button id="btnL" title="Step left">&#9664;</button>
    <button id="btnR" title="Step right">&#9654;</button>
  </div>
  <div class="ctl" id="trimRow">Trim:
    <button onclick="trim(-2)">&minus;</button>
    <span class="val" id="trimVal">0</span> &micro;s
    <button onclick="trim(2)">+</button>
    <span style="color:#888">(if the servo creeps when stopped)</span>
  </div>
</div>

<!-- PRESENCE -->
<div id="presence" class="page">
  <div id="presenceCircle"></div>
  <div id="pLabel" style="margin-bottom:10px">--</div>
  <div class="metric">CSI&nbsp;&nbsp;&nbsp;
    <div class="bar-wrap"><div id="csiBar" class="bar-fill" style="width:0%"></div></div>
    <span class="val" id="csiVal">--</span>
  </div>
  <div class="metric">RSSI&nbsp;&nbsp;
    <div class="bar-wrap"><div id="rssiBar" class="bar-fill" style="width:0%"></div></div>
    <span class="val" id="rssiVal">--</span>
  </div>
  <div class="metric">Fused
    <div class="bar-wrap"><div id="fusedBar" class="bar-fill" style="width:0%"></div></div>
    <span class="val" id="fusedVal">--</span>
  </div>
  <div class="metric" style="margin-top:8px">Station RSSI: <span class="val" id="rssiRef">--</span> dBm</div>
  <canvas id="wc" width="300" height="80" style="margin-top:10px"></canvas>
</div>

<!-- TELEMETRY -->
<div id="telem" class="page">
  <div class="metric">Yaw:     <span class="val" id="yaw">--</span>&deg;</div>
  <div class="metric">Pitch:   <span class="val" id="pitch">--</span>&deg;</div>
  <div class="metric">Roll:    <span class="val" id="roll">--</span>&deg;</div>
  <div class="metric">Alert:   <span class="val" id="alert">--</span></div>
  <div class="metric">Nearest: <span class="val" id="nearest">--</span></div>
  <div class="metric">Presence:<span class="val" id="wPresent">--</span></div>
</div>

<script>
const $ = id => document.getElementById(id);
const wifiHist = new Array(60).fill(0);
let _raw = null, _dirty = false, _active = 'radar', _manual = false;

// ── Connection (auto-reconnect + status dot) ───────────────────────────────
let ws;
function connect() {
  ws = new WebSocket('ws://' + location.hostname + '/ws');
  ws.onopen    = () => { $('conn').className = 'on'; };
  // Keep only the newest frame as a raw string: frames that arrive faster than the
  // screen refreshes are dropped WITHOUT being JSON-parsed.
  ws.onmessage = e => { _raw = e.data; _dirty = true; };
  ws.onclose   = () => { $('conn').className = ''; setTimeout(connect, 1000); };
}
connect();

(function raf() {
  requestAnimationFrame(raf);
  if (!_dirty) return;
  _dirty = false;
  let d; try { d = JSON.parse(_raw); } catch (_) { return; }
  wifiHist.push(d.wifi.score); wifiHist.shift();   // history keeps running on every page
  if (_active === 'radar')    drawRadar(d);
  if (_active === 'presence') drawPresence(d);
  if (_active === 'telem')    drawTelem(d);
})();

// Write to the DOM only when the value actually changed.
const _last = {};
function setText(id, v) { if (_last[id] !== v) { _last[id] = v; $(id).textContent = v; } }
function setCls(id, v)  { if (_last['c'+id] !== v) { _last['c'+id] = v; $(id).className = v; } }

// ── Radar ──────────────────────────────────────────────────────────────────
const RCX = 150, RCY = 275, RSCALE = 150 / 3000;
const radarCtx = $('rc').getContext('2d');
// Static grid rendered once on an offscreen canvas; each frame just blits it.
const radarBg = document.createElement('canvas'); radarBg.width = 300; radarBg.height = 280;
(function () {
  const c = radarBg.getContext('2d');
  c.fillStyle = '#111'; c.fillRect(0, 0, 300, 280);
  c.strokeStyle = '#222'; c.lineWidth = 1;
  [-60,-30,0,30,60].forEach(deg => {
    const r = deg * Math.PI / 180;
    c.beginPath(); c.moveTo(RCX, RCY);
    c.lineTo(RCX + Math.sin(r)*275, RCY - Math.cos(r)*275); c.stroke();
  });
  c.strokeStyle = '#333'; c.fillStyle = '#444'; c.font = '9px monospace';
  [[1000,'1m'],[2000,'2m'],[3000,'3m'],[4000,'4m']].forEach(([mm, lbl]) => {
    const pr = mm * RSCALE;
    c.beginPath(); c.arc(RCX, RCY, pr, Math.PI, 0, true); c.stroke();
    c.fillText(lbl, RCX + 4, RCY - pr + 12);
  });
})();

function drawRadar(d) {
  const ctx = radarCtx;
  ctx.drawImage(radarBg, 0, 0);

  ctx.font = '10px monospace';
  d.radar.targets.forEach(t => {
    if (!t.valid) return;
    const px = RCX + t.x * RSCALE, py = RCY - t.y * RSCALE;
    if (px < 0 || px > 300 || py < 0 || py > 280) return;
    ctx.fillStyle = t.dist < 1000 ? '#f00' : t.dist < 3000 ? '#ff0' : '#0f0';
    ctx.beginPath(); ctx.arc(px, py, 7, 0, 2*Math.PI); ctx.fill();
    ctx.fillStyle = '#aaa';
    ctx.fillText(Math.round(t.dist/10)+'cm', px+9, py-3);
  });

  // Servo pointing line — colour by state: 0=IDLE(grey) 1=TRACKING(blue) 2=MANUAL(orange)
  const sa = d.servo.angle, sr = (sa - 90) * Math.PI / 180;
  const sColor = d.servo.state === 1 ? '#08f' : d.servo.state === 2 ? '#f80' : '#555';
  ctx.strokeStyle = sColor; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(RCX, RCY);
  ctx.lineTo(RCX + Math.sin(sr)*260, RCY - Math.cos(sr)*260); ctx.stroke();
  ctx.fillStyle = sColor; ctx.font = '9px monospace';
  ctx.fillText('S', RCX + Math.sin(sr)*268 - 4, RCY - Math.cos(sr)*268 + 4);

  setText('trimVal', (d.servo.trim > 0 ? '+' : '') + d.servo.trim);
  setText('servoAngle', sa.toFixed(1) + '° [' + (['IDLE','TRACK','MANUAL'][d.servo.state] || '?') + ']');
  ['btnThreat','btnNearest','btnAvg'].forEach((id,i) => setCls(id, i === d.servo.mode ? 'active' : ''));
  _manual = d.servo.ctl === 1;
  setCls('btnAuto',   _manual ? '' : 'active');
  setCls('btnManual', _manual ? 'active' : '');
  setCls('pad',        _manual ? 'pad' : 'pad off');          // arrows only usable in manual
  setCls('servoModes', _manual ? 'ctl dim' : 'ctl');          // tracking modes only apply to auto

  // Text list rebuilt only when its content changed (textContent, not innerHTML).
  let info = d.radar.active + ' target(s) | nearest: ' +
    (d.radar.nearest > 0 ? Math.round(d.radar.nearest/10)+'cm' : '--');
  d.radar.targets.forEach((t,i) => {
    if (!t.valid) return;
    const dir = t.speed < 0 ? '\u25BC' : t.speed > 0 ? '\u25B2' : '-';
    info += '\nT'+(i+1)+': '+Math.round(t.dist/10)+'cm | '+t.angle.toFixed(1)+'\u00B0 | '+dir+' '+Math.abs(t.speed)+'cm/s';
  });
  setText('rInfo', info);
}

// ── Presence ───────────────────────────────────────────────────────────────
const wCtx = $('wc').getContext('2d');
function setBar(barId, valId, v) {
  const pct = Math.round((v || 0) * 100);
  const el = $(barId);
  if (_last[barId] !== pct) { _last[barId] = pct; el.style.width = pct + '%'; }
  setCls(barId, 'bar-fill' + (pct > 80 ? ' crit' : pct > 50 ? ' warn' : ''));
  setText(valId, pct + '%');
}
function drawPresence(d) {
  const w = d.wifi;
  setCls('presenceCircle', w.present ? 'on' : '');
  setText('pLabel', w.present ? 'PRESENCE DETECTED' : 'Clear');
  setBar('csiBar', 'csiVal', w.csi);
  setBar('rssiBar', 'rssiVal', w.rssi);
  setBar('fusedBar', 'fusedVal', w.score);
  setText('rssiRef', (w.rssi_ref != null && w.rssi_ref > -100) ? w.rssi_ref : '--');

  wCtx.fillStyle = '#111'; wCtx.fillRect(0,0,300,80);
  wCtx.strokeStyle = '#0f0'; wCtx.lineWidth = 1.5;
  wCtx.beginPath();
  wifiHist.forEach((v,i) => { const x = i*5, y = 80 - v*78; i === 0 ? wCtx.moveTo(x,y) : wCtx.lineTo(x,y); });
  wCtx.stroke();
}

// ── Telemetry (drawn only while its page is visible) ───────────────────────
function drawTelem(d) {
  setText('yaw',   d.imu.yaw.toFixed(1));
  setText('pitch', d.imu.pitch.toFixed(1));
  setText('roll',  d.imu.roll.toFixed(1));
  setText('alert', d.alert);
  setText('nearest', d.radar.nearest > 0 ? Math.round(d.radar.nearest) + ' mm' : '--');
  setText('wPresent', d.wifi.present ? 'DETECTED' : 'Clear');
}

// ── Servo mode / manual control ───────────────────────────────────────────
function setMode(m) { fetch('/servo?mode='+m); }
function trim(d) { fetch('/servo/trim?d=' + d, {cache: 'no-store'}); }
function setCtl(m)  {
  _manual = (m === 1);                                    // react immediately, the next frame confirms
  setCls('btnAuto',   _manual ? '' : 'active');
  setCls('btnManual', _manual ? 'active' : '');
  setCls('pad',       _manual ? 'pad' : 'pad off');
  setCls('servoModes', _manual ? 'ctl dim' : 'ctl');
  fetch('/servo/control?mode=' + m, {cache: 'no-store'});
}

// Manual: each tap asks for one small step (a few degrees); the firmware stops by itself.
function step(dir) { if (_manual) fetch('/servo/step?dir=' + dir, {cache: 'no-store'}); }
$('btnL').addEventListener('click', () => step(-1));
$('btnR').addEventListener('click', () => step(1));
// Keyboard: ← → while in manual mode on the Radar page
document.addEventListener('keydown', e => {
  if (!_manual || _active !== 'radar' || e.repeat) return;
  if (e.key === 'ArrowLeft')  { e.preventDefault(); step(-1); }
  if (e.key === 'ArrowRight') { e.preventDefault(); step(1); }
});

// ── Navigation ─────────────────────────────────────────────────────────────
function show(id, btn) {
  document.querySelectorAll('.page').forEach(p => p.classList.remove('active'));
  document.querySelectorAll('nav button').forEach(b => b.classList.remove('active'));
  $(id).classList.add('active');
  btn.classList.add('active');
  _active = id; _dirty = true;   // repaint the newly shown page immediately
}
</script>
</body>
</html>
)rawhtml";

static const char* alertLabel(AlertLevel a) {
    switch (a) {
        case AlertLevel::NEAR:   return "NEAR";
        case AlertLevel::MEDIUM: return "MEDIUM";
        case AlertLevel::FAR:    return "FAR";
        default:                 return "NONE";
    }
}

void WebApp::begin() {
    // TCP_NODELAY: without it Nagle holds small WebSocket frames back waiting for an
    // ACK, adding tens of ms of dashboard latency.
    _ws.onEvent([](AsyncWebSocket*, AsyncWebSocketClient* c, AwsEventType type,
                   void*, uint8_t*, size_t) {
        if (type == WS_EVT_CONNECT && c && c->client()) c->client()->setNoDelay(true);
    });
    _server.addHandler(&_ws);

    _server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
        // Progmem-style response: streams straight from flash, no heap copy of the page.
        AsyncWebServerResponse* r = req->beginResponse(
            200, "text/html; charset=utf-8",
            reinterpret_cast<const uint8_t*>(INDEX_HTML), sizeof(INDEX_HTML) - 1);
        r->addHeader("Cache-Control", "no-cache");
        req->send(r);
    });

    // /servo/control?mode=0|1  — 0 = automatic (radar tracking, default), 1 = manual (arrows)
    _server.on("/servo/control", HTTP_GET, [this](AsyncWebServerRequest* req) {
        if (_servo && req->hasParam("mode")) {
            int m = req->getParam("mode")->value().toInt();
            if (m == 0 || m == 1)
                _servo->setControl(m ? ServoControl::MANUAL : ServoControl::AUTO);
        }
        req->send(200, "text/plain", "ok");
    });

    // /servo/step?dir=-1|1  — manual mode: one step of SERVO_MANUAL_STEP_DEG (left / right)
    _server.on("/servo/step", HTTP_GET, [this](AsyncWebServerRequest* req) {
        if (_servo && req->hasParam("dir")) {
            int d = req->getParam("dir")->value().toInt();
            if (d == -1 || d == 1) _servo->manualStep(d);
        }
        req->send(200, "text/plain", "ok");
    });

    // /servo/trim?us=±N — adjust neutral pulse to stop servo drift (e.g. ?us=20)
    _server.on("/servo/trim", HTTP_GET, [this](AsyncWebServerRequest* req) {
        if (_servo && (req->hasParam("us") || req->hasParam("d"))) {
            int trim = req->hasParam("us") ? req->getParam("us")->value().toInt()
                                           : _servo->stopTrim() + req->getParam("d")->value().toInt();
            trim = constrain(trim, -100, 100);
            _servo->setStopTrim(trim);
            Serial.printf("[SERVO] trim set to %+d us (neutral = %d)\n",
                          trim, SERVO_STOP_US + trim);
        }
        req->send(200, "text/plain", "ok");
    });

    // /servo/sweep — hardware test: moves 0→90→180→90, check Serial for output
    _server.on("/servo/sweep", HTTP_GET, [this](AsyncWebServerRequest* req) {
        if (_servo && !_servo->sweeping()) {
            req->send(200, "text/plain", "sweep started, check Serial monitor");
            // Run sweep on a temporary task so we don't block the web handler.
            // While it runs, ServoTracker::update() leaves the servo output alone.
            xTaskCreate([](void* arg) {
                static_cast<ServoTracker*>(arg)->sweep();
                vTaskDelete(nullptr);
            }, "svSweep", 3072, _servo, 5, nullptr);
        } else {
            req->send(409, "text/plain", "sweep already running");
        }
    });

    // /servo?mode=0|1|2  — change servo tracking mode.
    // MUST stay registered AFTER every /servo/... route: the library matches "/servo" against
    // "/servo/anything" too, so registered first it would swallow /servo/control, /servo/step, ...
    _server.on("/servo", HTTP_GET, [this](AsyncWebServerRequest* req) {
        if (_servo && req->hasParam("mode")) {
            int m = req->getParam("mode")->value().toInt();
            if (m >= 0 && m <= 2)
                _servo->setMode(static_cast<ServoTrackMode>(m));
        }
        req->send(200, "text/plain", "ok");
    });

    _server.begin();
}

void WebApp::pushUpdate(const SensorSnapshot& snap) {
    _ws.cleanupClients();
    if (_ws.count() == 0) return;
    // Skip this frame if a slow client still has queued messages: dropping a
    // 150 ms update is harmless, an unbounded queue eats heap.
    if (!_ws.availableForWriteAll()) return;

    char buf[JSON_BUF];
    int n = buildJson(snap, buf, sizeof(buf));
    if (n > 0) _ws.textAll(buf, (size_t)n);
}

// Bounded writer: snprintf() returns the length it WOULD have written, so
// accumulating that value blindly can overrun the buffer. This tracks overflow.
namespace {
struct JsonOut {
    char*  buf;
    size_t size;
    size_t len = 0;
    bool   ok  = true;
    JsonOut(char* b, size_t n) : buf(b), size(n) {}
    __attribute__((format(printf, 2, 3)))
    void put(const char* fmt, ...) {
        if (!ok) return;
        va_list ap;
        va_start(ap, fmt);
        int w = vsnprintf(buf + len, size - len, fmt, ap);
        va_end(ap);
        if (w < 0 || (size_t)w >= size - len) { ok = false; return; }
        len += (size_t)w;
    }
};
}

// Returns the JSON length, or -1 if it did not fit.
int WebApp::buildJson(const SensorSnapshot& snap, char* buf, size_t size) const {
    JsonOut j(buf, size);
    j.put("{\"radar\":{\"targets\":[");
    for (uint8_t i = 0; i < LD2450::MAX_TARGETS; i++) {
        const RadarTarget& t = snap.targets[i];
        j.put("%s{\"x\":%d,\"y\":%d,\"speed\":%d,\"dist\":%d,\"angle\":%.1f,\"valid\":%s}",
              i ? "," : "", t.x_mm, t.y_mm, t.speed_cms, (int)t.cachedDist,
              t.cachedAngle, t.valid ? "true" : "false");
    }
    j.put("],\"active\":%u,\"nearest\":%d}"
          ",\"imu\":{\"yaw\":%.1f,\"pitch\":%.1f,\"roll\":%.1f}"
          ",\"wifi\":{\"present\":%s,\"score\":%.2f,\"csi\":%.2f,\"rssi\":%.2f,\"rssi_ref\":%d}"
          ",\"servo\":{\"angle\":%.1f,\"mode\":%u,\"state\":%u,\"ctl\":%u,\"trim\":%d}"
          ",\"alert\":\"%s\"}",
          (unsigned)snap.activeTargets, (int)snap.nearestMm,
          snap.head.yaw, snap.head.pitch, snap.head.roll,
          snap.humanPresent ? "true" : "false",
          snap.presenceScore, snap.csiScore, snap.rssiScore, (int)snap.lastRssi,
          snap.servoAngleDeg, (unsigned)snap.servoMode, (unsigned)snap.servoState, (unsigned)snap.servoCtl, _servo ? _servo->stopTrim() : 0,
          alertLabel(snap.alert));
    return j.ok ? (int)j.len : -1;
}
