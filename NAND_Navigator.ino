// =============================================================================
// NAND Navigators — Phase 4: WiFi AP + WebSocket + Command Dashboard
// All sensors + Madgwick + Dead Reckoning from Phase 2/3 PLUS:
//   • ESP32 WiFi Access Point: SSID="NAND_Navigator" PASS="soldier123"
//   • WebSocket server streaming JSON telemetry at 10Hz
//   • Full tactical dashboard served at http://192.168.4.1
//   • Mag saturation guard (auto 6DoF when mag > 7G)
//
// INSTALL BEFORE COMPILING (Library Manager):
//   AsyncTCP          — by dvarrel
//   ESPAsyncWebServer — by lacamera
//   (All Phase 2/3 libraries still required)
//
// SKETCH FOLDER must also contain: MadgwickAHRS.h  (from previous step)
//
// CONNECT: Phone/laptop → WiFi "NAND_Navigator" → browser → 192.168.4.1
// =============================================================================

#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>

// ── Sensor libraries ──────────────────────────────────────────────────────────
#include <SparkFun_ISM330DHCX.h>
#include <SparkFun_MMC5983MA_Arduino_Library.h>
#ifdef STATUS
  #undef STATUS
#endif
#include <SparkFunMPL3115A2.h>
#include <MAX30105.h>      // only for heartRate.h
#include "heartRate.h"
#include "MadgwickAHRS.h"  // local file in sketch folder

// =============================================================================
// I2C Addresses
// =============================================================================
#define ADDR_ISM330DHCX   0x6B
#define ADDR_MMC5983MA    0x30
#define ADDR_MPL3115A2    0x60
#define ADDR_MAX30100     0x57

// =============================================================================
// MAX30100 Register Map
// =============================================================================
#define MAX_REG_FIFO_WR_PTR  0x02
#define MAX_REG_OVF_COUNTER  0x03
#define MAX_REG_FIFO_RD_PTR  0x04
#define MAX_REG_FIFO_DATA    0x05
#define MAX_REG_MODE_CONFIG  0x06
#define MAX_REG_SPO2_CONFIG  0x07
#define MAX_REG_LED_CONFIG   0x09
#define MAX_REG_PART_ID      0xFF
#define MAX30100_PART_ID_VAL 0x11
#define FINGER_THRESHOLD     5000UL

// =============================================================================
// WiFi / WebSocket Configuration
// =============================================================================
#define WIFI_SSID        "prime"
#define WIFI_PASS        "password"
#define WS_INTERVAL_MS   100    // 10Hz WebSocket stream
#define PRINT_INTERVAL_MS 5000  // Serial print every 5s (reduced from 2s)

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
uint32_t lastWS    = 0;
uint32_t lastPrint = 0;

// =============================================================================
// Navigation Tuning
// =============================================================================
#define ZUPT_THRESHOLD   0.08f
#define BARO_ALPHA       0.98f
#define IMU_ODR_HZ       104.0f
#define IMU_DT           (1.0f / IMU_ODR_HZ)
#define MADGWICK_BETA    0.033f
// Mag saturation guard: Earth field max ≈ 0.65G. If reading > 7G = interference.
// Auto-switch to 6DoF (accel+gyro only) — stops the yaw-spin bug.
#define MAG_SAT_THRESHOLD 7.0f

// =============================================================================
// Sensor Objects
// =============================================================================
SparkFun_ISM330DHCX myISM;
SFE_MMC5983MA       myMag;
MPL3115A2           myPressure;
Madgwick            filter;
sfe_ism_data_t      accelData, gyroData;

// =============================================================================
// SpO2 Ring Buffer
// =============================================================================
#define SPO2_RING_SIZE 100
uint32_t spo2RingIR[SPO2_RING_SIZE];
uint32_t spo2RingRed[SPO2_RING_SIZE];
uint8_t  spo2RingHead  = 0;
int      spo2RingCount = 0;

// =============================================================================
// Beat-to-beat HR
// =============================================================================
const byte RATE_SIZE        = 4;
byte       rates[RATE_SIZE] = {0,0,0,0};
byte       rateSpot         = 0;
long       lastBeat         = 0;
float      beatsPerMinute   = 0;
int        beatAvg          = 0;

// =============================================================================
// Sensor flags and cached readings
// =============================================================================
bool ismOK = false, magOK = false, altOK = false, hrOK = false;

float ax_g=0, ay_g=0, az_g=0;
float gx_dps=0, gy_dps=0, gz_dps=0;
float mx_G=0, my_G=0, mz_G=0;
float altitude_m=0, temperature_C=0;
uint32_t irRaw=0, redRaw=0;
int32_t  spo2Value=0;
int8_t   spo2Valid=0;

float roll=0, pitch=0, yaw=0;
float vel_x=0, vel_y=0, vel_z=0;
float pos_x=0, pos_y=0, pos_z=0;
float baseline_alt=0;
bool  magSaturated = false;

// Loop timers
#define ISM_INTERVAL_MS   10
#define ALT_INTERVAL_MS  500
#define HR_INTERVAL_MS     5
uint32_t lastISM=0, lastAlt=0, lastHR=0;

// =============================================================================
// Embedded Dashboard HTML (served from RAM — no SPIFFS needed)
// =============================================================================
const char DASHBOARD_HTML[] PROGMEM = R"NAND(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>NAND Navigators</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:#050d05;color:#00ff41;font-family:'Courier New',monospace;
       min-height:100vh;display:flex;flex-direction:column}
  #header{background:#030803;border-bottom:1px solid #00aa2a;padding:10px 20px;
          display:flex;align-items:center;justify-content:space-between}
  #header h1{font-size:1.1em;letter-spacing:3px;color:#00ff41}
  #conn{font-size:0.75em;padding:3px 10px;border-radius:3px;background:#001a00;
        border:1px solid #00aa2a}
  #conn.live{background:#00330a;border-color:#00ff41;color:#00ff41}
  #conn.dead{background:#330000;border-color:#ff0000;color:#ff0000}
  #status-bar{background:#001a00;border-bottom:1px solid #006600;
               padding:6px 20px;font-size:0.8em;letter-spacing:2px;
               display:flex;gap:20px;align-items:center}
  .status-badge{padding:3px 12px;border-radius:2px;font-weight:bold;font-size:0.9em}
  .badge-stationary{background:#002200;color:#00aa00;border:1px solid #006600}
  .badge-moving{background:#003300;color:#00ff41;border:1px solid #00ff41}
  .badge-highhr{background:#330000;color:#ff4444;border:1px solid #aa0000;animation:blink 1s infinite}
  .badge-altchange{background:#333300;color:#ffff00;border:1px solid #aaaa00}
  @keyframes blink{0%,100%{opacity:1}50%{opacity:0.4}}
  #main{display:grid;grid-template-columns:420px 1fr;gap:12px;padding:12px;flex:1}
  #left-col{display:flex;flex-direction:column;gap:12px}
  #right-col{display:flex;flex-direction:column;gap:12px}
  .panel{background:#030d03;border:1px solid #006600;border-radius:4px;padding:12px}
  .panel-title{font-size:0.7em;letter-spacing:3px;color:#00aa00;
                border-bottom:1px solid #003300;padding-bottom:6px;margin-bottom:10px}
  /* Map Canvas */
  #map-wrap{position:relative;width:400px;height:400px}
  #map{border:1px solid #006600;background:#020702;display:block}
  #map-overlay{position:absolute;top:6px;left:6px;font-size:0.65em;color:#006600;
                pointer-events:none}
  #map-scale{position:absolute;bottom:6px;right:6px;font-size:0.65em;color:#004400}
  /* Vitals */
  .vitals-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
  .vital-box{background:#020802;border:1px solid #004400;border-radius:3px;
              padding:10px;text-align:center}
  .vital-label{font-size:0.65em;letter-spacing:2px;color:#006600;margin-bottom:4px}
  .vital-value{font-size:1.8em;color:#00ff41;font-weight:bold}
  .vital-unit{font-size:0.65em;color:#00aa00}
  .vital-box.alert{border-color:#ff4444;animation:blink 1s infinite}
  /* Orientation */
  .orient-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
  .orient-box{background:#020802;border:1px solid #004400;border-radius:3px;
               padding:8px;text-align:center}
  .orient-label{font-size:0.6em;letter-spacing:2px;color:#006600}
  .orient-value{font-size:1.3em;color:#00cc33}
  /* Altitude graph */
  #alt-canvas{display:block;background:#020702;border:1px solid #004400;border-radius:3px}
  /* IMU raw */
  .raw-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:4px}
  .raw-cell{background:#020802;border:1px solid #003300;border-radius:2px;
             padding:6px;font-size:0.75em;text-align:center}
  .raw-label{color:#006600;font-size:0.65em}
  .raw-val{color:#00cc33}
  /* Uptime */
  #footer{background:#030803;border-top:1px solid #003300;padding:6px 20px;
          font-size:0.65em;color:#006600;display:flex;justify-content:space-between}
  /* Position readout */
  .pos-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:4px}
  .pos-box{background:#020802;border:1px solid #004400;border-radius:3px;
            padding:8px;text-align:center}
  .pos-label{font-size:0.6em;letter-spacing:2px;color:#006600}
  .pos-value{font-size:1.1em;color:#00ff41}
</style>
</head>
<body>

<div id="header">
  <h1>⬡ NAND NAVIGATORS — COMMAND CENTER</h1>
  <span id="conn" class="dead">● DISCONNECTED</span>
</div>

<div id="status-bar">
  <span style="color:#006600;font-size:0.8em">STATUS</span>
  <span id="status-badge" class="status-badge badge-stationary">STATIONARY</span>
  <span style="color:#004400">|</span>
  <span style="color:#006600">HDG</span>
  <span id="hdr-yaw" style="color:#00ff41;font-size:0.9em">---°</span>
  <span style="color:#004400">|</span>
  <span style="color:#006600">ALT</span>
  <span id="hdr-alt" style="color:#00ff41;font-size:0.9em">--- m</span>
  <span style="color:#004400">|</span>
  <span style="color:#006600">2D DIST</span>
  <span id="hdr-dist" style="color:#00ff41;font-size:0.9em">0.000 m</span>
</div>

<div id="main">
  <!-- LEFT COLUMN: Map + Position -->
  <div id="left-col">
    <div class="panel">
      <div class="panel-title">▸ SOLDIER PATH — 2D TOP VIEW</div>
      <div id="map-wrap">
        <canvas id="map" width="400" height="400"></canvas>
        <div id="map-overlay">START ✕</div>
        <div id="map-scale">scale: <span id="scale-val">1m/div</span></div>
      </div>
    </div>

    <div class="panel">
      <div class="panel-title">▸ POSITION (relative to start)</div>
      <div class="pos-grid">
        <div class="pos-box"><div class="pos-label">X (East)</div>
          <div class="pos-value"><span id="pos-x">0.000</span> m</div></div>
        <div class="pos-box"><div class="pos-label">Y (North)</div>
          <div class="pos-value"><span id="pos-y">0.000</span> m</div></div>
        <div class="pos-box"><div class="pos-label">Z (Up)</div>
          <div class="pos-value"><span id="pos-z">0.000</span> m</div></div>
      </div>
    </div>
  </div>

  <!-- RIGHT COLUMN: Vitals + Orientation + IMU + Altitude -->
  <div id="right-col">

    <!-- Vitals -->
    <div class="panel">
      <div class="panel-title">▸ SOLDIER VITALS</div>
      <div class="vitals-grid">
        <div class="vital-box" id="hr-box">
          <div class="vital-label">HEART RATE</div>
          <div class="vital-value"><span id="hr-val">--</span></div>
          <div class="vital-unit">BPM</div>
        </div>
        <div class="vital-box">
          <div class="vital-label">SpO2</div>
          <div class="vital-value"><span id="spo2-val">--</span></div>
          <div class="vital-unit">%</div>
        </div>
        <div class="vital-box">
          <div class="vital-label">ALTITUDE</div>
          <div class="vital-value" style="font-size:1.4em"><span id="alt-val">---</span></div>
          <div class="vital-unit">m ASL</div>
        </div>
        <div class="vital-box">
          <div class="vital-label">TEMPERATURE</div>
          <div class="vital-value" style="font-size:1.4em"><span id="temp-val">--</span></div>
          <div class="vital-unit">°C</div>
        </div>
      </div>
      <div style="margin-top:8px;font-size:0.65em;color:#004400;text-align:center"
           id="hr-prompt"></div>
    </div>

    <!-- Orientation -->
    <div class="panel">
      <div class="panel-title">▸ ORIENTATION (Madgwick 9DoF β=0.033)</div>
      <div class="orient-grid">
        <div class="orient-box">
          <div class="orient-label">ROLL</div>
          <div class="orient-value"><span id="roll-val">--</span>°</div>
        </div>
        <div class="orient-box">
          <div class="orient-label">PITCH</div>
          <div class="orient-value"><span id="pitch-val">--</span>°</div>
        </div>
        <div class="orient-box">
          <div class="orient-label">YAW / HDG</div>
          <div class="orient-value"><span id="yaw-val">--</span>°</div>
        </div>
      </div>
      <div style="margin-top:8px;font-size:0.65em;color:#004400" id="mag-mode">
        Fusion mode: --
      </div>
    </div>

    <!-- Altitude Graph -->
    <div class="panel">
      <div class="panel-title">▸ RELATIVE ALTITUDE HISTORY</div>
      <canvas id="alt-canvas" width="100%" height="80"
              style="width:100%;height:80px"></canvas>
    </div>

    <!-- Raw IMU -->
    <div class="panel">
      <div class="panel-title">▸ RAW SENSOR DATA</div>
      <div class="raw-grid">
        <div class="raw-cell"><div class="raw-label">ACCEL X</div>
          <div class="raw-val"><span id="ax">--</span>g</div></div>
        <div class="raw-cell"><div class="raw-label">ACCEL Y</div>
          <div class="raw-val"><span id="ay">--</span>g</div></div>
        <div class="raw-cell"><div class="raw-label">ACCEL Z</div>
          <div class="raw-val"><span id="az">--</span>g</div></div>
        <div class="raw-cell"><div class="raw-label">GYRO X</div>
          <div class="raw-val"><span id="gx">--</span>°/s</div></div>
        <div class="raw-cell"><div class="raw-label">GYRO Y</div>
          <div class="raw-val"><span id="gy">--</span>°/s</div></div>
        <div class="raw-cell"><div class="raw-label">GYRO Z</div>
          <div class="raw-val"><span id="gz">--</span>°/s</div></div>
        <div class="raw-cell"><div class="raw-label">MAG X</div>
          <div class="raw-val"><span id="magx">--</span>G</div></div>
        <div class="raw-cell"><div class="raw-label">MAG Y</div>
          <div class="raw-val"><span id="magy">--</span>G</div></div>
        <div class="raw-cell"><div class="raw-label">MAG Z</div>
          <div class="raw-val"><span id="magz">--</span>G</div></div>
      </div>
    </div>

  </div><!-- end right-col -->
</div><!-- end main -->

<div id="footer">
  <span>NAND NAVIGATORS v4 — DSECE IoT Demo</span>
  <span>Uptime: <span id="uptime">--</span>s</span>
  <span>Packets: <span id="pkt-count">0</span></span>
</div>

<script>
// ── WebSocket ──────────────────────────────────────────────────────────────────
let ws, reconnectTimer;
let packetCount = 0;

function connect() {
  ws = new WebSocket('ws://' + location.hostname + '/ws');

  ws.onopen = () => {
    document.getElementById('conn').textContent = '● LIVE';
    document.getElementById('conn').className = 'live';
    clearTimeout(reconnectTimer);
  };

  ws.onclose = () => {
    document.getElementById('conn').textContent = '● DISCONNECTED';
    document.getElementById('conn').className = 'dead';
    reconnectTimer = setTimeout(connect, 2000);
  };

  ws.onerror = () => ws.close();

  ws.onmessage = (e) => {
    try {
      const d = JSON.parse(e.data);
      packetCount++;
      updateDashboard(d);
    } catch(ex) { console.error('JSON parse error', ex); }
  };
}

// ── Path State ──────────────────────────────────────────────────────────────────
const PATH_MAX = 1000;
let pathPts = [{x:0, y:0}];
let altHistory = [];
const ALT_HISTORY_MAX = 120;

// ── Dashboard Update ────────────────────────────────────────────────────────────
function updateDashboard(d) {
  // Status badge
  const badge = document.getElementById('status-badge');
  const st = d.status || 'STATIONARY';
  badge.textContent = st;
  badge.className = 'status-badge ' + {
    'STATIONARY':'badge-stationary',
    'MOVING':'badge-moving',
    'HIGH_HR':'badge-highhr',
    'ALT_CHANGE':'badge-altchange'
  }[st] || 'badge-stationary';

  // Header row
  document.getElementById('hdr-yaw').textContent  = (d.yaw||0).toFixed(1) + '°';
  document.getElementById('hdr-alt').textContent  = (d.altitude||0).toFixed(1) + ' m';
  const dist2d = Math.sqrt(d.x*d.x + d.y*d.y);
  document.getElementById('hdr-dist').textContent = dist2d.toFixed(3) + ' m';

  // Position
  document.getElementById('pos-x').textContent = (d.x||0).toFixed(3);
  document.getElementById('pos-y').textContent = (d.y||0).toFixed(3);
  document.getElementById('pos-z').textContent = (d.z||0).toFixed(3);

  // Vitals
  const hr = d.hr || 0;
  document.getElementById('hr-val').textContent   = hr > 0 ? hr : '--';
  document.getElementById('spo2-val').textContent = (d.spo2 > 0) ? d.spo2 : '--';
  document.getElementById('alt-val').textContent  = (d.altitude||0).toFixed(1);
  document.getElementById('temp-val').textContent = (d.temp||0).toFixed(1);

  const hrBox = document.getElementById('hr-box');
  const hrPrompt = document.getElementById('hr-prompt');
  if (d.ir_raw < 5000) {
    hrPrompt.textContent = '⚠ PLACE FINGER ON SENSOR';
    hrPrompt.style.color = '#aa4400';
  } else {
    hrPrompt.textContent = '';
  }
  hrBox.className = (hr > 100) ? 'vital-box alert' : 'vital-box';

  // Orientation
  document.getElementById('roll-val').textContent  = (d.roll||0).toFixed(1);
  document.getElementById('pitch-val').textContent = (d.pitch||0).toFixed(1);
  document.getElementById('yaw-val').textContent   = (d.yaw||0).toFixed(1);
  document.getElementById('mag-mode').textContent  =
    'Fusion mode: ' + (d.mag_sat ? '6DoF (mag saturated — move away from metal)' : '9DoF (mag+accel+gyro)');

  // Raw IMU
  document.getElementById('ax').textContent   = (d.ax||0).toFixed(3);
  document.getElementById('ay').textContent   = (d.ay||0).toFixed(3);
  document.getElementById('az').textContent   = (d.az||0).toFixed(3);
  document.getElementById('gx').textContent   = (d.gx||0).toFixed(2);
  document.getElementById('gy').textContent   = (d.gy||0).toFixed(2);
  document.getElementById('gz').textContent   = (d.gz||0).toFixed(2);
  document.getElementById('magx').textContent = (d.mx||0).toFixed(3);
  document.getElementById('magy').textContent = (d.my||0).toFixed(3);
  document.getElementById('magz').textContent = (d.mz||0).toFixed(3);

  // Footer
  document.getElementById('uptime').textContent   = Math.floor((d.timestamp||0)/1000);
  document.getElementById('pkt-count').textContent = packetCount;

  // Path
  pathPts.push({x: d.x||0, y: d.y||0});
  if (pathPts.length > PATH_MAX) pathPts.shift();
  drawMap();

  // Altitude history
  altHistory.push(d.z||0);
  if (altHistory.length > ALT_HISTORY_MAX) altHistory.shift();
  drawAltGraph();
}

// ── 2D Path Map ─────────────────────────────────────────────────────────────────
function drawMap() {
  const canvas = document.getElementById('map');
  const ctx = canvas.getContext('2d');
  const W = canvas.width, H = canvas.height;
  const CX = W/2, CY = H/2;

  // Auto-scale: find max extent of path
  let maxExt = 1.0;
  for (const p of pathPts) {
    maxExt = Math.max(maxExt, Math.abs(p.x), Math.abs(p.y));
  }
  // Round up to next 0.5m, leave 20% margin
  maxExt = Math.ceil(maxExt * 1.2 / 0.5) * 0.5;
  const scale = (W/2 - 20) / maxExt;  // pixels per metre
  document.getElementById('scale-val').textContent =
    (maxExt <= 5) ? '0.5m/div' : (maxExt <= 20 ? '2m/div' : '5m/div');

  ctx.clearRect(0, 0, W, H);

  // Background
  ctx.fillStyle = '#020702';
  ctx.fillRect(0, 0, W, H);

  // Grid lines
  ctx.strokeStyle = '#091409';
  ctx.lineWidth = 1;
  const gridStep = scale * (maxExt <= 5 ? 0.5 : maxExt <= 20 ? 2 : 5);
  for (let gx = CX % gridStep; gx < W; gx += gridStep) {
    ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, H); ctx.stroke();
  }
  for (let gy = CY % gridStep; gy < H; gy += gridStep) {
    ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(W, gy); ctx.stroke();
  }

  // Axis cross-hair
  ctx.strokeStyle = '#003800';
  ctx.lineWidth = 1;
  ctx.setLineDash([4,4]);
  ctx.beginPath(); ctx.moveTo(CX, 0); ctx.lineTo(CX, H); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(0, CY); ctx.lineTo(W, CY); ctx.stroke();
  ctx.setLineDash([]);

  // Axis labels
  ctx.fillStyle = '#004400';
  ctx.font = '10px Courier New';
  ctx.fillText('N', CX+4, 14);
  ctx.fillText('E', W-16, CY-4);

  // Path trail (fading green)
  if (pathPts.length > 1) {
    for (let i = 1; i < pathPts.length; i++) {
      const alpha = 0.2 + 0.8 * (i / pathPts.length);
      ctx.strokeStyle = `rgba(0,${Math.floor(100 + 100*alpha)},0,${alpha})`;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(CX + pathPts[i-1].x * scale, CY - pathPts[i-1].y * scale);
      ctx.lineTo(CX + pathPts[i].x   * scale, CY - pathPts[i].y   * scale);
      ctx.stroke();
    }
  }

  // Start marker (X)
  ctx.strokeStyle = '#006600';
  ctx.lineWidth = 2;
  const xs = 6;
  ctx.beginPath();
  ctx.moveTo(CX-xs, CY-xs); ctx.lineTo(CX+xs, CY+xs);
  ctx.moveTo(CX+xs, CY-xs); ctx.lineTo(CX-xs, CY+xs);
  ctx.stroke();

  // Current position (bright dot + direction tick)
  if (pathPts.length > 0) {
    const last = pathPts[pathPts.length-1];
    const px = CX + last.x * scale;
    const py = CY - last.y * scale;

    // Glow
    const grd = ctx.createRadialGradient(px, py, 0, px, py, 14);
    grd.addColorStop(0, 'rgba(0,255,65,0.3)');
    grd.addColorStop(1, 'rgba(0,255,65,0)');
    ctx.fillStyle = grd;
    ctx.beginPath(); ctx.arc(px, py, 14, 0, Math.PI*2); ctx.fill();

    // Dot
    ctx.fillStyle = '#00ff41';
    ctx.beginPath(); ctx.arc(px, py, 5, 0, Math.PI*2); ctx.fill();
  }
}

// ── Altitude Sparkline ──────────────────────────────────────────────────────────
function drawAltGraph() {
  const canvas = document.getElementById('alt-canvas');
  if (!canvas) return;
  const ctx = canvas.getContext('2d');
  const W = canvas.offsetWidth || 300;
  const H = canvas.offsetHeight || 80;
  canvas.width  = W;
  canvas.height = H;

  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = '#020702';
  ctx.fillRect(0, 0, W, H);

  if (altHistory.length < 2) return;

  let mn = altHistory[0], mx = altHistory[0];
  for (const v of altHistory) { mn = Math.min(mn,v); mx = Math.max(mx,v); }
  const range = Math.max(mx - mn, 0.5);

  // Zero line
  const zeroY = H - ((0 - mn) / range) * (H - 10) - 5;
  ctx.strokeStyle = '#003300';
  ctx.lineWidth = 1;
  ctx.setLineDash([3,3]);
  ctx.beginPath(); ctx.moveTo(0, zeroY); ctx.lineTo(W, zeroY); ctx.stroke();
  ctx.setLineDash([]);

  // Line
  ctx.beginPath();
  ctx.strokeStyle = '#00cc33';
  ctx.lineWidth = 2;
  for (let i = 0; i < altHistory.length; i++) {
    const x = (i / (ALT_HISTORY_MAX-1)) * W;
    const y = H - ((altHistory[i] - mn) / range) * (H - 10) - 5;
    i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
  }
  ctx.stroke();

  // Labels
  ctx.fillStyle = '#006600';
  ctx.font = '9px Courier New';
  ctx.fillText(mn.toFixed(2)+'m', 2, H-2);
  ctx.fillText(mx.toFixed(2)+'m', 2, 10);
}

// Start
connect();

// Redraw map on resize
window.addEventListener('resize', () => { drawMap(); drawAltGraph(); });
</script>
</body>
</html>
)NAND";

// =============================================================================
// MAX30100 Raw I2C Helpers
// =============================================================================
void maxWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(ADDR_MAX30100);
    Wire.write(reg); Wire.write(val);
    Wire.endTransmission();
}
uint8_t maxReadReg(uint8_t reg) {
    Wire.beginTransmission(ADDR_MAX30100);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0xFF;
    Wire.requestFrom((uint8_t)ADDR_MAX30100, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0xFF;
}
uint8_t maxFIFOSamplesAvailable() {
    uint8_t wr = maxReadReg(MAX_REG_FIFO_WR_PTR) & 0x0F;
    uint8_t rd = maxReadReg(MAX_REG_FIFO_RD_PTR) & 0x0F;
    return (wr - rd) & 0x0F;
}
bool maxReadOneSample(uint32_t &ir, uint32_t &red) {
    Wire.beginTransmission(ADDR_MAX30100);
    Wire.write(MAX_REG_FIFO_DATA);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)ADDR_MAX30100, (uint8_t)4) < 4) return false;
    ir  = ((uint32_t)Wire.read() << 8) | Wire.read();
    red = ((uint32_t)Wire.read() << 8) | Wire.read();
    return true;
}
// Returns true only when ≥1 fresh FIFO sample was read (FIX 1)
bool maxDrainFIFO() {
    uint8_t count = maxFIFOSamplesAvailable();
    if (count == 0) return false;
    bool got = false;
    for (uint8_t i = 0; i < count; i++) {
        uint32_t ir=0, red=0;
        if (maxReadOneSample(ir, red)) { irRaw=ir; redRaw=red; got=true; }
    }
    return got;
}
void maxClearFIFO() {
    maxWriteReg(MAX_REG_FIFO_WR_PTR, 0);
    maxWriteReg(MAX_REG_OVF_COUNTER, 0);
    maxWriteReg(MAX_REG_FIFO_RD_PTR, 0);
}
uint8_t i2cReadReg(uint8_t dev, uint8_t reg) {
    Wire.beginTransmission(dev); Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0xFF;
    Wire.requestFrom(dev, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0xFF;
}

// =============================================================================
// Sensor Init Functions
// =============================================================================
void initISM330DHCX() {
    Serial.print(F("[IMU] Init ISM330DHCX... "));
    if (!myISM.begin()) { Serial.println(F("FAIL")); while(1) delay(1000); }
    myISM.deviceReset();
    uint32_t t0 = millis();
    while (!myISM.getDeviceReset()) {
        if (millis()-t0 > 1000) { Serial.println(F("reset timeout")); while(1) delay(1000); }
        delay(1);
    }
    myISM.setDeviceConfig();        // MANDATORY: DEVICE_CONF=1 in CTRL9_XL
    myISM.setBlockDataUpdate();
    myISM.setAccelDataRate(ISM_XL_ODR_104Hz);
    myISM.setAccelFullScale(ISM_4g);
    myISM.setGyroDataRate(ISM_GY_ODR_104Hz);
    myISM.setGyroFullScale(ISM_500dps);
    myISM.setAccelFilterLP2();
    myISM.setAccelSlopeFilter(ISM_LP_ODR_DIV_100);
    myISM.setGyroFilterLP1();
    myISM.setGyroLP1Bandwidth(ISM_MEDIUM);
    ismOK = true;
    Serial.println(F("OK — 104Hz ±4g ±500dps"));
}

void initMMC5983MA() {
    Serial.print(F("[MAG] Init MMC5983MA... "));
    if (!myMag.begin()) { Serial.println(F("FAIL")); while(1) delay(1000); }
    myMag.softReset(); delay(20);
    magOK = true;
    Serial.println(F("OK — ±8G 18-bit"));
}

void initMPL3115A2() {
    Serial.print(F("[ALT] Init MPL3115A2... "));
    myPressure.begin();
    myPressure.setModeAltimeter();
    myPressure.setOversampleRate(7);
    myPressure.enableEventFlags();
    altOK = true;
    Serial.println(F("OK — Altimeter OSR=128 ±0.3m"));
}

void initMAX30100() {
    Serial.print(F("[HR]  Init MAX30100... "));
    uint8_t pid = maxReadReg(MAX_REG_PART_ID);
    if (pid != MAX30100_PART_ID_VAL) {
        Serial.printf("FAIL (Part ID=0x%02X)\n", pid); while(1) delay(1000);
    }
    maxWriteReg(MAX_REG_MODE_CONFIG, 0x40); delay(50);
    uint32_t t0 = millis();
    while (maxReadReg(MAX_REG_MODE_CONFIG) & 0x40) {
        if (millis()-t0 > 500) { Serial.println(F("reset timeout")); while(1) delay(1000); }
        delay(5);
    }
    maxClearFIFO();
    maxWriteReg(MAX_REG_SPO2_CONFIG, 0x47); // 16-bit, 100sps, 1600us
    maxWriteReg(MAX_REG_LED_CONFIG,  0xBB); // Red=37mA, IR=37mA
    maxWriteReg(MAX_REG_MODE_CONFIG, 0x03); // SpO2 mode
    delay(20);
    hrOK = true;
    Serial.println(F("OK — Part ID=0x11, SpO2 mode, 100sps, LEDs=37mA"));
}

void initNavigation() {
    filter.begin(IMU_ODR_HZ);
    filter.setBeta(MADGWICK_BETA);
    baseline_alt = myPressure.readAltitude();
    vel_x = vel_y = vel_z = 0;
    pos_x = pos_y = pos_z = 0;
    Serial.printf("[NAV] Baseline alt=%.2fm  beta=%.4f\n", baseline_alt, MADGWICK_BETA);
}

// =============================================================================
// Sensor Read Functions
// =============================================================================
void readISM330DHCX() {
    if (!ismOK || !myISM.checkStatus()) return;
    myISM.getAccel(&accelData); myISM.getGyro(&gyroData);
    ax_g   = accelData.xData * 0.001f;
    ay_g   = accelData.yData * 0.001f;
    az_g   = accelData.zData * 0.001f;
    gx_dps = gyroData.xData  * 0.001f;
    gy_dps = gyroData.yData  * 0.001f;
    gz_dps = gyroData.zData  * 0.001f;
}

void readMMC5983MA() {
    if (!magOK) return;
    uint32_t rawX=0, rawY=0, rawZ=0;
    myMag.getMeasurementXYZ(&rawX, &rawY, &rawZ);
    mx_G =  ((float)rawX / 131072.0f) * 8.0f;
    my_G =  ((float)rawY / 131072.0f) * 8.0f;
    mz_G = -((float)rawZ / 131072.0f) * 8.0f;  // negate Z per SmartElex manual
}

void readMPL3115A2() {
    if (!altOK) return;
    altitude_m    = myPressure.readAltitude();
    temperature_C = myPressure.readTemp();
}

// MAX30100 FIFO drain + beat detection (FIX 1+2+3)
void readMAX30100() {
    if (!hrOK) return;
    bool got = maxDrainFIFO();
    if (!got) return;

    // Push to SpO2 ring buffer (FIX 2)
    spo2RingIR[spo2RingHead]  = irRaw;
    spo2RingRed[spo2RingHead] = redRaw;
    spo2RingHead = (spo2RingHead + 1) % SPO2_RING_SIZE;
    if (spo2RingCount < SPO2_RING_SIZE) spo2RingCount++;

    // Beat detection only on fresh, above-threshold samples (FIX 3)
    if (irRaw > FINGER_THRESHOLD) {
        if (checkForBeat((long)irRaw)) {
            long delta = millis() - lastBeat;
            lastBeat   = millis();
            beatsPerMinute = 60000.0f / (float)delta;
            if (beatsPerMinute >= 20.0f && beatsPerMinute <= 250.0f) {
                rates[rateSpot++] = (byte)beatsPerMinute;
                rateSpot %= RATE_SIZE;
                beatAvg = 0;
                for (byte x = 0; x < RATE_SIZE; x++) beatAvg += rates[x];
                beatAvg /= RATE_SIZE;
            }
        }
    } else {
        beatsPerMinute = 0; beatAvg = 0; lastBeat = millis();
        for (byte x = 0; x < RATE_SIZE; x++) rates[x] = 0;
        rateSpot = 0;
    }
}

// Non-blocking SpO2 from ring buffer (FIX 2)
void updateSpO2() {
    if (spo2RingCount < SPO2_RING_SIZE) { spo2Valid=0; return; }
    uint32_t irSnap[SPO2_RING_SIZE], rdSnap[SPO2_RING_SIZE];
    for (int i=0; i<SPO2_RING_SIZE; i++) {
        int idx = (spo2RingHead + i) % SPO2_RING_SIZE;
        irSnap[i] = spo2RingIR[idx];
        rdSnap[i] = spo2RingRed[idx];
    }
    for (int i=0; i<SPO2_RING_SIZE; i++) {
        if (irSnap[i] < FINGER_THRESHOLD) { spo2Valid=0; return; }
    }
    uint64_t irSum=0, rdSum=0;
    uint32_t irMax=0, irMin=UINT32_MAX, rdMax=0, rdMin=UINT32_MAX;
    for (int i=0; i<SPO2_RING_SIZE; i++) {
        irSum += irSnap[i]; rdSum += rdSnap[i];
        if (irSnap[i]>irMax) irMax=irSnap[i]; if (irSnap[i]<irMin) irMin=irSnap[i];
        if (rdSnap[i]>rdMax) rdMax=rdSnap[i]; if (rdSnap[i]<rdMin) rdMin=rdSnap[i];
    }
    float irDC=(float)(irSum/SPO2_RING_SIZE), rdDC=(float)(rdSum/SPO2_RING_SIZE);
    float irAC=(irMax-irMin)/2.0f, rdAC=(rdMax-rdMin)/2.0f;
    if (irAC < 50.0f) { spo2Valid=0; return; }
    float R = (rdAC/rdDC)/(irAC/irDC);
    int32_t sp = (int32_t)(110.0f - 25.0f*R);
    if (sp>100) sp=100; if (sp<80) sp=80;
    spo2Value = sp; spo2Valid = 1;
}

// =============================================================================
// Navigation Update — Madgwick + Dead Reckoning
// Mag saturation guard: auto 6DoF when mag > 7G (FIX for yaw spin)
// =============================================================================
void updateNavigation() {
    if (!ismOK || !magOK) return;

    float gx = gx_dps * DEG_TO_RAD;
    float gy = gy_dps * DEG_TO_RAD;
    float gz = gz_dps * DEG_TO_RAD;
    float ax = ax_g, ay = ay_g, az = az_g;
    float mx = mx_G, my = my_G, mz = mz_G;

    // ── Mag saturation guard ─────────────────────────────────────────────────
    // Earth's field is 0.25–0.65G. Readings >7G = USB/metal interference.
    // Fall back to 6DoF (accel+gyro) to stop the 5°/s yaw spin.
    float magMag = sqrtf(mx*mx + my*my + mz*mz);
    magSaturated = (magMag > MAG_SAT_THRESHOLD || magMag < 0.05f);

    if (magSaturated) {
        filter.updateIMU(gx, gy, gz, ax, ay, az);   // 6DoF fallback
    } else {
        filter.update(gx, gy, gz, ax, ay, az, mx, my, mz);  // full 9DoF
    }

    roll  = filter.getRoll();
    pitch = filter.getPitch();
    yaw   = filter.getYaw();

    // World-frame rotation using quaternion
    float q0=filter.q0, q1=filter.q1, q2=filter.q2, q3=filter.q3;
    float ax_w = 2.0f*(q1*q3 - q0*q2) * 9.81f;
    float ay_w = 2.0f*(q2*q3 + q0*q1) * 9.81f;
    float az_w = (q0*q0 - q1*q1 - q2*q2 + q3*q3) * 9.81f;

    float ax_lin = ax_w;
    float ay_lin = ay_w;
    float az_lin = az_w - 9.81f;

    // ZUPT
    float accel_mag = sqrtf(ax*ax + ay*ay + az*az);
    bool stat = (fabsf(accel_mag - 1.0f) < ZUPT_THRESHOLD);
    if (stat) { vel_x=vel_y=vel_z=0.0f; }

    if (!stat) {
        vel_x += ax_lin * IMU_DT; vel_y += ay_lin * IMU_DT; vel_z += az_lin * IMU_DT;
        pos_x += vel_x  * IMU_DT; pos_y += vel_y  * IMU_DT; pos_z += vel_z  * IMU_DT;
    }

    // Baro altitude fusion
    if (altOK) {
        float baro_z = altitude_m - baseline_alt;
        pos_z = BARO_ALPHA * pos_z + (1.0f - BARO_ALPHA) * baro_z;
    }
}

// =============================================================================
// Determine status string for dashboard badge
// =============================================================================
const char* getNavStatus() {
    if (beatAvg > 100) return "HIGH_HR";
    if (fabsf(altitude_m - baseline_alt) > 1.5f) return "ALT_CHANGE";
    float am = sqrtf(ax_g*ax_g + ay_g*ay_g + az_g*az_g);
    return (fabsf(am - 1.0f) < ZUPT_THRESHOLD) ? "STATIONARY" : "MOVING";
}

// =============================================================================
// WebSocket Event Handler
// =============================================================================
void onWsEvent(AsyncWebSocket* svr, AsyncWebSocketClient* client,
               AwsEventType type, void* arg, uint8_t* data, size_t len) {
    if      (type == WS_EVT_CONNECT)    Serial.printf("[WS] Client %u connected\n", client->id());
    else if (type == WS_EVT_DISCONNECT) Serial.printf("[WS] Client %u disconnected\n", client->id());
}

// =============================================================================
// Send WebSocket JSON payload at 10Hz
// =============================================================================
void sendWebSocketUpdate() {
    if (!ws.count()) return;   // no clients — skip

    char json[640];
    snprintf(json, sizeof(json),
        "{"
        "\"x\":%.4f,\"y\":%.4f,\"z\":%.4f,"
        "\"heading\":%.1f,\"altitude\":%.2f,\"temp\":%.1f,"
        "\"hr\":%d,\"spo2\":%d,"
        "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.1f,"
        "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
        "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
        "\"mx\":%.3f,\"my\":%.3f,\"mz\":%.3f,"
        "\"ir_raw\":%lu,"
        "\"mag_sat\":%s,"
        "\"status\":\"%s\","
        "\"timestamp\":%lu,"
        "\"block_index\":0,\"block_hash\":\"000000000000\""
        "}",
        pos_x, pos_y, pos_z,
        yaw, altitude_m, temperature_C,
        beatAvg, (spo2Valid ? (int)spo2Value : 0),
        roll, pitch, yaw,
        ax_g, ay_g, az_g,
        gx_dps, gy_dps, gz_dps,
        mx_G, my_G, mz_G,
        irRaw,
        magSaturated ? "true" : "false",
        getNavStatus(),
        millis()
    );

    ws.textAll(json);
}

// =============================================================================
// setup()
// =============================================================================
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println(F("\n=== NAND Navigators Phase 4 ===\n"));

    Wire.begin(21, 22);
    Wire.setClock(400000);
    delay(100);

    // ── Sensors ──
    initISM330DHCX(); delay(50);
    initMMC5983MA();  delay(50);
    initMPL3115A2();  delay(50);
    initMAX30100();   delay(50);
    altitude_m = myPressure.readAltitude();
    initNavigation();

    // ── WiFi Access Point ──
    Serial.printf("[WiFi] Starting AP: %s\n", WIFI_SSID);
    WiFi.softAP(WIFI_SSID, WIFI_PASS);
    IPAddress ip = WiFi.softAPIP();
    Serial.printf("[WiFi] AP IP: %s\n", ip.toString().c_str());

    // ── WebSocket ──
    ws.onEvent(onWsEvent);
    server.addHandler(&ws);

    // ── HTTP Routes ──
    // Root: serve embedded dashboard HTML
    server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
        req->send_P(200, "text/html", DASHBOARD_HTML);
    });

    // Health check
    server.on("/ping", HTTP_GET, [](AsyncWebServerRequest* req) {
        req->send(200, "text/plain", "NAND_Navigator OK");
    });

    server.begin();
    Serial.println(F("[HTTP] Server started"));
    Serial.println(F("\n=== System ready ==="));
    Serial.printf("Connect to WiFi: %s  Password: %s\n", WIFI_SSID, WIFI_PASS);
    Serial.printf("Open browser:    http://%s\n\n", ip.toString().c_str());

    lastISM = lastAlt = lastHR = lastWS = lastPrint = millis();
}

// =============================================================================
// loop()
// =============================================================================
void loop() {
    uint32_t now = millis();

    ws.cleanupClients();   // must call every loop — frees dead connections

    if (now - lastHR    >= HR_INTERVAL_MS)   { lastHR=now;    readMAX30100(); }
    if (now - lastISM   >= ISM_INTERVAL_MS)  { lastISM=now;   readISM330DHCX(); readMMC5983MA(); updateNavigation(); }
    if (now - lastAlt   >= ALT_INTERVAL_MS)  { lastAlt=now;   readMPL3115A2(); }
    if (now - lastWS    >= WS_INTERVAL_MS)   { lastWS=now;    updateSpO2(); sendWebSocketUpdate(); }
    if (now - lastPrint >= PRINT_INTERVAL_MS) {
        lastPrint = now;
        Serial.printf("[NAV] Pos X:%.3f Y:%.3f Z:%.3f  Yaw:%.1f  HR:%d  SpO2:%s  Mag:%s  Clients:%u\n",
            pos_x, pos_y, pos_z, yaw, beatAvg,
            spo2Valid ? String(spo2Value).c_str() : "--",
            magSaturated ? "SAT(6DoF)" : "OK(9DoF)",
            ws.count());
    }
}
