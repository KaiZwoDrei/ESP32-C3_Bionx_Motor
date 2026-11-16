#pragma once
#include <Arduino.h>
#include <Update.h>
#include <esp_system.h>
#include "driver/twai.h"
#include "mongoose/mongoose.h"
#include "02_bionx_motor.h"
#include "05_can_functions.h"
#include "10_bionxregg.h"

// ============================================================
// Single-File HTML / CSS / JS Dark-Mode Dashboard (kompakt)
// ============================================================
static const char INDEX_HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="de">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>BionX ESP32</title>
<style>
  :root {
    --bg: #0b1120; --card: #16203a; --border: #273352;
    --accent: #38bdf8; --accent2: #0284c7;
    --ok: #22c55e; --warn: #f59e0b; --err: #ef4444;
    --text: #f1f5f9; --muted: #8ea0bd;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: -apple-system, 'Segoe UI', Roboto, sans-serif;
    background: var(--bg); color: var(--text);
    padding: 12px; max-width: 860px; margin: 0 auto;
  }
  .header {
    background: var(--card); border: 1px solid var(--border);
    border-radius: 10px; padding: 10px 14px; margin-bottom: 12px;
    display: flex; flex-wrap: wrap; justify-content: space-between;
    align-items: center; gap: 10px;
  }
  .header h1 { font-size: 1.1rem; }
  .badge {
    display: inline-flex; align-items: center; gap: 6px;
    padding: 4px 10px; border-radius: 20px; font-size: .8rem; font-weight: 600;
    background: rgba(34,197,94,.12); color: var(--ok); border: 1px solid var(--ok);
  }
  .badge.offline { background: rgba(245,158,11,.12); color: var(--warn); border-color: var(--warn); }
  .badge.error { background: rgba(239,68,68,.12); color: var(--err); border-color: var(--err); }
  .dot { width: 9px; height: 9px; border-radius: 50%; background: var(--ok); box-shadow: 0 0 6px var(--ok); }
  .badge.offline .dot { background: var(--warn); box-shadow: 0 0 6px var(--warn); }
  .badge.error .dot { background: var(--err); box-shadow: 0 0 6px var(--err); }
  .btn-group { display: flex; gap: 6px; }
  button {
    background: var(--accent); color: #001018; border: none;
    padding: 7px 12px; font-weight: 600; border-radius: 6px;
    cursor: pointer; font-size: .85rem; transition: background .15s;
  }
  button:hover { background: var(--accent2); color: #fff; }
  button.danger { background: var(--err); color: #fff; }
  button.secondary { background: var(--border); color: var(--text); }
  button.mode-active { background: var(--ok); color: #001018; }
  .live { display: grid; grid-template-columns: 150px 1fr; gap: 12px; margin-bottom: 12px; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 12px; }
  .gauge-wrap { display: flex; flex-direction: column; align-items: center; justify-content: center; }
  .gauge { transform: rotate(-90deg); }
  .gauge-bg { stroke: var(--border); }
  .gauge-val { stroke: var(--accent); transition: stroke-dashoffset .3s; }
  .gauge-text { position: absolute; inset: 0; display: flex; flex-direction: column; align-items: center; justify-content: center; }
  .gauge-num { font-size: 1.6rem; font-weight: 700; color: var(--accent); }
  .gauge-label { font-size: .7rem; color: var(--muted); text-transform: uppercase; }
  .gauge-outer { position: relative; width: 130px; height: 130px; }
  .tiles { display: grid; grid-template-columns: repeat(auto-fit, minmax(95px, 1fr)); gap: 8px; }
  .tile { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 8px 10px; }
  .tile .lbl { font-size: .68rem; color: var(--muted); text-transform: uppercase; letter-spacing: .4px; }
  .tile .val { font-size: 1.25rem; font-weight: 700; color: var(--accent); }
  .tile .val.stale { color: var(--err); }
  .tile .sub { font-size: .7rem; color: var(--muted); }
  .sec { font-size: .95rem; margin: 14px 0 8px; color: var(--accent); border-bottom: 1px solid var(--border); padding-bottom: 4px; }
  .form-group { margin-bottom: 10px; }
  .form-group label { display: block; font-size: .8rem; color: var(--muted); margin-bottom: 3px; }
  .form-row { display: flex; gap: 8px; align-items: center; }
  input[type="number"], input[type="text"], select {
    background: var(--bg); border: 1px solid var(--border); color: var(--text);
    padding: 6px 10px; border-radius: 6px; font-size: .9rem; width: 100%;
  }
  input[type="range"] { flex: 1; accent-color: var(--accent); }
  .progress-bar { width: 100%; height: 8px; background: var(--bg); border-radius: 4px; overflow: hidden; margin-top: 6px; display: none; }
  .progress-fill { height: 100%; background: var(--accent); width: 0%; transition: width .2s; }
  .warn-text { margin-top: 6px; font-size: .78rem; color: var(--warn); }
  .mono { font-family: monospace; font-size: .85rem; color: var(--accent); margin-top: 8px; }
  .mrow {
    display: grid; grid-template-columns: 1fr auto auto auto;
    gap: 8px; align-items: center; padding: 6px 4px;
    border-bottom: 1px solid var(--border); font-size: .85rem;
  }
  .mrow:last-child { border-bottom: none; }
  .mrow .mval { font-weight: 700; color: var(--accent); text-align: right; min-width: 70px; }
  .mrow .munit { color: var(--muted); font-size: .75rem; min-width: 34px; }
  .mrow button { padding: 3px 10px; font-size: .75rem; background: var(--border); color: var(--text); }
  .mrow button:hover { background: var(--accent); color: #001018; }
  .mrow .mval.err { color: var(--err); }
  .srow {
    display: grid; grid-template-columns: 100px 70px 1fr 70px auto auto;
    gap: 8px; align-items: center; padding: 8px 4px;
    border-bottom: 1px solid var(--border); font-size: .85rem;
  }
  .srow:last-child { border-bottom: none; }
  .srow .scur { font-weight: 700; color: var(--ok); text-align: right; font-size: .78rem; }
  .srow .scur.err { color: var(--err); }
  .srow input[type="number"] { padding: 4px 6px; font-size: .85rem; }
  .srow button { padding: 5px 9px; font-size: .72rem; }
  @media (max-width: 640px) {
    .srow { grid-template-columns: 80px 60px 1fr 55px auto auto; }
    .live { grid-template-columns: 1fr; }
    .gauge-wrap { flex-direction: row; gap: 12px; }
  }
</style>
</head>
<body>

<div class="header">
  <div style="display:flex;align-items:center;gap:10px">
    <h1>⚡ BionX</h1>
    <span class="badge" id="statusbadge"><span class="dot" id="statusDot"></span><span id="statusText">Verbinde…</span></span>
  </div>
  <div class="btn-group">
    <button class="secondary" onclick="triggerResetCAN()">Reset CAN</button>
    <button class="danger" onclick="triggerReboot()">Reboot</button>
  </div>
</div>

<div class="live">
  <div class="card gauge-wrap">
    <div class="gauge-outer">
      <svg class="gauge" width="130" height="130" viewBox="0 0 130 130">
        <circle class="gauge-bg" cx="65" cy="65" r="54" fill="none" stroke-width="12"/>
        <circle class="gauge-val" id="gaugeArc" cx="65" cy="65" r="54" fill="none" stroke-width="12"
                stroke-linecap="round" stroke-dasharray="339.3" stroke-dashoffset="339.3"/>
      </svg>
      <div class="gauge-text">
        <div class="gauge-num" id="gaugeNum">0</div>
        <div class="gauge-label">Assist %</div>
      </div>
    </div>
  </div>
  <div class="tiles">
    <div class="tile"><div class="lbl">Speed</div><div class="val" id="valKmh">0.0</div><div class="sub" id="valRpm">0 RPM</div></div>
    <div class="tile"><div class="lbl">Power</div><div class="val" id="valWatt">0</div><div class="sub">Watt</div></div>
    <div class="tile"><div class="lbl">Temp</div><div class="val" id="valTemp">0</div><div class="sub">°C · St: <span id="valStatus">0</span></div></div>
    <div class="tile"><div class="lbl">Torque</div><div class="val" id="valTorque">0</div><div class="sub">raw</div></div>
    <div class="tile"><div class="lbl">Spannung</div><div class="val" id="valVolt">0.0</div><div class="sub">Volt</div></div>
    <div class="tile"><div class="lbl">Bremse</div><div class="val" id="valBrake" style="font-size:1rem">offen</div><div class="sub">Soll: <span id="valTarget">0</span></div></div>
  </div>
</div>

<div class="sec">🧪 Motorassist-Test</div>
<div class="card">
  <div class="form-row" style="margin-bottom:10px">
    <button id="btnModeSlider" class="mode-active" onclick="setControlMode(2)">Slider</button>
    <button id="btnModeTorque" class="secondary" onclick="setControlMode(1)">Torque (4ms)</button>
    <button class="danger" style="margin-left:auto" onclick="stopConfigTest()">Stop</button>
  </div>
  <div id="sliderSection">
    <div class="form-group">
      <label>Assistenz: <span id="cfgAssistVal">0</span> %</label>
      <input type="range" id="cfgAssistSlider" min="0" max="100" value="0" step="1" oninput="setConfigTest()">
    </div>
    <div class="form-group">
      <label>Reku-Limit bei Bremse: <span id="cfgRegenVal">30</span> %</label>
      <input type="range" id="cfgRegenSlider" min="0" max="100" value="30" step="1" oninput="setConfigTest()">
    </div>
  </div>
  <div id="torqueInfo" style="display:none; font-size:.8rem; color:var(--muted)">
    Torque-Modus aktiv: 4-ms-Regelung steuert den Motor. Bremse = Rekuperation.
  </div>
  <div class="warn-text">Nur mit angehobenem, fixiertem Rad testen.</div>
</div>

<div class="sec">📊 Messwerte einlesen</div>
<div class="card">
  <div class="form-row" style="margin-bottom:8px">
    <button class="secondary" onclick="readAllMeasurements()">Alle einlesen</button>
    <span id="measStatus" style="font-size:.75rem;color:var(--muted)"></span>
  </div>
  <div id="measList"></div>
</div>

<div class="sec">⚙️ Einstellungen</div>
<div class="card" id="settingsList"></div>

<div class="sec">🔧 CAN-Register (frei)</div>
<div class="card">
  <div class="form-row" style="margin-bottom:8px">
    <div style="flex:1">
      <label style="font-size:.75rem;color:var(--muted)">Gerät</label>
      <select id="rawdevice">
        <option value="32">Motor (0x20)</option>
        <option value="16">Akku (0x10)</option>
      </select>
    </div>
    <div style="flex:1">
      <label style="font-size:.75rem;color:var(--muted)">Register (Hex/Dez)</label>
      <input type="text" id="rawreg" placeholder="0x8B oder 139">
    </div>
    <div style="flex:1">
      <label style="font-size:.75rem;color:var(--muted)">Wert (Hex/Dez)</label>
      <input type="text" id="rawval" placeholder="0x19 oder 25">
    </div>
  </div>
  <div class="form-row">
    <label style="font-size:.75rem"><input type="checkbox" id="rawunlock" checked> Unlock</label>
    <div style="margin-left:auto;display:flex;gap:6px">
      <button class="secondary" onclick="readRawReg()">Lesen</button>
      <button onclick="writeRawReg()">Schreiben</button>
    </div>
  </div>
  <div id="rawresult" class="mono"></div>
</div>

<div class="sec">🩺 Diagnose</div>
<div class="card">
  <div class="form-row" style="margin-bottom:8px">
    <button class="secondary" onclick="fetchDiag()">Aktualisieren</button>
    <label style="font-size:.75rem"><input type="checkbox" id="diagAuto"> alle 2 s</label>
    <span id="diagStatus" style="font-size:.75rem;color:var(--muted);margin-left:auto"></span>
  </div>
  <div id="diagOut" class="mono" style="font-size:.75rem;line-height:1.5"></div>
</div>

<div class="sec">📦 OTA Update</div>
<div class="card">
  <div class="form-row">
    <input type="file" id="otafile" accept=".bin">
    <button onclick="uploadFirmware()">Flash</button>
  </div>
  <div class="progress-bar" id="otaprogress"><div class="progress-fill" id="otafill"></div></div>
  <div id="otastatus" style="margin-top:6px;font-size:.75rem;color:var(--muted)"></div>
</div>

<script>
/* ================================================================
   WICHTIG: Alle Konstanten/Variablen ZUERST deklarieren,
   bevor sie in Funktionen oder Event-Handlern benutzt werden.
   ================================================================ */

/* ================= Basis ================= */
function parseHexOrDec(val) {
  if (typeof val === 'string' && val.trim().toLowerCase().startsWith('0x'))
    return parseInt(val, 16);
  return parseInt(val, 10);
}

/* ================= Konstanten ================= */
const RPM_FACTOR = 9.091;   // Registerfaktor raw -> rpm
const WHEEL_CIRC_M = 2.1;   // Radumfang in m (fuer Messwert-Umrechnung)
const TILE_IDS = ['valKmh','valWatt','valTemp','valTorque','valVolt'];
const GAUGE_LEN = 339.3;    // 2*PI*54

/* ================= Zustandsvariablen ================= */
let wheelCircM = 2.1;       // Fallback bis Telemetrie den echten Wert liefert
let offlineStreak = 0;
let configTestPending = false;

/* ================= CAN-Badge ================= */
function updateCanBadge(online) {
  const badge = document.getElementById('statusbadge');
  const txt = document.getElementById('statusText');
  if (online) {
    offlineStreak = 0;
    badge.className = 'badge';
    txt.textContent = 'Motor Verbunden';
  } else {
    offlineStreak++;
    if (offlineStreak >= 3) {
      badge.className = 'badge offline';
      txt.textContent = 'Motor Offline';
    }
  }
}
function setEspOffline() {
  document.getElementById('statusbadge').className = 'badge error';
  document.getElementById('statusText').textContent = 'ESP Offline';
}

/* ================= Gauge ================= */
function setGauge(pct) {
  pct = Math.max(0, Math.min(100, pct));
  document.getElementById('gaugeArc').style.strokeDashoffset = GAUGE_LEN * (1 - pct / 100);
  document.getElementById('gaugeNum').textContent = Math.round(pct);
}

/* ================= Live-Telemetrie ================= */
async function fetchTelemetry() {
  try {
    let res = await fetch('/api/telemetry');
    let data = await res.json();
    updateCanBadge(data.canMotorOnline);

    // Echten Radumfang uebernehmen, sobald geliefert
    if (data.wheelCircMm > 0) wheelCircM = data.wheelCircMm / 1000;

    // raw * 9.091 = rpm; rpm * Umfang * 60/1000 = km/h
    let rpm = (data.motorSpeed || 0) * RPM_FACTOR;
    document.getElementById('valKmh').textContent = (rpm * wheelCircM * 60 / 1000).toFixed(1);
    document.getElementById('valRpm').textContent = Math.round(rpm) + ' RPM';
    document.getElementById('valWatt').textContent = data.currentMotorPower || 0;
    document.getElementById('valTemp').textContent = data.motorTemperature || 0;
    document.getElementById('valStatus').textContent = data.motorStatus || 0;
    document.getElementById('valTorque').textContent = data.rawTorque || 0;
    document.getElementById('valVolt').textContent = ((data.motorVoltage || 0) / 1000).toFixed(1);
    document.getElementById('valBrake').textContent = data.brakePressed ? 'GEBREMST' : 'offen';
    document.getElementById('valTarget').textContent = data.testLevel || 0;

    let assist = data.controlMode === 1 ? (data.motorlevel || 0) : Math.abs(data.testLevel || 0);
    setGauge(assist);

    const isTorque = data.controlMode === 1;
    document.getElementById('btnModeTorque').className = isTorque ? 'mode-active' : 'secondary';
    document.getElementById('btnModeSlider').className = isTorque ? 'secondary' : 'mode-active';
    document.getElementById('sliderSection').style.display = isTorque ? 'none' : 'block';
    document.getElementById('torqueInfo').style.display = isTorque ? 'block' : 'none';

    TILE_IDS.forEach(id => document.getElementById(id).classList.remove('stale'));
  } catch(e) {
    TILE_IDS.forEach(id => document.getElementById(id).classList.add('stale'));
    setEspOffline();
  }
}

/* ================= Messwerte ================= */
const MOTOR_STATUS_TEXT = {
  0: 'Running', 1: 'NoCommand', 2: 'Startup', 3: 'I2CShutOff',
  4: 'AntiBackward', 5: 'AlarmRegen', 6: 'AlarmShort',
  7: 'OverSpeedI', 8: 'OverSpeedV', 9: 'V12UVP', 10: 'V12OVP',
  11: 'VPwrUVP', 12: 'VPwrOVP', 13: 'OCProtect',
  14: 'BadStatorPN', 15: 'HallError'
};

const MEASUREMENTS = [
  { name: 'Geschwindigkeit', dev: 32, reg: 0x11, scale: RPM_FACTOR * WHEEL_CIRC_M * 60 / 1000, unit: 'km/h', dec: 1 },
  { name: 'Leistungsmesser',  dev: 32, reg: 0x14, scale: 1.5625, unit: '%',  dec: 1 },
  { name: 'Motortemperatur',  dev: 32, reg: 0x16, scale: 1,      unit: '°C', dec: 0 },
  { name: 'Pedalkraft',       dev: 32, reg: 0x21, scale: 1.5625, unit: '%',  dec: 1 },
  { name: 'Sensor RPM',       dev: 32, reg: 0xC8, scale: RPM_FACTOR, unit: 'rpm', dec: 0 },
  { name: 'Sensor Noise',     dev: 32, regs: [0xC4, 0xC5], scale: 0.0015259, unit: '%', dec: 2 },
  { name: 'Sensor Delay',     dev: 32, regs: [0xC6, 0xC7], scale: 0.001, unit: 's', dec: 3 },
  { name: 'Motorstatus',      dev: 32, reg: 0x47, unit: '', text: v => MOTOR_STATUS_TEXT[v] || ('Code ' + v) },
  { name: 'Motorspannung',    dev: 32, regs: [0x70, 0x71], scale: 0.001, unit: 'V', dec: 2 },
  { name: '12V-Spannung',     dev: 32, regs: [0x72, 0x73], scale: 0.001, unit: 'V', dec: 2 },
  { name: '5V-Spannung',      dev: 32, regs: [0x74, 0x75], scale: 0.001, unit: 'V', dec: 2 },
  { name: 'Max Entladestrom', dev: 32, regs: [0x7A, 0x7B], scale: 0.001, unit: 'A', dec: 1 },
  { name: 'Max Reku-Strom',   dev: 32, regs: [0x7C, 0x7D], scale: 0.001, unit: 'A', dec: 1 },
  { name: 'Assist Offslope',  dev: 32, regs: [0xD0, 0xD1], scale: 3.05, unit: '%/s', dec: 1 },
  { name: 'Reku ab RPM',      dev: 32, reg: 0xD2, scale: RPM_FACTOR, unit: 'rpm', dec: 0 },
  { name: 'Derate Delta',     dev: 32, reg: 0xD3, scale: RPM_FACTOR, unit: 'rpm', dec: 0 },
  { name: 'Kilometerstand',   dev: 32, regs: [0x84, 0x85], scale: 1, unit: 'km', dec: 0 },
  { name: 'Betriebsstunden',  dev: 32, regs: [0x86, 0x87], scale: 1, unit: 'h',  dec: 0 },
  { name: 'SW-Version',       dev: 32, reg: 0x20, unit: '' },
  { name: 'Akku-SoC',         dev: 16, reg: 0x30, scale: 1, unit: '%', dec: 0 },
  { name: 'Akkuspannung',     dev: 16, regs: [0xA6, 0xA7], scale: 0.001, unit: 'V', dec: 2 },
  { name: 'Akkustrom',        dev: 16, regs: [0x1E, 0x1F], scale: 0.001, unit: 'A', dec: 2, signed: true },
];

function buildMeasurementList() {
  document.getElementById('measList').innerHTML = MEASUREMENTS.map((m, i) => `
    <div class="mrow">
      <div class="mname">${m.name}</div>
      <div class="mval" id="mval${i}">–</div>
      <div class="munit">${m.unit || ''}</div>
      <button onclick="readMeasurement(${i})">Lesen</button>
    </div>`).join('');
}

async function apiRead(dev, reg) {
  const res = await fetch(`/api/read?id=${dev}&reg=${reg}`);
  const json = await res.json();
  if (!json.success) throw new Error('read failed');
  return json.val;
}

async function readMeasurement(i) {
  const m = MEASUREMENTS[i];
  const el = document.getElementById('mval' + i);
  el.classList.remove('err');
  el.textContent = '…';
  try {
    let raw;
    if (m.regs) {
      const hi = await apiRead(m.dev, m.regs[0]);
      const lo = await apiRead(m.dev, m.regs[1]);
      raw = (hi << 8) | lo;
      if (m.signed && raw >= 0x8000) raw -= 0x10000;
    } else {
      raw = await apiRead(m.dev, m.reg);
    }
    if (m.text) el.textContent = m.text(raw);
    else el.textContent = (raw * (m.scale !== undefined ? m.scale : 1)).toFixed(m.dec || 0);
  } catch (e) {
    el.textContent = 'Fehler';
    el.classList.add('err');
  }
}

async function readAllMeasurements() {
  const status = document.getElementById('measStatus');
  for (let i = 0; i < MEASUREMENTS.length; i++) {
    status.textContent = `Lese ${i + 1}/${MEASUREMENTS.length}…`;
    await readMeasurement(i);
    await new Promise(r => setTimeout(r, 60));
  }
  status.textContent = 'Fertig';
  setTimeout(() => status.textContent = '', 3000);
}

/* ================= Einstellungen ================= */
const SETTINGS = [
  { name: 'Max Speed', unit: 'km/h', dev: 32, reg: 0x8B,
    min: 20, max: 60, step: 1, def: 25, toRaw: v => v, fromRaw: v => v },
  { name: 'Torque Gain', unit: '%', dev: 32, reg: 0xCE,
    min: 0, max: 200, step: 25, def: 100, toRaw: v => v, fromRaw: v => v },
  { name: 'Radumfang', unit: 'mm', dev: 32, regs: [0x44, 0x45],
    min: 1500, max: 2300, step: 10, def: 2100, toRaw: v => v, fromRaw: v => v },
  { name: 'Max Discharge', unit: 'A', dev: 32, regs: [0x7A, 0x7B],
    min: 5, max: 40, step: 0.5, def: 30, toRaw: v => Math.round(v * 1000), fromRaw: v => v / 1000 },
  { name: 'Max Regen', unit: 'A', dev: 32, regs: [0x7C, 0x7D],
    min: 1, max: 20, step: 0.5, def: 10, toRaw: v => Math.round(v * 1000), fromRaw: v => v / 1000 },
];

async function apiWrite(dev, reg, val, unlock) {
  const res = await fetch('/api/write', {
    method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({id: dev, reg: reg, val: val, unlock: unlock})
  });
  return (await res.json()).success;
}

function buildSettingsList() {
  document.getElementById('settingsList').innerHTML = SETTINGS.map((s, i) => `
    <div class="srow">
      <div class="sname">${s.name}</div>
      <div class="scur" id="scur${i}">?</div>
      <input type="range" id="sslider${i}" min="${s.min}" max="${s.max}" step="${s.step}" value="${s.def}"
             oninput="syncSetting(${i}, 'slider')">
      <input type="number" id="snum${i}" min="${s.min}" max="${s.max}" step="${s.step}" value="${s.def}"
             oninput="syncSetting(${i}, 'num')">
      <button class="secondary" onclick="readSetting(${i})">Lesen</button>
      <button onclick="writeSetting(${i})">Write</button>
    </div>`).join('');
}

function syncSetting(i, src) {
  const v = src === 'slider'
    ? document.getElementById('sslider' + i).value
    : document.getElementById('snum' + i).value;
  document.getElementById('sslider' + i).value = v;
  document.getElementById('snum' + i).value = v;
}

async function writeSetting(i) {
  const s = SETTINGS[i];
  const raw = s.toRaw(parseFloat(document.getElementById('snum' + i).value));
  let ok;
  if (s.regs) {
    ok = await apiWrite(s.dev, s.regs[0], (raw >> 8) & 0xFF, true)
      && await apiWrite(s.dev, s.regs[1], raw & 0xFF, true);
  } else {
    ok = await apiWrite(s.dev, s.reg, raw, true);
  }
  const el = document.getElementById('scur' + i);
  if (ok) {
    el.textContent = document.getElementById('snum' + i).value + ' ' + s.unit;
    el.classList.remove('err');
  } else {
    el.textContent = 'Fehler';
    el.classList.add('err');
  }
}

async function readSetting(i) {
  const s = SETTINGS[i];
  const el = document.getElementById('scur' + i);
  el.classList.remove('err');
  el.textContent = '…';
  try {
    let raw;
    if (s.regs) {
      raw = (await apiRead(s.dev, s.regs[0]) << 8) | await apiRead(s.dev, s.regs[1]);
    } else {
      raw = await apiRead(s.dev, s.reg);
    }
    const v = s.fromRaw(raw);
    el.textContent = v + ' ' + s.unit;
    document.getElementById('sslider' + i).value = v;
    document.getElementById('snum' + i).value = v;
  } catch (e) {
    el.textContent = 'Fehler';
    el.classList.add('err');
  }
}

/* ================= Test-Steuerung ================= */
async function setControlMode(mode) {
  try {
    await fetch('/api/config-mode', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({mode: mode})
    });
  } catch(e) {}
}

function getConfigTestPayload() {
  return {
    level: Number(document.getElementById('cfgAssistSlider').value),
    regen: Number(document.getElementById('cfgRegenSlider').value),
    enabled: true
  };
}
async function setConfigTest() {
  document.getElementById('cfgAssistVal').innerText = document.getElementById('cfgAssistSlider').value;
  document.getElementById('cfgRegenVal').innerText = document.getElementById('cfgRegenSlider').value;
  if (configTestPending) return;
  configTestPending = true;
  const payload = getConfigTestPayload();
  try {
    await fetch('/api/config-test', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload)
    });
  } finally {
    configTestPending = false;
    const now = getConfigTestPayload();
    if (now.level !== payload.level || now.regen !== payload.regen) setConfigTest();
  }
}
function stopConfigTest() {
  document.getElementById('cfgAssistSlider').value = 0;
  document.getElementById('cfgRegenSlider').value = 0;
  document.getElementById('cfgAssistVal').innerText = '0';
  document.getElementById('cfgRegenVal').innerText = '0';
  fetch('/api/config-test', {method:'POST', headers:{'Content-Type':'application/json'},
    body: JSON.stringify({level:0, regen:0, enabled:false})});
  fetch('/api/config-mode', {method:'POST', headers:{'Content-Type':'application/json'},
    body: JSON.stringify({mode:0})});
}

/* ================= CAN Raw / System / OTA ================= */
async function readRawReg() {
  let dev = parseInt(document.getElementById('rawdevice').value);
  let reg = parseHexOrDec(document.getElementById('rawreg').value);
  if (isNaN(reg)) { alert('Register ungültig (z.B. 0x8B oder 139)'); return; }
  let res = await fetch(`/api/read?id=${dev}&reg=${reg}`);
  let json = await res.json();
  if (json.success) {
    document.getElementById('rawval').value = json.val;
    document.getElementById('rawresult').innerText =
      `OK: 0x${reg.toString(16).toUpperCase()} = ${json.val} (0x${json.val.toString(16).toUpperCase()})`;
  } else {
    document.getElementById('rawresult').innerText = `Fehler: 0x${reg.toString(16).toUpperCase()}`;
  }
}
async function writeRawReg() {
  let dev = parseInt(document.getElementById('rawdevice').value);
  let reg = parseHexOrDec(document.getElementById('rawreg').value);
  let val = parseHexOrDec(document.getElementById('rawval').value);
  let unlock = document.getElementById('rawunlock').checked;
  if (isNaN(reg) || isNaN(val)) { alert('Register/Wert ungültig'); return; }
  let ok = await apiWrite(dev, reg, val, unlock);
  document.getElementById('rawresult').innerText = ok ?
    `Write OK: 0x${reg.toString(16).toUpperCase()} = ${val}` : 'Write fehlgeschlagen!';
}
async function triggerResetCAN() {
  if (confirm('CAN Bus resetten?')) {
    await fetch('/api/resetcan', {method: 'POST'});
    alert('CAN Reset ausgelöst.');
  }
}
async function triggerReboot() {
  if (confirm('ESP32 neu starten?')) {
    await fetch('/api/reboot', {method: 'POST'});
    alert('ESP32 startet neu...');
  }
}
/* ================= Diagnose ================= */
const RESET_REASON_TEXT = {
  0: 'unbekannt', 1: 'Einschalten', 2: 'externer Pin', 3: 'Software (esp_restart)',
  4: 'Absturz (Panic)', 5: 'Interrupt-Watchdog', 6: 'Task-Watchdog', 7: 'anderer Watchdog',
  8: 'Deep-Sleep', 9: 'Brownout (Unterspannung)', 10: 'SDIO', 11: 'USB', 12: 'JTAG'
};
const TWAI_STATE_TEXT = { 0: 'STOPPED', 1: 'RUNNING', 2: 'BUS_OFF', 3: 'RECOVERING' };

async function fetchDiag() {
  const out = document.getElementById('diagOut');
  const st = document.getElementById('diagStatus');
  try {
    const d = await (await fetch('/api/diag')).json();
    const reads = d.canReadOk + d.canReadFail;
    const failPct = reads ? (100 * d.canReadFail / reads).toFixed(2) : '0.00';
    const up = d.uptimeS;
    const upTxt = Math.floor(up / 3600) + 'h ' + Math.floor(up / 60) % 60 + 'm ' + up % 60 + 's';
    const tasks = (d.tasks || []).map(t =>
      `&nbsp;&nbsp;${t.name.padEnd(12, ' ')} ${t.free} B frei` + (t.free < 400 ? ' ⚠️' : '')).join('<br>');
    out.innerHTML =
      `<b>System</b><br>` +
      `&nbsp;&nbsp;Laufzeit ${upTxt}, letzter Reset: ${RESET_REASON_TEXT[d.resetReason] || d.resetReason}<br>` +
      `&nbsp;&nbsp;Heap frei ${d.heapFree} B (Minimum ${d.heapMin} B)<br>` +
      `<b>CAN</b><br>` +
      `&nbsp;&nbsp;Reads OK ${d.canReadOk}, Fehler ${d.canReadFail} (${failPct} %), davon Mutex-Timeout ${d.canMutexTimeout}<br>` +
      `&nbsp;&nbsp;Resets ${d.canResets}, letzter Fehlercode E${d.canLastError}<br>` +
      `&nbsp;&nbsp;TWAI ${d.twaiOk ? (TWAI_STATE_TEXT[d.twaiState] || d.twaiState) : 'n/a'}, ` +
      `TX-Err ${d.txErr}, RX-Err ${d.rxErr}, Busfehler ${d.busErr}, RX verpasst ${d.rxMissed}, Arb. verloren ${d.arbLost}<br>` +
      `<b>Motor</b><br>` +
      `&nbsp;&nbsp;Radumfang ${d.wheelCircMm} mm, Temperatur ${d.tempC} °C, Leistung ${d.tempDerate} %` +
      (d.tempDerate < 100 ? ' (Temperatur-Drosselung aktiv)' : '') + `<br>` +
      `<b>Stack-Reserve (Minimum seit Start)</b><br>` + tasks;
    st.innerText = new Date().toLocaleTimeString();
  } catch (e) {
    st.innerText = 'keine Verbindung';
  }
}
setInterval(() => { if (document.getElementById('diagAuto').checked) fetchDiag(); }, 2000);

/* ================= OTA (in 8-KB-Stuecken) ================= */
async function uploadFirmware() {
  const fileInput = document.getElementById('otafile');
  if (!fileInput.files.length) { alert('.bin wählen!'); return; }
  const file = fileInput.files[0];
  const progressBar = document.getElementById('otaprogress');
  const progressFill = document.getElementById('otafill');
  const statusDiv = document.getElementById('otastatus');
  const CHUNK = 8192;

  if (!confirm(`${file.name} (${Math.round(file.size / 1024)} KB) flashen? Der Motor wird dabei abgeschaltet.`)) return;

  progressBar.style.display = 'block';
  for (let off = 0; off < file.size; off += CHUNK) {
    const part = file.slice(off, off + CHUNK);
    let ok = false, msg = '';
    for (let retry = 0; retry < 3 && !ok; retry++) {
      try {
        const res = await fetch(`/api/firmware?offset=${off}&total=${file.size}`,
                                {method: 'POST', body: part});
        const j = await res.json();
        ok = res.ok && j.success;
        msg = j.error || '';
        if (!ok && msg) break;  // Fehler vom ESP: nicht wiederholen
      } catch (e) { msg = 'Verbindung unterbrochen'; }
    }
    if (!ok) {
      statusDiv.innerText = `Fehler bei ${Math.round(off / 1024)} KB: ${msg}. Alte Firmware läuft weiter.`;
      return;
    }
    const pct = Math.round(Math.min(off + CHUNK, file.size) / file.size * 100);
    progressFill.style.width = pct + '%';
    statusDiv.innerText = 'Upload: ' + pct + '%';
  }
  statusDiv.innerText = 'Flash OK! Neustart... (Seite lädt in 8 s neu)';
  setTimeout(() => location.reload(), 8000);
}

/* ================= Init (ganz am Ende) ================= */
buildMeasurementList();
buildSettingsList();
setInterval(fetchTelemetry, 500);
fetchTelemetry();
</script>
</body>
</html>
)rawliteral";

// Mongoose Core Integration & API Callback
static struct mg_mgr g_web_mgr;
static uint32_t g_restart_at_ms = 0;  // != 0: Neustart nach dem Senden der Antwort

extern bool configMode;

static void bionx_http_handler(struct mg_connection *c, int ev, void *ev_data) {
  if (ev == MG_EV_HTTP_MSG) {
    struct mg_http_message *hm = (struct mg_http_message *) ev_data;

    // Captive-Portal-Checks: direkt das Dashboard ausliefern
    if (mg_match(hm->uri, mg_str("/generate_204"), NULL) ||
        mg_match(hm->uri, mg_str("/gen_204"), NULL) ||
        mg_match(hm->uri, mg_str("/hotspot-detect.html"), NULL) ||
        mg_match(hm->uri, mg_str("/library/test/success.html"), NULL) ||
        mg_match(hm->uri, mg_str("/connecttest.txt"), NULL) ||
        mg_match(hm->uri, mg_str("/ncsi.txt"), NULL) ||
        mg_match(hm->uri, mg_str("/fwlink"), NULL)) {
      mg_http_reply(c, 200, "Content-Type: text/html\r\nCache-Control: no-cache\r\n",
                    "%s", INDEX_HTML_PAGE);
      return;
    }

    // Serve Main UI Dashboard Page
    if (mg_match(hm->uri, mg_str("/"), NULL)) {
      mg_http_reply(c, 200, "Content-Type: text/html\r\nCache-Control: no-cache\r\n", "%s", INDEX_HTML_PAGE);
    }

    // GET /api/telemetry
    else if (mg_match(hm->uri, mg_str("/api/telemetry"), NULL)) {
      mg_http_reply(c, 200, "Content-Type: application/json\r\nCache-Control: no-cache\r\n",
        "{\"configMode\":%s,\"canMotorOnline\":%s,\"controlMode\":%d,\"wheelCircMm\":%u,\"motorSpeed\":%u,\"motorPower\":%u,\"motorTemperature\":%u,\"motorStatus\":%u,\"motorVoltage\":%u,\"rawTorque\":%u,\"motorlevel\":%d,\"testLevel\":%d,\"brakePressed\":%s,\"currentMotorPower\":%u,\"tempDerate\":%u}",
        configMode ? "true" : "false",
        canMotorOnline ? "true" : "false",
        controlSource,
        motorState.wheelCircMm,
        motorState.motorSpeed, motorState.motorPower,
        motorState.motorTemperature, motorState.motorStatus, motorState.motorVoltage,
        motorState.rawTorque, motorState.motorlevel, configTargetLevel,
        configBrakePressed ? "true" : "false", motorState.currentMotorPower,
        (unsigned) tempDeratePercent);
    }

    // GET /api/read?id=32&reg=139
    else if (mg_match(hm->uri, mg_str("/api/read"), NULL)) {
      struct mg_str idv = mg_http_var(hm->query, mg_str("id"));
      struct mg_str regv = mg_http_var(hm->query, mg_str("reg"));

      int canid = idv.len > 0 ? atoi(idv.buf) : BXID_MOTOR;
      int regaddr = regv.len > 0 ? atoi(regv.buf) : 0;

      uint16_t val = 0;
      bool ok = readBionxRegister((uint8_t)canid, (uint8_t)regaddr, &val);

      mg_http_reply(c, 200, "Content-Type: application/json\r\nCache-Control: no-cache\r\n",
        "{\"success\":%s,\"id\":%d,\"reg\":%d,\"val\":%u}",
        ok ? "true" : "false", canid, regaddr, val);
    }

    // POST /api/write
    else if (mg_match(hm->uri, mg_str("/api/write"), NULL)) {
      long canid = mg_json_get_long(hm->body, "$.id", BXID_MOTOR);
      long regaddr = mg_json_get_long(hm->body, "$.reg", 0);
      long val = mg_json_get_long(hm->body, "$.val", 0);
      bool unlock = false;
      mg_json_get_bool(hm->body, "$.unlock", &unlock);

      if (unlock && canid == BXID_MOTOR) {
        writeBionxRegister(BXID_MOTOR, REG_MOTOR_PROTECT_UNLOCK, MOTOR_PROTECT_UNLOCK_KEY);
        vTaskDelay(pdMS_TO_TICKS(10));
      }

      bool ok = writeBionxRegister((uint8_t)canid, (uint8_t)regaddr, (uint16_t)val);

      // Radumfang geaendert -> statusTask liest ihn neu, Display-km/h stimmt sofort
      if (ok && canid == BXID_MOTOR &&
          (regaddr == REG_MOTOR_GEOMETRY_CIRC_HI || regaddr == REG_MOTOR_GEOMETRY_CIRC_LO)) {
        wheelCircReload = true;
      }

      mg_http_reply(c, 200, "Content-Type: application/json\r\nCache-Control: no-cache\r\n",
        "{\"success\":%s,\"id\":%ld,\"reg\":%ld,\"val\":%ld}",
        ok ? "true" : "false", canid, regaddr, val);
    }

    // Config-Mode: Slider/Reku-Limit
    else if (mg_match(hm->uri, mg_str("/api/config-test"), NULL)) {
      long level = mg_json_get_long(hm->body, "$.level", 0);
      long regen = mg_json_get_long(hm->body, "$.regen", 30);
      bool enabled = false;
      mg_json_get_bool(hm->body, "$.enabled", &enabled);
      level = level < 0 ? 0 : (level > 100 ? 100 : level);
      regen = regen < 0 ? 0 : (regen > 100 ? 100 : regen);
      configAssistLevel = (int16_t) level;
      configRegenLimit = (uint8_t) regen;
      configAssistEnabled = enabled && level > 0;
      mg_http_reply(c, 200, "Content-Type: application/json\r\n",
        "{\"success\":true,\"level\":%d,\"regen\":%d,\"enabled\":%s}",
        configAssistLevel, configRegenLimit,
        configAssistEnabled ? "true" : "false");
    }

    // Config-Mode: Schreibquelle umschalten (0=niemand, 1=torqueTask, 2=Slider)
    else if (mg_match(hm->uri, mg_str("/api/config-mode"), NULL)) {
      long mode = mg_json_get_long(hm->body, "$.mode", 2);

      controlSource = 0;
      vTaskDelay(pdMS_TO_TICKS(30));

      if (mode == 1) controlSource = 1;
      else if (mode == 2) controlSource = 2;
      else controlSource = 0;

      mg_http_reply(c, 200, "Content-Type: application/json\r\n",
        "{\"success\":true,\"mode\":%d}", controlSource);
    }

    // POST /api/resetcan
    else if (mg_match(hm->uri, mg_str("/api/resetcan"), NULL)) {
      canbus_reset();
      mg_http_reply(c, 200, "Content-Type: application/json\r\n", "{\"success\":true}");
    }

    // POST /api/reboot
    else if (mg_match(hm->uri, mg_str("/api/reboot"), NULL)) {
      mg_http_reply(c, 200, "Content-Type: application/json\r\n", "{\"success\":true}");
      g_restart_at_ms = millis() + 500;  // Neustart erst nach dem Senden (web_dashboard_poll)
    }

    // POST /api/firmware?offset=..&total=..  - OTA in Stuecken
    // Der Browser schickt die .bin in 8-KB-Teilen. So muss Mongoose nie das ganze
    // Image (~840 KB) im RAM puffern. Update schreibt in die freie OTA-Partition,
    // bei Fehlern bleibt die laufende Firmware aktiv.
    else if (mg_match(hm->uri, mg_str("/api/firmware"), NULL)) {
      char buf[16];
      long offset = mg_http_get_var(&hm->query, "offset", buf, sizeof(buf)) > 0 ? atol(buf) : -1;
      long total  = mg_http_get_var(&hm->query, "total",  buf, sizeof(buf)) > 0 ? atol(buf) : -1;
      static long otaExpected = 0;
      const char *err = NULL;

      if (offset < 0 || total <= 0 || hm->body.len == 0) {
        err = "Parameter fehlen";
      } else if (offset == 0) {
        controlSource = 0;  // Motor waehrend des Updates sicher aus
        if (Update.isRunning()) Update.abort();
        otaExpected = 0;
        if (!Update.begin((size_t) total)) err = "Update.begin fehlgeschlagen (Datei zu gross?)";
      } else if (!Update.isRunning() || offset != otaExpected) {
        err = "Reihenfolge falsch, bitte neu starten";
      }

      if (!err) {
        size_t written = Update.write((uint8_t *) hm->body.buf, hm->body.len);
        if (written != hm->body.len) {
          err = "Schreiben fehlgeschlagen";
          Update.abort();
        } else {
          otaExpected = offset + (long) hm->body.len;
        }
      }

      if (!err && otaExpected >= total) {
        if (Update.end(true)) {
          DBG_PRINTLN("[OTA] Erfolgreich, Neustart...");
          mg_http_reply(c, 200, "Content-Type: application/json\r\n", "{\"success\":true,\"done\":true}");
          g_restart_at_ms = millis() + 1000;
          return;
        }
        err = "Pruefung fehlgeschlagen (keine gueltige Firmware?)";
      }

      if (err) {
        DBG_PRINTF("[OTA] Fehler: %s\n", err);
        mg_http_reply(c, 500, "Content-Type: application/json\r\n",
                      "{\"success\":false,\"error\":\"%s\"}", err);
      } else {
        mg_http_reply(c, 200, "Content-Type: application/json\r\n",
                      "{\"success\":true,\"done\":false}");
      }
    }

    // GET /api/diag - Diagnose: CAN-Zaehler, TWAI-Status, Stacks, Heap
    else if (mg_match(hm->uri, mg_str("/api/diag"), NULL)) {
      twai_status_info_t st = {};
      bool stOk = (twai_get_status_info(&st) == ESP_OK);

      // Freie Stack-Bytes (Minimum seit Start) je Task
      static const char *TASK_NAMES[] = {
        "Torque", "KeepAlive", "Status", "Button", "CANWatch", "CfgActuator", "Mongoose", "loopTask"
      };
      char tasks[360];
      size_t n = 0;
      tasks[0] = 0;
      for (size_t i = 0; i < sizeof(TASK_NAMES) / sizeof(TASK_NAMES[0]); i++) {
        TaskHandle_t h = xTaskGetHandle(TASK_NAMES[i]);
        if (!h) continue;
        int w = snprintf(tasks + n, sizeof(tasks) - n, "%s{\"name\":\"%s\",\"free\":%u}",
                         n ? "," : "", TASK_NAMES[i], (unsigned) uxTaskGetStackHighWaterMark(h));
        if (w < 0 || (size_t) w >= sizeof(tasks) - n) { tasks[n] = 0; break; }
        n += (size_t) w;
      }

      mg_http_reply(c, 200, "Content-Type: application/json\r\nCache-Control: no-cache\r\n",
        "{\"uptimeS\":%lu,\"resetReason\":%d,\"heapFree\":%u,\"heapMin\":%u,"
        "\"canReadOk\":%lu,\"canReadFail\":%lu,\"canMutexTimeout\":%lu,\"canResets\":%lu,"
        "\"canLastError\":%u,\"twaiOk\":%s,\"twaiState\":%d,\"txErr\":%lu,\"rxErr\":%lu,"
        "\"busErr\":%lu,\"rxMissed\":%lu,\"arbLost\":%lu,"
        "\"wheelCircMm\":%u,\"tempC\":%u,\"tempDerate\":%u,\"tasks\":[%s]}",
        (unsigned long) (millis() / 1000), (int) esp_reset_reason(),
        (unsigned) ESP.getFreeHeap(), (unsigned) ESP.getMinFreeHeap(),
        (unsigned long) canStatReadOk, (unsigned long) canStatReadFail,
        (unsigned long) canStatMutexTimeout, (unsigned long) canStatResets,
        (unsigned) canStatLastError, stOk ? "true" : "false", (int) st.state,
        (unsigned long) st.tx_error_counter, (unsigned long) st.rx_error_counter,
        (unsigned long) st.bus_error_count, (unsigned long) st.rx_missed_count,
        (unsigned long) st.arb_lost_count,
        (unsigned) motorState.wheelCircMm, (unsigned) motorState.motorTemperature,
        (unsigned) tempDeratePercent, tasks);
    }

    else {
      mg_http_reply(c, 404, "", "Not Found");
    }
  }
}

// Initialise Dashboard Server
inline void web_dashboard_init(void) {
  mg_mgr_init(&g_web_mgr);
  mg_http_listen(&g_web_mgr, "http://0.0.0.0:80", bionx_http_handler, NULL);
  Serial.println("Dashboard Single-file Mongoose Web Server listening on port 80");
}

// Poll Dashboard Server
inline void web_dashboard_poll(void) {
  mg_mgr_poll(&g_web_mgr, 50);
  if (g_restart_at_ms != 0 && (int32_t) (millis() - g_restart_at_ms) >= 0) {
    esp_restart();
  }
}
