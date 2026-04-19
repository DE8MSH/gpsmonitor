#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <WebSocketsServer.h>
#include <DNSServer.h>
#include <TinyGPS++.h>
#include <SoftwareSerial.h>
#include <ESP8266HTTPUpdateServer.h>
#include <math.h>
#include <string.h>

// --------------------------------------------------
// WLAN / AP
// --------------------------------------------------
const char* ap_ssid = "Fahrrad-GPS-Monitor";
const char* ap_pass = "12345678";
const char* fw_user = "admin";
const char* fw_pass = "bike-ota";

IPAddress apIP(192, 168, 4, 1);
IPAddress apMask(255, 255, 255, 0);

DNSServer dnsServer;
ESP8266WebServer server(80);
ESP8266HTTPUpdateServer httpUpdater;
WebSocketsServer webSocket(81);

// --------------------------------------------------
// PINS
// SoftwareSerial(rxPin, txPin)
// D1/GPIO5  <- GPS TX
// D2/GPIO4  -> GPS RX
// D6/GPIO12 <- PPS
// --------------------------------------------------
const uint8_t GPS_RX_FROM_MODULE_PIN = 5;   // D1
const uint8_t GPS_TX_TO_MODULE_PIN   = 4;   // D2
const uint8_t PPS_PIN                = 12;  // D6

SoftwareSerial gpsSerial(GPS_RX_FROM_MODULE_PIN, GPS_TX_TO_MODULE_PIN);
TinyGPSPlus gps;

// --------------------------------------------------
// PPS
// --------------------------------------------------
volatile bool ppsEdge = false;
volatile uint32_t ppsCounter = 0;

void ICACHE_RAM_ATTR handlePPS() {
  ppsEdge = true;
  ppsCounter++;
}

// --------------------------------------------------
// SAT-DATEN / NMEA
// --------------------------------------------------
enum {
  SYS_UNKNOWN = 0,
  SYS_GPS     = 1,
  SYS_GLONASS = 2,
  SYS_GALILEO = 3,
  SYS_BEIDOU  = 4,
  SYS_NAVIC   = 5,
  SYS_QZSS    = 6,
  SYS_MIXED   = 7
};

struct SatInfo {
  bool     valid;
  uint8_t  system;
  uint16_t prn;
  uint8_t  elev;
  uint16_t az;
  int8_t   snr;       // -1 = unbekannt / leer
  bool     used;
  uint32_t seenMs;
};

static const uint8_t MAX_SATS = 40;
SatInfo sats[MAX_SATS];

static const uint8_t MAX_USED_KEYS = 24;
uint16_t usedKeys[MAX_USED_KEYS];
uint8_t usedKeyCount = 0;
uint32_t lastGsaSentenceMs = 0;

uint8_t ggaQuality = 0;   // 0..8
uint8_t gsaFixMode = 1;   // 1=no fix, 2=2D, 3=3D
float ggaAltMslM = NAN;   // Höhe über MSL/Geoid aus GGA Feld 9
float geoidSepM  = NAN;   // Geoid Separation aus GGA Feld 11
float gsaPdop    = NAN;
float gsaVdop    = NAN;
double tripMeters = 0.0;
float maxSpeedKmhStat = 0.0f;
float avgMovingSpeedKmh = 0.0f;
float climbRateMps = 0.0f;
float snrAvgDbHz = NAN;
uint32_t movingTimeMs = 0;
float lastAltForVspdM = NAN;

// NMEA line buffer
static const size_t NMEA_BUF_SZ = 128;
char nmeaBuf[NMEA_BUF_SZ];
size_t nmeaLen = 0;

// --------------------------------------------------
// SPEED / FIX MODEL
// --------------------------------------------------
struct Fix {
  double lat;
  double lon;
  uint32_t sod;
  bool valid;
};

Fix prevFix = {0, 0, 0, false};
Fix currFix = {0, 0, 0, false};

uint32_t lastFixSecondSeen = 0xFFFFFFFF;

float gpsSentenceSpeedKmh = NAN;
float posDerivedSpeedKmh  = NAN;
float speedTargetKmh      = 0.0f;
float speedRampStartKmh   = 0.0f;
float speedDisplayKmh     = 0.0f;

uint32_t lastPpsMs = 0;
bool haveSeenPps = false;

// --------------------------------------------------
// UI / JSON state
// --------------------------------------------------
uint32_t lastStatePushMs = 0;
uint32_t lastSkyPushMs   = 0;

char lastStateJson[900];
char lastSkyJson[2200];

// --------------------------------------------------
// HTML
// --------------------------------------------------
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="de">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <meta http-equiv="Cache-Control" content="no-store, no-cache, must-revalidate, max-age=0">
  <meta http-equiv="Pragma" content="no-cache">
  <meta http-equiv="Expires" content="0">
  <title>BIKE RADAR</title>
  <style>
    :root {
      --bg:#000;
      --panel:#101010;
      --line:#00ff88;
      --dim:#6dc7a0;
      --txt:#fff;
      --muted:#999;
      --used:#00ff88;
      --seen:#00c8ff;
      --weak:#666;
      --pps:#ff3030;
    }
    html,body {
      background: var(--bg);
      color: var(--line);
      font-family: Arial, sans-serif;
      text-align: center;
      margin: 0;
      padding: 0;
    }
    body { padding: 14px; }
    h1 {
      color: #fff;
      text-shadow: 0 0 12px var(--line);
      margin: 6px 0 10px 0;
      letter-spacing: 1px;
    }
    .wrap {
      display: flex;
      flex-wrap: wrap;
      gap: 14px;
      justify-content: center;
      align-items: flex-start;
    }
    .box {
      border: 2px solid var(--line);
      border-radius: 16px;
      background: var(--panel);
      box-shadow: 0 0 18px rgba(0,255,136,.12);
      padding: 16px 18px;
      min-width: 300px;
    }
    .telemetry p {
      margin: 8px 0;
      font-size: 1rem;
    }
    .telemetry-grid {
      display: grid;
      grid-template-columns: repeat(2, minmax(0, 1fr));
      gap: 4px 18px;
      text-align: left;
      margin-top: 10px;
    }
    .telemetry-grid p {
      margin: 5px 0;
      font-size: .96rem;
      overflow-wrap: anywhere;
    }
    a {
      color: #9fe8ff;
      text-decoration: none;
    }
    .label { color: var(--dim); }
    .val {
      color: var(--txt);
      font-weight: bold;
      font-size: 1.15rem;
    }
    .big {
      font-size: 1.7rem;
      letter-spacing: .5px;
    }
    #pps {
      width: 52px;
      height: 52px;
      border-radius: 50%;
      margin: 0 auto 10px auto;
      background: #333;
      transition: background .08s, box-shadow .08s, transform .08s;
    }
    .hit {
      background: var(--pps) !important;
      box-shadow: 0 0 28px var(--pps);
      transform: scale(1.06);
    }
    #ws, #radarInfo, .small {
      color: var(--muted);
      font-size: .86rem;
      margin-top: 8px;
    }
    #radarBox {
      padding-bottom: 10px;
    }
    canvas {
      width: 320px;
      height: 320px;
      max-width: 82vw;
      max-height: 82vw;
      background: #050505;
      border-radius: 14px;
      display: block;
      margin: 6px auto 6px auto;
    }
    .legend {
      display: flex;
      justify-content: center;
      gap: 18px;
      flex-wrap: wrap;
      margin-top: 4px;
      font-size: .9rem;
    }
    .dot {
      display:inline-block;
      width:10px;
      height:10px;
      border-radius:50%;
      margin-right:6px;
      vertical-align:middle;
    }
    .used { background: var(--used); box-shadow: 0 0 8px var(--used); }
    .seen { background: var(--seen); box-shadow: 0 0 8px var(--seen); }
    .weak { background: var(--weak); }
  </style>
</head>
<body>
  <h1>BIKE RADAR</h1>

  <div class="wrap">
    <div class="box telemetry">
      <div id="pps"></div>

      <p><span class="label">TIME:</span> <span id="t" class="val">--:--:--</span></p>
      <p><span class="label">DATE:</span> <span id="dt" class="val">--.--.----</span></p>
      <p><span class="label">SPEED:</span> <span id="sp" class="val big">0.0</span> <span class="label">km/h</span></p>

      <div class="telemetry-grid">
        <p><span class="label">COURSE:</span> <span id="co" class="val">--</span> <span class="label">°</span></p>
        <p><span class="label">VSPD:</span> <span id="vs" class="val">0.00</span> <span class="label">m/s</span></p>

        <p><span class="label">LAT:</span> <span id="la" class="val">--</span></p>
        <p><span class="label">LON:</span> <span id="lo" class="val">--</span></p>

        <p><span class="label">ALT MSL:</span> <span id="am" class="val">--</span> <span class="label">m</span></p>
        <p><span class="label">ELLIPSOID:</span> <span id="ae" class="val">--</span> <span class="label">m</span></p>

        <p><span class="label">GEOID SEP:</span> <span id="gs" class="val">--</span> <span class="label">m</span></p>
        <p><span class="label">MAIDENHEAD:</span> <span id="mh" class="val">--</span></p>

        <p><span class="label">SAT USE:</span> <span id="su" class="val">0</span></p>
        <p><span class="label">SAT VIEW:</span> <span id="sv" class="val">0</span></p>

        <p><span class="label">HDOP:</span> <span id="hd" class="val">--</span></p>
        <p><span class="label">PDOP:</span> <span id="pd" class="val">--</span></p>

        <p><span class="label">VDOP:</span> <span id="vd" class="val">--</span></p>
        <p><span class="label">SNR AVG:</span> <span id="sn" class="val">--</span></p>

        <p><span class="label">TRIP:</span> <span id="tr" class="val">0.00</span> <span class="label">km</span></p>
        <p><span class="label">V MAX:</span> <span id="vm" class="val">0.0</span> <span class="label">km/h</span></p>

        <p><span class="label">AVG MOV:</span> <span id="av" class="val">0.0</span> <span class="label">km/h</span></p>
        <p><span class="label">FIX:</span> <span id="fx" class="val">NOFIX</span></p>

        <p><span class="label">QUAL:</span> <span id="fq" class="val">NONE</span></p>
        <p><span class="label">AGE:</span> <span id="ag" class="val">--</span> <span class="label">ms</span></p>

        <p><span class="label">PPS:</span> <span id="pp" class="val">0</span></p>
        <p><span class="label">SYS VIS:</span> <span id="yv" class="val">--</span></p>

        <p><span class="label">SYS FIX:</span> <span id="yu" class="val">--</span></p>
      </div>

      <div class="small">Zeit ist GPS / UTC · <a href="/update">Firmware-Update</a></div>
      <div id="ws">WS: connecting...</div>
    </div>

    <div class="box" id="radarBox">
      <canvas id="radar" width="320" height="320"></canvas>
      <div id="radarInfo">Radar: warte auf GSV...</div>
      <div class="legend">
        <span><span class="dot used"></span> im Fix</span>
        <span><span class="dot seen"></span> nur sichtbar</span>
        <span><span class="dot weak"></span> kein SNR</span>
      </div>
    </div>

    <div class="box" id="speedoBox">
      <canvas id="speedo" width="320" height="320"></canvas>
      <div id="speedoInfo">Tacho: 0 bis 180 km/h</div>
      <div class="small">Nadel folgt der geglätteten GPS-Geschwindigkeit</div>
    </div>
  </div>

  <script>
    let ws = null;
    let reconnectTimer = null;
    let satData = [];
    let currentSpeed = 0;
    const satTrail = {};
    const TRAIL_TIMEOUT_MS = 15000;
    const VECTOR_GAIN = 12.0;
    const MIN_MOVE_PX = 0.8;

    function setText(id, val) {
      document.getElementById(id).innerText = val;
    }

    function flashPps() {
      const p = document.getElementById('pps');
      p.classList.add('hit');
      setTimeout(() => p.classList.remove('hit'), 160);
    }

    const WS_HOST = '192.168.4.1';

    function connectWS() {
      if (ws) {
        try { ws.close(); } catch(e) {}
      }

      setText('ws', 'WS: connecting...');
      ws = new WebSocket('ws://' + WS_HOST + ':81/');

      ws.onopen = () => setText('ws', 'WS: online');

      ws.onclose = () => {
        setText('ws', 'WS: reconnect...');
        if (reconnectTimer) clearTimeout(reconnectTimer);
        reconnectTimer = setTimeout(connectWS, 1000);
      };

      ws.onerror = () => {
        try { ws.close(); } catch(e) {}
      };

      ws.onmessage = (e) => {
        if (e.data === 'P') {
          flashPps();
          return;
        }

        try {
          const d = JSON.parse(e.data);

          if (d.k === 'state') {
            setText('t',  d.t);
            setText('dt', d.dt);
            setText('sp', d.sp);
            currentSpeed = Number(d.sp) || 0;
            drawSpeedo();
            setText('co', d.co);
            setText('vs', d.vs);
            setText('la', d.la);
            setText('lo', d.lo);
            setText('am', d.am);
            setText('ae', d.ae);
            setText('gs', d.gs);
            setText('mh', d.mh);
            setText('su', d.su);
            setText('sv', d.sv);
            setText('hd', d.hd);
            setText('pd', d.pd);
            setText('vd', d.vd);
            setText('sn', d.sn);
            setText('tr', d.tr);
            setText('vm', d.vm);
            setText('av', d.av);
            setText('fx', d.fx);
            setText('fq', d.fq);
            setText('ag', d.ag);
            setText('pp', d.pp);
            setText('yv', d.yv);
            setText('yu', d.yu);
          } else if (d.k === 'sky') {
            satData = Array.isArray(d.sat) ? d.sat : [];
            drawRadar();
          }
        } catch(err) {
        }
      };
    }

    function satColor(s) {
      if (s.u) return '#00ff88';
      if (s.n <= 0) return '#666666';
      return '#00c8ff';
    }

    function satKey(s) {
      return String(s.g) + ':' + String(s.p);
    }

    function polarToXY(s, cx, cy, R) {
      const elev = Math.max(0, Math.min(90, Number(s.e) || 0));
      const az   = ((Number(s.a) || 0) % 360 + 360) % 360;
      const rr = R * (90 - elev) / 90;
      const rad = az * Math.PI / 180;
      return {
        x: cx + Math.sin(rad) * rr,
        y: cy - Math.cos(rad) * rr
      };
    }

    function updateSatTrail(cx, cy, R) {
      const now = Date.now();

      for (const s of satData) {
        const key = satKey(s);
        const pt = polarToXY(s, cx, cy, R);

        if (!satTrail[key]) satTrail[key] = [];
        satTrail[key].push({ x: pt.x, y: pt.y, t: now });
        if (satTrail[key].length > 3) satTrail[key].shift();
      }

      for (const key of Object.keys(satTrail)) {
        const arr = satTrail[key];
        if (!arr.length || now - arr[arr.length - 1].t > TRAIL_TIMEOUT_MS) {
          delete satTrail[key];
        }
      }
    }

    function drawMotionVector(ctx, s, cx, cy, R) {
      const key = satKey(s);
      const arr = satTrail[key];
      if (!arr || arr.length < 2) return;

      const p1 = arr[arr.length - 2];
      const p2 = arr[arr.length - 1];

      let dx = p2.x - p1.x;
      let dy = p2.y - p1.y;
      const d = Math.sqrt(dx * dx + dy * dy);
      if (d < MIN_MOVE_PX) return;

      dx *= VECTOR_GAIN;
      dy *= VECTOR_GAIN;

      let x2 = p2.x + dx;
      let y2 = p2.y + dy;

      const vx = x2 - cx;
      const vy = y2 - cy;
      const vr = Math.sqrt(vx * vx + vy * vy);
      if (vr > R - 4) {
        const k = (R - 4) / vr;
        x2 = cx + vx * k;
        y2 = cy + vy * k;
      }

      ctx.save();
      ctx.strokeStyle = s.u ? 'rgba(0,255,136,0.85)' : 'rgba(0,200,255,0.75)';
      ctx.lineWidth = s.u ? 2.2 : 1.6;
      ctx.shadowBlur = 10;
      ctx.shadowColor = s.u ? 'rgba(0,255,136,0.9)' : 'rgba(0,200,255,0.8)';

      ctx.beginPath();
      ctx.moveTo(p2.x, p2.y);
      ctx.lineTo(x2, y2);
      ctx.stroke();

      const ang = Math.atan2(y2 - p2.y, x2 - p2.x);
      const ah = 6;
      ctx.beginPath();
      ctx.moveTo(x2, y2);
      ctx.lineTo(x2 - ah * Math.cos(ang - 0.45), y2 - ah * Math.sin(ang - 0.45));
      ctx.moveTo(x2, y2);
      ctx.lineTo(x2 - ah * Math.cos(ang + 0.45), y2 - ah * Math.sin(ang + 0.45));
      ctx.stroke();
      ctx.restore();
    }

    function drawSpeedo() {
      const c = document.getElementById('speedo');
      if (!c) return;
      const ctx = c.getContext('2d');
      const w = c.width;
      const h = c.height;
      const cx = w / 2;
      const cy = h / 2;
      const R = Math.min(w, h) * 0.42;
      const innerR = R * 0.72;
      const start = Math.PI * 0.75;
      const end = Math.PI * 2.25;
      const maxSpeed = 180;
      const spd = Math.max(0, Math.min(maxSpeed, Number(currentSpeed) || 0));
      const ang = start + (end - start) * (spd / maxSpeed);

      ctx.clearRect(0, 0, w, h);
      ctx.fillStyle = '#050505';
      ctx.fillRect(0, 0, w, h);

      ctx.save();
      ctx.beginPath();
      ctx.arc(cx, cy, R, 0, Math.PI * 2);
      ctx.clip();

      const innerGlow = ctx.createRadialGradient(cx, cy, R * 0.08, cx, cy, R);
      innerGlow.addColorStop(0.00, 'rgba(0,255,136,0.18)');
      innerGlow.addColorStop(0.32, 'rgba(0,255,136,0.10)');
      innerGlow.addColorStop(0.70, 'rgba(0,120,70,0.05)');
      innerGlow.addColorStop(1.00, 'rgba(0,0,0,0.00)');
      ctx.fillStyle = innerGlow;
      ctx.fillRect(cx - R, cy - R, 2 * R, 2 * R);

      const glass = ctx.createLinearGradient(cx - R, cy - R, cx + R, cy + R);
      glass.addColorStop(0.00, 'rgba(255,255,255,0.16)');
      glass.addColorStop(0.18, 'rgba(255,255,255,0.06)');
      glass.addColorStop(0.45, 'rgba(255,255,255,0.00)');
      glass.addColorStop(1.00, 'rgba(255,255,255,0.03)');
      ctx.fillStyle = glass;
      ctx.beginPath();
      ctx.ellipse(cx - R * 0.18, cy - R * 0.34, R * 0.95, R * 0.55, -0.45, 0, Math.PI * 2);
      ctx.fill();

      ctx.strokeStyle = 'rgba(255,255,255,0.18)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(cx, cy, R - 2, -Math.PI * 0.92, -Math.PI * 0.26);
      ctx.stroke();
      ctx.restore();

      ctx.strokeStyle = 'rgba(0,255,136,0.45)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(cx, cy, R, 0, Math.PI * 2);
      ctx.stroke();

      ctx.strokeStyle = 'rgba(0,255,136,0.12)';
      ctx.lineWidth = 18;
      ctx.beginPath();
      ctx.arc(cx, cy, R * 0.82, start, end);
      ctx.stroke();

      const valueGlow = ctx.createLinearGradient(0, 0, w, 0);
      valueGlow.addColorStop(0.00, 'rgba(0,180,255,0.75)');
      valueGlow.addColorStop(0.55, 'rgba(0,255,136,0.92)');
      valueGlow.addColorStop(1.00, 'rgba(255,220,120,0.90)');
      ctx.strokeStyle = valueGlow;
      ctx.lineWidth = 10;
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.arc(cx, cy, R * 0.82, start, ang);
      ctx.stroke();

      for (let v = 0; v <= maxSpeed; v += 10) {
        const a = start + (end - start) * (v / maxSpeed);
        const isMajor = (v % 20) === 0;
        const r1 = isMajor ? R * 0.66 : R * 0.71;
        const r2 = R * 0.80;
        const x1 = cx + Math.cos(a) * r1;
        const y1 = cy + Math.sin(a) * r1;
        const x2 = cx + Math.cos(a) * r2;
        const y2 = cy + Math.sin(a) * r2;

        ctx.strokeStyle = isMajor ? 'rgba(255,255,255,0.82)' : 'rgba(160,255,220,0.45)';
        ctx.lineWidth = isMajor ? 2.2 : 1.2;
        ctx.beginPath();
        ctx.moveTo(x1, y1);
        ctx.lineTo(x2, y2);
        ctx.stroke();

        if (isMajor) {
          const rt = R * 0.57;
          const xt = cx + Math.cos(a) * rt;
          const yt = cy + Math.sin(a) * rt;
          ctx.fillStyle = '#d7fff0';
          ctx.font = 'bold 13px Arial';
          ctx.textAlign = 'center';
          ctx.textBaseline = 'middle';
          ctx.fillText(String(v), xt, yt);
        }
      }

      ctx.strokeStyle = 'rgba(0,255,136,0.14)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(cx, cy, innerR, 0, Math.PI * 2);
      ctx.stroke();

      const nx = cx + Math.cos(ang) * (R * 0.64);
      const ny = cy + Math.sin(ang) * (R * 0.64);

      ctx.save();
      ctx.strokeStyle = 'rgba(255,70,70,0.95)';
      ctx.shadowBlur = 14;
      ctx.shadowColor = 'rgba(255,70,70,0.95)';
      ctx.lineWidth = 4;
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(nx, ny);
      ctx.stroke();
      ctx.restore();

      ctx.fillStyle = '#ff5454';
      ctx.beginPath();
      ctx.arc(cx, cy, 8, 0, Math.PI * 2);
      ctx.fill();

      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 40px Arial';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(spd.toFixed(1), cx, cy + 8);

      ctx.fillStyle = '#9ff5cf';
      ctx.font = 'bold 14px Arial';
      ctx.fillText('km/h', cx, cy + 42);

      ctx.fillStyle = '#7dffca';
      ctx.font = 'bold 16px Arial';
      ctx.fillText('TACHO', cx, cy - 54);
    }

    function drawRadar() {
      const c = document.getElementById('radar');
      const ctx = c.getContext('2d');
      const w = c.width;
      const h = c.height;
      const cx = w / 2;
      const cy = h / 2;
      const R = Math.min(w, h) * 0.42;

      updateSatTrail(cx, cy, R);

      ctx.clearRect(0, 0, w, h);
      ctx.fillStyle = '#050505';
      ctx.fillRect(0, 0, w, h);

      // innerer Glow + Glas-Look
      ctx.save();
      ctx.beginPath();
      ctx.arc(cx, cy, R, 0, Math.PI * 2);
      ctx.clip();

      const innerGlow = ctx.createRadialGradient(cx, cy, R * 0.08, cx, cy, R);
      innerGlow.addColorStop(0.00, 'rgba(0,255,136,0.18)');
      innerGlow.addColorStop(0.35, 'rgba(0,255,136,0.10)');
      innerGlow.addColorStop(0.70, 'rgba(0,160,90,0.05)');
      innerGlow.addColorStop(1.00, 'rgba(0,0,0,0.00)');
      ctx.fillStyle = innerGlow;
      ctx.fillRect(cx - R, cy - R, 2 * R, 2 * R);

      const glass = ctx.createLinearGradient(cx - R, cy - R, cx + R, cy + R);
      glass.addColorStop(0.00, 'rgba(255,255,255,0.16)');
      glass.addColorStop(0.18, 'rgba(255,255,255,0.06)');
      glass.addColorStop(0.45, 'rgba(255,255,255,0.00)');
      glass.addColorStop(1.00, 'rgba(255,255,255,0.03)');
      ctx.fillStyle = glass;
      ctx.beginPath();
      ctx.ellipse(cx - R * 0.18, cy - R * 0.34, R * 0.95, R * 0.55, -0.45, 0, Math.PI * 2);
      ctx.fill();

      ctx.strokeStyle = 'rgba(255,255,255,0.20)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(cx, cy, R - 2, -Math.PI * 0.92, -Math.PI * 0.26);
      ctx.stroke();
      ctx.restore();

      ctx.strokeStyle = 'rgba(0,255,136,0.45)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(cx, cy, R, 0, Math.PI * 2);
      ctx.stroke();

      // rings
      ctx.strokeStyle = '#144d34';
      ctx.lineWidth = 1;
      [1.0, 2/3, 1/3].forEach(fr => {
        ctx.beginPath();
        ctx.arc(cx, cy, R * fr, 0, Math.PI * 2);
        ctx.stroke();
      });

      // cross
      ctx.beginPath();
      ctx.moveTo(cx, cy - R);
      ctx.lineTo(cx, cy + R);
      ctx.moveTo(cx - R, cy);
      ctx.lineTo(cx + R, cy);
      ctx.stroke();

      // diagonals
      ctx.beginPath();
      ctx.moveTo(cx - R * 0.707, cy - R * 0.707);
      ctx.lineTo(cx + R * 0.707, cy + R * 0.707);
      ctx.moveTo(cx + R * 0.707, cy - R * 0.707);
      ctx.lineTo(cx - R * 0.707, cy + R * 0.707);
      ctx.stroke();

      // cardinal labels
      ctx.fillStyle = '#7dffca';
      ctx.font = '14px Arial';
      ctx.textAlign = 'center';
      ctx.fillText('N', cx, cy - R - 8);
      ctx.fillText('S', cx, cy + R + 18);
      ctx.fillText('W', cx - R - 12, cy + 5);
      ctx.fillText('E', cx + R + 12, cy + 5);

      // elevation labels
      ctx.fillStyle = '#557e69';
      ctx.font = '12px Arial';
      ctx.fillText('30°', cx + 5, cy - R * (2/3) - 2);
      ctx.fillText('60°', cx + 5, cy - R * (1/3) - 2);
      ctx.fillText('90°', cx + 16, cy - 2);

      const sorted = satData.slice().sort((a, b) => {
        if ((b.u|0) !== (a.u|0)) return (b.u|0) - (a.u|0);
        return (b.n|0) - (a.n|0);
      });

      let usedCnt = 0;
      for (const s of sorted) {
        if (s.u) usedCnt++;

        const elev = Math.max(0, Math.min(90, Number(s.e) || 0));
        const az   = ((Number(s.a) || 0) % 360 + 360) % 360;
        const snr  = Number(s.n) || 0;

        const rr = R * (90 - elev) / 90;
        const rad = az * Math.PI / 180;
        const x = cx + Math.sin(rad) * rr;
        const y = cy - Math.cos(rad) * rr;

        const size = 5 + Math.max(0, Math.min(6, snr / 10));

        drawMotionVector(ctx, s, cx, cy, R);

        ctx.beginPath();
        ctx.fillStyle = satColor(s);
        ctx.shadowBlur = 10;
        ctx.shadowColor = satColor(s);
        ctx.arc(x, y, size, 0, Math.PI * 2);
        ctx.fill();
        ctx.shadowBlur = 0;

        ctx.fillStyle = '#ffffff';
        ctx.font = '11px Arial';
        ctx.textAlign = 'center';
        ctx.fillText(String(s.p), x, y - size - 4);
      }

      const info = satData.length
        ? ('sichtbar: ' + satData.length + ' | im Fix: ' + usedCnt)
        : 'Radar: keine GSV-Daten';
      setText('radarInfo', info);
    }

    window.addEventListener('load', () => {
      connectWS();
      drawRadar();
      drawSpeedo();
    });
  </script>
</body>
</html>
)rawliteral";

// --------------------------------------------------
// HELPERS
// --------------------------------------------------
uint8_t hexNibble(char c) {
  if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
  if (c >= 'A' && c <= 'F') return (uint8_t)(10 + c - 'A');
  if (c >= 'a' && c <= 'f') return (uint8_t)(10 + c - 'a');
  return 0;
}

bool nmeaChecksumOk(const char* s) {
  if (!s || s[0] != '$') return false;
  const char* star = strchr(s, '*');
  if (!star || !star[1] || !star[2]) return false;

  uint8_t cs = 0;
  for (const char* p = s + 1; p < star; p++) cs ^= (uint8_t)(*p);

  uint8_t got = (uint8_t)((hexNibble(star[1]) << 4) | hexNibble(star[2]));
  return cs == got;
}

int splitCsvPreserveEmpty(char* s, char* out[], int maxItems) {
  int n = 0;
  out[n++] = s;
  for (char* p = s; *p && n < maxItems; p++) {
    if (*p == ',') {
      *p = '\0';
      out[n++] = p + 1;
    }
  }
  return n;
}

int toIntSafe(const char* s, int def = -1) {
  if (!s || !*s) return def;
  return atoi(s);
}

float toFloatSafe(const char* s, float def = NAN) {
  if (!s || !*s) return def;
  return (float)atof(s);
}

uint8_t systemFromTalker(const char* tag) {
  if (!tag || strlen(tag) < 2) return SYS_UNKNOWN;

  if (tag[0] == 'G' && tag[1] == 'P') return SYS_GPS;
  if (tag[0] == 'G' && tag[1] == 'L') return SYS_GLONASS;
  if (tag[0] == 'G' && tag[1] == 'A') return SYS_GALILEO;
  if ((tag[0] == 'G' && tag[1] == 'B') || (tag[0] == 'B' && tag[1] == 'D')) return SYS_BEIDOU;
  if (tag[0] == 'G' && tag[1] == 'I') return SYS_NAVIC;
  if ((tag[0] == 'G' && tag[1] == 'Q') || (tag[0] == 'Q' && tag[1] == 'Z')) return SYS_QZSS;
  if (tag[0] == 'G' && tag[1] == 'N') return SYS_MIXED;

  return SYS_UNKNOWN;
}

uint8_t systemFromNmeaSystemId(int sid) {
  switch (sid) {
    case 1: return SYS_GPS;
    case 2: return SYS_GLONASS;
    case 3: return SYS_GALILEO;
    case 4: return SYS_BEIDOU;
    default: return SYS_UNKNOWN;
  }
}

uint16_t satKey(uint8_t system, uint16_t prn) {
  return (uint16_t)(((uint16_t)(system & 0x0F) << 10) | (prn & 0x03FF));
}

bool keyIsUsed(uint16_t key) {
  for (uint8_t i = 0; i < usedKeyCount; i++) {
    if (usedKeys[i] == key) return true;
  }
  return false;
}

void refreshUsedFlags() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (!sats[i].valid) continue;
    if (now - sats[i].seenMs > 8000) {
      sats[i].valid = false;
      continue;
    }
    sats[i].used = keyIsUsed(satKey(sats[i].system, sats[i].prn));
  }
}

int findSatIndex(uint8_t system, uint16_t prn) {
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (sats[i].valid && sats[i].system == system && sats[i].prn == prn) return i;
  }
  return -1;
}

int allocSatIndex() {
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (!sats[i].valid) return i;
  }

  uint32_t oldest = 0xFFFFFFFF;
  int oldestIdx = 0;
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (sats[i].seenMs < oldest) {
      oldest = sats[i].seenMs;
      oldestIdx = i;
    }
  }
  return oldestIdx;
}

void upsertSat(uint8_t system, uint16_t prn, uint8_t elev, uint16_t az, int8_t snr) {
  if (prn == 0) return;

  int idx = findSatIndex(system, prn);
  if (idx < 0) idx = allocSatIndex();

  sats[idx].valid  = true;
  sats[idx].system = system;
  sats[idx].prn    = prn;
  sats[idx].elev   = elev;
  sats[idx].az     = az;
  sats[idx].snr    = snr;
  sats[idx].seenMs = millis();
  sats[idx].used   = keyIsUsed(satKey(system, prn));
}

uint8_t visibleSatCount() {
  uint32_t now = millis();
  uint8_t c = 0;
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (sats[i].valid && (now - sats[i].seenMs <= 5000)) c++;
  }
  return c;
}

uint8_t visibleSatCountBySystem(uint8_t system) {
  uint32_t now = millis();
  uint8_t c = 0;
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (sats[i].valid && sats[i].system == system && (now - sats[i].seenMs <= 5000)) c++;
  }
  return c;
}

uint8_t usedSatCountBySystem(uint8_t system) {
  uint32_t now = millis();
  uint8_t c = 0;
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (sats[i].valid && sats[i].system == system && sats[i].used && (now - sats[i].seenMs <= 5000)) c++;
  }
  return c;
}

float meanVisibleSnr() {
  uint32_t now = millis();
  int sum = 0;
  int cnt = 0;
  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (!sats[i].valid) continue;
    if (now - sats[i].seenMs > 5000) continue;
    if (sats[i].snr > 0) {
      sum += sats[i].snr;
      cnt++;
    }
  }
  if (cnt == 0) return NAN;
  return (float)sum / (float)cnt;
}

const char* fixModeText(uint8_t mode) {
  switch (mode) {
    case 2: return "2D";
    case 3: return "3D";
    default: return "NOFIX";
  }
}

const char* qualityText(uint8_t q) {
  switch (q) {
    case 1: return "GPS";
    case 2: return "DGPS";
    case 3: return "PPS";
    case 4: return "RTK";
    case 5: return "FLOAT";
    case 6: return "DR";
    case 7: return "MANUAL";
    case 8: return "SIM";
    default: return "NONE";
  }
}

bool altitudeLooksReliable() {
  if (ggaQuality == 0) return false;
  if (!gps.location.isValid()) return false;
  if (!gps.satellites.isValid() || gps.satellites.value() < 5) return false;
  if (!gps.hdop.isValid() || gps.hdop.hdop() > 5.0) return false;
  if (gps.location.age() > 3000) return false;
  return true;
}

uint32_t gpsSecondsOfDay() {
  return (uint32_t)gps.time.hour() * 3600UL +
         (uint32_t)gps.time.minute() * 60UL +
         (uint32_t)gps.time.second();
}

bool maidenhead6(double lat, double lon, char* out, size_t len) {
  if (len < 7) return false;
  if (!isfinite(lat) || !isfinite(lon) || lat < -90.0 || lat > 90.0 || lon > 180.0 || lon < -180.0) {
    if (len >= 3) strcpy(out, "--");
    return false;
  }

  double adjLon = lon + 180.0;
  double adjLat = lat + 90.0;

  if (adjLon >= 360.0) adjLon = 359.999999;
  if (adjLat >= 180.0) adjLat = 179.999999;

  int A = (int)(adjLon / 20.0);
  int B = (int)(adjLat / 10.0);

  adjLon -= A * 20.0;
  adjLat -= B * 10.0;

  int C = (int)(adjLon / 2.0);
  int D = (int)(adjLat / 1.0);

  adjLon -= C * 2.0;
  adjLat -= D * 1.0;

  int E = (int)(adjLon * 12.0);
  int F = (int)(adjLat * 24.0);

  if (E < 0) E = 0; if (E > 23) E = 23;
  if (F < 0) F = 0; if (F > 23) F = 23;

  out[0] = 'A' + A;
  out[1] = 'A' + B;
  out[2] = '0' + C;
  out[3] = '0' + D;
  out[4] = 'a' + E;
  out[5] = 'a' + F;
  out[6] = '\0';
  return true;
}

// --------------------------------------------------
// SPEED
// --------------------------------------------------
float getInterpolatedSpeedKmh() {
  if (!haveSeenPps) return speedTargetKmh;

  float phase = (millis() - lastPpsMs) / 1000.0f;
  if (phase < 0.0f) phase = 0.0f;
  if (phase > 1.0f) phase = 1.0f;

  float v = speedRampStartKmh + (speedTargetKmh - speedRampStartKmh) * phase;
  if (v < 0.15f) v = 0.0f;
  return v;
}

void updateSpeedModelFromGps() {
  if (!gps.time.isValid() || !gps.location.isValid()) return;

  uint32_t sod = gpsSecondsOfDay();
  if (sod == lastFixSecondSeen) return;
  lastFixSecondSeen = sod;

  Fix newFix;
  newFix.lat = gps.location.lat();
  newFix.lon = gps.location.lng();
  newFix.sod = sod;
  newFix.valid = true;

  uint32_t dt = 0;
  double distM = 0.0;

  if (gps.speed.isValid() && gps.speed.age() < 2000) {
    float v = gps.speed.kmph();
    if (isfinite(v) && v >= 0.0f && v < 120.0f) gpsSentenceSpeedKmh = v;
  }

  if (currFix.valid) {
    prevFix = currFix;

    if (newFix.sod >= prevFix.sod) dt = newFix.sod - prevFix.sod;
    else dt = (86400UL - prevFix.sod) + newFix.sod;

    if (dt > 0 && dt <= 3) {
      distM = TinyGPSPlus::distanceBetween(
        prevFix.lat, prevFix.lon,
        newFix.lat, newFix.lon
      );

      float v = (float)((distM * 3.6) / dt);
      if (distM < 1.5) v = 0.0f;

      if (isfinite(v) && v >= 0.0f && v < 120.0f) posDerivedSpeedKmh = v;
    }
  }

  currFix = newFix;

  bool haveNmea = isfinite(gpsSentenceSpeedKmh);
  bool havePos  = isfinite(posDerivedSpeedKmh);

  float candidate = NAN;

  if (haveNmea && havePos) {
    if (fabsf(gpsSentenceSpeedKmh - posDerivedSpeedKmh) > 15.0f) {
      candidate = posDerivedSpeedKmh;
    } else {
      candidate = 0.70f * gpsSentenceSpeedKmh + 0.30f * posDerivedSpeedKmh;
    }
  } else if (haveNmea) {
    candidate = gpsSentenceSpeedKmh;
  } else if (havePos) {
    candidate = posDerivedSpeedKmh;
  }

  if (!isfinite(candidate)) return;
  if (candidate < 0.8f) candidate = 0.0f;

  speedTargetKmh = 0.72f * speedTargetKmh + 0.28f * candidate;

  if (candidate > maxSpeedKmhStat) maxSpeedKmhStat = candidate;

  if (dt > 0 && dt <= 3) {
    if (distM >= 1.8) tripMeters += distM;

    if (candidate >= 1.0f || distM >= 2.0) {
      movingTimeMs += dt * 1000UL;
    }

    if (movingTimeMs > 0) {
      avgMovingSpeedKmh = (float)((tripMeters / 1000.0) / ((double)movingTimeMs / 3600000.0));
    }

    float altNow = NAN;
    if (isfinite(ggaAltMslM)) altNow = ggaAltMslM;
    else if (gps.altitude.isValid()) altNow = gps.altitude.meters();

    if (isfinite(altNow)) {
      if (isfinite(lastAltForVspdM)) {
        float rawVspd = (altNow - lastAltForVspdM) / (float)dt;
        climbRateMps = 0.80f * climbRateMps + 0.20f * rawVspd;
        if (fabsf(climbRateMps) < 0.03f) climbRateMps = 0.0f;
      }
      lastAltForVspdM = altNow;
    }
  }
}

// --------------------------------------------------
// NMEA PARSER (zusätzlich zu TinyGPS++)
// --------------------------------------------------
void parseGGA(char* f[], int n) {
  if (n < 12) return;

  ggaQuality = (uint8_t)toIntSafe(f[6], 0);

  if (f[9] && *f[9]) ggaAltMslM = (float)atof(f[9]);
  else ggaAltMslM = NAN;

  if (f[11] && *f[11]) geoidSepM = (float)atof(f[11]);
  else geoidSepM = NAN;
}

void parseGSA(char* f[], int n) {
  if (n < 17) return;

  uint32_t now = millis();
  if (now - lastGsaSentenceMs > 1400) {
    usedKeyCount = 0;
  }
  lastGsaSentenceMs = now;

  gsaFixMode = (uint8_t)toIntSafe(f[2], 1);
  if (n > 15) gsaPdop = toFloatSafe(f[15], NAN);
  if (n > 17) gsaVdop = toFloatSafe(f[17], NAN);

  uint8_t system = systemFromTalker(f[0]);
  if (system == SYS_MIXED && n >= 19) {
    int sid = toIntSafe(f[18], 0);
    uint8_t sidSys = systemFromNmeaSystemId(sid);
    if (sidSys != SYS_UNKNOWN) system = sidSys;
  }

  for (int i = 3; i <= 14 && i < n; i++) {
    int prn = toIntSafe(f[i], 0);
    if (prn <= 0) continue;

    uint16_t key = satKey(system, (uint16_t)prn);

    bool exists = false;
    for (uint8_t k = 0; k < usedKeyCount; k++) {
      if (usedKeys[k] == key) {
        exists = true;
        break;
      }
    }

    if (!exists && usedKeyCount < MAX_USED_KEYS) {
      usedKeys[usedKeyCount++] = key;
    }
  }

  refreshUsedFlags();
}

void parseGSV(char* f[], int n) {
  if (n < 4) return;

  uint8_t system = systemFromTalker(f[0]);

  for (int base = 4; base + 3 < n; base += 4) {
    int prn  = toIntSafe(f[base + 0], 0);
    int elev = toIntSafe(f[base + 1], 0);
    int az   = toIntSafe(f[base + 2], 0);

    int snr;
    if (f[base + 3] && *f[base + 3]) snr = atoi(f[base + 3]);
    else snr = -1;

    if (prn <= 0) continue;
    if (elev < 0) elev = 0;
    if (elev > 90) elev = 90;
    if (az < 0) az = 0;
    if (az > 359) az = 359;
    if (snr > 99) snr = 99;

    upsertSat(system, (uint16_t)prn, (uint8_t)elev, (uint16_t)az, (int8_t)snr);
  }
}

void parseNmeaSentence(const char* line) {
  if (!line || strlen(line) < 10) return;
  if (!nmeaChecksumOk(line)) return;

  char work[NMEA_BUF_SZ];
  strncpy(work, line + 1, sizeof(work) - 1);
  work[sizeof(work) - 1] = '\0';

  char* star = strchr(work, '*');
  if (star) *star = '\0';

  char* fields[24];
  int count = splitCsvPreserveEmpty(work, fields, 24);
  if (count < 1) return;

  size_t tagLen = strlen(fields[0]);
  if (tagLen < 5) return;

  const char* type = fields[0] + tagLen - 3;

  if (strcmp(type, "GGA") == 0) {
    parseGGA(fields, count);
  } else if (strcmp(type, "GSA") == 0) {
    parseGSA(fields, count);
  } else if (strcmp(type, "GSV") == 0) {
    parseGSV(fields, count);
  }
}

void feedNmeaChar(char c) {
  if (c == '$') {
    nmeaLen = 0;
    nmeaBuf[nmeaLen++] = c;
    return;
  }

  if (nmeaLen == 0) return;

  if (nmeaLen < (NMEA_BUF_SZ - 1)) {
    nmeaBuf[nmeaLen++] = c;
  }

  if (c == '\n') {
    nmeaBuf[nmeaLen] = '\0';
    parseNmeaSentence(nmeaBuf);
    nmeaLen = 0;
  }
}

// --------------------------------------------------
// JSON
// --------------------------------------------------
void buildStateJson() {
  char tBuf[10]  = "--:--:--";
  char dBuf[16]  = "--.--.----";
  char laBuf[20] = "--";
  char loBuf[20] = "--";
  char spBuf[12] = "0.0";
  char coBuf[12] = "--";
  char hdBuf[12] = "--";
  char pdBuf[12] = "--";
  char vdBuf[12] = "--";
  char snBuf[12] = "--";
  char agBuf[16] = "--";
  char amBuf[16] = "--";
  char aeBuf[16] = "--";
  char gsBuf[16] = "--";
  char mhBuf[8]  = "--";
  char trBuf[16] = "0.00";
  char vmBuf[12] = "0.0";
  char avBuf[12] = "0.0";
  char vsBuf[12] = "0.00";
  char yvBuf[32] = "--";
  char yuBuf[32] = "--";

  if (gps.time.isValid()) {
    snprintf(tBuf, sizeof(tBuf), "%02d:%02d:%02d",
             gps.time.hour(), gps.time.minute(), gps.time.second());
  }

  if (gps.date.isValid()) {
    snprintf(dBuf, sizeof(dBuf), "%02d.%02d.%04d",
             gps.date.day(), gps.date.month(), gps.date.year());
  }

  if (gps.location.isValid()) {
    snprintf(laBuf, sizeof(laBuf), "%.6f", gps.location.lat());
    snprintf(loBuf, sizeof(loBuf), "%.6f", gps.location.lng());

    unsigned long age = gps.location.age();
    snprintf(agBuf, sizeof(agBuf), "%lu", age);

    maidenhead6(gps.location.lat(), gps.location.lng(), mhBuf, sizeof(mhBuf));
  }

  bool showAlt = altitudeLooksReliable();

  if (showAlt && isfinite(ggaAltMslM)) {
    snprintf(amBuf, sizeof(amBuf), "%.1f", ggaAltMslM);
  }

  if (showAlt && isfinite(ggaAltMslM) && isfinite(geoidSepM)) {
    snprintf(aeBuf, sizeof(aeBuf), "%.1f", ggaAltMslM + geoidSepM);
  }

  if (showAlt && isfinite(geoidSepM)) {
    snprintf(gsBuf, sizeof(gsBuf), "%.1f", geoidSepM);
  }

  if (gps.hdop.isValid()) {
    snprintf(hdBuf, sizeof(hdBuf), "%.1f", gps.hdop.hdop());
  }

  if (isfinite(gsaPdop)) snprintf(pdBuf, sizeof(pdBuf), "%.1f", gsaPdop);
  if (isfinite(gsaVdop)) snprintf(vdBuf, sizeof(vdBuf), "%.1f", gsaVdop);

  speedDisplayKmh = getInterpolatedSpeedKmh();
  snprintf(spBuf, sizeof(spBuf), "%.1f", speedDisplayKmh);

  if (gps.course.isValid() && speedDisplayKmh >= 1.0f) {
    snprintf(coBuf, sizeof(coBuf), "%.1f", gps.course.deg());
  }

  refreshUsedFlags();
  snrAvgDbHz = meanVisibleSnr();
  if (isfinite(snrAvgDbHz)) snprintf(snBuf, sizeof(snBuf), "%.1f", snrAvgDbHz);

  snprintf(trBuf, sizeof(trBuf), "%.2f", tripMeters / 1000.0);
  snprintf(vmBuf, sizeof(vmBuf), "%.1f", maxSpeedKmhStat);
  snprintf(avBuf, sizeof(avBuf), "%.1f", avgMovingSpeedKmh);
  snprintf(vsBuf, sizeof(vsBuf), "%.2f", climbRateMps);

  snprintf(yvBuf, sizeof(yvBuf), "G%u L%u E%u B%u",
           visibleSatCountBySystem(SYS_GPS),
           visibleSatCountBySystem(SYS_GLONASS),
           visibleSatCountBySystem(SYS_GALILEO),
           visibleSatCountBySystem(SYS_BEIDOU));

  snprintf(yuBuf, sizeof(yuBuf), "G%u L%u E%u B%u",
           usedSatCountBySystem(SYS_GPS),
           usedSatCountBySystem(SYS_GLONASS),
           usedSatCountBySystem(SYS_GALILEO),
           usedSatCountBySystem(SYS_BEIDOU));

  snprintf(lastStateJson, sizeof(lastStateJson),
           "{\"k\":\"state\","
           "\"t\":\"%s\","
           "\"dt\":\"%s\","
           "\"sp\":\"%s\","
           "\"co\":\"%s\","
           "\"vs\":\"%s\","
           "\"la\":\"%s\","
           "\"lo\":\"%s\","
           "\"am\":\"%s\","
           "\"ae\":\"%s\","
           "\"gs\":\"%s\","
           "\"mh\":\"%s\","
           "\"su\":%lu,"
           "\"sv\":%u,"
           "\"hd\":\"%s\","
           "\"pd\":\"%s\","
           "\"vd\":\"%s\","
           "\"sn\":\"%s\","
           "\"tr\":\"%s\","
           "\"vm\":\"%s\","
           "\"av\":\"%s\","
           "\"fx\":\"%s\","
           "\"fq\":\"%s\","
           "\"ag\":\"%s\","
           "\"pp\":%lu,"
           "\"yv\":\"%s\","
           "\"yu\":\"%s\"}",
           tBuf,
           dBuf,
           spBuf,
           coBuf,
           vsBuf,
           laBuf,
           loBuf,
           amBuf,
           aeBuf,
           gsBuf,
           mhBuf,
           (unsigned long)(gps.satellites.isValid() ? gps.satellites.value() : 0),
           visibleSatCount(),
           hdBuf,
           pdBuf,
           vdBuf,
           snBuf,
           trBuf,
           vmBuf,
           avBuf,
           fixModeText(gsaFixMode),
           qualityText(ggaQuality),
           agBuf,
           (unsigned long)ppsCounter,
           yvBuf,
           yuBuf);
}

void buildSkyJson() {
  refreshUsedFlags();

  size_t pos = 0;
  uint8_t sv = visibleSatCount();

  pos += snprintf(lastSkyJson + pos, sizeof(lastSkyJson) - pos,
                  "{\"k\":\"sky\",\"sv\":%u,\"sat\":[", sv);

  bool first = true;
  uint32_t now = millis();

  for (uint8_t i = 0; i < MAX_SATS; i++) {
    if (!sats[i].valid) continue;
    if (now - sats[i].seenMs > 5000) continue;

    if (!first) {
      pos += snprintf(lastSkyJson + pos, sizeof(lastSkyJson) - pos, ",");
    }

    pos += snprintf(lastSkyJson + pos, sizeof(lastSkyJson) - pos,
                    "{\"g\":%u,\"p\":%u,\"e\":%u,\"a\":%u,\"n\":%d,\"u\":%u}",
                    sats[i].system,
                    sats[i].prn,
                    sats[i].elev,
                    sats[i].az,
                    sats[i].snr,
                    sats[i].used ? 1 : 0);

    if (pos >= sizeof(lastSkyJson) - 64) break;
    first = false;
  }

  snprintf(lastSkyJson + pos, sizeof(lastSkyJson) - pos, "]}");
}

// --------------------------------------------------
// WEB
// --------------------------------------------------
void handleRoot() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "0");
  server.send_P(200, "text/html; charset=utf-8", index_html);
}

void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  (void)payload;
  (void)length;

  if (type == WStype_CONNECTED) {
    webSocket.sendTXT(num, lastStateJson);
    webSocket.sendTXT(num, lastSkyJson);
  }
}

// --------------------------------------------------
// SETUP / LOOP
// --------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(50);

  gpsSerial.begin(9600);

  pinMode(PPS_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(PPS_PIN), handlePPS, RISING);

  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(apIP, apIP, apMask);
  WiFi.softAP(ap_ssid, ap_pass);

  delay(200);

  dnsServer.start(53, "*", apIP);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/generate_204", HTTP_GET, handleRoot);
  server.on("/hotspot-detect.html", HTTP_GET, handleRoot);
  server.on("/ncsi.txt", HTTP_GET, handleRoot);
  server.on("/favicon.ico", HTTP_GET, []() {
    server.send(204, "text/plain", "");
  });
  httpUpdater.setup(&server, "/update", fw_user, fw_pass);
  server.onNotFound(handleRoot);
  server.begin();

  webSocket.begin();
  webSocket.enableHeartbeat(15000, 3000, 2);
  webSocket.onEvent(onWsEvent);

  buildStateJson();
  buildSkyJson();

  Serial.println();
  Serial.println("AP gestartet");
  Serial.print("SSID: ");
  Serial.println(ap_ssid);
  Serial.print("IP: ");
  Serial.println(WiFi.softAPIP());
}

void loop() {
  dnsServer.processNextRequest();
  server.handleClient();
  webSocket.loop();

  for (uint8_t i = 0; i < 64 && gpsSerial.available(); i++) {
    char c = (char)gpsSerial.read();
    gps.encode(c);
    feedNmeaChar(c);
  }

  updateSpeedModelFromGps();

  if (ppsEdge) {
    noInterrupts();
    ppsEdge = false;
    interrupts();

    haveSeenPps = true;
    lastPpsMs = millis();
    speedRampStartKmh = speedDisplayKmh;
    webSocket.broadcastTXT("P");
  }

  if (millis() - lastStatePushMs >= 400) {
    lastStatePushMs = millis();
    buildStateJson();
    webSocket.broadcastTXT(lastStateJson);
  }

  if (millis() - lastSkyPushMs >= 1200) {
    lastSkyPushMs = millis();
    buildSkyJson();
    webSocket.broadcastTXT(lastSkyJson);
  }

  yield();
}