#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

// ---------------- Wi-Fi AP ----------------
// Your phone connects directly to this Wi-Fi network.
// Then open http://192.168.4.1 in a browser.
const char* AP_SSID = "ClimberRobot";
const char* AP_PASS = "robot1234"; // 8+ chars (Wi-Fi WPA2 requires it)

WebServer server(80);
WebSocketsServer ws(81); // ws://192.168.4.1:81/

// ---------------- Pins ----------------
const int MOTOR_PIN = D2;   // PWM output to motor driver enable/PWM
const int A_PIN     = D3;   // H-bridge input A
const int B_PIN     = D5;   // H-bridge input B
const int CS_OUT    = A7;   // current-sense analog input (ADC)

// ---------------- PWM (LEDC) ----------------
const int PWM_CH   = 0;
const int PWM_FREQ = 20000;
const int PWM_RES  = 8;      // 0..255

// ---------------- Control state ----------------
enum ControlMode { MODE_MANUAL = 1, MODE_EXPERIMENT = 2 };

volatile ControlMode mode = MODE_MANUAL;

// Manual mode: slider sets speed directly
volatile int manualSpeed = 0;     // -255..255

// Experiment mode: latched target speed + ramp acceleration
volatile bool  expRunning     = false;
volatile int   expTargetSpeed = 0;  // -255..255
volatile float expAccel       = 2.0f; // capped to 4.0

// Output state (this is the command we apply to the motor driver)
float currentSpeed = 0.0f;        // -255..255
float targetSpeed  = 0.0f;        // -255..255
float accel         = 2.0f;

// Failsafe
uint32_t lastMsgMs = 0;
const uint32_t FAILSAFE_MANUAL_MS = 60000;    
const uint32_t FAILSAFE_EXP_MS    = 60000;   

// Telemetry rate
const uint32_t TELEMETRY_MS = 50;

// Accel cap (your request)
const float ACCEL_MAX = 4.0f;

static int clampi(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
static float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static void applyMotor(float speed255) {
  if (speed255 > 5) {
    digitalWrite(A_PIN, HIGH);
    digitalWrite(B_PIN, LOW);
  } else if (speed255 < -5) {
    digitalWrite(A_PIN, LOW);
    digitalWrite(B_PIN, HIGH);
  } else {
    digitalWrite(A_PIN, LOW);
    digitalWrite(B_PIN, LOW);
  }
  ledcWrite(PWM_CH, abs((int)speed255));
}

static void hardStop() {
  expRunning = false;
  manualSpeed = 0;
  targetSpeed = 0;
  accel = ACCEL_MAX; // fast ramp-down
}

// ---------------- Web UI ----------------
static const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html>
<head>
  <meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no" />
  <title>ClimberRobot Control</title>
  <style>
    body { font-family: -apple-system, system-ui, Arial; margin: 0; background: #0b0b0f; color: #fff; }
    .wrap { max-width: 860px; margin: 0 auto; padding: 16px; }
    .card { background: #151521; border: 1px solid #2a2a3a; border-radius: 16px; padding: 14px; margin-bottom: 12px; }
    .row { display:flex; gap:12px; flex-wrap:wrap; align-items:center; }
    .pill { padding: 6px 10px; background:#22223a; border:1px solid #34345a; border-radius: 999px; font-size: 13px; }
    .btn { background:#2f6bff; color:#fff; border:0; padding: 10px 14px; border-radius: 12px; font-weight: 900; }
    .btn:active { transform: scale(0.98); }
    .btn2 { background:#3a3a52; }
    .danger { background:#d23b3b; }
    .muted { color:#a7a7c7; font-size: 13px; line-height: 1.35; }
    input[type=range] { width: 100%; max-width: 520px; }
    .tabs { display:flex; gap:10px; }
    .tab { flex:1; padding:10px 12px; border-radius: 12px; border: 1px solid #2a2a3a; background:#0f0f18; color:#d8d8ff; font-weight:900; }
    .tab.active { background:#2f6bff; border-color:#2f6bff; color:#fff; }
    .big { font-size: 18px; font-weight: 1000; margin-bottom: 6px; }
    .grid { display:grid; grid-template-columns: 1fr; gap: 12px; }
    .label { font-weight: 900; margin-top: 6px; }
    .val { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; }
    canvas { width: 100%; height: 220px; border-radius: 12px; border: 1px solid #2a2a3a; background: #0f0f18; }
    .chartTitle { font-weight:1000; margin: 6px 0 8px; }
    code { color: #d8d8ff; }
  </style>
</head>
<body>
  <div class="wrap">

    <div class="card">
      <div class="row">
        <div class="pill" id="status">WS: connecting…</div>
        <div class="pill val" id="telemetry">mode=? target=? actual=? cs=?</div>
        <button class="btn danger" id="stop">STOP</button>
      </div>
      <div class="muted" style="margin-top:10px">
        Connect your phone to Wi-Fi: <b>ClimberRobot</b>, then open <span class="val">http://192.168.4.1</span>.
      </div>
    </div>

    <div class="card">
      <div class="tabs">
        <button class="tab active" id="tabManual">Manual Velocity</button>
        <button class="tab" id="tabExp">Target + Accel Experiment</button>
      </div>
      <div class="muted" style="margin-top:10px" id="desc">
        Manual mode streams speed continuously.
      </div>
    </div>

    <div class="card" id="panelManual">
      <div class="big">Manual Velocity</div>
      <div class="muted">Slide to directly set motor output. Releasing returns to 0.</div>

      <div class="label">Speed: <span class="val" id="mSpeedLbl">0</span></div>
      <input id="mSpeed" type="range" min="-255" max="255" value="0" step="1">
      <div class="row" style="margin-top:10px">
        <button class="btn btn2" id="mZero">Center (0)</button>
      </div>
    </div>

    <div class="card" id="panelExp" style="display:none">
      <div class="big">Experiment Control</div>
      <div class="muted">
        Choose a target speed and an acceleration (capped at 4), then press <b>SEND / RUN</b>.
        It keeps running until STOP.
      </div>

      <div class="grid" style="margin-top:12px">
        <div>
          <div class="label">Target speed: <span class="val" id="eTargetLbl">180</span></div>
          <input id="eTarget" type="range" min="-255" max="255" value="180" step="1">
        </div>

        <div>
          <div class="label">Acceleration: <span class="val" id="eAccelLbl">2.00</span></div>
          <input id="eAccel" type="range" min="0.05" max="4.00" value="2.00" step="0.05">
        </div>
      </div>

      <div class="row" style="margin-top:10px">
        <button class="btn" id="eRun">SEND / RUN</button>
        <button class="btn btn2" id="eStopLocal">Stop (target=0)</button>
      </div>

      <div style="margin-top:16px">
        <div class="chartTitle">CS_OUT (current sense) vs time</div>
        <canvas id="chartCS" width="900" height="260"></canvas>
      </div>

      <div style="margin-top:14px">
        <div class="chartTitle">Target & Actual speed vs time</div>
        <canvas id="chartSpeed" width="900" height="260"></canvas>
      </div>

      <div class="muted" style="margin-top:10px">
        Charts show the last ~10 seconds. CS_OUT is the raw ADC reading.
      </div>
    </div>

  </div>

<script>
(() => {
  const statusEl = document.getElementById('status');
  const telemEl  = document.getElementById('telemetry');

  const tabManual = document.getElementById('tabManual');
  const tabExp    = document.getElementById('tabExp');
  const panelManual = document.getElementById('panelManual');
  const panelExp    = document.getElementById('panelExp');
  const desc = document.getElementById('desc');

  const stopBtn = document.getElementById('stop');

  // Manual controls
  const mSpeed = document.getElementById('mSpeed');
  const mSpeedLbl = document.getElementById('mSpeedLbl');
  const mZero = document.getElementById('mZero');

  // Experiment controls
  const eTarget = document.getElementById('eTarget');
  const eAccel  = document.getElementById('eAccel');
  const eTargetLbl = document.getElementById('eTargetLbl');
  const eAccelLbl  = document.getElementById('eAccelLbl');
  const eRun = document.getElementById('eRun');
  const eStopLocal = document.getElementById('eStopLocal');

  // Charts
  const csCanvas = document.getElementById('chartCS');
  const spCanvas = document.getElementById('chartSpeed');
  const csCtx = csCanvas.getContext('2d');
  const spCtx = spCanvas.getContext('2d');

  let ws;
  let activeTab = "manual";

  // Rolling telemetry buffer (~10s at 20Hz = ~200 points)
  const WINDOW_MS = 10000;
  const tArr = [];
  const csArr = [];
  const tgtArr = [];
  const actArr = [];

  function setTab(which) {
    activeTab = which;
    if (which === "manual") {
      tabManual.classList.add("active");
      tabExp.classList.remove("active");
      panelManual.style.display = "";
      panelExp.style.display = "none";
      desc.textContent = "Manual mode streams speed continuously.";
      sendJSON({ mode: "manual" });
    } else {
      tabExp.classList.add("active");
      tabManual.classList.remove("active");
      panelExp.style.display = "";
      panelManual.style.display = "none";
      desc.textContent = "Experiment mode latches target + accel when you press SEND / RUN.";
      sendJSON({ mode: "experiment" });
    }
  }

  function connectWS() {
    ws = new WebSocket(`ws://${location.hostname}:81/`);
    ws.onopen = () => {
      statusEl.textContent = 'WS: connected';
      statusEl.style.background = '#1f6f3a';
      sendJSON({ mode: activeTab });
    };
    ws.onclose = () => {
      statusEl.textContent = 'WS: disconnected';
      statusEl.style.background = '#22223a';
      setTimeout(connectWS, 400);
    };
    ws.onerror = () => {
      statusEl.textContent = 'WS: error';
      statusEl.style.background = '#7a2a2a';
    };
    ws.onmessage = (ev) => {
      try {
        const o = JSON.parse(ev.data);
        if (!o || typeof o.t !== 'number') return;

        const modeTxt = (o.mode === 1 ? "manual" : "experiment");
        telemEl.textContent = `mode=${modeTxt} target=${o.target} actual=${o.actual} cs=${o.cs}`;

        tArr.push(o.t);
        csArr.push(o.cs);
        tgtArr.push(o.target);
        actArr.push(o.actual);

        const tMin = o.t - WINDOW_MS;
        while (tArr.length && tArr[0] < tMin) {
          tArr.shift(); csArr.shift(); tgtArr.shift(); actArr.shift();
        }
      } catch {}
    };
  }

  function sendJSON(obj) {
    if (!ws || ws.readyState !== 1) return;
    ws.send(JSON.stringify(obj));
  }

  // Manual speed streaming
  mSpeed.addEventListener('input', () => {
    const v = parseInt(mSpeed.value, 10);
    mSpeedLbl.textContent = String(v);
    sendJSON({ manualSpeed: v });
  });

  // On release, snap back to center
  mSpeed.addEventListener('change', () => {
    mSpeed.value = "0";
    mSpeedLbl.textContent = "0";
    sendJSON({ manualSpeed: 0 });
  });

  mZero.addEventListener('click', () => {
    mSpeed.value = "0";
    mSpeedLbl.textContent = "0";
    sendJSON({ manualSpeed: 0 });
  });

  // Experiment labels
  function refreshExpLabels() {
    eTargetLbl.textContent = String(parseInt(eTarget.value, 10));
    eAccelLbl.textContent  = Number.parseFloat(eAccel.value).toFixed(2);
  }
  eTarget.addEventListener('input', refreshExpLabels);
  eAccel.addEventListener('input', refreshExpLabels);
  refreshExpLabels();

  eRun.addEventListener('click', () => {
    const target = parseInt(eTarget.value, 10);
    const accel  = parseFloat(eAccel.value);
    sendJSON({ run: 1, target, accel });
  });

  eStopLocal.addEventListener('click', () => {
    sendJSON({ run: 1, target: 0, accel: 4.0 });
  });

  stopBtn.addEventListener('click', () => sendJSON({ stop: 1 }));

  tabManual.addEventListener('click', () => setTab("manual"));
  tabExp.addEventListener('click', () => setTab("experiment"));

  // -------- Chart drawing --------
  function drawAxes(ctx, W, H, pad=30) {
    ctx.strokeStyle = "#2a2a3a";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(pad, pad);
    ctx.lineTo(pad, H - pad);
    ctx.lineTo(W - pad, H - pad);
    ctx.stroke();
  }

  function drawSeries(ctx, W, H, xs, ys, xMin, xMax, yMin, yMax, pad=30) {
    if (xs.length < 2) return;
    const xScale = (W - 2*pad) / (xMax - xMin || 1);
    const yScale = (H - 2*pad) / (yMax - yMin || 1);

    ctx.beginPath();
    for (let i = 0; i < xs.length; i++) {
      const x = pad + (xs[i] - xMin) * xScale;
      const y = (H - pad) - (ys[i] - yMin) * yScale;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
  }

  function minMax(arr, fallbackMin=0, fallbackMax=1) {
    if (!arr.length) return [fallbackMin, fallbackMax];
    let mn = arr[0], mx = arr[0];
    for (const v of arr) { if (v < mn) mn = v; if (v > mx) mx = v; }
    if (mn === mx) { mn -= 1; mx += 1; }
    return [mn, mx];
  }

  function render() {
    if (panelExp.style.display !== "none") {
      const n = tArr.length;

      // CS_OUT chart
      const Wc = csCanvas.width, Hc = csCanvas.height;
      csCtx.clearRect(0, 0, Wc, Hc);
      drawAxes(csCtx, Wc, Hc);

      if (n >= 2) {
        const xMin = tArr[0], xMax = tArr[n-1];
        let [yMin, yMax] = minMax(csArr, 0, 4095);
        const padY = (yMax - yMin) * 0.1;
        yMin -= padY; yMax += padY;

        csCtx.strokeStyle = "#2f6bff";
        csCtx.lineWidth = 2;
        drawSeries(csCtx, Wc, Hc, tArr, csArr, xMin, xMax, yMin, yMax);

        csCtx.fillStyle = "#a7a7c7";
        csCtx.font = "16px ui-monospace, Menlo, monospace";
        csCtx.fillText(`cs: ${csArr[n-1]}`, 40, 28);
      } else {
        csCtx.fillStyle = "#a7a7c7";
        csCtx.font = "16px ui-monospace, Menlo, monospace";
        csCtx.fillText("waiting for telemetry…", 40, 28);
      }

      // Speed chart
      const Ws = spCanvas.width, Hs = spCanvas.height;
      spCtx.clearRect(0, 0, Ws, Hs);
      drawAxes(spCtx, Ws, Hs);

      if (n >= 2) {
        const xMin = tArr[0], xMax = tArr[n-1];
        const [mnT, mxT] = minMax(tgtArr, -255, 255);
        const [mnA, mxA] = minMax(actArr, -255, 255);
        let yMin = Math.min(mnT, mnA);
        let yMax = Math.max(mxT, mxA);
        const padY = (yMax - yMin) * 0.1;
        yMin -= padY; yMax += padY;

        // target (blue)
        spCtx.strokeStyle = "#2f6bff";
        spCtx.lineWidth = 2;
        drawSeries(spCtx, Ws, Hs, tArr, tgtArr, xMin, xMax, yMin, yMax);

        // actual (gray)
        spCtx.strokeStyle = "#a7a7c7";
        spCtx.lineWidth = 2;
        drawSeries(spCtx, Ws, Hs, tArr, actArr, xMin, xMax, yMin, yMax);

        spCtx.fillStyle = "#a7a7c7";
        spCtx.font = "16px ui-monospace, Menlo, monospace";
        spCtx.fillText(`target:${tgtArr[n-1]} actual:${actArr[n-1]}`, 40, 28);
      }
    }

    requestAnimationFrame(render);
  }

  connectWS();
  render();
})();
</script>
</body>
</html>
)HTML";

// ---------------- WebSocket parsing helpers ----------------
static bool extractInt(const String& s, const char* key, int& out) {
  int idx = s.indexOf(key);
  if (idx < 0) return false;
  int colon = s.indexOf(':', idx);
  if (colon < 0) return false;
  int end = s.indexOf(',', colon);
  if (end < 0) end = s.indexOf('}', colon);
  if (end < 0) return false;
  out = s.substring(colon + 1, end).toInt();
  return true;
}

static bool extractFloat(const String& s, const char* key, float& out) {
  int idx = s.indexOf(key);
  if (idx < 0) return false;
  int colon = s.indexOf(':', idx);
  if (colon < 0) return false;
  int end = s.indexOf(',', colon);
  if (end < 0) end = s.indexOf('}', colon);
  if (end < 0) return false;
  out = s.substring(colon + 1, end).toFloat();
  return true;
}

static bool hasKey(const String& s, const char* key) {
  return s.indexOf(key) >= 0;
}

// ---------------- WebSocket handler ----------------
void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  (void)num;

  if (type == WStype_CONNECTED) {
    lastMsgMs = millis();
  } else if (type == WStype_DISCONNECTED) {
    lastMsgMs = millis();
  } else if (type == WStype_TEXT) {
    String msg;
    msg.reserve(length + 1);
    for (size_t i = 0; i < length; i++) msg += (char)payload[i];
    lastMsgMs = millis();

    // Big red STOP works in any mode
    if (hasKey(msg, "\"stop\"")) {
      hardStop();
      return;
    }

    // Switch modes from the tabs
    if (hasKey(msg, "\"mode\"")) {
      if (msg.indexOf("manual") >= 0) {
        mode = MODE_MANUAL;
        expRunning = false;
        targetSpeed = 0;
      } else if (msg.indexOf("experiment") >= 0) {
        mode = MODE_EXPERIMENT;
        manualSpeed = 0;
      }
    }

    // Manual slider updates
    int mspd;
    if (extractInt(msg, "\"manualSpeed\"", mspd)) {
      mode = MODE_MANUAL;
      expRunning = false;
      manualSpeed = clampi(mspd, -255, 255);
      return;
    }

    // Experiment "SEND / RUN"
    int runVal;
    if (extractInt(msg, "\"run\"", runVal) && runVal == 1) {
      int tgt;
      float acc;

      if (extractInt(msg, "\"target\"", tgt)) expTargetSpeed = clampi(tgt, -255, 255);

      if (extractFloat(msg, "\"accel\"", acc)) {
        // Cap accel to 4 like you asked
        expAccel = clampf(acc, 0.01f, ACCEL_MAX);
      }

      mode = MODE_EXPERIMENT;
      expRunning = true;
      return;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(600);

  pinMode(A_PIN, OUTPUT);
  pinMode(B_PIN, OUTPUT);
  pinMode(MOTOR_PIN, OUTPUT);
  pinMode(CS_OUT, INPUT);

  ledcSetup(PWM_CH, PWM_FREQ, PWM_RES);
  ledcAttachPin(MOTOR_PIN, PWM_CH);
  ledcWrite(PWM_CH, 0);

  // This AP setup tends to behave well with iPhones.
  WiFi.disconnect(true, true);
  delay(200);
  WiFi.mode(WIFI_AP);
  delay(200);
  WiFi.softAP(AP_SSID, AP_PASS, 6, false, 1);

  IPAddress ip = WiFi.softAPIP();
  Serial.println("\n--- ClimberRobot Web Control ---");
  Serial.print("SSID: "); Serial.println(AP_SSID);
  Serial.print("PASS: "); Serial.println(AP_PASS);
  Serial.print("Open: http://"); Serial.println(ip);

  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.begin();

  ws.begin();
  ws.onEvent(onWsEvent);

  lastMsgMs = millis();
}

void loop() {
  server.handleClient();
  ws.loop();

  uint32_t now = millis();

  // Figure out what target + accel should be based on the mode
  if (mode == MODE_MANUAL) {
    // In manual mode, if the phone stops sending updates, we stop.
    if (now - lastMsgMs > FAILSAFE_MANUAL_MS) {
      targetSpeed = 0;
      accel = ACCEL_MAX;
    } else {
      targetSpeed = (float)manualSpeed;
      accel = ACCEL_MAX; // keep manual feeling responsive
    }
  } else { // experiment mode
    if (expRunning) {
      // If the phone disappears for a while, stop for safety.
      if (now - lastMsgMs > FAILSAFE_EXP_MS) {
        expRunning = false;
        targetSpeed = 0;
        accel = ACCEL_MAX;
      } else {
        targetSpeed = (float)expTargetSpeed;
        accel = clampf(expAccel, 0.01f, ACCEL_MAX);
      }
    } else {
      targetSpeed = 0;
      accel = ACCEL_MAX;
    }
  }

  // Ramp the commanded speed toward the target
  if (currentSpeed < targetSpeed) {
    currentSpeed += accel;
    if (currentSpeed > targetSpeed) currentSpeed = targetSpeed;
  } else if (currentSpeed > targetSpeed) {
    currentSpeed -= accel;
    if (currentSpeed < targetSpeed) currentSpeed = targetSpeed;
  }

  applyMotor(currentSpeed);

  // Send telemetry for the charts
  static uint32_t lastTx = 0;
  if (now - lastTx >= TELEMETRY_MS) {
    lastTx = now;

    int cs = analogRead(CS_OUT);
    int tgt = (int)targetSpeed;
    int act = (int)currentSpeed;
    int m = (mode == MODE_MANUAL ? 1 : 2);

    String msg = "{";
    msg += "\"t\":"; msg += String((uint32_t)now);
    msg += ",\"mode\":"; msg += String(m);
    msg += ",\"target\":"; msg += String(tgt);
    msg += ",\"actual\":"; msg += String(act);
    msg += ",\"cs\":"; msg += String(cs);
    msg += "}";

    ws.broadcastTXT(msg);
  }

  delay(5);
}
