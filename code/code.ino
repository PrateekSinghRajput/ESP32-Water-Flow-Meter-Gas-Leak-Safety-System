#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Preferences.h>


const char* ssid     = "Prateek";
const char* password = "justdoelectronics@#12345";


#define FLOW_SENSOR_PIN  35   
#define GAS_SENSOR_PIN   32  
#define RELAY_PIN        26  
#define LED1_PIN         14  
#define LED2_PIN         25
#define WIFI_LED_PIN     27
#define LCD_SDA_PIN      21  
#define LCD_SCL_PIN      22  

#define RELAY_ACTIVE_LOW true               

const float FLOW_CALIBRATION_FACTOR = 7.5f;
const float DRY_RUN_MIN_FLOW        = 0.5f;  
const float LEAK_MIN_FLOW           = 0.1f;  

const unsigned long IP_DISPLAY_DURATION = 10000; 
const unsigned long DRY_RUN_TIMEOUT_MS  = 10000; 


enum FaultType : uint8_t {
  FAULT_NONE = 0,
  FAULT_DRY_RUN,
  FAULT_HIGH_GAS,
  FAULT_QUOTA,
  FAULT_LEAK
};


float flowThreshold   = 5.0f;   
float literQuota      = 10.0f;  
int   gasLimit        = 60;    
float leakDurationMin = 5.0f; 
bool  autoMode        = true;  


WebServer server(80);
Preferences prefs;
LiquidCrystal_I2C* lcd = nullptr;

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t pulseCount = 0;

unsigned long lastMeasureTime  = 0;
unsigned long lastWifiCheck    = 0;
unsigned long lastBlinkTime    = 0;
unsigned long ipDisplayStart   = 0;
unsigned long dryRunStartTime  = 0;
unsigned long dryRunElapsedSec = 0;
unsigned long leakStartTime    = 0;
unsigned long leakElapsedSec   = 0;

bool showingIpScreen = false;
bool blinkPhase      = false;
bool leakAlert       = false;

float pulseFreqHz = 0.0f;
float flowRate    = 0.0f;
float totalLiters = 0.0f;
int   gasRaw      = 0;
int   gasPercent  = 0;

bool relayState = false;
bool led1State  = false;
bool led2State  = false;
FaultType faultLatched = FAULT_NONE;

// ==========================================
// INTERRUPT SERVICE ROUTINE (ZJ-S201 HALL SENSOR)
// ==========================================
void IRAM_ATTR pulseCounter() {
  portENTER_CRITICAL_ISR(&mux);
  pulseCount++;
  portEXIT_CRITICAL_ISR(&mux);
}

// ==========================================
// FLASH STORAGE (PREFERENCES / NVS)
// ==========================================
void loadSettings() {
  prefs.begin("flowmon", false);
  flowThreshold   = prefs.getFloat("flowThr", 5.0f);
  literQuota      = prefs.getFloat("quota", 10.0f);
  gasLimit        = prefs.getInt("gasLim", 60);
  leakDurationMin = prefs.getFloat("leakMin", 5.0f);
  autoMode        = prefs.getBool("autoMode", true);
  prefs.end();

  Serial.printf("Loaded NVS -> FlowThr: %.1f L/m | Quota: %.2f L | GasLim: %d%% | Leak: %.1f min | Mode: %s\n",
                flowThreshold, literQuota, gasLimit, leakDurationMin, autoMode ? "AUTO" : "MANUAL");
}

void saveSettings() {
  prefs.begin("flowmon", false);
  prefs.putFloat("flowThr", flowThreshold);
  prefs.putFloat("quota", literQuota);
  prefs.putInt("gasLim", gasLimit);
  prefs.putFloat("leakMin", leakDurationMin);
  prefs.putBool("autoMode", autoMode);
  prefs.end();
  Serial.println("Settings saved to ESP32 NVS Flash.");
}

// ==========================================
// FAULT LABEL HELPER
// ==========================================
const char* getFaultName(FaultType f) {
  switch (f) {
    case FAULT_DRY_RUN:  return "DRY-RUN FAULT";
    case FAULT_HIGH_GAS: return "HIGH GAS TRIP";
    case FAULT_QUOTA:    return "LITER QUOTA REACHED";
    case FAULT_LEAK:     return "WATER LEAK DETECTED";
    default:             return "NONE";
  }
}

// ==========================================
// LCD HELPER FUNCTIONS (16x2 I2C)
// ==========================================
uint8_t detectLcdAddress() {
  const uint8_t addresses[] = {0x27, 0x3F};
  for (uint8_t addr : addresses) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("16x2 I2C LCD detected at 0x%02X\n", addr);
      return addr;
    }
  }
  Serial.println("I2C LCD not detected; defaulting to 0x27");
  return 0x27;
}

void lcdPrintLine(uint8_t row, const char* text) {
  if (!lcd) return;
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16.16s", text);
  lcd->setCursor(0, row);
  lcd->print(buf);
}

void updateLCD() {
  if (!lcd || showingIpScreen) return;

  char line0[17];
  char line1[17];

  if (faultLatched != FAULT_NONE) {
    switch (faultLatched) {
      case FAULT_DRY_RUN:
        snprintf(line0, sizeof(line0), "FAULT: DRY-RUN!");
        snprintf(line1, sizeof(line1), "Rly:OFF ClearUI");
        break;
      case FAULT_HIGH_GAS:
        snprintf(line0, sizeof(line0), "FAULT: HIGH GAS!");
        snprintf(line1, sizeof(line1), "Gas:%3d%% ClearUI", gasPercent);
        break;
      case FAULT_QUOTA:
        snprintf(line0, sizeof(line0), "QUOTA REACHED!");
        snprintf(line1, sizeof(line1), "Tot:%5.1fL ClrUI", totalLiters);
        break;
      case FAULT_LEAK:
        snprintf(line0, sizeof(line0), "WATER LEAK ALRT!");
        snprintf(line1, sizeof(line1), "Flw:%4.1f ClearUI", flowRate);
        break;
      default:
        break;
    }
  } else {
    snprintf(line0, sizeof(line0), "Flw:%5.2f L/min", flowRate);
    snprintf(line1, sizeof(line1), "Gas:%3d%% Rly:%s", gasPercent, relayState ? "ON" : "OFF");
  }

  lcdPrintLine(0, line0);
  lcdPrintLine(1, line1);
}

// ==========================================
// HARDWARE HELPER FUNCTIONS
// ==========================================
void applyRelay(bool state) {
  bool wasOff = !relayState;
  relayState = state;

  if (RELAY_ACTIVE_LOW) {
    digitalWrite(RELAY_PIN, state ? LOW : HIGH);
  } else {
    digitalWrite(RELAY_PIN, state ? HIGH : LOW);
  }

  if (state && wasOff && autoMode) {
    dryRunStartTime  = millis();
    dryRunElapsedSec = 0;
  } else if (!state) {
    dryRunStartTime  = 0;
    dryRunElapsedSec = 0;
  }
}

void updateLEDs() {
  if (faultLatched != FAULT_NONE || leakAlert) {
    led1State = blinkPhase;
    led2State = !blinkPhase;
  } else {
    bool thresholdCrossed = (flowRate >= flowThreshold);
    led1State = thresholdCrossed;
    led2State = thresholdCrossed;
  }

  digitalWrite(LED1_PIN, led1State ? HIGH : LOW);
  digitalWrite(LED2_PIN, led2State ? HIGH : LOW);
}

int readSmoothedGasADC() {
  long sum = 0;
  const int samples = 10;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(GAS_SENSOR_PIN);
    delayMicroseconds(200);
  }
  return (int)(sum / samples);
}

// ==========================================
// SAFETY & AUTO-CUTOFF ENGINE (1s TICK)
// ==========================================
void evaluateSafetyLogic(unsigned long now) {
  // 1. Leak Duration Detection (low continuous flow: 0.1 L/min <= flow < flowThreshold)
  bool lowContinuousFlow = (flowRate >= LEAK_MIN_FLOW && flowRate < flowThreshold);
  if (lowContinuousFlow) {
    if (leakStartTime == 0) {
      leakStartTime = now;
    }
    leakElapsedSec = (now - leakStartTime) / 1000;
    unsigned long leakTargetSec = (unsigned long)(leakDurationMin * 60.0f);

    if (leakTargetSec > 0 && leakElapsedSec >= leakTargetSec) {
      leakAlert = true;
      if (autoMode && faultLatched == FAULT_NONE) {
        applyRelay(false);
        faultLatched = FAULT_LEAK;
        Serial.println("AUTO-CUTOFF: Water leak duration exceeded!");
      }
    }
  } else {
    leakStartTime  = 0;
    leakElapsedSec = 0;
  }

  // 2. Auto-Cutoff Protections
  if (!autoMode) {
    dryRunStartTime  = 0;
    dryRunElapsedSec = 0;
    return;
  }

  if (gasPercent >= gasLimit) {
    if (relayState) applyRelay(false);
    if (faultLatched == FAULT_NONE) {
      faultLatched = FAULT_HIGH_GAS;
      Serial.println("AUTO-CUTOFF: High gas level detected!");
    }
    return;
  }

  if (literQuota > 0.0f && relayState && totalLiters >= literQuota) {
    applyRelay(false);
    faultLatched = FAULT_QUOTA;
    Serial.println("AUTO-CUTOFF: Target liter quota reached!");
    return;
  }

  if (relayState) {
    if (flowRate < DRY_RUN_MIN_FLOW) {
      if (dryRunStartTime == 0) {
        dryRunStartTime = now;
      }
      dryRunElapsedSec = (now - dryRunStartTime) / 1000;

      if (now - dryRunStartTime >= DRY_RUN_TIMEOUT_MS) {
        applyRelay(false);
        faultLatched = FAULT_DRY_RUN;
        Serial.println("AUTO-CUTOFF: Dry-run fault latched!");
      }
    } else {
      dryRunStartTime  = 0;
      dryRunElapsedSec = 0;
    }
  } else {
    dryRunStartTime  = 0;
    dryRunElapsedSec = 0;
  }
}

// ==========================================
// MODERN LOCAL WEB DASHBOARD WITH LIVE ZJ-S201 FLOW ANIMATION (WHITE THEME)
// ==========================================
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title> Dashboard </title>
  <style>
    :root {
      --bg: #ffffff;
      --surface: #f8fafc;
      --card: #ffffff;
      --border: #e2e8f0;
      --text: #0f172a;
      --muted: #64748b;
      --accent: #0284c7;
      --green: #16a34a;
      --yellow: #d97706;
      --red: #dc2626;
    }
    * { box-sizing: border-box; margin: 0; padding: 0; font-family: 'Segoe UI', system-ui, -apple-system, sans-serif; }
    body {
      background: var(--bg);
      color: var(--text);
      min-height: 100vh;
      padding: 18px 14px 40px;
    }
    .container { max-width: 1060px; margin: 0 auto; }
    header {
      display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center;
      gap: 12px; margin-bottom: 18px; padding-bottom: 14px; border-bottom: 2px solid #f1f5f9;
    }
    .title h1 { font-size: 1.38rem; font-weight: 800; letter-spacing: -0.02em; color: #0f172a; }
    .title p { font-size: 0.82rem; color: var(--muted); margin-top: 3px; }
    .status-pill {
      display: inline-flex; align-items: center; gap: 8px;
      background: #f0fdf4; color: #15803d;
      border: 1px solid #bbf7d0;
      padding: 6px 14px; border-radius: 999px; font-size: 0.8rem; font-weight: 700;
    }
    .status-pill.offline {
      background: #fef2f2; color: #b91c1c; border-color: #fecaca;
    }
    .dot { width: 8px; height: 8px; border-radius: 50%; background: currentColor; }

    .fault-banner {
      display: none;
      justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 12px;
      background: #fef2f2;
      border: 1.5px solid #ef4444;
      border-radius: 14px;
      padding: 14px 18px;
      margin-bottom: 18px;
      box-shadow: 0 6px 20px rgba(220, 38, 38, 0.12);
    }
    .fault-banner.show { display: flex; }
    .fault-title { color: #991b1b; font-weight: 800; font-size: 0.98rem; }
    .fault-sub { color: #b91c1c; font-size: 0.82rem; margin-top: 2px; }
    .btn-danger {
      background: var(--red); color: #fff; border: none; padding: 10px 16px;
      border-radius: 10px; font-weight: 700; font-size: 0.84rem; cursor: pointer;
    }
    .btn-danger:hover { background: #b91c1c; }

    .grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(290px, 1fr));
      gap: 16px;
    }
    .card {
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 16px;
      padding: 18px;
      box-shadow: 0 4px 16px rgba(15, 23, 42, 0.06);
      transition: border-color 0.25s ease, box-shadow 0.25s ease;
    }
    .card.alert { border-color: #ef4444; box-shadow: 0 0 0 3px rgba(239, 68, 68, 0.12); }
    .card.wide { grid-column: 1 / -1; }
    .card-header {
      display: flex; justify-content: space-between; align-items: center; gap: 10px; margin-bottom: 12px;
    }
    .card-title { font-size: 0.85rem; font-weight: 700; color: #475569; text-transform: uppercase; letter-spacing: 0.06em; }
    .badge {
      font-size: 0.72rem; font-weight: 700; padding: 4px 10px; border-radius: 999px;
      background: #e0f2fe; color: #0369a1; white-space: nowrap;
    }
    .badge.safe { background: #dcfce7; color: #15803d; }
    .badge.warn { background: #fef3c7; color: #b45309; }
    .badge.danger { background: #fee2e2; color: #b91c1c; }

    .sensor-stage {
      background: #f8fafc;
      border: 1px solid #e2e8f0;
      border-radius: 14px;
      padding: 10px;
      overflow: hidden;
    }
    #flowCanvas {
      width: 100%;
      height: auto;
      display: block;
    }
    .sensor-metrics {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(140px, 1fr));
      gap: 10px;
      margin-top: 12px;
    }
    .metric-box {
      background: var(--surface);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 10px 12px;
    }
    .metric-lbl { font-size: 0.72rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.04em; font-weight: 600; }
    .metric-val { font-size: 1.05rem; font-weight: 800; color: var(--text); margin-top: 3px; }

    .big-value { font-size: 2.3rem; font-weight: 800; line-height: 1.1; margin: 4px 0 12px; color: #0f172a; }
    .unit { font-size: 0.92rem; font-weight: 500; color: var(--muted); margin-left: 4px; }

    .bar-track {
      width: 100%; height: 9px; background: #e2e8f0; border-radius: 999px; overflow: hidden; margin-bottom: 12px;
    }
    .bar-fill {
      height: 100%; width: 0%; border-radius: 999px;
      background: linear-gradient(90deg, #0284c7, #38bdf8);
      transition: width 0.35s ease, background 0.35s ease;
    }
    .sub-row {
      display: flex; justify-content: space-between; align-items: center;
      font-size: 0.83rem; color: var(--muted); margin-top: 8px;
    }
    .sub-row strong { color: var(--text); }

    .ctrl-box {
      display: flex; justify-content: space-between; align-items: center; gap: 10px;
      background: var(--surface); border: 1px solid var(--border);
      padding: 13px; border-radius: 12px; margin-top: 10px;
    }
    .switch { position: relative; display: inline-block; width: 58px; height: 32px; flex-shrink: 0; }
    .switch input { opacity: 0; width: 0; height: 0; }
    .slider {
      position: absolute; cursor: pointer; inset: 0; background: #cbd5e1;
      border-radius: 999px; transition: 0.25s;
    }
    .slider:before {
      position: absolute; content: ""; height: 24px; width: 24px; left: 4px; bottom: 4px;
      background: #ffffff; border-radius: 50%; transition: 0.25s;
      box-shadow: 0 2px 4px rgba(15, 23, 42, 0.2);
    }
    input:checked + .slider { background: var(--green); }
    input:checked + .slider.blue { background: var(--accent); }
    input:checked + .slider:before { transform: translateX(26px); }
    input:disabled + .slider { opacity: 0.45; cursor: not-allowed; }

    .timer-pill {
      margin-top: 10px; padding: 9px 12px; border-radius: 10px;
      background: #fffbeb; border: 1px solid #f59e0b;
      color: #92400e; font-size: 0.81rem; font-weight: 700; display: none;
    }
    .timer-pill.show { display: block; }

    .led-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 12px; }
    .led-item {
      display: flex; align-items: center; gap: 10px;
      background: var(--surface); border: 1px solid var(--border);
      padding: 10px 12px; border-radius: 10px; font-size: 0.83rem; font-weight: 600; color: #334155;
    }
    .led-bulb {
      width: 13px; height: 13px; border-radius: 50%; background: #cbd5e1; transition: all 0.2s;
    }
    .led-bulb.on { background: var(--red); box-shadow: 0 0 10px rgba(220, 38, 38, 0.75); }

    .settings-grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(185px, 1fr));
      gap: 14px;
      margin-bottom: 14px;
    }
    .field label { display: block; font-size: 0.76rem; color: #475569; margin-bottom: 6px; font-weight: 600; }
    input[type="number"] {
      width: 100%; background: #ffffff; border: 1px solid #cbd5e1; color: var(--text);
      padding: 9px 12px; border-radius: 10px; font-size: 0.92rem; outline: none;
    }
    input[type="number"]:focus { border-color: var(--accent); box-shadow: 0 0 0 3px rgba(2, 132, 199, 0.14); }
    .btn-primary {
      background: linear-gradient(135deg, #0284c7, #0ea5e9); color: #fff; border: none;
      padding: 10px 18px; border-radius: 10px; font-weight: 700; font-size: 0.85rem; cursor: pointer;
    }
    .btn-primary:hover { filter: brightness(0.95); }
    .btn-ghost {
      background: #ffffff; border: 1px solid #cbd5e1; color: #475569;
      padding: 5px 10px; border-radius: 8px; font-size: 0.75rem; font-weight: 600; cursor: pointer;
    }
    .btn-ghost:hover { border-color: var(--text); color: var(--text); }
    .save-row { display: flex; align-items: center; gap: 14px; flex-wrap: wrap; }
    #saveMsg { font-size: 0.82rem; color: var(--green); font-weight: 700; }

    footer { text-align: center; margin-top: 24px; font-size: 0.78rem; color: var(--muted); }
  </style>
</head>
<body>
  <div class="container">
    <header>
      <div class="title">
        <h1> Dasboard </h1>
        <p></p>
      </div>
      <div id="connPill" class="status-pill">
        <span class="dot"></span>
        <span id="connText">Connected</span>
      </div>
    </header>

    <div id="faultBanner" class="fault-banner">
      <div>
        <div id="faultTitle" class="fault-title">FAULT LATCHED</div>
        <div id="faultSub" class="fault-sub">Relay locked OFF for safety. Clear fault to unlock.</div>
      </div>
      <button class="btn-danger" onclick="clearFault()">Clear Fault &amp; Unlock</button>
    </div>

    <div class="grid">
      <!-- Real-Time ZJ-S201 Water Flow Sensor Visualizer -->
      <div class="card wide" id="sensorCard">
        <div class="card-header">
          <span class="card-title"> </span>
          <span id="visStateBadge" class="badge">IDLE (0.00 L/min)</span>
        </div>
        <div class="sensor-stage">
          <canvas id="flowCanvas" width="760" height="230"></canvas>
        </div>
        <div class="sensor-metrics">
          <div class="metric-box">
            <div class="metric-lbl">Inlet Status (G1/2&quot;)</div>
            <div class="metric-val" id="visInlet">NO FLOW</div>
          </div>
          <div class="metric-box">
            <div class="metric-lbl"> Hall Pulse </div>
            <div class="metric-val" id="visHz">0.0 Hz</div>
          </div>
          <div class="metric-box">
            <div class="metric-lbl">Outlet Flow Rate</div>
            <div class="metric-val" id="visOutlet">0.00 L/min</div>
          </div>
          <div class="metric-box">
            <div class="metric-lbl">Flow Velocity</div>
            <div class="metric-val" id="visMls">0.0 mL/s</div>
          </div>
        </div>
      </div>

      <!-- Mode  -->
      <div class="card">
        <div class="card-header">
          <span class="card-title">Mode &amp; Relay Control</span>
          <span id="modeBadge" class="badge">AUTO-CUTOFF</span>
        </div>

        <div class="ctrl-box">
          <div>
            <div style="font-weight:700; font-size:0.94rem;">Auto-Cutoff Mode</div>
            <div id="modeSub" style="font-size:0.77rem; color:var(--muted);">Trips on Gas, Dry-Run, Quota &amp; Leak</div>
          </div>
          <label class="switch">
            <input type="checkbox" id="modeToggle" onchange="toggleMode(this.checked)">
            <span class="slider blue"></span>
          </label>
        </div>

        <div class="ctrl-box">
          <div>
            <div style="font-weight:700; font-size:0.94rem;"> Relay </div>
            <div id="relaySub" style="font-size:0.77rem; color:var(--muted);">Currently OFF</div>
          </div>
          <label class="switch">
            <input type="checkbox" id="relayToggle" onchange="toggleRelay(this.checked)">
            <span class="slider"></span>
          </label>
        </div>

        <div id="dryRunPill" class="timer-pill">
          Dry-Run Check: No flow (&lt; 0.5 L/m) &mdash; Cutoff in <span id="dryRunRemain">10</span>s
        </div>
      </div>

      <!-- Water Flow & Quota Card -->
      <div class="card" id="flowCard">
        <div class="card-header">
          <span class="card-title">Water Flow &amp; Quota</span>
          <span id="flowBadge" class="badge safe">Normal</span>
        </div>
        <div class="big-value"><span id="flowVal">0.00</span><span class="unit">L/min</span></div>
        <div class="bar-track"><div id="flowBar" class="bar-fill"></div></div>

        <div class="sub-row">
          <span>Volume: <strong id="totalVal">0.000 L</strong> / <strong id="quotaDisp">10.0 L</strong></span>
          <button class="btn-ghost" onclick="resetTotal()">Reset</button>
        </div>
        <div class="bar-track" style="margin-top:6px; height:7px;">
          <div id="quotaBar" class="bar-fill" style="background:linear-gradient(90deg,#16a34a,#22c55e);"></div>
        </div>
        <div class="sub-row">
          <span>Leak Monitor:</span>
          <strong id="leakStatus">No Leak</strong>
        </div>
      </div>

      <!-- Gas Sensor & LEDs Card -->
      <div class="card" id="gasCard">
        <div class="card-header">
          <span class="card-title">Gas Sensor &amp; LEDs</span>
          <span id="gasBadge" class="badge safe">Air Safe</span>
        </div>
        <div class="big-value"><span id="gasPct">0</span><span class="unit">%</span></div>
        <div class="bar-track"><div id="gasBar" class="bar-fill"></div></div>
        <div class="sub-row">
          <span>Raw ADC: <strong id="gasRaw">0</strong></span>
          <span>Alarm Limit: <strong id="gasLimDisp">60%</strong></span>
        </div>
        <div class="sub-row">
          <span>Wi-Fi Signal (RSSI):</span>
          <strong id="rssiVal">-- dBm</strong>
        </div>
        <div class="led-grid">
          <div class="led-item">
            <span id="led1Bulb" class="led-bulb"></span>
            <span>LED 1 (14)</span>
          </div>
          <div class="led-item">
            <span id="led2Bulb" class="led-bulb"></span>
            <span>LED 2 (27)</span>
          </div>
        </div>
      </div>

      <!-- Persistent NVS Flash Settings Card -->
      <div class="card wide">
        <div class="card-header">
          <span class="card-title"> Settings </span>
          <span class="badge safe">Saved Across Reboots</span>
        </div>
        <div class="settings-grid">
          <div class="field">
            <label for="inFlowThr">Flow Threshold (L/min)</label>
            <input type="number" id="inFlowThr" step="0.5" min="0.5" max="200">
          </div>
          <div class="field">
            <label for="inQuota">Liter Quota (L, 0 = Off)</label>
            <input type="number" id="inQuota" step="0.5" min="0" max="10000">
          </div>
          <div class="field">
            <label for="inGasLim">Gas Alarm Limit (%)</label>
            <input type="number" id="inGasLim" step="1" min="10" max="100">
          </div>
          <div class="field">
            <label for="inLeakMin">Leak Alert Duration (min)</label>
            <input type="number" id="inLeakMin" step="0.5" min="0.2" max="1440">
          </div>
        </div>
        <div class="save-row">
          <button class="btn-primary" onclick="saveSettings()">Save Settings to Flash</button>
          <span id="saveMsg"></span>
        </div>
      </div>
    </div>

    <footer> ESP32 Local Web Server </footer>
  </div>
  <script>
    let settingsLoaded = false;

    // REAL-TIME ZJ-S201 1/2-INCH FLOW ANIMATION ENGINE (WHITE THEME)
    const canvas = document.getElementById('flowCanvas');
    const ctx = canvas.getContext('2d');
    const W = canvas.width;
    const H = canvas.height;

    const anim = {
      targetFlow: 0,
      smoothFlow: 0,
      pulseHz: 0,
      threshold: 5.0,
      leakActive: false,
      rotorAngle: 0,
      wavePhase: 0,
      hallFlash: 0,
      lastBladeIdx: 0,
      arrowOffset: 0,
      waveBuf: new Array(130).fill(0),
      particles: []
    };

    for (let i = 0; i < 42; i++) {
      anim.particles.push({
        x: 34 + Math.random() * 692,
        yOff: (Math.random() - 0.5) * 32,
        r: 2 + Math.random() * 2.6,
        spd: 0.75 + Math.random() * 0.55
      });
    }

    const rRect = (c, x, y, w, h, r) => {
      c.beginPath();
      c.moveTo(x + r, y);
      c.lineTo(x + w - r, y);
      c.quadraticCurveTo(x + w, y, x + w, y + r);
      c.lineTo(x + w, y + h - r);
      c.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
      c.lineTo(x + r, y + h);
      c.quadraticCurveTo(x, y + h, x, y + h - r);
      c.lineTo(x, y + r);
      c.quadraticCurveTo(x, y, x + r, y);
      c.closePath();
    };

    let lastFrameTime = performance.now();

    const drawZJ201 = (now) => {
      const dt = Math.min((now - lastFrameTime) / 1000, 0.05);
      lastFrameTime = now;

      anim.smoothFlow += (anim.targetFlow - anim.smoothFlow) * Math.min(dt * 5.5, 1);
      if (anim.smoothFlow < 0.02 && anim.targetFlow === 0) anim.smoothFlow = 0;

      const f = anim.smoothFlow;
      const isAlert = f >= anim.threshold && f > 0;
      const isLeak  = !isAlert && anim.leakActive && f > 0.05;

      const waterMain = f < 0.05 ? '#94a3b8' : (isAlert ? '#dc2626' : (isLeak ? '#d97706' : '#0284c7'));
      const waterGlow = f < 0.05 ? '#64748b' : (isAlert ? '#b91c1c' : (isLeak ? '#b45309' : '#0369a1'));
      const waterFill = f < 0.05 ? '#f1f5f9' : (isAlert ? '#fee2e2' : (isLeak ? '#fef3c7' : '#e0f2fe'));

      const radPerSec = f * 1.45;
      anim.rotorAngle = (anim.rotorAngle + radPerSec * dt) % (Math.PI * 2);
      const bladeIdx = Math.floor((anim.rotorAngle / (Math.PI * 2)) * 6);
      if (f > 0.05 && bladeIdx !== anim.lastBladeIdx) {
        anim.hallFlash = 1.0;
        anim.lastBladeIdx = bladeIdx;
      }
      anim.hallFlash = Math.max(0, anim.hallFlash - dt * 5.0);

      const liveHz = f > 0.05 ? Math.max(anim.pulseHz, f * 7.5) : 0;
      if (liveHz > 0) {
        anim.wavePhase += liveHz * dt * 0.65;
        anim.waveBuf.push((Math.sin(anim.wavePhase * Math.PI * 2) >= 0) ? 1 : 0);
      } else {
        anim.waveBuf.push(0);
      }
      if (anim.waveBuf.length > 130) anim.waveBuf.shift();

      anim.arrowOffset = (anim.arrowOffset + f * 38 * dt) % 36;

      ctx.clearRect(0, 0, W, H);

      const cy = 132;
      const cx = 365;

      ctx.strokeStyle = 'rgba(15, 23, 42, 0.05)';
      ctx.lineWidth = 1;
      for (let gx = 20; gx < W; gx += 40) {
        ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, H); ctx.stroke();
      }
      for (let gy = 20; gy < H; gy += 40) {
        ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(W, gy); ctx.stroke();
      }

      // Inlet and outlet pipes
      ctx.fillStyle = '#e2e8f0';
      ctx.fillRect(28, cy - 26, 674, 52);
      ctx.strokeStyle = '#94a3b8';
      ctx.lineWidth = 2;
      ctx.strokeRect(28, cy - 26, 674, 52);

      ctx.fillStyle = waterFill;
      ctx.fillRect(30, cy - 20, 670, 40);

      // G1/2 threads and flanges
      ctx.fillStyle = '#94a3b8';
      for (let t = 0; t < 5; t++) {
        ctx.fillRect(195 + t * 8, cy - 30, 4, 60);
        ctx.fillRect(496 + t * 8, cy - 30, 4, 60);
      }
      ctx.fillStyle = '#64748b';
      ctx.fillRect(236, cy - 34, 14, 68);
      ctx.fillRect(480, cy - 34, 14, 68);

      // Water particles
      const baseSpeed = f * 48;
      for (let p of anim.particles) {
        if (f > 0.04) {
          p.x += baseSpeed * p.spd * dt;
          if (p.x > 698) {
            p.x = 32;
            p.yOff = (Math.random() - 0.5) * 30;
          }
        }
        const dx = p.x - cx;
        let py = cy + p.yOff;
        if (Math.abs(dx) < 52) {
          const push = Math.cos((dx / 52) * Math.PI * 0.5) * 14;
          py += (p.yOff >= 0 ? push : -push);
        }

        if (f > 0.3) {
          const tail = Math.min(f * 2.4, 24);
          ctx.strokeStyle = waterMain;
          ctx.lineWidth = p.r * 0.9;
          ctx.beginPath();
          ctx.moveTo(p.x - tail, py);
          ctx.lineTo(p.x, py);
          ctx.stroke();
        }
        ctx.fillStyle = waterGlow;
        ctx.beginPath();
        ctx.arc(p.x, py, p.r, 0, Math.PI * 2);
        ctx.fill();
      }

      // Directional flow chevrons
      ctx.strokeStyle = f > 0.05 ? waterGlow : '#94a3b8';
      ctx.lineWidth = 2.2;
      const drawArrows = (startX, endX) => {
        for (let ax = startX + anim.arrowOffset; ax < endX; ax += 36) {
          ctx.beginPath();
          ctx.moveTo(ax - 7, cy - 7);
          ctx.lineTo(ax, cy);
          ctx.lineTo(ax - 7, cy + 7);
          ctx.stroke();
        }
      };
      drawArrows(46, 184);
      drawArrows(546, 684);

      // Central ZJ-S201 cutaway body
      rRect(ctx, cx - 115, cy - 60, 230, 120, 18);
      ctx.fillStyle = '#ffffff';
      ctx.fill();
      ctx.lineWidth = 2.5;
      ctx.strokeStyle = isAlert ? '#dc2626' : '#0284c7';
      ctx.stroke();

      ctx.beginPath();
      ctx.arc(cx, cy, 48, 0, Math.PI * 2);
      ctx.fillStyle = waterFill;
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = waterMain;
      ctx.stroke();

      // 6-blade magnetic pinwheel rotor
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate(anim.rotorAngle);
      for (let b = 0; b < 6; b++) {
        ctx.rotate((Math.PI * 2) / 6);
        rRect(ctx, -4, -40, 8, 30, 3);
        ctx.fillStyle = (b % 2 === 0) ? '#0284c7' : '#475569';
        ctx.fill();
        if (b % 2 === 0) {
          ctx.fillStyle = '#ffffff';
          ctx.beginPath();
          ctx.arc(0, -34, 2.5, 0, Math.PI * 2);
          ctx.fill();
        }
      }
      ctx.beginPath();
      ctx.arc(0, 0, 11, 0, Math.PI * 2);
      ctx.fillStyle = '#334155';
      ctx.fill();
      ctx.beginPath();
      ctx.arc(0, 0, 5, 0, Math.PI * 2);
      ctx.fillStyle = '#f8fafc';
      ctx.fill();
      ctx.restore();

      // Top sealed Hall-effect cap and 3 wires
      rRect(ctx, cx - 56, cy - 96, 112, 38, 8);
      ctx.fillStyle = '#f1f5f9';
      ctx.fill();
      ctx.strokeStyle = '#64748b';
      ctx.lineWidth = 1.8;
      ctx.stroke();

      const flashAlpha = 0.25 + anim.hallFlash * 0.75;
      ctx.beginPath();
      ctx.arc(cx, cy - 66, 6, 0, Math.PI * 2);
      ctx.fillStyle = f > 0.05 ? `rgba(217, 119, 6, ${flashAlpha})` : '#cbd5e1';
      ctx.fill();

      ctx.fillStyle = '#0f172a';
      ctx.font = 'bold 11px Segoe UI, sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText('ZJ-S201 HALL', cx, cy - 79);

      const drawWire = (yOff, color, label) => {
        ctx.strokeStyle = color;
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.moveTo(cx + 56, cy - 86 + yOff);
        ctx.lineTo(cx + 98, cy - 86 + yOff);
        ctx.stroke();
        ctx.fillStyle = '#334155';
        ctx.font = 'bold 9.5px Segoe UI, sans-serif';
        ctx.textAlign = 'left';
        ctx.fillText(label, cx + 102, cy - 83 + yOff);
      };
      drawWire(0,  '#dc2626', '+5V');
      drawWire(11, '#334155', 'GND');
      drawWire(22, '#ca8a04', 'SIG (GPIO 35)');

      // Live Hall square-wave pulse monitor
      const ox = 568, oy = 14, ow = 176, oh = 66;
      rRect(ctx, ox, oy, ow, oh, 10);
      ctx.fillStyle = '#ffffff';
      ctx.fill();
      ctx.strokeStyle = '#cbd5e1';
      ctx.lineWidth = 1.5;
      ctx.stroke();

      ctx.fillStyle = '#475569';
      ctx.font = 'bold 10px Segoe UI, sans-serif';
      ctx.textAlign = 'left';
      ctx.fillText('HALL PULSE WAVE', ox + 10, oy + 16);
      ctx.fillStyle = '#d97706';
      ctx.textAlign = 'right';
      ctx.fillText(liveHz.toFixed(1) + ' Hz', ox + ow - 10, oy + 16);

      ctx.strokeStyle = f > 0.05 ? '#d97706' : '#94a3b8';
      ctx.lineWidth = 2;
      ctx.beginPath();
      const stepX = (ow - 20) / (anim.waveBuf.length - 1);
      for (let i = 0; i < anim.waveBuf.length; i++) {
        const wx = ox + 10 + i * stepX;
        const wy = oy + 54 - anim.waveBuf[i] * 26;
        if (i === 0) ctx.moveTo(wx, wy);
        else ctx.lineTo(wx, wy);
      }
      ctx.stroke();

      // Inlet and outlet labels
      ctx.textAlign = 'left';
      ctx.fillStyle = '#0284c7';
      ctx.font = 'bold 12px Segoe UI, sans-serif';
      ctx.fillText('WATER IN ->', 34, cy - 36);
      ctx.fillStyle = '#475569';
      ctx.font = '11px Segoe UI, sans-serif';
      ctx.fillText('G1/2 Inlet (1/2 in)', 34, cy + 44);

      ctx.textAlign = 'right';
      ctx.fillStyle = isAlert ? '#dc2626' : '#0284c7';
      ctx.font = 'bold 12px Segoe UI, sans-serif';
      ctx.fillText('-> WATER OUT', 698, cy - 36);
      ctx.fillStyle = '#475569';
      ctx.font = '11px Segoe UI, sans-serif';
      ctx.fillText('G1/2 Outlet (1/2 in)', 698, cy + 44);

      ctx.textAlign = 'center';
      ctx.fillStyle = '#64748b';
      ctx.font = 'bold 10.5px Segoe UI, sans-serif';
      ctx.fillText('FLOW DIRECTION  >>>  1-30 L/min', cx, cy + 76);

      requestAnimationFrame(drawZJ201);
    };

    requestAnimationFrame(drawZJ201);

    // ESP32 LIVE API POLLING & CONTROLS
    const fetchData = async () => {
      try {
        const res = await fetch('/api/data');
        if (!res.ok) throw new Error('HTTP error');
        const d = await res.json();

        anim.targetFlow = d.flow;
        anim.pulseHz    = d.pulseHz;
        anim.threshold  = d.threshold;
        anim.leakActive = (d.leakAlert || d.leakSec > 0);

        const mls = (d.flow * 1000.0) / 60.0;
        document.getElementById('visInlet').textContent  = d.flow >= 0.05 ? 'FLOWING IN' : 'NO FLOW';
        document.getElementById('visHz').textContent     = d.pulseHz.toFixed(1) + ' Hz';
        document.getElementById('visOutlet').textContent = d.flow.toFixed(2) + ' L/min';
        document.getElementById('visMls').textContent    = mls.toFixed(1) + ' mL/s';

        const visBadge = document.getElementById('visStateBadge');
        const sensorCard = document.getElementById('sensorCard');
        if (d.flow >= d.threshold && d.flow > 0) {
          visBadge.textContent = 'HIGH FLOW ALERT';
          visBadge.className = 'badge danger';
          sensorCard.classList.add('alert');
        } else if (d.leakAlert || d.leakSec > 0) {
          visBadge.textContent = 'LOW FLOW / LEAK';
          visBadge.className = 'badge warn';
          sensorCard.classList.remove('alert');
        } else if (d.flow >= 0.05) {
          visBadge.textContent = 'FLOWING NORMAL';
          visBadge.className = 'badge safe';
          sensorCard.classList.remove('alert');
        } else {
          visBadge.textContent = 'IDLE (0.00 L/min)';
          visBadge.className = 'badge';
          sensorCard.classList.remove('alert');
        }

        const pill = document.getElementById('connPill');
        pill.classList.remove('offline');
        document.getElementById('connText').textContent = 'Connected';

        if (!settingsLoaded) {
          document.getElementById('inFlowThr').value = d.threshold.toFixed(1);
          document.getElementById('inQuota').value   = d.quota.toFixed(1);
          document.getElementById('inGasLim').value  = d.gasLimit;
          document.getElementById('inLeakMin').value = d.leakMin.toFixed(1);
          settingsLoaded = true;
        }

        const banner = document.getElementById('faultBanner');
        const relayToggle = document.getElementById('relayToggle');
        if (d.fault > 0 || d.leakAlert) {
          banner.classList.add('show');
          document.getElementById('faultTitle').textContent =
            d.fault > 0 ? ('FAULT LATCHED: ' + d.faultText) : 'ALERT: WATER LEAK DETECTED';
          document.getElementById('faultSub').textContent =
            (d.fault > 0 && d.autoMode)
              ? 'Auto-Cutoff tripped the relay and latched the 16x2 LCD. Clear fault to unlock.'
              : 'Continuous low-flow leak detected. Check tap/pipe and clear alert.';
        } else {
          banner.classList.remove('show');
        }

        document.getElementById('modeToggle').checked = d.autoMode;
        const mBadge = document.getElementById('modeBadge');
        mBadge.textContent = d.autoMode ? 'AUTO-CUTOFF' : 'MANUAL';
        mBadge.className = d.autoMode ? 'badge safe' : 'badge warn';
        document.getElementById('modeSub').textContent = d.autoMode
          ? ''
          : '';

        relayToggle.checked = d.relay;
        relayToggle.disabled = (d.autoMode && d.fault > 0);
        document.getElementById('relaySub').textContent = (d.autoMode && d.fault > 0)
          ? 'Locked OFF (Clear Fault First)'
          : (d.relay ? 'Active (Energized)' : '');

        const dryPill = document.getElementById('dryRunPill');
        if (d.autoMode && d.relay && d.dryRunSec > 0) {
          dryPill.classList.add('show');
          document.getElementById('dryRunRemain').textContent = Math.max(d.dryRunMax - d.dryRunSec, 0);
        } else {
          dryPill.classList.remove('show');
        }

        document.getElementById('flowVal').textContent = d.flow.toFixed(2);
        document.getElementById('totalVal').textContent = d.total.toFixed(3) + ' L';
        document.getElementById('quotaDisp').textContent = d.quota > 0 ? (d.quota.toFixed(1) + ' L') : 'Off';

        const flowPct = Math.min((d.flow / Math.max(d.threshold * 1.5, 1)) * 100, 100);
        const flowBar = document.getElementById('flowBar');
        const flowBadge = document.getElementById('flowBadge');
        const flowCard = document.getElementById('flowCard');
        flowBar.style.width = flowPct + '%';

        if (d.flow >= d.threshold) {
          flowBar.style.background = 'linear-gradient(90deg, #dc2626, #ef4444)';
          flowBadge.textContent = 'Threshold Crossed';
          flowBadge.className = 'badge danger';
          flowCard.classList.add('alert');
        } else {
          flowBar.style.background = 'linear-gradient(90deg, #0284c7, #38bdf8)';
          flowBadge.textContent = 'Normal';
          flowBadge.className = 'badge safe';
          flowCard.classList.remove('alert');
        }

        const qPct = d.quota > 0 ? Math.min((d.total / d.quota) * 100, 100) : 0;
        document.getElementById('quotaBar').style.width = qPct + '%';

        const leakTargetSec = Math.round(d.leakMin * 60);
        const leakEl = document.getElementById('leakStatus');
        if (d.leakAlert) {
          leakEl.textContent = 'LEAK DETECTED!';
          leakEl.style.color = '#dc2626';
        } else if (d.leakSec > 0) {
          leakEl.textContent = 'Low Flow: ' + d.leakSec + 's / ' + leakTargetSec + 's';
          leakEl.style.color = '#d97706';
        } else {
          leakEl.textContent = 'No Leak';
          leakEl.style.color = '#16a34a';
        }

        document.getElementById('gasPct').textContent = d.gasPct;
        document.getElementById('gasRaw').textContent = d.gasRaw;
        document.getElementById('gasLimDisp').textContent = d.gasLimit + '%';
        document.getElementById('rssiVal').textContent = d.rssi + ' dBm';

        const gasBar = document.getElementById('gasBar');
        const gasBadge = document.getElementById('gasBadge');
        const gasCard = document.getElementById('gasCard');
        gasBar.style.width = d.gasPct + '%';

        if (d.gasPct >= d.gasLimit) {
          gasBar.style.background = 'linear-gradient(90deg, #dc2626, #ef4444)';
          gasBadge.textContent = 'Gas Alarm!';
          gasBadge.className = 'badge danger';
          gasCard.classList.add('alert');
        } else if (d.gasPct >= Math.max(d.gasLimit - 20, 15)) {
          gasBar.style.background = 'linear-gradient(90deg, #d97706, #f59e0b)';
          gasBadge.textContent = 'Elevated';
          gasBadge.className = 'badge warn';
          gasCard.classList.remove('alert');
        } else {
          gasBar.style.background = 'linear-gradient(90deg, #16a34a, #22c55e)';
          gasBadge.textContent = 'Air Safe';
          gasBadge.className = 'badge safe';
          gasCard.classList.remove('alert');
        }

        document.getElementById('led1Bulb').className = 'led-bulb' + (d.led1 ? ' on' : '');
        document.getElementById('led2Bulb').className = 'led-bulb' + (d.led2 ? ' on' : '');
      } catch (err) {
        const pill = document.getElementById('connPill');
        pill.classList.add('offline');
        document.getElementById('connText').textContent = 'Reconnecting...';
      }
    };

    window.toggleMode = async (isAuto) => {
      await fetch('/api/mode?auto=' + (isAuto ? '1' : '0'));
      fetchData();
    };

    window.toggleRelay = async (isOn) => {
      await fetch('/api/relay?state=' + (isOn ? '1' : '0'));
      fetchData();
    };

    window.clearFault = async () => {
      await fetch('/api/clearfault');
      fetchData();
    };

    window.resetTotal = async () => {
      await fetch('/api/reset');
      fetchData();
    };

    window.saveSettings = async () => {
      const ft = parseFloat(document.getElementById('inFlowThr').value);
      const q  = parseFloat(document.getElementById('inQuota').value);
      const gl = parseInt(document.getElementById('inGasLim').value, 10);
      const lm = parseFloat(document.getElementById('inLeakMin').value);
      if (isNaN(ft) || isNaN(q) || isNaN(gl) || isNaN(lm)) return;

      const url = `/api/settings?flowThr=${ft.toFixed(1)}&quota=${q.toFixed(2)}&gasLim=${gl}&leakMin=${lm.toFixed(1)}`;
      await fetch(url);
      const msg = document.getElementById('saveMsg');
      msg.textContent = 'Saved to ESP32 Flash!';
      setTimeout(() => { msg.textContent = ''; }, 3000);
      fetchData();
    };

    fetchData();
    setInterval(fetchData, 1000);
  </script>
</body>
</html>
)rawliteral";

// ==========================================
// HTTP ROUTE HANDLERS
// ==========================================
void handleRoot() {
  server.send_P(200, "text/html", index_html);
}

void handleApiData() {
  char json[576];
  snprintf(
    json, sizeof(json),
    "{\"flow\":%.2f,\"pulseHz\":%.1f,\"total\":%.3f,\"threshold\":%.1f,\"quota\":%.2f,"
    "\"gasRaw\":%d,\"gasPct\":%d,\"gasLimit\":%d,"
    "\"relay\":%s,\"autoMode\":%s,\"led1\":%s,\"led2\":%s,"
    "\"fault\":%u,\"faultText\":\"%s\","
    "\"dryRunSec\":%lu,\"dryRunMax\":%lu,"
    "\"leakMin\":%.1f,\"leakSec\":%lu,\"leakAlert\":%s,\"rssi\":%d}",
    flowRate,
    pulseFreqHz,
    totalLiters,
    flowThreshold,
    literQuota,
    gasRaw,
    gasPercent,
    gasLimit,
    relayState ? "true" : "false",
    autoMode   ? "true" : "false",
    led1State  ? "true" : "false",
    led2State  ? "true" : "false",
    (unsigned int)faultLatched,
    getFaultName(faultLatched),
    dryRunElapsedSec,
    DRY_RUN_TIMEOUT_MS / 1000,
    leakDurationMin,
    leakElapsedSec,
    leakAlert ? "true" : "false",
    WiFi.RSSI()
  );
  server.send(200, "application/json", json);
}

void handleMode() {
  if (server.hasArg("auto")) {
    autoMode = (server.arg("auto") == "1");
    if (autoMode && relayState) {
      dryRunStartTime  = millis();
      dryRunElapsedSec = 0;
    } else if (!autoMode) {
      dryRunStartTime  = 0;
      dryRunElapsedSec = 0;
    }
    saveSettings();
    updateLCD();
  }
  handleApiData();
}

void handleRelay() {
  if (server.hasArg("state")) {
    bool newState = (server.arg("state") == "1");
    if (autoMode && faultLatched != FAULT_NONE && newState) {
      Serial.println("Relay ON blocked: clear latched fault first.");
    } else {
      applyRelay(newState);
      updateLCD();
    }
  }
  handleApiData();
}

void handleSettings() {
  bool changed = false;

  if (server.hasArg("flowThr")) {
    float v = server.arg("flowThr").toFloat();
    if (v >= 0.5f && v <= 200.0f) { flowThreshold = v; changed = true; }
  }
  if (server.hasArg("quota")) {
    float v = server.arg("quota").toFloat();
    if (v >= 0.0f && v <= 10000.0f) { literQuota = v; changed = true; }
  }
  if (server.hasArg("gasLim")) {
    int v = server.arg("gasLim").toInt();
    if (v >= 10 && v <= 100) { gasLimit = v; changed = true; }
  }
  if (server.hasArg("leakMin")) {
    float v = server.arg("leakMin").toFloat();
    if (v >= 0.2f && v <= 1440.0f) { leakDurationMin = v; changed = true; }
  }

  if (changed) {
    saveSettings();
    updateLEDs();
    updateLCD();
  }
  handleApiData();
}

void handleClearFault() {
  if (faultLatched == FAULT_QUOTA) {
    totalLiters = 0.0f;
  }
  faultLatched     = FAULT_NONE;
  leakAlert        = false;
  leakStartTime    = 0;
  leakElapsedSec   = 0;
  dryRunStartTime  = 0;
  dryRunElapsedSec = 0;
  updateLEDs();
  updateLCD();
  Serial.println("Fault latch cleared from dashboard.");
  handleApiData();
}

void handleResetTotal() {
  totalLiters = 0.0f;
  updateLCD();
  handleApiData();
}

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(200);

  loadSettings();

  Wire.begin(LCD_SDA_PIN, LCD_SCL_PIN);
  uint8_t lcdAddr = detectLcdAddress();
  lcd = new LiquidCrystal_I2C(lcdAddr, 16, 2);
  lcd->init();
  lcd->backlight();

  lcdPrintLine(0, "WiFi Connecting");
  lcdPrintLine(1, ssid);

  pinMode(FLOW_SENSOR_PIN, INPUT); // GPIO 35 is input-only (add external 10k pull-up to 3.3V)
  pinMode(GAS_SENSOR_PIN, INPUT);
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(LED1_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);
  pinMode(WIFI_LED_PIN, OUTPUT);

  applyRelay(false);
  digitalWrite(LED1_PIN, LOW);
  digitalWrite(LED2_PIN, LOW);
  digitalWrite(WIFI_LED_PIN, LOW);

  analogReadResolution(12);
  analogSetPinAttenuation(GAS_SENSOR_PIN, ADC_11db);

  attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_PIN), pulseCounter, FALLING);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(ssid, password);
  Serial.print("\nConnecting to Mobile Hotspot: ");
  Serial.println(ssid);

  int retries = 0;
  while (WiFi.status() != WL_CONNECTED && retries < 40) {
    delay(500);
    Serial.print(".");
    retries++;
  }

  server.on("/", handleRoot);
  server.on("/api/data", handleApiData);
  server.on("/api/mode", handleMode);
  server.on("/api/relay", handleRelay);
  server.on("/api/settings", handleSettings);
  server.on("/api/clearfault", handleClearFault);
  server.on("/api/reset", handleResetTotal);
  server.begin();
  Serial.println("\nHTTP server started.");

  if (WiFi.status() == WL_CONNECTED) {
    digitalWrite(WIFI_LED_PIN, HIGH); // Turn ON Red Wi-Fi LED
    String ipStr = WiFi.localIP().toString();
    Serial.println("Wi-Fi Connected!");
    Serial.print("Dashboard IP Address: http://");
    Serial.println(ipStr);

    if (MDNS.begin("esp32-monitor")) {
      Serial.println("mDNS active: http://esp32-monitor.local");
    }

    lcdPrintLine(0, "WiFi Connected!");
    lcdPrintLine(1, ipStr.c_str());
    showingIpScreen = true;
    ipDisplayStart  = millis();
  } else {
    digitalWrite(WIFI_LED_PIN, LOW);
    Serial.println("Failed to connect. Check 2.4 GHz Hotspot SSID/Password.");
    lcdPrintLine(0, "WiFi Failed!");
    lcdPrintLine(1, "Check Hotspot");
    delay(3000);
    showingIpScreen = false;
    updateLCD();
  }

  lastMeasureTime = millis();
  lastBlinkTime   = millis();
}

// ==========================================
// MAIN LOOP
// ==========================================
void loop() {
  server.handleClient();

  unsigned long now = millis();

  if (showingIpScreen && (now - ipDisplayStart >= IP_DISPLAY_DURATION)) {
    showingIpScreen = false;
    updateLCD();
  }

  if ((faultLatched != FAULT_NONE || leakAlert) && (now - lastBlinkTime >= 500)) {
    lastBlinkTime = now;
    blinkPhase = !blinkPhase;
    updateLEDs();
  }

  if (now - lastMeasureTime >= 1000) {
    unsigned long elapsedMs = now - lastMeasureTime;
    lastMeasureTime = now;

    // Keep Red Wi-Fi LED synced with live connection state
    digitalWrite(WIFI_LED_PIN, (WiFi.status() == WL_CONNECTED) ? HIGH : LOW);

    portENTER_CRITICAL(&mux);
    uint32_t currentPulses = pulseCount;
    pulseCount = 0;
    portEXIT_CRITICAL(&mux);

    pulseFreqHz = (currentPulses * 1000.0f) / (float)elapsedMs;
    flowRate    = pulseFreqHz / FLOW_CALIBRATION_FACTOR;
    totalLiters += (flowRate / 60.0f) * ((float)elapsedMs / 1000.0f);

    gasRaw = readSmoothedGasADC();
    gasPercent = constrain(map(gasRaw, 0, 4095, 0, 100), 0, 100);

    evaluateSafetyLogic(now);
    updateLEDs();
    updateLCD();

    Serial.printf("Mode:%s | Flow:%.2f L/m (%.1f Hz) | Tot:%.2f/%.1f L | Gas:%d%%/%d%% | Rly:%s | Fault:%s\n",
                  autoMode ? "AUTO" : "MAN", flowRate, pulseFreqHz, totalLiters, literQuota,
                  gasPercent, gasLimit, relayState ? "ON" : "OFF", getFaultName(faultLatched));
  }

  if (now - lastWifiCheck >= 10000) {
    lastWifiCheck = now;
    if (WiFi.status() != WL_CONNECTED) {
      digitalWrite(WIFI_LED_PIN, LOW);
      Serial.println("Hotspot disconnected. Attempting reconnect...");
      WiFi.disconnect();
      WiFi.begin(ssid, password);
    }
  }
}