/*
 * Smart Vehicle Parking Management System
 * — with ESP32 Access Point & Live Web Dashboard —
 *
 * Hardware:
 *   - ESP32 (main controller)
 *   - 2x HC-SR04 ultrasonic sensors (one per parking space)
 *   - 16x2 I2C LCD display (0x27)
 *   - 2x Green LEDs  (available spaces)
 *   - 2x Red LEDs    (occupied spaces)
 *   - 1x SG90 servo  (entrance gate)
 *
 * Wi-Fi Access Point:
 *   SSID     : SmartParking
 *   Password : parking123
 *   IP       : 192.168.4.1
 *   Dashboard: http://192.168.4.1
 *   JSON API : http://192.168.4.1/data
 *
 * Communication:
 *   - I2C   : ESP32 <-> LCD    (SDA=21, SCL=22)
 *   - GPIO  : ESP32 <-> HC-SR04 (trigger + echo per sensor)
 *   - PWM   : ESP32 -> Servo   (GPIO 13, 50 Hz)
 *   - UART  : ESP32 -> PC      (115200 bps, debug)
 *   - Wi-Fi : ESP32 AP mode    (serve HTML dashboard + JSON)
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WebServer.h>
/* ─── Wi-Fi Access Point Credentials ────────────────────────── */
const char* AP_SSID     = "SmartParking";
const char* AP_PASSWORD = "parking123";   // min 8 chars for WPA2
/* ─── Pin Definitions ─────────────────────────────────────────── */
const int TRIG1 = 5;
const int ECHO1 = 18;
const int TRIG2 = 19;
const int ECHO2 = 23;
const int GREEN_LED_1 = 25;
const int RED_LED_1   = 26;
const int GREEN_LED_2 = 27;
const int RED_LED_2   = 14;
const int SERVO_PIN = 13;
/* ─── Constants ──────────────────────────────────────────────── */
const float OCCUPANCY_THRESHOLD_CM = 50.0;
const int   GATE_OPEN_ANGLE        = 90;
const int   GATE_CLOSE_ANGLE       = 0;
const int   GATE_OPEN_DELAY        = 3000;
const int   LOOP_DELAY             = 500;
/* ─── Objects ────────────────────────────────────────────────── */
LiquidCrystal_I2C lcd(0x27, 16, 2);
Servo             gateServo;
WebServer         server(80);
/* ─── State Variables ────────────────────────────────────────── */
bool  space1Occupied = false;
bool  space2Occupied = false;
int   freeSpaces     = 2;
bool  gateOpen       = false;
float lastDist1      = 0.0;
float lastDist2      = 0.0;
unsigned long gateEvents = 0;   // total gate open events
/* ─── Forward Declarations ───────────────────────────────────── */
float        measureDistance(int trigPin, int echoPin);
float        applyCorrection(float raw);
void         updateLEDs();
void         updateLCD();
void         controlGate();
void         printSerialStatus(float d1, float d2);
void         handleRoot();
void         handleData();
void         handleNotFound();
String       buildHTML();
/* ═══════════════════════════════════════════════════════════════
   SETUP
   ═══════════════════════════════════════════════════════════════ */
void setup() {
  Serial.begin(115200);
  Serial.println("=== Smart Parking System — Boot ===");
  /* Sensor pins */
  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);
  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);
  /* LED pins */
  pinMode(GREEN_LED_1, OUTPUT);
  pinMode(RED_LED_1,   OUTPUT);
  pinMode(GREEN_LED_2, OUTPUT);
  pinMode(RED_LED_2,   OUTPUT);
  /* I2C + LCD */
  Wire.begin();
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("Smart Parking");
  lcd.setCursor(0, 1);
  lcd.print("Starting AP...");
  delay(1000);
  /* ── Start Access Point ── */
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  IPAddress apIP = WiFi.softAPIP();
  Serial.print("[Wi-Fi] AP SSID : ");
  Serial.println(AP_SSID);
  Serial.print("[Wi-Fi] AP IP   : ");
  Serial.println(apIP);
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("AP: SmartParking");
  lcd.setCursor(0, 1);
  lcd.print(apIP);
  delay(3000);
  lcd.clear();
  /* ── Web Server Routes ── */
  server.on("/",      handleRoot);
  server.on("/data",  handleData);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("[Web] Server started on port 80");
  /* Servo */
  ESP32PWM::allocateTimer(0);
  gateServo.setPeriodHertz(50);
  gateServo.attach(SERVO_PIN, 500, 2400);
  gateServo.write(GATE_CLOSE_ANGLE);
  delay(500);
  Serial.println("Initialization complete. Monitoring started.");
  Serial.println("-------------------------------------------");
}
/* ═══════════════════════════════════════════════════════════════
   MAIN LOOP
   ═══════════════════════════════════════════════════════════════ */
void loop() {
  /* Handle incoming HTTP requests */
  server.handleClient();
  /* 1. Read sensors */
  float dist1 = measureDistance(TRIG1, ECHO1);
  float dist2 = measureDistance(TRIG2, ECHO2);
  /* 2. Apply calibration correction */
  dist1 = applyCorrection(dist1);
  dist2 = applyCorrection(dist2);
  /* 3. Store for web dashboard */
  lastDist1 = dist1;
  lastDist2 = dist2;
  /* 4. Determine occupancy */
  space1Occupied = (dist1 < OCCUPANCY_THRESHOLD_CM);
  space2Occupied = (dist2 < OCCUPANCY_THRESHOLD_CM);
  freeSpaces     = (!space1Occupied ? 1 : 0) + (!space2Occupied ? 1 : 0);
  /* 5. Update outputs */
  updateLEDs();
  updateLCD();
  controlGate();
  /* 6. UART debug */
  printSerialStatus(dist1, dist2);
  delay(LOOP_DELAY);
}
/* ═══════════════════════════════════════════════════════════════
   measureDistance
   ═══════════════════════════════════════════════════════════════ */
float measureDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) return 999.0;
  return duration * 0.0343 / 2.0;
}
/* ═══════════════════════════════════════════════════════════════
   applyCorrection  y = 0.998x + 0.12
   ═══════════════════════════════════════════════════════════════ */
float applyCorrection(float raw) {
  if (raw >= 999.0) return raw;
  return 0.998f * raw + 0.12f;
}
/* ═══════════════════════════════════════════════════════════════
   updateLEDs
   ═══════════════════════════════════════════════════════════════ */
void updateLEDs() {
  digitalWrite(GREEN_LED_1, space1Occupied ? LOW  : HIGH);
  digitalWrite(RED_LED_1,   space1Occupied ? HIGH : LOW);
  digitalWrite(GREEN_LED_2, space2Occupied ? LOW  : HIGH);
  digitalWrite(RED_LED_2,   space2Occupied ? HIGH : LOW);
}
/* ═══════════════════════════════════════════════════════════════
   updateLCD
   ═══════════════════════════════════════════════════════════════ */
void updateLCD() {
  lcd.clear();
  if (freeSpaces == 0) {
    lcd.setCursor(0, 0);
    lcd.print("  PARKING FULL  ");
    lcd.setCursor(0, 1);
    lcd.print(" No spaces left ");
  } else {
    lcd.setCursor(0, 0);
    lcd.print("Parking Avail.  ");
    lcd.setCursor(0, 1);
    lcd.print("Free:");
    lcd.print(freeSpaces);
    lcd.print(" ");
    lcd.print(space1Occupied ? "[X]" : "[O]");
    lcd.print(space2Occupied ? "[X]" : "[O]");
  }
}
/* ═══════════════════════════════════════════════════════════════
   controlGate
   ═══════════════════════════════════════════════════════════════ */
void controlGate() {
  if (freeSpaces > 0) {
    if (!gateOpen) {
      gateServo.write(GATE_OPEN_ANGLE);
      gateOpen = true;
      gateEvents++;
      Serial.println("[GATE] --> OPEN  (spaces available)");
      delay(GATE_OPEN_DELAY);
      gateServo.write(GATE_CLOSE_ANGLE);
      gateOpen = false;
      Serial.println("[GATE] --> CLOSED (after delay)");
    }
  } else {
    if (gateOpen) {
      gateServo.write(GATE_CLOSE_ANGLE);
      gateOpen = false;
      Serial.println("[GATE] --> CLOSED (parking full)");
    }
  }
}
/* ═══════════════════════════════════════════════════════════════
   printSerialStatus
   ═══════════════════════════════════════════════════════════════ */
void printSerialStatus(float d1, float d2) {
  Serial.print("Space A: ");
  Serial.print(d1, 1);
  Serial.print(" cm -> ");
  Serial.print(space1Occupied ? "OCCUPIED" : "Available");
  Serial.print(" | Space B: ");
  Serial.print(d2, 1);
  Serial.print(" cm -> ");
  Serial.print(space2Occupied ? "OCCUPIED" : "Available");
  Serial.print(" | Free: ");
  Serial.print(freeSpaces);
  Serial.print(" | Gate: ");
  Serial.println(gateOpen ? "OPEN" : "CLOSED");
}
/* ═══════════════════════════════════════════════════════════════
   handleRoot  — serves the HTML dashboard
   ═══════════════════════════════════════════════════════════════ */
void handleRoot() {
  server.send(200, "text/html", buildHTML());
}
/* ═══════════════════════════════════════════════════════════════
   handleData  — JSON API endpoint  GET /data
   Response example:
   {
     "space1": { "distance": 23.5, "occupied": true  },
     "space2": { "distance": 120.3,"occupied": false },
     "freeSpaces": 1,
     "gateOpen": false,
     "gateEvents": 4,
     "threshold": 50.0
   }
   ═══════════════════════════════════════════════════════════════ */
void handleData() {
  String json = "{";
  json += "\"space1\":{\"distance\":" + String(lastDist1, 1) +
          ",\"occupied\":" + (space1Occupied ? "true" : "false") + "},";
  json += "\"space2\":{\"distance\":" + String(lastDist2, 1) +
          ",\"occupied\":" + (space2Occupied ? "true" : "false") + "},";
  json += "\"freeSpaces\":" + String(freeSpaces) + ",";
  json += "\"gateOpen\":"   + String(gateOpen ? "true" : "false") + ",";
  json += "\"gateEvents\":" + String(gateEvents) + ",";
  json += "\"threshold\":"  + String(OCCUPANCY_THRESHOLD_CM, 1);
  json += "}";
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", json);
}
/* ═══════════════════════════════════════════════════════════════
   handleNotFound
   ═══════════════════════════════════════════════════════════════ */
void handleNotFound() {
  server.send(404, "text/plain", "404 Not Found");
}
/* ═══════════════════════════════════════════════════════════════
   buildHTML
   Self-contained dashboard — auto-refreshes via fetch() every 1 s.
   No external CDN needed; works offline on the AP network.
   ═══════════════════════════════════════════════════════════════ */
String buildHTML() {
  String html = R"rawhtml(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Smart Parking Dashboard</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: 'Segoe UI', Arial, sans-serif;
    background: #0f172a;
    color: #e2e8f0;
    min-height: 100vh;
    padding: 20px;
  }
  h1 {
    text-align: center;
    font-size: 1.6rem;
    margin-bottom: 6px;
    color: #38bdf8;
    letter-spacing: 1px;
  }
  .subtitle {
    text-align: center;
    color: #64748b;
    font-size: 0.85rem;
    margin-bottom: 24px;
  }
  .grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 16px;
    max-width: 620px;
    margin: 0 auto 20px;
  }
  .card {
    background: #1e293b;
    border-radius: 14px;
    padding: 20px;
    text-align: center;
    border: 2px solid #334155;
    transition: border-color 0.3s;
  }
  .card.occupied  { border-color: #ef4444; }
  .card.available { border-color: #22c55e; }
  .card-title { font-size: 0.8rem; color: #94a3b8; text-transform: uppercase; letter-spacing: 1px; margin-bottom: 10px; }
  .badge {
    display: inline-block;
    padding: 6px 18px;
    border-radius: 999px;
    font-weight: 700;
    font-size: 0.95rem;
    margin-bottom: 10px;
  }
  .badge.occ  { background: #ef4444; color: #fff; }
  .badge.free { background: #22c55e; color: #fff; }
  .distance { font-size: 1.8rem; font-weight: 700; color: #f1f5f9; }
  .distance span { font-size: 0.9rem; color: #94a3b8; margin-left: 4px; }
  .wide-card {
    background: #1e293b;
    border-radius: 14px;
    padding: 18px 24px;
    max-width: 620px;
    margin: 0 auto 16px;
    border: 2px solid #334155;
    display: flex;
    justify-content: space-between;
    align-items: center;
    flex-wrap: wrap;
    gap: 12px;
  }
  .stat-label { font-size: 0.78rem; color: #64748b; text-transform: uppercase; letter-spacing: 1px; }
  .stat-value { font-size: 1.5rem; font-weight: 700; color: #38bdf8; }
  .gate-open   { color: #22c55e; }
  .gate-closed { color: #ef4444; }
  .bar-wrap {
    background: #334155;
    border-radius: 999px;
    height: 10px;
    margin-top: 8px;
    overflow: hidden;
  }
  .bar-fill {
    height: 100%;
    border-radius: 999px;
    background: #22c55e;
    transition: width 0.5s ease;
  }
  .footer {
    text-align: center;
    color: #475569;
    font-size: 0.75rem;
    margin-top: 10px;
  }
  .pulse { animation: pulse 1.5s infinite; }
  @keyframes pulse {
    0%, 100% { opacity: 1; }
    50%       { opacity: 0.4; }
  }
</style>
</head>
<body>

<h1>&#x1F697; Smart Parking</h1>
<p class="subtitle">Live Dashboard &mdash; auto-refresh every 1 s</p>

<div class="grid">
  <div class="card" id="card1">
    <div class="card-title">Space A</div>
    <div class="badge" id="badge1">--</div><br>
    <div class="distance" id="dist1">--<span>cm</span></div>
  </div>
  <div class="card" id="card2">
    <div class="card-title">Space B</div>
    <div class="badge" id="badge2">--</div><br>
    <div class="distance" id="dist2">--<span>cm</span></div>
  </div>
</div>

<div class="wide-card">
  <div>
    <div class="stat-label">Free Spaces</div>
    <div class="stat-value" id="freeSpaces">--</div>
    <div class="bar-wrap" style="width:140px">
      <div class="bar-fill" id="freeBar" style="width:100%"></div>
    </div>
  </div>
  <div>
    <div class="stat-label">Gate Status</div>
    <div class="stat-value" id="gateStatus">--</div>
  </div>
  <div>
    <div class="stat-label">Gate Events</div>
    <div class="stat-value" id="gateEvents">--</div>
  </div>
</div>

<p class="footer" id="lastUpdate">Waiting for data...</p>

<script>
  const TOTAL = 2;

  async function fetchData() {
    try {
      const res  = await fetch('/data');
      const d    = await res.json();

      // Space A
      updateSpace('card1','badge1','dist1', d.space1.occupied, d.space1.distance);
      // Space B
      updateSpace('card2','badge2','dist2', d.space2.occupied, d.space2.distance);

      // Free spaces
      document.getElementById('freeSpaces').textContent = d.freeSpaces + ' / ' + TOTAL;
      document.getElementById('freeBar').style.width = (d.freeSpaces / TOTAL * 100) + '%';
      document.getElementById('freeBar').style.background = d.freeSpaces === 0 ? '#ef4444' : '#22c55e';

      // Gate
      const gs = document.getElementById('gateStatus');
      gs.textContent = d.gateOpen ? 'OPEN' : 'CLOSED';
      gs.className = 'stat-value ' + (d.gateOpen ? 'gate-open pulse' : 'gate-closed');

      document.getElementById('gateEvents').textContent = d.gateEvents;

      const now = new Date();
      document.getElementById('lastUpdate').textContent =
        'Last update: ' + now.toLocaleTimeString();

    } catch(e) {
      document.getElementById('lastUpdate').textContent = 'Connection error — retrying...';
    }
  }

  function updateSpace(cardId, badgeId, distId, occupied, dist) {
    const card  = document.getElementById(cardId);
    const badge = document.getElementById(badgeId);
    const distEl = document.getElementById(distId);

    card.className  = 'card ' + (occupied ? 'occupied' : 'available');
    badge.className = 'badge ' + (occupied ? 'occ' : 'free');
    badge.textContent = occupied ? 'OCCUPIED' : 'AVAILABLE';

    const safeD = dist >= 999 ? '---' : dist.toFixed(1);
    distEl.innerHTML = safeD + '<span>cm</span>';
  }

  fetchData();
  setInterval(fetchData, 1000);
</script>
</body>
</html>
)rawhtml";
  return html;
}
