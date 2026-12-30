#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <math.h>

const char* AP_SSID = "SNTL_220V_Monitor";
const char* AP_PASS = "SNTL@2026";

const int SENSOR_PINS[5] = {36, 39, 34, 35, 32};
const int PIN_V_ZMPT     = 33;
const int ALARM_LED_PIN  = 2;
const int RELAY_PINS[4]  = {25, 26, 27, 14};

#define RELAY_ACTIVE_LOW true

const float DIVIDER_GAIN      = 1.5f;
const float NOISE_FLOOR_A     = 0.08f;
const unsigned long SAMPLE_MS = 40;

Preferences prefs;
WebServer server(80);

float zmptCalibFactor  = 0.42f;
float acsSens_mV_per_A = 185.0f;
float theftThreshold_A = 0.20f;
bool  autoTripMode     = true;

float currentRMS[5]   = {0, 0, 0, 0, 0};
float voltageRMS      = 0.0f;
float zmptRawRMS_mV   = 0.0f;
float zmptPP_mV       = 0.0f;
float housesSum_A     = 0.0f;
float line3Theft_A    = 0.0f;
float zoneATheft_A    = 0.0f;
float lastTripTheft_A = 0.0f;
float totalTheft_A    = 0.0f;
float theftPowerW     = 0.0f;

bool relayState[4]    = {false, false, false, false};
bool line3Tripped     = false;
int  line3Confirm     = 0;
int  zoneAConfirm     = 0;
int  scanIndex        = 0;
char systemStatus[24] = "NORMAL";

void applyRelay(int idx, bool on) {
  if (idx < 0 || idx >= 4) return;
  relayState[idx] = on;
  bool pinLevel = RELAY_ACTIVE_LOW ? !on : on;
  digitalWrite(RELAY_PINS[idx], pinLevel ? HIGH : LOW);
}

float measureChannelRMS_mV(int pin, float &adcPPOut) {
  double sum = 0.0;
  double sumSq = 0.0;
  int minV = 5000;
  int maxV = 0;
  uint32_t count = 0;
  unsigned long tStart = millis();

  while (millis() - tStart < SAMPLE_MS) {
    int mv = analogReadMilliVolts(pin);
    if (mv < minV) minV = mv;
    if (mv > maxV) maxV = mv;
    sum += mv;
    sumSq += (double)mv * (double)mv;
    count++;
  }

  if (count < 10) {
    adcPPOut = 0.0f;
    return 0.0f;
  }

  adcPPOut = (float)(maxV - minV);
  double mean = sum / count;
  double var  = (sumSq / count) - (mean * mean);
  if (var < 0.0) var = 0.0;

  return (float)(sqrt(var) * DIVIDER_GAIN);
}

void evaluateNetwork() {
  float iMain  = currentRMS[0];
  float iH1    = currentRMS[1];
  float iH2    = currentRMS[2];
  float iH3    = currentRMS[3];
  float iLine3 = currentRMS[4];

  housesSum_A = iH1 + iH2 + iH3;

  float diffL3 = iLine3 - iH3;
  line3Theft_A = (diffL3 > 0.0f) ? diffL3 : 0.0f;

  float iZoneASupply = iMain - iLine3;
  float diffZA = iZoneASupply - (iH1 + iH2);
  zoneATheft_A = (diffZA > 0.0f) ? diffZA : 0.0f;

  if (line3Theft_A >= theftThreshold_A) {
    if (line3Confirm < 2) line3Confirm++;
    if (line3Confirm >= 2 && autoTripMode) {
      if (!line3Tripped) lastTripTheft_A = line3Theft_A;
      line3Tripped = true;
      applyRelay(3, false);
    }
  } else {
    line3Confirm = 0;
  }

  if (zoneATheft_A >= theftThreshold_A) {
    if (zoneAConfirm < 2) zoneAConfirm++;
  } else {
    zoneAConfirm = 0;
  }

  bool l3ManualAlert = (!autoTripMode && line3Confirm >= 2);
  bool zaAlert       = (zoneAConfirm >= 2);
  float vEff         = (voltageRMS >= 100.0f) ? voltageRMS : 220.0f;
  float l3DisplayA   = (line3Theft_A > 0.0f) ? line3Theft_A : lastTripTheft_A;

  if ((line3Tripped || l3ManualAlert) && zaAlert) {
    strcpy(systemStatus, "THEFT_BOTH");
    totalTheft_A = l3DisplayA + zoneATheft_A;
    theftPowerW  = vEff * totalTheft_A;
    digitalWrite(ALARM_LED_PIN, HIGH);
  } else if (line3Tripped) {
    strcpy(systemStatus, "THEFT_LINE3_AUTO");
    totalTheft_A = l3DisplayA;
    theftPowerW  = vEff * totalTheft_A;
    digitalWrite(ALARM_LED_PIN, HIGH);
  } else if (l3ManualAlert) {
    strcpy(systemStatus, "THEFT_LINE3_MAN");
    totalTheft_A = line3Theft_A;
    theftPowerW  = vEff * totalTheft_A;
    digitalWrite(ALARM_LED_PIN, HIGH);
  } else if (zaAlert) {
    strcpy(systemStatus, "THEFT_ZONE_A");
    totalTheft_A = zoneATheft_A;
    theftPowerW  = vEff * totalTheft_A;
    digitalWrite(ALARM_LED_PIN, HIGH);
  } else {
    strcpy(systemStatus, "NORMAL");
    totalTheft_A = 0.0f;
    theftPowerW  = 0.0f;
    digitalWrite(ALARM_LED_PIN, LOW);
  }
}

void stepSensorMeasurements() {
  float pp = 0.0f;
  if (scanIndex < 5) {
    float rms_mV = measureChannelRMS_mV(SENSOR_PINS[scanIndex], pp);
    float amps   = (acsSens_mV_per_A > 1.0f) ? (rms_mV / acsSens_mV_per_A) : 0.0f;
    currentRMS[scanIndex] = (amps < NOISE_FLOOR_A) ? 0.0f : amps;
  } else {
    zmptRawRMS_mV = measureChannelRMS_mV(PIN_V_ZMPT, zmptPP_mV);
    float v = zmptRawRMS_mV * zmptCalibFactor;
    voltageRMS = (v < 25.0f) ? 0.0f : v;
    evaluateNetwork();
  }
  scanIndex = (scanIndex + 1) % 6;
}

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="ar" dir="rtl"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>SNTL. IOT — مراقبة الخطوط</title>
<style>
body{font-family:sans-serif;background:#0f172a;color:#f1f5f9;margin:0;padding:12px}
.card{background:#1e293b;border-radius:12px;padding:14px;margin-bottom:12px}
.banner{padding:14px;border-radius:12px;text-align:center;font-weight:bold;font-size:1.02rem;margin-bottom:12px}
.ok{background:#065f46;color:#a7f3d0}.err{background:#991b1b;color:#fecaca}.warn{background:#92400e;color:#fde68a}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.metric{background:#0f172a;padding:10px;border-radius:8px;text-align:center}
.metric b{display:block;font-size:1.3rem;color:#38bdf8;margin-top:4px}
.row{display:flex;justify-content:space-between;align-items:center;padding:8px 0;border-bottom:1px solid #334155}
button{border:none;border-radius:8px;padding:9px 14px;font-weight:bold;cursor:pointer;color:#fff}
.on{background:#16a34a}.off{background:#475569}.iso{background:#dc2626}.act{background:#2563eb;width:48%}
.modebar{display:flex;gap:8px;margin-top:8px}
.mbtn{flex:1;padding:10px;border-radius:8px;background:#334155;color:#cbd5e1}
.mbtn.activeA{background:#2563eb;color:#fff}
.mbtn.activeM{background:#d97706;color:#fff}
input{width:85px;padding:6px;border-radius:6px;border:1px solid #475569;background:#0f172a;color:#fff;text-align:center}
small{color:#94a3b8}
</style></head><body>
<h3 style="text-align:center;margin:4px 0 10px">SNTL. IOT — مراقبة وعزل الخطوط</h3>
<div id="st" class="banner ok">جاري الاتصال...</div>

<div class="card">
  <div style="display:flex;justify-content:space-between;align-items:center">
    <b>وضع الفصل عند السرقة</b>
    <small id="modeDesc">تلقائي</small>
  </div>
  <div class="modebar">
    <button id="mAuto" class="mbtn" onclick="setMode(1)">فصل تلقائي (Auto)</button>
    <button id="mMan" class="mbtn" onclick="setMode(0)">فصل يدوي (Manual)</button>
  </div>
</div>

<div class="card grid">
  <div class="metric"><small>الجهد (V)</small><b id="vrms">0.0</b></div>
  <div class="metric"><small>التيار الرئيسي (A)</small><b id="imain">0.00</b></div>
  <div class="metric"><small>تيار الخط 3 (A)</small><b id="il3">0.00</b></div>
  <div class="metric"><small>مجموع المنازل 3 (A)</small><b id="isum">0.00</b></div>
  <div class="metric"><small>تيار السرقة (A)</small><b id="ith" style="color:#f87171">0.00</b></div>
  <div class="metric"><small>القدرة المسروقة (W)</small><b id="pth" style="color:#fbbf24">0.0</b></div>
</div>

<div class="card">
  <div class="row"><span>منزل 1 (الخط 1) — <b id="h1">0.00 A</b></span><button id="b0" class="off" onclick="tog(0)">OFF</button></div>
  <div class="row"><span>منزل 2 (الخط 2) — <b id="h2">0.00 A</b></span><button id="b1" class="off" onclick="tog(1)">OFF</button></div>
  <div class="row"><span>منزل 3 (الخط 3) — <b id="h3">0.00 A</b></span><button id="b2" class="off" onclick="tog(2)">OFF</button></div>
  <div class="row" style="border:none"><span><b>قاطع عزل الخط 3</b><br><small id="l3msg">متاح للتحكم</small></span><button id="b3" class="off" onclick="tog(3)">OFF</button></div>
  <div style="display:flex;justify-content:space-between;margin-top:10px">
    <button class="act" onclick="allR(1)">تشغيل الكل</button>
    <button class="act" style="background:#dc2626" onclick="allR(0)">إطفاء الكل</button>
  </div>
</div>

<div class="card">
  <small>معايرة الحساسات (ADC Vpp: <span id="vpp">0</span> mV | Vraw: <span id="vraw">0</span> mV)</small>
  <div class="row"><span>معامل الجهد (ZMPT)</span><input id="vfac" type="number" step="0.01"></div>
  <div class="row"><span>حساسية ACS (mV/A)</span><input id="asens" type="number" step="1"></div>
  <div class="row" style="border:none"><span>عتبة السرقة (A)</span><input id="tthr" type="number" step="0.02"></div>
  <button class="act" style="width:100%;margin-top:8px" onclick="saveCal()">حفظ المعايرة في الذاكرة</button>
</div>

<script>
const $=id=>document.getElementById(id);
let loadedCal=false;
function tog(i){ fetch('/api/relay?idx='+i).catch(()=>{}); }
function allR(v){ fetch('/api/relay?all='+v).catch(()=>{}); }
function setMode(v){ fetch('/api/mode?auto='+v).catch(()=>{}); }
function saveCal(){
  const u='/api/calib?vfac='+$('vfac').value+'&asens='+$('asens').value+'&tthr='+$('tthr').value;
  fetch(u).then(()=>alert('تم الحفظ بنجاح')).catch(()=>{});
}
function poll(){
  fetch('/api/data').then(r=>r.json()).then(d=>{
    $('vrms').textContent=d.vrms.toFixed(1);
    $('imain').textContent=d.imain.toFixed(2);
    $('il3').textContent=d.iline3.toFixed(2);
    $('isum').textContent=d.isum.toFixed(2);
    $('ith').textContent=d.itheft.toFixed(2);
    $('pth').textContent=d.ptheft.toFixed(1);
    $('h1').textContent=d.houses[0].toFixed(2)+' A';
    $('h2').textContent=d.houses[1].toFixed(2)+' A';
    $('h3').textContent=d.houses[2].toFixed(2)+' A';
    $('vpp').textContent=d.vpp.toFixed(0);
    $('vraw').textContent=d.vraw.toFixed(1);

    $('mAuto').className='mbtn'+(d.auto?' activeA':'');
    $('mMan').className='mbtn'+(!d.auto?' activeM':'');
    $('modeDesc').textContent=d.auto?'يفصل الخط 3 تلقائياً':'إنذار فقط (الفصل بيدك)';

    for(let i=0;i<4;i++){
      const btn=$('b'+i);
      btn.textContent=d.relays[i]?'ON':'OFF';
      btn.className=d.relays[i]?'on':(i===3&&d.l3trip?'iso':'off');
    }

    if(d.l3trip){
      $('l3msg').textContent='تم العزل تلقائياً — اضغط ON لإعادة التوصيل بعد إزالة التعدي';
    } else if(d.status==='THEFT_LINE3_MAN'){
      $('l3msg').textContent='سرقة نشطة الآن — اضغط الزر لفصل الخط 3 يدوياً!';
    } else {
      $('l3msg').textContent='متاح للتحكم';
    }

    if(d.status==='THEFT_LINE3_AUTO'){
      $('st').className='banner err';
      $('st').textContent='سرقة على الخط 3 — تم العزل تلقائياً (الخطان 1 و2 شغالان)';
    } else if(d.status==='THEFT_LINE3_MAN'){
      $('st').className='banner err';
      $('st').textContent='تنبيه سرقة على الخط 3 (وضع يدوي) — اضغط زر قاطع الخط 3 للفصل!';
    } else if(d.status==='THEFT_ZONE_A'){
      $('st').className='banner warn';
      $('st').textContent='تحذير: سرقة مكتشفة في الخط الرئيسي / القطاع A';
    } else if(d.status==='THEFT_BOTH'){
      $('st').className='banner err';
      $('st').textContent='سرقة مكتشفة في الخط 3 والقطاع الرئيسي معاً!';
    } else {
      $('st').className='banner ok';
      $('st').textContent='الشبكة متزنة — لا توجد سرقة';
    }

    if(!loadedCal){
      $('vfac').value=d.vfac; $('asens').value=d.asens; $('tthr').value=d.tthr; loadedCal=true;
    }
  }).catch(()=>{}).finally(()=>{ setTimeout(poll, 1200); });
}
poll();
</script></body></html>
)rawliteral";

void handleRoot() {
  server.sendHeader("Connection", "close");
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleApiData() {
  char json[450];
  snprintf(json, sizeof(json),
    "{\"status\":\"%s\",\"vrms\":%.2f,\"imain\":%.3f,\"iline3\":%.3f,\"isum\":%.3f,"
    "\"itheft\":%.3f,\"ptheft\":%.1f,\"l3trip\":%d,\"auto\":%d,"
    "\"houses\":[%.3f,%.3f,%.3f],\"relays\":[%d,%d,%d,%d],"
    "\"vpp\":%.1f,\"vraw\":%.1f,\"vfac\":%.3f,\"asens\":%.1f,\"tthr\":%.2f}",
    systemStatus, voltageRMS, currentRMS[0], currentRMS[4], housesSum_A,
    totalTheft_A, theftPowerW, line3Tripped ? 1 : 0, autoTripMode ? 1 : 0,
    currentRMS[1], currentRMS[2], currentRMS[3],
    relayState[0], relayState[1], relayState[2], relayState[3],
    zmptPP_mV, zmptRawRMS_mV, zmptCalibFactor, acsSens_mV_per_A, theftThreshold_A);
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", json);
}

void handleApiMode() {
  if (server.hasArg("auto")) {
    autoTripMode = (server.arg("auto") == "1");
    prefs.begin("sntl_cfg", false);
    prefs.putBool("autotrip", autoTripMode);
    prefs.end();
  }
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", autoTripMode ? "AUTO" : "MANUAL");
}

void handleApiRelay() {
  if (server.hasArg("all")) {
    bool st = (server.arg("all") == "1");
    if (st) {
      line3Tripped = false;
      line3Confirm = 0;
      lastTripTheft_A = 0.0f;
    }
    for (int i = 0; i < 4; i++) applyRelay(i, st);
  } else if (server.hasArg("idx")) {
    int idx = server.arg("idx").toInt();
    if (idx == 3) {
      line3Tripped = false;
      line3Confirm = 0;
      lastTripTheft_A = 0.0f;
    }
    if (idx >= 0 && idx < 4) applyRelay(idx, !relayState[idx]);
  }
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "OK");
}

void handleApiCalib() {
  if (server.hasArg("vfac"))  zmptCalibFactor  = server.arg("vfac").toFloat();
  if (server.hasArg("asens")) acsSens_mV_per_A = server.arg("asens").toFloat();
  if (server.hasArg("tthr"))  theftThreshold_A = server.arg("tthr").toFloat();

  prefs.begin("sntl_cfg", false);
  prefs.putFloat("vfac", zmptCalibFactor);
  prefs.putFloat("asens", acsSens_mV_per_A);
  prefs.putFloat("tthr", theftThreshold_A);
  prefs.end();

  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "SAVED");
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  pinMode(ALARM_LED_PIN, OUTPUT);
  digitalWrite(ALARM_LED_PIN, LOW);

  for (int i = 0; i < 4; i++) {
    pinMode(RELAY_PINS[i], OUTPUT);
    applyRelay(i, false);
  }

  prefs.begin("sntl_cfg", true);
  zmptCalibFactor  = prefs.getFloat("vfac", 0.42f);
  acsSens_mV_per_A = prefs.getFloat("asens", 185.0f);
  theftThreshold_A = prefs.getFloat("tthr", 0.20f);
  autoTripMode     = prefs.getBool("autotrip", true);
  prefs.end();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_15dBm);

  server.on("/", handleRoot);
  server.on("/api/data", handleApiData);
  server.on("/api/mode", handleApiMode);
  server.on("/api/relay", handleApiRelay);
  server.on("/api/calib", handleApiCalib);
  server.begin();

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  esp_task_wdt_config_t wdt_cfg = { .timeout_ms = 8000, .idle_core_mask = 0, .trigger_panic = true };
  esp_task_wdt_reconfigure(&wdt_cfg);
#else
  esp_task_wdt_init(8, true);
#endif
  esp_task_wdt_add(NULL);

  Serial.println("SNTL. IOT Ready");
}

void loop() {
  esp_task_wdt_reset();
  server.handleClient();
  stepSensorMeasurements();
  yield();
}
