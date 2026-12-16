// SPDX-License-Identifier: MIT
//
// WBGT Web Monitor  M5Stack ATOM Lite + ENV III (SHT30 + QMP6988) または BME280
// センサーは起動時に自動で判別する(Grove端子)。
// 既存WiFiに接続(STA)。失敗したら本機がアクセスポイント(AP)になる。
// WBGTは温度・湿度からの簡易推定値(日射・輻射なしの室内/日陰向け)。

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <M5UnitENV.h>      // SHT30 / QMP6988 (M5Stack ENV III)
#include "MiniBME280.h"    // BME280 (自作の最小ドライバー)
#include <Adafruit_NeoPixel.h>

// ================= 設定 =================
const char* STA_SSID = "YOUR_SSID";
const char* STA_PASS = "YOUR_PASSWORD";
const uint32_t STA_TIMEOUT_MS = 15000;      // この時間つながらなければAPへ

const char* AP_SSID = "WBGT-Monitor";
const char* AP_PASS = "wbgt12345";          // 8文字以上
const int   AP_CHANNEL = 1;                 // 親機モードのWi-Fiチャネル(1〜13、日本の2.4GHz帯)

const char* HOSTNAME = "wbgt";              // http://wbgt.local/ (STA時)

#define PIN_SDA 26                          // ATOM Lite Grove端子
#define PIN_SCL 32
#define PIN_LED 27                          // 本体のSK6812
const float TEMP_OFFSET = 0.0f;             // センサー自己発熱の補正(例: -0.5)
const uint32_t READ_INTERVAL_MS = 2000;
// ========================================

SHT3X sht3x;        // ENV III: 温湿度 (I2C 0x44)
QMP6988 qmp;        // ENV III: 気圧   (I2C 0x70)
MiniBME280 bme;     // BME280 (I2C 0x76 / 0x77)
bool shtReady = false, qmpReady = false;
Adafruit_NeoPixel led(1, PIN_LED, NEO_GRB + NEO_KHZ800);
WebServer server(80);

struct Reading {
  bool ok = false;
  float t = 0, h = 0, p = 0, wbgt = 0;
  int level = 0;
} cur;

bool apMode = false;

// 環境省の区分: 0 ほぼ安全 / 1 注意 / 2 警戒 / 3 厳重警戒 / 4 危険
int levelOf(float w) {
  if (w >= 31) return 4;
  if (w >= 28) return 3;
  if (w >= 25) return 2;
  if (w >= 21) return 1;
  return 0;
}

// 日射なしの簡易推定: WBGT = 0.567*Ta + 0.393*e + 3.94 (e: 水蒸気圧 hPa)
float calcWbgt(float t, float rh) {
  float e = rh / 100.0f * 6.1078f * powf(10.0f, 7.5f * t / (t + 237.3f));
  return 0.567f * t + 0.393f * e + 3.94f;
}

void setLed(int level, bool err) {
  static const uint8_t col[5][3] = {
    {0, 0, 255},     // ほぼ安全 青
    {0, 160, 255},   // 注意 水色
    {255, 200, 0},   // 警戒 黄
    {255, 80, 0},    // 厳重警戒 橙
    {255, 0, 0}      // 危険 赤
  };
  led.setBrightness(25);
  if (err) led.setPixelColor(0, led.Color(160, 0, 160));
  else led.setPixelColor(0, led.Color(col[level][0], col[level][1], col[level][2]));
  led.show();
}

// ---------- センサー(ENV III / BME280 を自動判別) ----------
enum SensorType { SENSOR_NONE, SENSOR_ENV3, SENSOR_BME280 };
SensorType sensorType = SENSOR_NONE;
bool bmpOnly = false;        // 湿度のない BMP280 が見つかった(非対応)
int failCount = 0;           // 連続して読み取りに失敗した回数

static bool i2cAck(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

const char* sensorName() {
  switch (sensorType) {
    case SENSOR_ENV3:   return "ENV III";
    case SENSOR_BME280: return "BME280";
    default:            return bmpOnly ? "BMP280-unsupported" : "none";
  }
}

// I2Cを調べて接続中のセンサーを判別する。
//  1) SHT30(0x44)があれば ENV III(気圧は QMP6988 0x70 から)
//  2) なければ 0x76 / 0x77 に BME280 があるか調べる
void detectSensor() {
  sensorType = SENSOR_NONE;
  shtReady = qmpReady = false;
  bmpOnly = false;
  failCount = 0;
  cur.p = 0;                               // 前のセンサーの気圧を残さない

  if (i2cAck(SHT3X_I2C_ADDR)) {
    shtReady = sht3x.begin(&Wire, SHT3X_I2C_ADDR, PIN_SDA, PIN_SCL, 400000U);
    if (shtReady) {
      qmpReady = qmp.begin(&Wire, QMP6988_SLAVE_ADDRESS_L, PIN_SDA, PIN_SCL, 400000U);
      sensorType = SENSOR_ENV3;
      Serial.printf("センサー: ENV III (SHT30%s)\n", qmpReady ? " + QMP6988" : "のみ。QMP6988は未検出");
      return;
    }
  }

  const uint8_t addrs[] = {0x76, 0x77};
  for (uint8_t a : addrs) {
    uint8_t id = MiniBME280::chipId(Wire, a);
    if (id == 0x60 && bme.begin(Wire, a)) {
      sensorType = SENSOR_BME280;
      Serial.printf("センサー: BME280 (0x%02X)\n", a);
      return;
    }
    if (id == 0x56 || id == 0x57 || id == 0x58) bmpOnly = true;
  }
}

void readSensor() {
  if (sensorType == SENSOR_NONE) detectSensor();   // 未接続でも毎回探す(抜き差しに対応)

  bool ok = false;
  float t = 0, h = 0, pr = 0;
  if (sensorType == SENSOR_ENV3) {
    if (!qmpReady) qmpReady = qmp.begin(&Wire, QMP6988_SLAVE_ADDRESS_L, PIN_SDA, PIN_SCL, 400000U);
    if (sht3x.update()) { t = sht3x.cTemp; h = sht3x.humidity; ok = true; }
    if (ok && qmpReady && qmp.update()) {
      pr = qmp.pressure;
      if (pr > 2000.0f) pr /= 100.0f;      // Pa → hPa
    }
  } else if (sensorType == SENSOR_BME280) {
    ok = bme.read(t, h, pr);
  }
  if (ok) {
    t += TEMP_OFFSET;
    if (isnan(t) || isnan(h)) ok = false;
  }

  if (!ok) {
    // 3回続けて失敗したらセンサーを取り外したとみなし、次回から判別し直す
    if (sensorType != SENSOR_NONE && ++failCount >= 3) sensorType = SENSOR_NONE;
    cur.ok = false;
    setLed(0, true);
    return;
  }
  failCount = 0;
  // 気圧はWBGTに使わない表示用。範囲外は異常値として無視(未取得なら0=「--」表示)
  if (pr >= 300.0f && pr <= 1100.0f) cur.p = pr;
  cur.ok = true;
  cur.t = t; cur.h = h;
  cur.wbgt = calcWbgt(t, h);
  cur.level = levelOf(cur.wbgt);
  setLed(cur.level, false);
}

const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="ja"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>WBGT モニター</title>
<style>
  :root{--bg:#2b6fd6;--fg:#fff}
  body{margin:0;min-height:100vh;display:flex;flex-direction:column;align-items:center;
       justify-content:center;font-family:system-ui,sans-serif;background:var(--bg);
       color:var(--fg);transition:background .6s,color .6s;text-align:center}
  .label{font-size:1.2rem;opacity:.85}
  .wbgt{font-size:6.5rem;font-weight:700;line-height:1.1}
  .wbgt small{font-size:2rem;font-weight:400}
  .level{font-size:2.2rem;font-weight:700;margin:.2em 0}
  .advice{font-size:1.1rem;max-width:30em;padding:0 1em;min-height:3em}
  .grid{display:flex;gap:2em;margin-top:1.5em;font-size:1.3rem}
  .grid div span{display:block;font-size:.85rem;opacity:.8}
  .foot{margin-top:2em;font-size:.8rem;opacity:.7}
</style></head><body>
  <div class="label">WBGT(推定 暑さ指数)</div>
  <div class="wbgt"><span id="w">--.-</span><small> ℃</small></div>
  <div class="level" id="lv">接続中…</div>
  <div class="advice" id="ad"></div>
  <div class="grid">
    <div><span>気温</span><b id="t">--</b> ℃</div>
    <div><span>湿度</span><b id="h">--</b> %</div>
    <div><span>気圧</span><b id="p">----</b> hPa</div>
  </div>
  <div class="foot" id="ft"></div>
<script>
const LV=[
 {n:"ほぼ安全",bg:"#2b6fd6",fg:"#fff",a:"通常の生活で問題ありません。激しい運動時は水分補給を。"},
 {n:"注意",bg:"#7fd0f2",fg:"#0b2a3a",a:"熱中症の危険は小さいですが、運動時は適度に水分補給を。"},
 {n:"警戒",bg:"#ffe14d",fg:"#3a3000",a:"積極的に水分・塩分を補給し、休憩をとりましょう。"},
 {n:"厳重警戒",bg:"#ff9a2e",fg:"#3a1a00",a:"こまめに休憩し、激しい運動は控えめに。涼しい環境へ。"},
 {n:"危険",bg:"#d9232d",fg:"#fff",a:"高齢者は安静にし、涼しい場所へ。激しい運動は中止を。"}
];
const $=id=>document.getElementById(id);
async function tick(){
  try{
    const r=await fetch('/api',{cache:'no-store'}); const d=await r.json();
    if(!d.ok){$('lv').textContent=d.sensor==='BMP280-unsupported'?'BMP280は湿度がなく非対応です':'センサーエラー';return;}
    const L=LV[d.level];
    document.documentElement.style.setProperty('--bg',L.bg);
    document.documentElement.style.setProperty('--fg',L.fg);
    $('w').textContent=d.wbgt.toFixed(1);
    $('lv').textContent=L.n; $('ad').textContent=L.a;
    $('t').textContent=d.t.toFixed(1); $('h').textContent=d.h.toFixed(0);
    $('p').textContent=d.p>0?d.p.toFixed(0):'--';
    $('ft').textContent=(d.mode==='AP'?'APモード':'WiFi接続')+' / '+d.ip+' / センサー: '+d.sensor+' / 日射なしの簡易推定値';
  }catch(e){$('lv').textContent='通信エラー';}
}
tick(); setInterval(tick,2000);
</script></body></html>)HTML";

void handleApi() {
  String ip = apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  char buf[260];
  snprintf(buf, sizeof(buf),
    "{\"ok\":%s,\"wbgt\":%.2f,\"t\":%.2f,\"h\":%.1f,\"p\":%.1f,\"level\":%d,\"mode\":\"%s\",\"sensor\":\"%s\",\"ip\":\"%s\"}",
    cur.ok ? "true" : "false", cur.wbgt, cur.t, cur.h, cur.p, cur.level,
    apMode ? "AP" : "STA", sensorName(), ip.c_str());
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

void startWiFi() {
  WiFi.persistent(false);
  WiFi.setHostname(HOSTNAME);
  WiFi.mode(WIFI_STA);
  WiFi.begin(STA_SSID, STA_PASS);
  Serial.printf("WiFi接続中: %s ", STA_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < STA_TIMEOUT_MS) {
    delay(300); Serial.print('.');
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    apMode = false;
    Serial.printf("接続OK  http://%s/\n", WiFi.localIP().toString().c_str());
    if (MDNS.begin(HOSTNAME)) Serial.printf("または http://%s.local/\n", HOSTNAME);
  } else {
    apMode = true;
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    int ch = constrain(AP_CHANNEL, 1, 13);   // 範囲外は丸める
    WiFi.softAP(AP_SSID, AP_PASS, ch);
    Serial.printf("APモード開始  SSID=%s  ch=%d  http://%s/\n", AP_SSID, ch, WiFi.softAPIP().toString().c_str());
  }
}

void setup() {
  Serial.begin(115200);
  led.begin(); led.setBrightness(25);
  led.setPixelColor(0, led.Color(255, 255, 255)); led.show();   // 起動中は白

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  detectSensor();
  if (sensorType == SENSOR_NONE) Serial.println("センサーが見つかりません(ENV III / BME280の接続を確認)");
  else if (sensorType == SENSOR_ENV3 && !qmpReady) Serial.println("QMP6988が見つかりません(気圧は表示されません)");

  startWiFi();

  server.on("/", []() { server.send_P(200, "text/html; charset=utf-8", INDEX_HTML); });
  server.on("/api", handleApi);
  server.begin();
  readSensor();
}

void loop() {
  server.handleClient();
  static uint32_t last = 0;
  if (millis() - last >= READ_INTERVAL_MS) {
    last = millis();
    readSensor();
    if (cur.ok) Serial.printf("[%s] T=%.1f H=%.0f%% P=%.0fhPa WBGT=%.1f level=%d\n",
                              sensorName(), cur.t, cur.h, cur.p, cur.wbgt, cur.level);
  }
}
