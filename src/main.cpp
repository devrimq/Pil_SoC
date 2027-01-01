#include <Arduino.h>
#include <Wire.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <DNSServer.h>
#include <LittleFS.h>
#include <Adafruit_INA219.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// --- DONANIM PINLERI (Ortak I2C Hatti: OLED 0x3C + INA219 0x40) ---
#define I2C_SDA   D2   // GPIO4 -> OLED SDA + INA219 SDA
#define I2C_SCL   D1   // GPIO5 -> OLED SCL + INA219 SCL
#define OLED_ADDR 0x3C

Adafruit_SSD1306 display(128, 64, &Wire, -1);
Adafruit_INA219  ina219(0x40);
ESP8266WebServer server(80);
DNSServer        dnsServer;

// --- TEMEL SABITLER ---
const char* AP_SSID       = "Pil_SoC";
const char* AP_PASS       = "12345678";
const char* CSV_FILE_PATH = "/desarj_kayit.csv";

const float V_NOM         = 3.7f;   // Excel (1_Desarj_mAh B3) nominal pil gerilimi
const float R_TOP         = 1.563f; // Excel (2_Olcumler K3) ortalama toplam ic direnc
const float V_NO_BAT      = 1.50f;  // Pil yok esigi (V)
const float I_LOAD_MIN    = 0.02f;  // Bosta / Yukte gecis esigi (A)

// --- YONTEM 1: OCV -> SoC TABLOSU (4_Arduino_Tablosu) ---
struct OcvPoint { float voc, soc; };
const OcvPoint ocvTable[] = {
    {3.00f,   0.0f}, {3.06f,   2.1f}, {3.28f,   3.7f}, {3.43f,   6.1f}, {3.48f,  13.5f},
    {3.54f,  21.2f}, {3.58f,  29.1f}, {3.61f,  37.2f}, {3.64f,  45.4f}, {3.68f,  53.8f},
    {3.74f,  62.5f}, {3.82f,  71.4f}, {3.90f,  80.7f}, {3.94f,  90.2f}, {4.01f, 100.0f}
};
const int OCV_SIZE = sizeof(ocvTable) / sizeof(ocvTable[0]);

// --- YONTEM 2: 53 NOKTALI EXCEL IZGARASI (4_Arduino_Tablosu) ---
struct GridPoint { float v, i, soc; };
const GridPoint gridData[] = {
    {3.03f, 0.62f, 100.0f},
    {3.42f, 0.34f,  90.2f}, {2.93f, 0.61f,  90.2f}, {2.72f, 0.79f,  90.2f}, {2.33f, 1.02f,  90.2f},
    {3.38f, 0.33f,  80.7f}, {2.97f, 0.60f,  80.7f}, {2.69f, 0.77f,  80.7f}, {2.31f, 1.01f,  80.7f},
    {3.32f, 0.33f,  71.4f}, {2.91f, 0.59f,  71.4f}, {2.64f, 0.76f,  71.4f}, {2.27f, 1.00f,  71.4f},
    {3.25f, 0.32f,  62.5f}, {2.85f, 0.58f,  62.5f}, {2.59f, 0.74f,  62.5f}, {2.22f, 0.97f,  62.5f},
    {3.19f, 0.32f,  53.8f}, {2.79f, 0.57f,  53.8f}, {2.53f, 0.73f,  53.8f}, {2.17f, 0.95f,  53.8f},
    {3.16f, 0.31f,  45.4f}, {2.78f, 0.56f,  45.4f}, {2.51f, 0.72f,  45.4f}, {2.15f, 0.94f,  45.4f},
    {3.14f, 0.31f,  37.2f}, {2.75f, 0.56f,  37.2f}, {2.49f, 0.72f,  37.2f}, {2.14f, 0.94f,  37.2f},
    {3.11f, 0.31f,  29.1f}, {2.73f, 0.55f,  29.1f}, {2.48f, 0.71f,  29.1f}, {2.12f, 0.93f,  29.1f},
    {3.06f, 0.30f,  21.2f}, {2.69f, 0.55f,  21.2f}, {2.46f, 0.70f,  21.2f}, {2.10f, 0.92f,  21.2f},
    {3.01f, 0.30f,  13.5f}, {2.65f, 0.53f,  13.5f}, {2.39f, 0.69f,  13.5f}, {2.05f, 0.87f,  13.5f},
    {2.97f, 0.30f,   6.1f}, {2.61f, 0.53f,   6.1f}, {2.37f, 0.68f,   6.1f}, {2.03f, 0.89f,   6.1f},
    {2.83f, 0.28f,   3.7f}, {2.49f, 0.50f,   3.7f}, {2.25f, 0.65f,   3.7f}, {1.93f, 0.84f,   3.7f},
    {2.65f, 0.26f,   2.1f}, {2.33f, 0.47f,   2.1f}, {2.09f, 0.61f,   2.1f}, {1.80f, 0.79f,   2.1f}
};
const int   GRID_SIZE = sizeof(gridData) / sizeof(gridData[0]);
const float V_MIN = 1.80f, V_MAX = 3.45f;
const float I_MIN = 0.25f, I_MAX = 1.05f;

// --- SISTEM DURUMU VE FILTRE ---
const int FILTER_N = 10;
float vBuf[FILTER_N], iBuf[FILTER_N];
int   bufIdx = 0;

float curV = 0.0f, curI = 0.0f, curP = 0.0f, curVoc = 0.0f;
float socOCV = 0.0f, soc3Pt = 0.0f;
const char* curMod = "PIL YOK";

bool inaReady = false, fsReady = false, isRecording = false;
unsigned long recStartMs = 0, lastLogSec = 0;
float prevLogP = -1.0f, totalEnergyJ = 0.0f, drawnMah = 0.0f;

// --- 1. SENSOR OKUMA ---
void readINA219(float &vOut, float &iOut) {
    float v = ina219.getBusVoltage_V() + (ina219.getShuntVoltage_mV() / 1000.0f);
    float i = fabsf(ina219.getCurrent_mA() / 1000.0f);
    vOut = (v < 0.0f) ? 0.0f : v;
    iOut = (i < 0.005f) ? 0.0f : i;
}

// --- 2. YONTEM 1: SABIT IC DIRENC (OCV -> SoC) ---
float calcSoC_OCV(float v, float i) {
    if (v < V_NO_BAT) return 0.0f;
    float voc = v + (i * R_TOP);
    if (voc <= ocvTable[0].voc) return ocvTable[0].soc;
    if (voc >= ocvTable[OCV_SIZE - 1].voc) return ocvTable[OCV_SIZE - 1].soc;

    for (int k = 0; k < OCV_SIZE - 1; k++) {
        if (voc >= ocvTable[k].voc && voc <= ocvTable[k + 1].voc) {
            float t = (voc - ocvTable[k].voc) / (ocvTable[k + 1].voc - ocvTable[k].voc);
            return ocvTable[k].soc + t * (ocvTable[k + 1].soc - ocvTable[k].soc);
        }
    }
    return 0.0f;
}

// --- 3. YONTEM 2: 3 NOKTA DOGRUSAL (BARISANTRIK) + IDW YEDEGI ---
float calcSoC_3Pt(float v, float i) {
    if (v < V_NO_BAT) return 0.0f;

    float minD[3] = {1e9f, 1e9f, 1e9f};
    int   idx[3]  = {0, 0, 0};
    float vn = (v - V_MIN) / (V_MAX - V_MIN);
    float in = (i - I_MIN) / (I_MAX - I_MIN);

    for (int k = 0; k < GRID_SIZE; k++) {
        float dv = vn - (gridData[k].v - V_MIN) / (V_MAX - V_MIN);
        float di = in - (gridData[k].i - I_MIN) / (I_MAX - I_MIN);
        float d  = sqrtf(dv * dv + di * di);
        if (d < minD[0]) {
            minD[2] = minD[1]; idx[2] = idx[1];
            minD[1] = minD[0]; idx[1] = idx[0];
            minD[0] = d;       idx[0] = k;
        } else if (d < minD[1]) {
            minD[2] = minD[1]; idx[2] = idx[1];
            minD[1] = d;       idx[1] = k;
        } else if (d < minD[2]) {
            minD[2] = d;       idx[2] = k;
        }
    }

    if (minD[0] < 1e-4f) return gridData[idx[0]].soc;

    float v1 = (gridData[idx[0]].v - V_MIN) / (V_MAX - V_MIN), i1 = (gridData[idx[0]].i - I_MIN) / (I_MAX - I_MIN);
    float v2 = (gridData[idx[1]].v - V_MIN) / (V_MAX - V_MIN), i2 = (gridData[idx[1]].i - I_MIN) / (I_MAX - I_MIN);
    float v3 = (gridData[idx[2]].v - V_MIN) / (V_MAX - V_MIN), i3 = (gridData[idx[2]].i - I_MIN) / (I_MAX - I_MIN);

    float det = (v1 - v3) * (i2 - i3) - (v2 - v3) * (i1 - i3);
    if (fabsf(det) > 1e-4f) {
        float w1 = ((i2 - i3) * (vn - v3) + (v3 - v2) * (in - i3)) / det;
        float w2 = ((i3 - i1) * (vn - v3) + (v1 - v3) * (in - i3)) / det;
        float w3 = 1.0f - w1 - w2;
        if (w1 >= -0.5f && w1 <= 1.5f && w2 >= -0.5f && w2 <= 1.5f && w3 >= -0.5f && w3 <= 1.5f) {
            float res = w1 * gridData[idx[0]].soc + w2 * gridData[idx[1]].soc + w3 * gridData[idx[2]].soc;
            return constrain(res, 0.0f, 100.0f);
        }
    }

    float wSum = 0.0f, sSum = 0.0f;
    for (int j = 0; j < 3; j++) {
        float w = 1.0f / (minD[j] + 1e-5f);
        sSum += w * gridData[idx[j]].soc;
        wSum += w;
    }
    return constrain(sSum / wSum, 0.0f, 100.0f);
}

// --- 4. ANLIK OLCUM VE MOD GUNCELLEME ---
void updateMeasurements() {
    if (!inaReady) return;

    float sV = 0.0f, sI = 0.0f;
    for (int k = 0; k < FILTER_N; k++) { sV += vBuf[k]; sI += iBuf[k]; }
    curV = sV / FILTER_N;
    curI = sI / FILTER_N;
    curP = curV * curI;

    if (curV < V_NO_BAT) {
        curMod = "PIL YOK";
        curVoc = 0.0f; socOCV = 0.0f; soc3Pt = 0.0f;
    } else if (curI < I_LOAD_MIN) {
        curMod = "BOSTA (VOC)";
        curVoc = curV;
        socOCV = calcSoC_OCV(curV, 0.0f);
        soc3Pt = socOCV;
    } else {
        curMod = "YUK ALTINDA";
        curVoc = curV + (curI * R_TOP);
        socOCV = calcSoC_OCV(curV, curI);
        soc3Pt = calcSoC_3Pt(curV, curI);
    }

    Serial.printf("[%s] V:%.2fV I:%.2fA Voc:%.2fV | OCV:%.1f%% 3Pt:%.1f%% | %.1fmAh\n",
                  curMod, curV, curI, curVoc, socOCV, soc3Pt, drawnMah);
}

// --- 5. OLED GUNCELLEME ---
void updateOLED() {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);

    display.setCursor(0, 0);
    display.print(inaReady ? curMod : "INA219 BAGLI DEGIL!");
    display.setCursor(0, 14);
    display.printf("V: %.2fV  I: %.2fA", curV, curI);
    display.setCursor(0, 28);
    display.printf("SoC (OCV) : %%%.1f", socOCV);
    display.setCursor(0, 40);
    display.printf("SoC (3-Pt): %%%.1f", soc3Pt);
    display.setCursor(0, 54);
    display.print(isRecording ? "KAYIT AKTIF | .4.1" : "Pil_SoC | 192.168.4.1");
    display.display();
}

// --- 6. EXCEL (1_Desarj_mAh) UYUMLU CSV KAYIT ---
void logCsvRow() {
    if (!isRecording || !inaReady || !fsReady) return;

    unsigned long nowSec = (millis() - recStartMs) / 1000;
    unsigned long dt = (prevLogP < 0.0f) ? 0 : (nowSec - lastLogSec);
    float stepJ = (prevLogP < 0.0f) ? 0.0f : ((prevLogP + curP) * 0.5f * dt);

    totalEnergyJ += stepJ;
    drawnMah = (totalEnergyJ / (V_NOM * 3600.0f)) * 1000.0f;
    prevLogP = curP;
    lastLogSec = nowSec;

    File f = LittleFS.open(CSV_FILE_PATH, "a");
    if (!f) return;

    char line[180];
    snprintf(line, sizeof(line),
             "%.2f;%.2f;%.2f;%.2f;%.3f;%lu;%.1f;%.1f;%.1f;%.1f;%.1f;%s\n",
             nowSec / 60.0f, curVoc, curV, curI, curP, dt,
             stepJ, totalEnergyJ, drawnMah, socOCV, soc3Pt, curMod);

    for (char* p = line; *p; p++) if (*p == '.') *p = ',';
    f.print(line);
    f.close();
}

// --- 7. WEB ARAYUZU ---
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="tr"><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SoC</title>
<style>
  body{font-family:Arial,sans-serif;background:#121212;color:#fff;text-align:center;margin:0;padding:15px}
  h2{color:#00e676;margin:4px 0}
  .badge{display:inline-block;padding:5px 12px;border-radius:999px;background:#263238;color:#ffd740;font-weight:bold;margin:6px 0}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;max-width:420px;margin:12px auto}
  .card{background:#1e1e1e;padding:13px;border-radius:10px;border:1px solid #333}
  .val{font-size:1.5em;font-weight:bold;color:#4fc3f7;margin-top:4px}
  .soc{color:#00e676}
  .btn{padding:11px 15px;font-size:.95em;border:none;border-radius:8px;cursor:pointer;margin:4px;font-weight:bold;text-decoration:none;display:inline-block}
  .b1{background:#00c853;color:#000}.b2{background:#ff5252;color:#fff}.b3{background:#2979ff;color:#fff}
</style></head><body>
  <h2>SoC</h2>
  <div class="badge" id="mod">--</div>
  <div class="grid">
    <div class="card">Gerilim<div class="val" id="v">0.00 V</div></div>
    <div class="card">Akım<div class="val" id="i">0.00 A</div></div>
    <div class="card">Güç<div class="val" id="p">0.00 W</div></div>
    <div class="card">Çekilen mAh<div class="val" id="mah">0.0</div></div>
    <div class="card">SoC (OCV)<div class="val soc" id="s1">%0.0</div></div>
    <div class="card">SoC (3-Nokta)<div class="val soc" id="s2">%0.0</div></div>
  </div>
  <div>
    <button class="btn b1" onclick="rec(1)">Kaydı Başlat</button>
    <button class="btn b2" onclick="rec(0)">Durdur</button>
    <a class="btn b3" href="/download">Excel CSV İndir</a>
  </div>
  <p id="st" style="color:#ffd740;font-size:.9em">Beklemede</p>
<script>
  function poll(){
    fetch('/data').then(r=>r.json()).then(d=>{
      mod.innerText=d.ina?d.mod:'INA219 BAGLI DEGIL';
      v.innerText=d.v.toFixed(2)+' V'; i.innerText=d.i.toFixed(2)+' A';
      p.innerText=d.p.toFixed(2)+' W'; mah.innerText=d.mah.toFixed(1)+' mAh';
      s1.innerText='%'+d.s1.toFixed(1); s2.innerText='%'+d.s2.toFixed(1);
      st.innerText=d.rec?'KAYDEDİLİYOR...':'Beklemede';
    }).catch(()=>{}).finally(()=>setTimeout(poll,1000));
  }
  function rec(s){
    if(s===1&&!confirm('Yeni kayıt başlatılacak, önceki CSV silinecek. Devam?'))return;
    fetch('/record?state='+s).catch(()=>{});
  }
  poll();
</script></body></html>
)rawliteral";

void handleData() {
    char json[200];
    snprintf(json, sizeof(json),
             "{\"ina\":%s,\"mod\":\"%s\",\"v\":%.3f,\"i\":%.3f,\"p\":%.3f,\"mah\":%.1f,\"s1\":%.1f,\"s2\":%.1f,\"rec\":%s}",
             inaReady ? "true" : "false", curMod, curV, curI, curP, drawnMah, socOCV, soc3Pt,
             isRecording ? "true" : "false");
    server.send(200, "application/json", json);
}

void handleRecord() {
    if (server.hasArg("state") && fsReady) {
        int s = server.arg("state").toInt();
        if (s == 1 && !isRecording) {
            File f = LittleFS.open(CSV_FILE_PATH, "w");
            if (f) {
                f.print("\xEF\xBB\xBF");
                f.println("Sure (dk);V_OC (V);V_yuk (V);Akim I (A);Guc P (W);Delta_t (s);Aralik enerjisi (J);Toplam enerji (J);Cekilen mAh;SoC_OCV (%);SoC_3Pt (%);Mod");
                f.close();
                recStartMs = millis(); lastLogSec = 0;
                prevLogP = -1.0f; totalEnergyJ = 0.0f; drawnMah = 0.0f;
                isRecording = true;
            }
        } else if (s == 0) {
            isRecording = false;
        }
    }
    server.send(200, "text/plain", "OK");
}

void handleDownload() {
    if (!fsReady || !LittleFS.exists(CSV_FILE_PATH)) {
        server.send(404, "text/plain", "Henuz kayit yok.");
        return;
    }
    File f = LittleFS.open(CSV_FILE_PATH, "r");
    server.sendHeader("Content-Disposition", "attachment; filename=SoC_Desarj.csv");
    server.streamFile(f, "text/csv");
    f.close();
}

// --- 8. SETUP & LOOP ---
void setup() {
    Serial.begin(115200);
    delay(200);

    Wire.begin(I2C_SDA, I2C_SCL); // Tek ortak I2C hatti (OLED + INA219)

    if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(0, 20);
        display.println("SoC Basliyor...");
        display.display();
    }

    fsReady = LittleFS.begin();

    if (ina219.begin()) {
        inaReady = true;
        ina219.setCalibration_32V_2A();
        Serial.println("INA219 hazir (D1/D2 ortak I2C).");
        float v0 = 0.0f, i0 = 0.0f;
        readINA219(v0, i0);
        for (int k = 0; k < FILTER_N; k++) { vBuf[k] = v0; iBuf[k] = i0; }
    } else {
        Serial.println("HATA: INA219 bulunamadi! (D1/D2 ve 3V3/GND kontrol et)");
    }

    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    dnsServer.start(53, "*", WiFi.softAPIP()); // Captive Portal: tum istekleri 192.168.4.1'e yonlendirir

    server.on("/",         []() { server.send_P(200, "text/html", INDEX_HTML); });
    server.on("/data",     handleData);
    server.on("/record",   handleRecord);
    server.on("/download", handleDownload);
    server.onNotFound([]() {
        server.sendHeader("Location", "http://192.168.4.1/", true);
        server.send(302, "text/plain", "");
    });
    server.begin();
}

void loop() {
    dnsServer.processNextRequest();
    server.handleClient();

    static unsigned long tSample = 0, tUpdate = 0;
    unsigned long now = millis();

    if (now - tSample >= 100 && inaReady) {
        tSample = now;
        readINA219(vBuf[bufIdx], iBuf[bufIdx]);
        bufIdx = (bufIdx + 1) % FILTER_N;
    }

    if (now - tUpdate >= 1000) {
        tUpdate = now;
        updateMeasurements();
        updateOLED();
        logCsvRow();
    }
}
