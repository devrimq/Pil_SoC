#include <Arduino.h>
#include <Wire.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <LittleFS.h>
#include <Adafruit_INA219.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// --- I2C PIN TANIMLARI ---
#define OLED_SDA D2
#define OLED_SCL D1

#define INA_SDA  D4
#define INA_SCL  D5

// --- DONANIM VE EKRAN TANIMLARI ---
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
Adafruit_INA219 ina219(0x40);
ESP8266WebServer server(80);

// --- WI-FI (SOFT AP) AYARLARI ---
const char* AP_SSID = "Pil_SoC";
const char* AP_PASS = "12345678";

// --- KALIBRASYON CARPANLARI ---
const float V_CAL_FACTOR = 1.000f;
const float V_CAL_OFFSET = 0.000f;
const float I_CAL_FACTOR = 1.000f;
const float I_CAL_OFFSET = 0.000f;

// --- MOD ESIKLERI ---
const float V_NO_BATTERY_THRESHOLD = 1.50f; // Pil yok esigi (Volt)
const float I_LOAD_THRESHOLD       = 0.02f; // Bosta / Yukte gecis esigi (Amper)

// --- YONTEM 1: SABIT IC DIRENC VE GERCEK OCV-SoC TABLOSU (4_Arduino_Tablosu) ---
const float R_TOP = 1.563f;

struct OcvPoint {
    float voc;
    float soc;
};

const OcvPoint ocvTable[] = {
    {3.00f,   0.0f},
    {3.06f,   2.1f},
    {3.28f,   3.7f},
    {3.43f,   6.1f},
    {3.48f,  13.5f},
    {3.54f,  21.2f},
    {3.58f,  29.1f},
    {3.61f,  37.2f},
    {3.64f,  45.4f},
    {3.68f,  53.8f},
    {3.74f,  62.5f},
    {3.82f,  71.4f},
    {3.90f,  80.7f},
    {3.94f,  90.2f},
    {4.01f, 100.0f}
};
const int OCV_TABLE_SIZE = sizeof(ocvTable) / sizeof(ocvTable[0]);

// --- YONTEM 2: 3 NOKTALI DOGRUSAL ENTERPOLASYON IZGARA TABLOSU (53 GERCEK OLCUM) ---
struct GridPoint {
    float v_yuk;
    float i_yuk;
    float soc;
};

const GridPoint gridData[] = {
    // 0 dk - %100.0 (4.7 Ohm)
    {3.03f, 0.62f, 100.0f},
    // 15 dk - %90.2 (10, 4.7, 3.3, 2.2 Ohm)
    {3.42f, 0.34f,  90.2f}, {2.93f, 0.61f,  90.2f}, {2.72f, 0.79f,  90.2f}, {2.33f, 1.02f,  90.2f},
    // 30 dk - %80.7
    {3.38f, 0.33f,  80.7f}, {2.97f, 0.60f,  80.7f}, {2.69f, 0.77f,  80.7f}, {2.31f, 1.01f,  80.7f},
    // 45 dk - %71.4
    {3.32f, 0.33f,  71.4f}, {2.91f, 0.59f,  71.4f}, {2.64f, 0.76f,  71.4f}, {2.27f, 1.00f,  71.4f},
    // 60 dk - %62.5
    {3.25f, 0.32f,  62.5f}, {2.85f, 0.58f,  62.5f}, {2.59f, 0.74f,  62.5f}, {2.22f, 0.97f,  62.5f},
    // 75 dk - %53.8
    {3.19f, 0.32f,  53.8f}, {2.79f, 0.57f,  53.8f}, {2.53f, 0.73f,  53.8f}, {2.17f, 0.95f,  53.8f},
    // 90 dk - %45.4
    {3.16f, 0.31f,  45.4f}, {2.78f, 0.56f,  45.4f}, {2.51f, 0.72f,  45.4f}, {2.15f, 0.94f,  45.4f},
    // 105 dk - %37.2
    {3.14f, 0.31f,  37.2f}, {2.75f, 0.56f,  37.2f}, {2.49f, 0.72f,  37.2f}, {2.14f, 0.94f,  37.2f},
    // 120 dk - %29.1
    {3.11f, 0.31f,  29.1f}, {2.73f, 0.55f,  29.1f}, {2.48f, 0.71f,  29.1f}, {2.12f, 0.93f,  29.1f},
    // 135 dk - %21.2
    {3.06f, 0.30f,  21.2f}, {2.69f, 0.55f,  21.2f}, {2.46f, 0.70f,  21.2f}, {2.10f, 0.92f,  21.2f},
    // 150 dk - %13.5
    {3.01f, 0.30f,  13.5f}, {2.65f, 0.53f,  13.5f}, {2.39f, 0.69f,  13.5f}, {2.05f, 0.87f,  13.5f},
    // 165 dk - %6.1
    {2.97f, 0.30f,   6.1f}, {2.61f, 0.53f,   6.1f}, {2.37f, 0.68f,   6.1f}, {2.03f, 0.89f,   6.1f},
    // 170 dk - %3.7
    {2.83f, 0.28f,   3.7f}, {2.49f, 0.50f,   3.7f}, {2.25f, 0.65f,   3.7f}, {1.93f, 0.84f,   3.7f},
    // 174 dk - %2.1
    {2.65f, 0.26f,   2.1f}, {2.33f, 0.47f,   2.1f}, {2.09f, 0.61f,   2.1f}, {1.80f, 0.79f,   2.1f}
};
const int GRID_SIZE = sizeof(gridData) / sizeof(gridData[0]);

const float V_MIN = 1.80f, V_MAX = 3.45f;
const float I_MIN = 0.25f, I_MAX = 1.05f;

// --- FILTRE VE SISTEM DEGISKENLERI ---
enum MeasureMode {
    MODE_NO_BATTERY,
    MODE_IDLE,
    MODE_LOADED
};

const int FILTER_SAMPLES = 10;
float vBuffer[FILTER_SAMPLES];
float iBuffer[FILTER_SAMPLES];
int bufIndex = 0;

struct SoC3PtDetail {
    float s1, s2, s3;
    float w1, w2, w3;
    const char* method;
};

float currentV      = 0.0f;
float currentI      = 0.0f;
float currentP      = 0.0f;
float currentVocEst = 0.0f;
float socOCV        = 0.0f;
float soc3Pt        = 0.0f;
MeasureMode currentMode = MODE_NO_BATTERY;
SoC3PtDetail last3Pt    = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, "PIL_YOK"};

bool isRecording = false;
bool inaReady    = false;
bool fsReady     = false;
unsigned long recordStartTime  = 0;
unsigned long lastUpdateMillis = 0;
const char* CSV_FILE_PATH = "/desarj_kayit.csv";

const char* modeText(MeasureMode m) {
    switch (m) {
        case MODE_LOADED: return "YUK ALTINDA";
        case MODE_IDLE:   return "BOSTA (VOC)";
        default:          return "PIL YOK";
    }
}

const char* modeCsvText(MeasureMode m) {
    switch (m) {
        case MODE_LOADED: return "YUK";
        case MODE_IDLE:   return "BOSTA";
        default:          return "PIL_YOK";
    }
}

// --- INA219 ORTAK OKUMA FONKSIYONU ---
void readINA219Sample(float &outV, float &outI) {
    Wire.begin(INA_SDA, INA_SCL);
    float busV     = ina219.getBusVoltage_V();
    float shuntV   = ina219.getShuntVoltage_mV() / 1000.0f;
    float totalV   = busV + shuntV;
    float currentA = ina219.getCurrent_mA() / 1000.0f;

    if (currentA < 0.0f) currentA = -currentA;
    if (currentA < 0.005f) currentA = 0.0f;
    if (totalV < 0.0f) totalV = 0.0f;

    outV = (totalV * V_CAL_FACTOR) + V_CAL_OFFSET;
    outI = (currentA * I_CAL_FACTOR) + I_CAL_OFFSET;
}

// --- HESAPLAMA FONKSIYONLARI ---
float hesaplaSoC_OCV(float v_yuk, float i_yuk) {
    if (v_yuk < V_NO_BATTERY_THRESHOLD) return 0.0f;

    float v_oc = v_yuk + (i_yuk * R_TOP);

    if (v_oc <= ocvTable[0].voc) return ocvTable[0].soc;
    if (v_oc >= ocvTable[OCV_TABLE_SIZE - 1].voc) return ocvTable[OCV_TABLE_SIZE - 1].soc;

    for (int i = 0; i < OCV_TABLE_SIZE - 1; i++) {
        if (v_oc >= ocvTable[i].voc && v_oc <= ocvTable[i + 1].voc) {
            float oran = (v_oc - ocvTable[i].voc) / (ocvTable[i + 1].voc - ocvTable[i].voc);
            return ocvTable[i].soc + oran * (ocvTable[i + 1].soc - ocvTable[i].soc);
        }
    }
    return 0.0f;
}

float hesaplaSoC_3Nokta(float v_yuk, float i_yuk) {
    if (v_yuk < V_NO_BATTERY_THRESHOLD) return 0.0f;

    float minDist[3] = {1e9f, 1e9f, 1e9f};
    int minIdx[3]    = {0, 0, 0};

    float vNorm = (v_yuk - V_MIN) / (V_MAX - V_MIN);
    float iNorm = (i_yuk - I_MIN) / (I_MAX - I_MIN);

    for (int k = 0; k < GRID_SIZE; k++) {
        float gvNorm = (gridData[k].v_yuk - V_MIN) / (V_MAX - V_MIN);
        float giNorm = (gridData[k].i_yuk - I_MIN) / (I_MAX - I_MIN);

        float dv = vNorm - gvNorm;
        float di = iNorm - giNorm;
        float dist = sqrtf(dv * dv + di * di);

        if (dist < minDist[0]) {
            minDist[2] = minDist[1]; minIdx[2] = minIdx[1];
            minDist[1] = minDist[0]; minIdx[1] = minIdx[0];
            minDist[0] = dist;       minIdx[0] = k;
        } else if (dist < minDist[1]) {
            minDist[2] = minDist[1]; minIdx[2] = minIdx[1];
            minDist[1] = dist;       minIdx[1] = k;
        } else if (dist < minDist[2]) {
            minDist[2] = dist;       minIdx[2] = k;
        }
    }

    if (minDist[0] < 0.0001f) {
        last3Pt = {gridData[minIdx[0]].soc, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, "TAM_NOKTA"};
        return gridData[minIdx[0]].soc;
    }

    // 3 nokta arasinda dogrusal (barisantrik / duzlem) katsayi cozumu:
    // w1*V1 + w2*V2 + w3*V3 = V,  w1*I1 + w2*I2 + w3*I3 = I,  w1 + w2 + w3 = 1
    float v1 = (gridData[minIdx[0]].v_yuk - V_MIN) / (V_MAX - V_MIN);
    float i1 = (gridData[minIdx[0]].i_yuk - I_MIN) / (I_MAX - I_MIN);
    float v2 = (gridData[minIdx[1]].v_yuk - V_MIN) / (V_MAX - V_MIN);
    float i2 = (gridData[minIdx[1]].i_yuk - I_MIN) / (I_MAX - I_MIN);
    float v3 = (gridData[minIdx[2]].v_yuk - V_MIN) / (V_MAX - V_MIN);
    float i3 = (gridData[minIdx[2]].i_yuk - I_MIN) / (I_MAX - I_MIN);

    float det = (v1 - v3) * (i2 - i3) - (v2 - v3) * (i1 - i3);
    if (fabsf(det) > 1e-4f) {
        float w1 = ((i2 - i3) * (vNorm - v3) + (v3 - v2) * (iNorm - i3)) / det;
        float w2 = ((i3 - i1) * (vNorm - v3) + (v1 - v3) * (iNorm - i3)) / det;
        float w3 = 1.0f - w1 - w2;

        // Ucgenin icinde veya yakininda ise dogrusal katsayilari kullan
        if (w1 >= -0.5f && w1 <= 1.5f && w2 >= -0.5f && w2 <= 1.5f && w3 >= -0.5f && w3 <= 1.5f) {
            last3Pt = {
                gridData[minIdx[0]].soc, gridData[minIdx[1]].soc, gridData[minIdx[2]].soc,
                w1, w2, w3, "DOGRUSAL"
            };
            float linearSoC = w1 * gridData[minIdx[0]].soc
                            + w2 * gridData[minIdx[1]].soc
                            + w3 * gridData[minIdx[2]].soc;
            return constrain(linearSoC, 0.0f, 100.0f);
        }
    }

    // Yedek (3 nokta dogrusal dizilmisse veya izgara disindaysa): mesafe agirlikli (IDW)
    float rawW[3];
    float sumWeights = 0.0f;
    for (int j = 0; j < 3; j++) {
        rawW[j] = 1.0f / (minDist[j] + 1e-5f);
        sumWeights += rawW[j];
    }
    float nw0 = rawW[0] / sumWeights;
    float nw1 = rawW[1] / sumWeights;
    float nw2 = rawW[2] / sumWeights;

    last3Pt = {
        gridData[minIdx[0]].soc, gridData[minIdx[1]].soc, gridData[minIdx[2]].soc,
        nw0, nw1, nw2, "IDW"
    };

    float result = nw0 * gridData[minIdx[0]].soc
                 + nw1 * gridData[minIdx[1]].soc
                 + nw2 * gridData[minIdx[2]].soc;
    return constrain(result, 0.0f, 100.0f);
}

// --- OLED EKRAN GUNCELLEME (D1/D2 HATTINA GECER) ---
void updateOLED() {
    Wire.begin(OLED_SDA, OLED_SCL);
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);

    display.setCursor(0, 0);
    if (!inaReady) {
        display.print("INA219 BAGLI DEGIL!");
    } else {
        display.printf("MOD: %s", modeText(currentMode));
    }

    display.setCursor(0, 14);
    display.printf("V: %.2fV  I: %.2fA", currentV, currentI);

    display.setCursor(0, 28);
    display.printf("SoC (OCV) : %%%.1f", socOCV);

    display.setCursor(0, 40);
    display.printf("SoC (3-Pt): %%%.1f", soc3Pt);

    display.setCursor(0, 54);
    if (isRecording) {
        display.print("KAYIT AKTIF | .4.1");
    } else {
        display.print("Pil_SoC | 192.168.4.1");
    }

    display.display();
}

// --- WEB ARAYUZU (HTML & API) ---
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Pil SoC - 18650 Analiz</title>
<style>
  body { font-family: Arial, sans-serif; background: #121212; color: #fff; text-align: center; margin: 0; padding: 15px; }
  h2 { color: #00e676; margin: 4px 0; }
  .badge { display: inline-block; padding: 5px 12px; border-radius: 999px; background: #263238; color: #ffd740; font-size: 0.9em; font-weight: bold; margin-top: 6px; }
  .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; max-width: 420px; margin: 15px auto; }
  .card { background: #1e1e1e; padding: 14px; border-radius: 10px; border: 1px solid #333; }
  .val { font-size: 1.55em; font-weight: bold; color: #4fc3f7; margin-top: 5px; }
  .soc { color: #00e676; }
  .btn { padding: 12px 16px; font-size: 0.95em; border: none; border-radius: 8px; cursor: pointer; margin: 5px; font-weight: bold; }
  .btn-start { background: #00c853; color: #000; }
  .btn-stop { background: #ff5252; color: #fff; }
  .btn-dl { background: #2979ff; color: #fff; text-decoration: none; display: inline-block; }
</style>
</head>
<body>
  <h2>Pil SoC</h2>
  <small>18650 Batarya Doluluk Analiz Sistemi</small><br>
  <div class="badge" id="mod">--</div>
  <div class="grid">
    <div class="card">Gerilim<div class="val" id="v">0.00 V</div></div>
    <div class="card">Akım<div class="val" id="i">0.00 A</div></div>
    <div class="card">Anlık Güç<div class="val" id="p">0.00 W</div></div>
    <div class="card">Kayıt Durumu<div class="val" id="rec" style="font-size:1.1em;color:#ffd740;">Beklemede</div></div>
    <div class="card">SoC (OCV)<div class="val soc" id="soc1">%0.0</div></div>
    <div class="card">SoC (3-Nokta)<div class="val soc" id="soc2">%0.0</div></div>
  </div>
  <div>
    <button class="btn btn-start" onclick="toggleRec(1)">Kaydı Başlat</button>
    <button class="btn btn-stop" onclick="toggleRec(0)">Durdur</button>
    <a class="btn btn-dl" href="/download">CSV İndir</a>
  </div>
<script>
  function updateData() {
    fetch('/data').then(r => r.json()).then(d => {
      document.getElementById('mod').innerText = d.ina ? d.mod : 'INA219 BAGLI DEGIL';
      document.getElementById('v').innerText = d.v.toFixed(2) + ' V';
      document.getElementById('i').innerText = d.i.toFixed(2) + ' A';
      document.getElementById('p').innerText = d.p.toFixed(2) + ' W';
      document.getElementById('soc1').innerText = '%' + d.soc1.toFixed(1);
      document.getElementById('soc2').innerText = '%' + d.soc2.toFixed(1);
      document.getElementById('rec').innerText = d.rec ? 'KAYDEDİLİYOR' : 'Beklemede';
    }).catch(() => {}).finally(() => {
      setTimeout(updateData, 1000);
    });
  }
  function toggleRec(state) {
    if (state === 1 && !confirm('Yeni kayıt başlatılacak ve önceki CSV dosyası silinecek. Devam edilsin mi?')) return;
    fetch('/record?state=' + state).catch(() => {});
  }
  updateData();
</script>
</body>
</html>
)rawliteral";

void handleRoot() {
    server.send_P(200, "text/html", INDEX_HTML);
}

void handleData() {
    char json[200];
    snprintf(json, sizeof(json),
             "{\"ina\":%s,\"mod\":\"%s\",\"v\":%.3f,\"i\":%.3f,\"p\":%.3f,\"soc1\":%.2f,\"soc2\":%.2f,\"rec\":%s}",
             inaReady ? "true" : "false",
             modeText(currentMode),
             currentV, currentI, currentP, socOCV, soc3Pt,
             isRecording ? "true" : "false");
    server.send(200, "application/json", json);
}

void handleRecord() {
    if (server.hasArg("state") && fsReady) {
        int state = server.arg("state").toInt();
        if (state == 1 && !isRecording) {
            File f = LittleFS.open(CSV_FILE_PATH, "w");
            if (f) {
                // UTF-8 BOM + Turkce Excel uyumlu (;) ayiricili baslik
                f.print("\xEF\xBB\xBF");
                f.println("Sure_sn;Sure_dk;Mod;V_yuk_V;Akim_A;Guc_W;V_OC_tahmin_V;SoC_OCV_Yuzde;Komsu1_SoC;w1;Komsu2_SoC;w2;Komsu3_SoC;w3;Yontem_3Pt;SoC_3Pt_Yuzde");
                f.close();
                recordStartTime = millis();
                isRecording = true;
            }
        } else if (state == 0) {
            isRecording = false;
        }
    }
    server.send(200, "text/plain", "OK");
}

void handleDownload() {
    if (!fsReady || !LittleFS.exists(CSV_FILE_PATH)) {
        server.send(404, "text/plain", "Henuz kayit dosyasi olusturulmadi.");
        return;
    }
    File f = LittleFS.open(CSV_FILE_PATH, "r");
    server.sendHeader("Content-Disposition", "attachment; filename=Pil_SoC_Veriler.csv");
    server.streamFile(f, "text/csv");
    f.close();
}

// --- SETUP & LOOP ---
void setup() {
    Serial.begin(115200);
    delay(200);

    // 1. OLED Baslat (D1/D2)
    Wire.begin(OLED_SDA, OLED_SCL);
    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        Serial.println("OLED bulunamadi!");
    } else {
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(0, 16);
        display.println("Pil SoC Basliyor...");
        display.setCursor(0, 32);
        display.print("AP: ");
        display.println(AP_SSID);
        display.display();
    }

    fsReady = LittleFS.begin();
    if (!fsReady) {
        Serial.println("HATA: LittleFS baslatilamadi!");
    }

    // 2. INA219 Baslat (D4/D5)
    Wire.begin(INA_SDA, INA_SCL);
    if (ina219.begin()) {
        inaReady = true;
        ina219.setCalibration_32V_2A();
        Serial.println("INA219 basariyla baslatildi (D4/D5).");

        float initV = 0.0f, initI = 0.0f;
        readINA219Sample(initV, initI);
        for (int i = 0; i < FILTER_SAMPLES; i++) {
            vBuffer[i] = initV;
            iBuffer[i] = initI;
        }
    } else {
        inaReady = false;
        Serial.println("HATA: INA219 bulunamadi! (D4/D5 pinlerini kontrol edin)");
    }

    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.print("AP: ");
    Serial.print(AP_SSID);
    Serial.print(" | IP: ");
    Serial.println(WiFi.softAPIP());

    server.on("/", handleRoot);
    server.on("/data", handleData);
    server.on("/record", handleRecord);
    server.on("/download", handleDownload);
    server.begin();
}

void loop() {
    server.handleClient();

    static unsigned long lastSampleMillis = 0;
    if (millis() - lastSampleMillis >= 100) {
        lastSampleMillis = millis();

        if (inaReady) {
            float rawV = 0.0f, rawI = 0.0f;
            readINA219Sample(rawV, rawI);
            vBuffer[bufIndex] = rawV;
            iBuffer[bufIndex] = rawI;
            bufIndex = (bufIndex + 1) % FILTER_SAMPLES;
        }
    }

    if (millis() - lastUpdateMillis >= 1000) {
        lastUpdateMillis = millis();

        if (inaReady) {
            float sumV = 0.0f, sumI = 0.0f;
            for (int i = 0; i < FILTER_SAMPLES; i++) {
                sumV += vBuffer[i];
                sumI += iBuffer[i];
            }

            currentV = sumV / FILTER_SAMPLES;
            currentI = sumI / FILTER_SAMPLES;
            currentP = currentV * currentI;

            if (currentV < V_NO_BATTERY_THRESHOLD) {
                currentMode   = MODE_NO_BATTERY;
                currentVocEst = 0.0f;
                socOCV        = 0.0f;
                soc3Pt        = 0.0f;
                last3Pt       = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, "PIL_YOK"};
            } else if (currentI < I_LOAD_THRESHOLD) {
                currentMode   = MODE_IDLE;
                currentVocEst = currentV;
                socOCV        = hesaplaSoC_OCV(currentV, 0.0f);
                soc3Pt        = socOCV; // Bosta 3-nokta sapmasini engeller
                last3Pt       = {socOCV, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, "BOSTA"};
            } else {
                currentMode   = MODE_LOADED;
                currentVocEst = currentV + (currentI * R_TOP);
                socOCV        = hesaplaSoC_OCV(currentV, currentI);
                soc3Pt        = hesaplaSoC_3Nokta(currentV, currentI);
            }

            Serial.printf("[%s] V: %.2fV | I: %.2fA | Voc: %.2fV | SoC_OCV: %.1f%% | SoC_3Pt: %.1f%% (%s)\n",
                          modeCsvText(currentMode), currentV, currentI, currentVocEst,
                          socOCV, soc3Pt, last3Pt.method);
        }

        updateOLED();

        if (isRecording && inaReady && fsReady) {
            File f = LittleFS.open(CSV_FILE_PATH, "a");
            if (f) {
                unsigned long elapsedSec = (millis() - recordStartTime) / 1000;
                float elapsedMin = elapsedSec / 60.0f;
                char line[220];
                snprintf(line, sizeof(line),
                         "%lu;%.2f;%s;%.3f;%.3f;%.3f;%.3f;%.2f;%.1f;%.4f;%.1f;%.4f;%.1f;%.4f;%s;%.2f\n",
                         elapsedSec, elapsedMin, modeCsvText(currentMode),
                         currentV, currentI, currentP, currentVocEst, socOCV,
                         last3Pt.s1, last3Pt.w1, last3Pt.s2, last3Pt.w2, last3Pt.s3, last3Pt.w3,
                         last3Pt.method, soc3Pt);
                // Turkce Excel'de cift tiklamayla sayi olarak acilmasi icin '.' -> ','
                for (char* p = line; *p; p++) {
                    if (*p == '.') *p = ',';
                }
                f.print(line);
                f.close();
            }
        }
    }
}
