// NMEA2000 -> MQTT/MQTTS Gateway fuer ESP32
// CAN (VP230 / SN65HVD230, passiv), Fast-Packet-Reassemblierung, Dekodierung,
// SD-Log (SPI), GPIO-Sensoren/Aktoren, Web-Konfiguration.

#include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#include <PubSubClient.h>
#include <SPI.h>
#include <SD.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <driver/twai.h>
#include <time.h>
#include <string.h>

static const char* CFG_PATH = "/config.json";
static const int MAX_SENS = 16;
static const int MAX_FP = 16;
static const int PUB_SLOTS = 256;

// ESP32 (WROOM-32) GPIO-Tabellen
static const uint8_t OUT_PINS[] = {0,2,4,5,12,13,14,15,16,17,18,19,21,22,23,25,26,27,32,33};
static const uint8_t IN_ONLY[]  = {34,35,36,39};
static const uint8_t ADC_PINS[] = {32,33,34,35,36,39};   // ADC1: nutzbar bei aktivem WLAN
static const uint8_t RES_PINS[] = {1,3,6,7,8,9,10,11};   // UART0 und Flash

static bool inList(int p, const uint8_t* l, size_t n) { for (size_t i = 0; i < n; i++) if (l[i] == p) return true; return false; }
static bool validPin(int p)  { return inList(p, OUT_PINS, sizeof OUT_PINS) || inList(p, IN_ONLY, sizeof IN_ONLY); }
static bool inputOnly(int p) { return inList(p, IN_ONLY, sizeof IN_ONLY); }
static bool adcPin(int p)    { return inList(p, ADC_PINS, sizeof ADC_PINS); }
static bool knownType(const String& t) {
  return t == "digital_in" || t == "digital_out" || t == "analog_in" || t == "pulse" || t == "ds18b20";
}

static const char* DEFAULT_CFG = R"({
 "wifi":{"ssid":"","pass":"","dhcp":true,"ip":"","gw":"","mask":"","dns":""},
 "mqtt":{"host":"broker.local","port":1883,"tls":false,"insecure":false,"user":"","pass":"",
         "client":"n2k-gw","prefix":"n2k","throttle_ms":1000,"raw":false,"ca":""},
 "can":{"tx":21,"rx":22},
 "sd":{"enabled":false,"cs":5,"sck":18,"miso":19,"mosi":23},
 "gpio":[]
})";

DynamicJsonDocument cfg(12288);
DynamicJsonDocument msgDoc(3072);
AsyncWebServer web(80);

WiFiClient plainNet;
WiFiClientSecure tlsNet;
PubSubClient mqPlain(plainNet);
PubSubClient mqTls(tlsNet);
PubSubClient* mq = &mqPlain;
String caPem;
String mqttHost;
String lastErr;
uint32_t nextMqttTry = 0;
bool apActive = false;
uint32_t lastWifiOkMs = 0;
const uint32_t AP_TIMEOUT_MS = 30000;
const char* AP_PASS = "n2k-setup";
String apSsid;

uint32_t framesRx = 0, framesDecoded = 0, msgsPublished = 0;
uint32_t restartAt = 0;
bool restartPending = false;

bool sdOk = false;
File logFile;
String logName;
uint32_t lastFlush = 0;

uint32_t slotKey[PUB_SLOTS];
uint32_t slotTime[PUB_SLOTS];

struct FastPacket {
  bool active = false;
  uint8_t src = 0, dst = 0, prio = 0, lastFrame = 0;
  uint32_t pgn = 0;
  uint16_t total = 0, got = 0;
  uint8_t buf[223];
};
FastPacket fp[MAX_FP];

// Laufzeitdaten der Sensoren/Aktoren (Index = Position in cfg["gpio"])
struct Rt { uint32_t nextRun = 0, lastCount = 0, lastMs = 0, convReady = 0; uint8_t phase = 0; };
Rt rt[MAX_SENS];
volatile uint32_t pulses[MAX_SENS];
float sensorVal[MAX_SENS];
uint8_t outState[MAX_SENS];
OneWire* owOf[40];
DallasTemperature* dtOf[40];
int ordOf[MAX_SENS];

// ---------- Hilfsfunktionen ----------
static inline uint16_t u16(const uint8_t* d, int o) { return d[o] | (d[o + 1] << 8); }
static inline int16_t  i16(const uint8_t* d, int o) { return (int16_t)u16(d, o); }
static inline uint32_t u32(const uint8_t* d, int o) {
  return (uint32_t)d[o] | ((uint32_t)d[o + 1] << 8) | ((uint32_t)d[o + 2] << 16) | ((uint32_t)d[o + 3] << 24);
}
static inline int32_t i32(const uint8_t* d, int o) { return (int32_t)u32(d, o); }
const double RAD2DEG = 57.29577951308232;
const double MS2KN = 1.943844;

String toHex(const uint8_t* d, size_t n) {
  String s;
  char b[3];
  for (size_t i = 0; i < n; i++) { snprintf(b, sizeof b, "%02X", d[i]); s += b; }
  return s;
}

String timestampStr() {
  time_t t;
  time(&t);
  if (t < 1600000000) return String(millis()) + "ms";
  struct tm tmv;
  gmtime_r(&t, &tmv);
  char buf[32];
  strftime(buf, sizeof buf, "%Y-%m-%dT%H:%M:%SZ", &tmv);
  return String(buf);
}

bool parseAddr(const String& hex, uint8_t* a) {
  if (hex.length() != 16) return false;
  for (int i = 0; i < 8; i++) {
    char b[3] = {hex[i * 2], hex[i * 2 + 1], 0};
    a[i] = (uint8_t)strtoul(b, nullptr, 16);
  }
  return true;
}

// ---------- Pinbelegung und Validierung ----------
// Fuellt own[] mit dem Besitzer je GPIO und liefert eine Fehlermeldung oder "".
String buildPins(JsonObjectConst c, String* own) {
  for (int p = 0; p < 40; p++) own[p] = "";
  for (size_t i = 0; i < sizeof RES_PINS; i++) own[RES_PINS[i]] = "reserviert";
  String err;
  auto claim = [&](int pin, const String& who, int need) {
    if (!err.isEmpty()) return;
    if (!validPin(pin)) { err = "GPIO " + String(pin) + " ist ungueltig oder reserviert (" + who + ")"; return; }
    if (need == 1 && inputOnly(pin)) { err = "GPIO " + String(pin) + " ist nur Eingang (" + who + ")"; return; }
    if (need == 2 && !adcPin(pin)) { err = "GPIO " + String(pin) + " ist kein ADC1-Pin (" + who + ")"; return; }
    if (own[pin].length()) { err = "GPIO " + String(pin) + " doppelt belegt: " + own[pin] + " / " + who; return; }
    own[pin] = who;
  };
  claim(c["can"]["tx"] | -1, "CAN TX", 1);
  claim(c["can"]["rx"] | -1, "CAN RX", 0);
  if (c["sd"]["enabled"] | false) {
    claim(c["sd"]["cs"] | -1, "SD CS", 1);
    claim(c["sd"]["sck"] | -1, "SD SCK", 1);
    claim(c["sd"]["miso"] | -1, "SD MISO", 0);
    claim(c["sd"]["mosi"] | -1, "SD MOSI", 1);
  }
  JsonArrayConst g = c["gpio"].as<JsonArrayConst>();
  if (g.size() > MAX_SENS) return "Maximal " + String(MAX_SENS) + " Eintraege erlaubt";
  String names[MAX_SENS];
  size_t i = 0;
  for (JsonVariantConst v : g) {
    JsonObjectConst s = v.as<JsonObjectConst>();
    String name = String(s["name"] | "");
    String type = String(s["type"] | "digital_in");
    int pin = s["pin"] | -1;
    if (!name.length()) return "Eintrag " + String(i + 1) + ": Name fehlt";
    for (unsigned k = 0; k < name.length(); k++) {
      char ch = name[k];
      if (!isalnum(ch) && ch != '_' && ch != '-') return "Name '" + name + "' enthaelt ungueltige Zeichen";
    }
    for (size_t j = 0; j < i; j++) if (names[j] == name) return "Name '" + name + "' ist doppelt";
    names[i++] = name;
    if (!knownType(type)) return "Typ '" + type + "' unbekannt";
    if (type == "ds18b20") {
      if (!(validPin(pin) && own[pin] == "1-Wire")) claim(pin, "1-Wire", 0);
    } else {
      int need = type == "digital_out" ? 1 : (type == "analog_in" ? 2 : 0);
      claim(pin, "Sensor " + name, need);
    }
    if (!err.isEmpty()) return err;
  }
  return "";
}

// ---------- Konfiguration ----------
void loadConfig() {
  bool ok = false;
  if (LittleFS.exists(CFG_PATH)) {
    File f = LittleFS.open(CFG_PATH, "r");
    if (f) ok = deserializeJson(cfg, f) == DeserializationError::Ok;
    f.close();
  }
  if (!ok) {
    cfg.clear();
    deserializeJson(cfg, DEFAULT_CFG);
  }
}

String prefix() { return String(cfg["mqtt"]["prefix"] | "n2k"); }
bool mqttReady() { return mq->connected(); }

JsonObject sensorCfg(size_t idx) {
  JsonArray g = cfg["gpio"].as<JsonArray>();
  if (idx >= g.size()) return JsonObject();
  return g[idx].as<JsonObject>();
}

// ---------- NMEA2000 Dekodierung ----------
bool isFastPacket(uint32_t pgn) {
  switch (pgn) {
    case 126996: case 127489: case 127493: case 127496: case 127497: case 127498:
    case 127506: case 127507: case 127513: case 129029: case 129038: case 129039:
    case 129040: case 129041: case 129044: case 129284: case 129285: case 129540:
    case 129794: case 129795: case 129796: case 129797: case 129809: case 129810:
    case 130074: case 130820:
      return true;
    default:
      return false;
  }
}

bool decodePgn(uint32_t pgn, const uint8_t* d, size_t len, JsonObject o) {
  switch (pgn) {
    case 129025:  // Position, Rapid Update
      if (len < 8) return false;
      if (i32(d, 0) != 0x7FFFFFFF) o["lat"] = i32(d, 0) * 1e-7;
      if (i32(d, 4) != 0x7FFFFFFF) o["lon"] = i32(d, 4) * 1e-7;
      return true;

    case 129026:  // COG & SOG, Rapid Update
      if (len < 6) return false;
      o["sid"] = d[0];
      o["cog_ref"] = d[1] & 0x03;
      if (u16(d, 2) != 0xFFFF) o["cog_deg"] = u16(d, 2) * 0.0001 * RAD2DEG;
      if (u16(d, 4) != 0xFFFF) o["sog_kn"] = u16(d, 4) * 0.01 * MS2KN;
      return true;

    case 127251:  // Drehrate
      if (len < 5) return false;
      if (i32(d, 1) != 0x7FFFFFFF) o["rot_deg_s"] = i32(d, 1) * 3.125e-8 * RAD2DEG;
      return true;

    case 127250:  // Kurs
      if (len < 8) return false;
      o["sid"] = d[0];
      if (u16(d, 1) != 0xFFFF) o["heading_deg"] = u16(d, 1) * 0.0001 * RAD2DEG;
      o["ref"] = (d[7] & 0x03) == 0 ? "true" : "magnetic";
      return true;

    case 127245:  // Ruder
      if (len < 6) return false;
      o["instance"] = d[0];
      if (i16(d, 4) != 0x7FFF) o["position_deg"] = i16(d, 4) * 0.0001 * RAD2DEG;
      return true;

    case 127488:  // Motor, Rapid Update
      if (len < 3) return false;
      o["instance"] = d[0];
      if (u16(d, 1) != 0xFFFF) o["rpm"] = u16(d, 1) * 0.25;
      return true;

    case 127508:  // Batterie
      if (len < 7) return false;
      o["instance"] = d[0];
      if (u16(d, 1) != 0xFFFF) o["voltage_v"] = u16(d, 1) * 0.01;
      if (i16(d, 3) != 0x7FFF) o["current_a"] = i16(d, 3) * 0.1;
      if (u16(d, 5) != 0xFFFF) o["temp_c"] = u16(d, 5) * 0.01 - 273.15;
      return true;

    case 128259:  // Geschwindigkeit durchs Wasser
      if (len < 3) return false;
      if (u16(d, 1) != 0xFFFF) o["stw_kn"] = u16(d, 1) * 0.01 * MS2KN;
      return true;

    case 128267:  // Wassertiefe
      if (len < 5) return false;
      if (u32(d, 1) != 0xFFFFFFFF) o["depth_m"] = u32(d, 1) * 0.01;
      return true;

    case 130306: {  // Wind
      if (len < 6) return false;
      if (u16(d, 1) != 0xFFFF) o["wind_speed_kn"] = u16(d, 1) * 0.01 * MS2KN;
      if (u16(d, 3) != 0xFFFF) o["wind_angle_deg"] = u16(d, 3) * 0.0001 * RAD2DEG;
      static const char* refs[] = {"true_north", "magnetic", "apparent", "true_boat", "true_water"};
      uint8_t r = d[5] & 0x07;
      o["ref"] = r < 5 ? refs[r] : "other";
      return true;
    }

    case 130312:  // Temperatur
      if (len < 6) return false;
      o["sid"] = d[0];
      o["instance"] = d[1];
      o["source"] = d[2];
      if (u16(d, 3) != 0xFFFF) o["temp_c"] = u16(d, 3) * 0.01 - 273.15;
      return true;

    default:
      return false;
  }
}

// ---------- Veroeffentlichung ----------
void publishSensor(const String& name, float v, const String& unit) {
  if (!mqttReady()) return;
  DynamicJsonDocument d(256);
  d["ts"] = timestampStr();
  d["value"] = v;
  d["unit"] = unit;
  String out;
  serializeJson(d, out);
  String topic = prefix() + "/sensor/" + name;
  mq->publish(topic.c_str(), out.c_str());
}

void publishOutput(size_t idx) {
  JsonObject s = sensorCfg(idx);
  if (s.isNull() || String(s["type"] | "") != "digital_out" || !mqttReady()) return;
  String topic = prefix() + "/out/" + String(s["name"] | "") + "/state";
  mq->publish(topic.c_str(), outState[idx] ? "1" : "0", true);
}

bool setOutputByName(const String& name, bool on) {
  JsonArray g = cfg["gpio"].as<JsonArray>();
  for (size_t idx = 0; idx < g.size() && idx < MAX_SENS; idx++) {
    JsonObject s = g[idx].as<JsonObject>();
    if (String(s["type"] | "") != "digital_out" || String(s["name"] | "") != name) continue;
    int pin = s["pin"] | -1;
    if (!validPin(pin)) return false;
    digitalWrite(pin, on ? HIGH : LOW);
    outState[idx] = on ? 1 : 0;
    publishOutput(idx);
    return true;
  }
  return false;
}

// ---------- Nachrichten verarbeiten ----------
void onMessage(uint32_t pgn, uint8_t src, uint8_t dst, uint8_t prio, const uint8_t* d, size_t len) {
  framesRx++;
  uint32_t now = millis();

  if (sdOk && logFile) {
    String line = String(now) + "," + String(pgn) + "," + String(src) + "," + String(dst) + ","
                + String(prio) + "," + String(len) + "," + toHex(d, len);
    logFile.println(line);
  }

  if (!mqttReady()) return;

  uint32_t key = (pgn << 8) | src;
  uint32_t idx = (key * 2654435761u) >> 24;
  uint32_t thr = cfg["mqtt"]["throttle_ms"] | 1000;
  if (slotKey[idx] == key && now - slotTime[idx] < thr) return;
  slotKey[idx] = key;
  slotTime[idx] = now;

  msgDoc.clear();
  msgDoc["ts"] = timestampStr();
  msgDoc["pgn"] = pgn;
  msgDoc["src"] = src;
  msgDoc["dst"] = dst;
  msgDoc["prio"] = prio;
  msgDoc["len"] = len;
  JsonObject fields = msgDoc.createNestedObject("fields");
  bool decoded = decodePgn(pgn, d, len, fields);
  if (decoded) framesDecoded++;
  else msgDoc.remove("fields");
  if (!decoded || (cfg["mqtt"]["raw"] | false)) msgDoc["raw"] = toHex(d, len);

  String topic = prefix() + "/pgn/" + String(pgn) + "/" + String(src);
  String payload;
  serializeJson(msgDoc, payload);
  if (mq->publish(topic.c_str(), payload.c_str())) msgsPublished++;
}

// ---------- Fast-Packets ----------
void finishFast(FastPacket& p) {
  onMessage(p.pgn, p.src, p.dst, p.prio, p.buf, p.total);
  p.active = false;
}

void handleFrame(uint32_t id, const uint8_t* d, uint8_t len) {
  uint8_t prio = (id >> 26) & 0x07;
  uint8_t dp = (id >> 24) & 0x01;
  uint8_t pf = (id >> 16) & 0xFF;
  uint8_t ps = (id >> 8) & 0xFF;
  uint8_t src = id & 0xFF;
  uint32_t pgn;
  uint8_t dst = 0xFF;
  if (pf < 240) { pgn = (dp << 16) | (pf << 8); dst = ps; }
  else          { pgn = (dp << 16) | (pf << 8) | ps; }

  if (!isFastPacket(pgn)) {
    onMessage(pgn, src, dst, prio, d, len);
    return;
  }

  uint8_t frame = d[0] & 0x1F;
  int slot = -1;
  for (int i = 0; i < MAX_FP; i++)
    if (fp[i].active && fp[i].src == src && fp[i].pgn == pgn) { slot = i; break; }

  if (frame == 0) {
    if (slot < 0)
      for (int i = 0; i < MAX_FP; i++) if (!fp[i].active) { slot = i; break; }
    if (slot < 0 || len < 2) return;
    FastPacket& p = fp[slot];
    p.total = d[1];
    if (p.total > sizeof(p.buf)) return;
    p.active = true; p.src = src; p.pgn = pgn; p.dst = dst; p.prio = prio;
    p.lastFrame = 0;
    size_t n = min<size_t>(6, p.total);
    memcpy(p.buf, d + 2, n);
    p.got = n;
    if (p.got >= p.total) finishFast(p);
  } else {
    if (slot < 0) return;
    FastPacket& p = fp[slot];
    if (frame != (uint8_t)(p.lastFrame + 1)) { p.active = false; return; }
    p.lastFrame = frame;
    size_t n = min<size_t>(7, p.total - p.got);
    memcpy(p.buf + p.got, d + 1, n);
    p.got += n;
    if (p.got >= p.total) finishFast(p);
  }
}

// ---------- MQTT ----------
void mqttCallback(char* topic, byte* payload, unsigned int len) {
  String t(topic);
  String pre = prefix() + "/out/";
  if (!t.startsWith(pre) || !t.endsWith("/set")) return;
  String name = t.substring(pre.length(), t.length() - 4);
  String v;
  for (unsigned int k = 0; k < len; k++) v += (char)payload[k];
  v.toLowerCase();
  setOutputByName(name, v == "1" || v == "on" || v == "true");
}

void mqttSetup() {
  bool tls = cfg["mqtt"]["tls"] | false;
  mqttHost = String(cfg["mqtt"]["host"] | "");
  uint16_t port = cfg["mqtt"]["port"] | (tls ? 8883 : 1883);
  mq = tls ? &mqTls : &mqPlain;
  mqPlain.setBufferSize(2048);
  mqTls.setBufferSize(2048);
  mqPlain.setCallback(mqttCallback);
  mqTls.setCallback(mqttCallback);
  mq->setServer(mqttHost.c_str(), port);
  if (tls) {
    if (cfg["mqtt"]["insecure"] | false) {
      tlsNet.setInsecure();
    } else {
      caPem = String(cfg["mqtt"]["ca"] | "");
      if (caPem.length()) tlsNet.setCACert(caPem.c_str());
    }
  }
}

void mqttLoop() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!mq->connected()) {
    if (millis() < nextMqttTry) return;
    nextMqttTry = millis() + 5000;
    String cid = String(cfg["mqtt"]["client"] | "n2k-gw");
    String user = String(cfg["mqtt"]["user"] | "");
    String pass = String(cfg["mqtt"]["pass"] | "");
    String lwt = prefix() + "/status";
    if (mq->connect(cid.c_str(), user.c_str(), pass.c_str(), lwt.c_str(), 0, true, "offline")) {
      mq->publish(lwt.c_str(), "online", true);
      mq->subscribe((prefix() + "/out/+/set").c_str());
      for (size_t i = 0; i < MAX_SENS; i++) publishOutput(i);
    }
  }
  mq->loop();
}

// ---------- SD-Log (SPI) ----------
void sdSetup() {
  sdOk = false;
  if (!(cfg["sd"]["enabled"] | false)) return;
  int cs = cfg["sd"]["cs"] | 5, sck = cfg["sd"]["sck"] | 18;
  int miso = cfg["sd"]["miso"] | 19, mosi = cfg["sd"]["mosi"] | 23;
  SPI.begin(sck, miso, mosi, cs);
  if (!SD.begin(cs, SPI)) { Serial.println("SD: kein Zugriff"); return; }
  char name[24];
  for (int n = 1; n < 1000; n++) {
    snprintf(name, sizeof name, "/n2k_%03d.csv", n);
    if (!SD.exists(name)) break;
  }
  logName = name;
  logFile = SD.open(logName, FILE_WRITE);
  if (!logFile) return;
  logFile.println("ms,pgn,src,dst,prio,len,hex");
  sdOk = true;
}

// ---------- CAN (TWAI) ----------
void canSetup() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)(int)(cfg["can"]["tx"] | 21),
      (gpio_num_t)(int)(cfg["can"]["rx"] | 22),
      TWAI_MODE_LISTEN_ONLY);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_250KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK)
    Serial.println("CAN gestartet (250 kbit/s, listen-only)");
  else
    Serial.println("CAN-Fehler");
}

void canPoll() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    if (m.extd) handleFrame(m.identifier, m.data, m.data_length_code);
  }
}

// ---------- GPIO: Eingaenge, Ausgaenge, Sensoren ----------
void IRAM_ATTR pulseIsr(void* arg) { pulses[(intptr_t)arg]++; }

void gpioSetup() {
  for (int p = 0; p < 40; p++) { owOf[p] = nullptr; dtOf[p] = nullptr; }
  int dsCount[40] = {0};
  size_t i = 0;
  JsonArray g = cfg["gpio"].as<JsonArray>();
  for (JsonObject s : g) {
    if (i >= MAX_SENS) break;
    int pin = s["pin"] | -1;
    String type = String(s["type"] | "digital_in");
    String pull = String(s["pull"] | "none");
    if (validPin(pin)) {
      if (type == "digital_out") {
        pinMode(pin, OUTPUT);
        outState[i] = (s["init"] | 0) ? 1 : 0;
        digitalWrite(pin, outState[i] ? HIGH : LOW);
      } else if (type == "ds18b20") {
        if (!owOf[pin]) {
          owOf[pin] = new OneWire(pin);
          dtOf[pin] = new DallasTemperature(owOf[pin]);
          dtOf[pin]->begin();
          dtOf[pin]->setWaitForConversion(false);
        }
        ordOf[i] = dsCount[pin]++;
      } else {
        uint8_t mode = INPUT;
        if (pull == "up") mode = INPUT_PULLUP;
        else if (pull == "down") mode = INPUT_PULLDOWN;
        pinMode(pin, mode);
        if (type == "pulse") attachInterruptArg(pin, pulseIsr, (void*)(intptr_t)i, RISING);
      }
    }
    i++;
  }
}

void gpioLoop() {
  uint32_t now = millis();
  size_t i = 0;
  JsonArray g = cfg["gpio"].as<JsonArray>();
  for (JsonObject s : g) {
    if (i >= MAX_SENS) break;
    size_t idx = i++;
    String type = String(s["type"] | "digital_in");
    int pin = s["pin"] | -1;
    if (type == "digital_out" || !validPin(pin)) continue;
    Rt& r = rt[idx];
    String name = String(s["name"] | "");
    String unit = String(s["unit"] | "");
    float scale = s["scale"] | 1.0f;
    float offset = s["offset"] | 0.0f;
    uint32_t interval = (s["interval"] | 10) * 1000UL;

    if (type == "ds18b20") {
      if (!dtOf[pin]) continue;
      if (r.phase == 0) {
        if (now < r.nextRun) continue;
        dtOf[pin]->requestTemperatures();   // nicht blockierend, Ergebnis nach ~800 ms
        r.phase = 1;
        r.convReady = now + 800;
        continue;
      }
      if (now < r.convReady) continue;
      r.phase = 0;
      r.nextRun = now + interval;
      uint8_t addr[8];
      bool ok;
      String hex = String(s["address"] | "");
      if (hex.length() == 16) ok = parseAddr(hex, addr);
      else ok = dtOf[pin]->getAddress(addr, ordOf[idx]);
      if (!ok) { sensorVal[idx] = NAN; continue; }
      float t = dtOf[pin]->getTempC(addr);
      if (t <= -126.0f) { sensorVal[idx] = NAN; continue; }   // Sensor nicht erreichbar
      sensorVal[idx] = t * scale + offset;
      publishSensor(name, sensorVal[idx], unit);
      continue;
    }

    if (now < r.nextRun) continue;
    r.nextRun = now + interval;
    float raw;
    if (type == "analog_in") {
      raw = analogReadMilliVolts(pin);
    } else if (type == "pulse") {
      uint32_t c = pulses[idx];
      uint32_t dt = now - r.lastMs;
      raw = (r.lastMs && dt) ? (c - r.lastCount) * 1000.0f / dt : 0.0f;  // Hz
      r.lastCount = c;
      r.lastMs = now;
    } else {
      raw = digitalRead(pin);
    }
    sensorVal[idx] = raw * scale + offset;
    publishSensor(name, sensorVal[idx], unit);
  }
}

// ---------- Web-Oberflaeche ----------
const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html><html lang="de"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>NMEA2000 Gateway</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;background:#0f1720;color:#e6edf3}
main{max-width:1100px;margin:auto;padding:16px}
fieldset{border:1px solid #334;border-radius:8px;margin:12px 0}
label{display:block;margin:6px 0;font-size:14px}
input,select,textarea{padding:5px;background:#1b2632;color:#e6edf3;border:1px solid #334;border-radius:4px;box-sizing:border-box;max-width:100%}
input[type=text],input[type=password],input[type=number],textarea{width:100%}
table{width:100%;border-collapse:collapse;font-size:12px}
td{padding:2px}
td input,td select{width:100%;min-width:60px}
button{padding:8px 14px;background:#2b7fd6;color:#fff;border:0;border-radius:6px;cursor:pointer;margin:4px 0}
button.d{background:#8a3a3a}
button:focus,input:focus,select:focus,textarea:focus{outline:2px solid #6aa9ff}
pre{background:#1b2632;padding:8px;overflow:auto;border-radius:6px;font-size:12px}
#pins{display:grid;grid-template-columns:repeat(auto-fill,minmax(120px,1fr));gap:4px;font-size:12px}
.pin{padding:4px;border-radius:4px;background:#1f3a2a}
.pin.used{background:#1d3550}
.pin.res{background:#2a2a2a;color:#888}
.pin.inv{border:1px dashed #6aa9ff}
#err{color:#ff8080;white-space:pre-wrap}
</style></head><body><main>
<h1>NMEA2000 Gateway</h1>
<pre id="status">lade...</pre>
<form id="f">
<fieldset><legend>WLAN</legend>
<label>SSID <input type="text" name="wifi.ssid"></label>
<label>Passwort <input type="password" name="wifi.pass"></label>
<label>DHCP <input type="checkbox" name="wifi.dhcp"></label>
<label>Statische IP <input type="text" name="wifi.ip"></label>
<label>Gateway <input type="text" name="wifi.gw"></label>
<label>Netzmaske <input type="text" name="wifi.mask"></label>
<label>DNS <input type="text" name="wifi.dns"></label>
</fieldset>
<fieldset><legend>MQTT / MQTTS</legend>
<label>Host <input type="text" name="mqtt.host"></label>
<label>Port <input type="number" name="mqtt.port"></label>
<label>TLS (MQTTS) <input type="checkbox" name="mqtt.tls"></label>
<label>Zertifikat nicht pruefen (unsicher) <input type="checkbox" name="mqtt.insecure"></label>
<label>CA-Zertifikat (PEM) <textarea name="mqtt.ca" rows="4"></textarea></label>
<label>Benutzer <input type="text" name="mqtt.user"></label>
<label>Passwort <input type="password" name="mqtt.pass"></label>
<label>Client-ID <input type="text" name="mqtt.client"></label>
<label>Topic-Praefix <input type="text" name="mqtt.prefix"></label>
<label>Drosselung je PGN/Quelle (ms) <input type="number" name="mqtt.throttle_ms"></label>
<label>Rohdaten immer mitsenden <input type="checkbox" name="mqtt.raw"></label>
</fieldset>
<fieldset><legend>CAN und SD-Karte (SPI)</legend>
<label>CAN TX-GPIO <input type="number" name="can.tx"></label>
<label>CAN RX-GPIO <input type="number" name="can.rx"></label>
<label>SD-Logging aktiv <input type="checkbox" name="sd.enabled"></label>
<label>SD CS <input type="number" name="sd.cs"></label>
<label>SD SCK <input type="number" name="sd.sck"></label>
<label>SD MISO <input type="number" name="sd.miso"></label>
<label>SD MOSI <input type="number" name="sd.mosi"></label>
</fieldset>
<fieldset><legend>GPIO: Eingaenge, Ausgaenge, Sensoren (max. 16)</legend>
<table><thead><tr><th>Name</th><th>GPIO</th><th>Typ</th><th>Pull</th><th>Intervall s</th><th>Skala</th><th>Offset</th><th>Einheit</th><th>Init</th><th>Adresse DS18B20</th><th></th></tr></thead>
<tbody id="rows"></tbody></table>
<button type="button" id="add">+ Eintrag hinzufuegen</button>
<p style="font-size:13px">Typen: digital_in, digital_out (Ausgang, Init 0/1), analog_in (mV, nur ADC1-Pins 32-36, 39), pulse (Frequenz in Hz, Interrupt), ds18b20 (1-Wire, 4,7 kOhm Pull-up an den Datenpin). Adresse ist optional (16 Hex-Zeichen), sonst Reihenfolge am Bus.</p>
<h3>Pinbelegung</h3><div id="pins"></div>
</fieldset>
<div id="err"></div>
<button type="submit">Speichern und neu starten</button> <span id="msg"></span>
</form>
<h2>Live-Werte und Ausgaenge</h2><div id="live"></div>
<p><a href="/api/sd/list">SD-Log-Dateien</a></p>
<script>
const $ = id => document.getElementById(id);
const f = $('f');
const ALL = [0,2,4,5,12,13,14,15,16,17,18,19,21,22,23,25,26,27,32,33,34,35,36,39];
const RES = [1,3,6,7,8,9,10,11];
const TYPES = ['digital_in','digital_out','analog_in','pulse','ds18b20'];
const PULLS = ['none','up','down'];
const esc = s => String(s ?? '').replace(/[&<>"]/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
function get(o, p) { return p.split('.').reduce((a, k) => a && a[k], o); }
function setPath(o, p, v) {
  const k = p.split('.');
  let c = o;
  k.slice(0, -1).forEach(x => c = c[x] = c[x] || {});
  c[k[k.length - 1]] = v;
}
function addRow(s = {}) {
  const tr = document.createElement('tr');
  tr.innerHTML = `
  <td><input data-f="name" value="${esc(s.name)}"></td>
  <td><input data-f="pin" type="number" value="${esc(s.pin)}"></td>
  <td><select data-f="type">${TYPES.map(t => `<option${t === (s.type || 'digital_in') ? ' selected' : ''}>${t}</option>`).join('')}</select></td>
  <td><select data-f="pull">${PULLS.map(p => `<option${p === (s.pull || 'none') ? ' selected' : ''}>${p}</option>`).join('')}</select></td>
  <td><input data-f="interval" type="number" value="${esc(s.interval ?? 10)}"></td>
  <td><input data-f="scale" type="number" step="any" value="${esc(s.scale ?? 1)}"></td>
  <td><input data-f="offset" type="number" step="any" value="${esc(s.offset ?? 0)}"></td>
  <td><input data-f="unit" value="${esc(s.unit)}"></td>
  <td><select data-f="init"><option value="0">0</option><option value="1"${s.init ? ' selected' : ''}>1</option></select></td>
  <td><input data-f="address" value="${esc(s.address)}"></td>
  <td><button type="button" class="d">x</button></td>`;
  tr.querySelector('button').onclick = () => { tr.remove(); render(); };
  tr.oninput = tr.onchange = render;
  $('rows').appendChild(tr);
}
function collect() {
  const c = { wifi: {}, mqtt: {}, can: {}, sd: {}, gpio: [] };
  for (const el of f.querySelectorAll('[name]')) {
    const v = el.type === 'checkbox' ? el.checked
            : el.type === 'number' ? (el.value === '' ? null : Number(el.value)) : el.value;
    setPath(c, el.name, v);
  }
  for (const tr of $('rows').rows) {
    const o = {};
    tr.querySelectorAll('[data-f]').forEach(el => {
      let v = el.value;
      if (['pin','interval','scale','offset'].includes(el.dataset.f)) v = v === '' ? null : Number(v);
      if (el.dataset.f === 'init') v = Number(v);
      o[el.dataset.f] = v;
    });
    c.gpio.push(o);
  }
  return c;
}
function render() {
  const c = collect();
  const own = {};
  RES.forEach(p => own[p] = 'reserviert');
  own[c.can.tx] = 'CAN TX';
  own[c.can.rx] = 'CAN RX';
  if (c.sd.enabled) [['cs','SD CS'],['sck','SD SCK'],['miso','SD MISO'],['mosi','SD MOSI']].forEach(([k, n]) => own[c.sd[k]] = n);
  c.gpio.forEach(g => { if (g.pin != null) own[g.pin] = g.type === 'ds18b20' ? '1-Wire' : 'Sensor ' + (g.name || '?'); });
  const all = [...new Set([...ALL, ...RES])].sort((a, b) => a - b);
  $('pins').innerHTML = all.map(p => {
    const o = own[p];
    const cls = o === 'reserviert' ? 'res' : (o ? 'used' : '');
    const inv = (p >= 34 && p <= 39) ? ' inv' : '';
    return `<div class="pin ${cls}${inv}">GPIO ${p}<br>${esc(o || 'frei')}${inv ? '<br>nur Eingang' : ''}</div>`;
  }).join('');
}
async function status() {
  try {
    const s = await (await fetch('/api/status')).json();
    $('status').textContent = JSON.stringify(s, null, 1);
  } catch (e) {}
}
async function live() {
  try {
    const d = await (await fetch('/api/gpio')).json();
    const box = $('live');
    box.innerHTML = '';
    d.forEach(g => {
      const row = document.createElement('div');
      const v = typeof g.value === 'number' ? (Number.isInteger(g.value) ? g.value : g.value.toFixed(2)) : '-';
      row.textContent = `${g.name} (GPIO ${g.pin}, ${g.type}): ${v} ${g.unit || ''} `;
      if (g.type === 'digital_out') {
        const b = document.createElement('button');
        b.textContent = g.value ? 'auf 0 schalten' : 'auf 1 schalten';
        b.onclick = async () => {
          await fetch(`/api/out?name=${encodeURIComponent(g.name)}&value=${g.value ? 0 : 1}`, { method: 'POST' });
          live();
        };
        row.appendChild(b);
      }
      box.appendChild(row);
    });
  } catch (e) {}
}
async function load() {
  const c = await (await fetch('/api/config')).json();
  for (const el of f.querySelectorAll('[name]')) {
    const v = get(c, el.name);
    if (el.type === 'checkbox') el.checked = !!v; else el.value = v ?? '';
  }
  $('rows').innerHTML = '';
  (c.gpio || []).forEach(addRow);
  render();
}
$('add').onclick = () => { addRow({}); render(); };
f.oninput = render;
f.onsubmit = async e => {
  e.preventDefault();
  $('err').textContent = '';
  const r = await fetch('/api/config', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(collect())
  });
  const t = await r.text();
  if (r.ok) $('msg').textContent = t; else $('err').textContent = t;
};
setInterval(() => { status(); live(); }, 2000);
status();
live();
load();
</script>
</main></body></html>)HTML";

// ---------- Web-Routen ----------
void setupRoutes() {
  web.on("/", HTTP_GET, [](AsyncWebServerRequest* r) {
    r->send_P(200, "text/html", INDEX_HTML);
  });

  web.on("/api/config", HTTP_GET, [](AsyncWebServerRequest* r) {
    String out;
    serializeJson(cfg, out);
    r->send(200, "application/json", out);
  });

  web.on("/api/config", HTTP_POST,
    [](AsyncWebServerRequest* r) {
      intptr_t st = (intptr_t)r->_tempObject;
      if (st == 1)      r->send(200, "text/plain", "Gespeichert. Gateway startet neu...");
      else if (st == 3) r->send(400, "text/plain", lastErr);
      else              r->send(400, "text/plain", "Ungueltiges JSON");
    },
    nullptr,
    [](AsyncWebServerRequest* r, uint8_t* data, size_t len, size_t index, size_t total) {
      if (index == 0) r->_tempObject = new String();
      String* b = (String*)r->_tempObject;
      if (!b) return;
      b->concat((const char*)data, len);
      if (index + len < total) return;

      DynamicJsonDocument in(12288);
      bool parsed = deserializeJson(in, *b) == DeserializationError::Ok && in.is<JsonObject>();
      delete b;
      r->_tempObject = (void*)(intptr_t)2;
      if (!parsed) return;

      String own[40];
      lastErr = buildPins(in.as<JsonObjectConst>(), own);
      if (lastErr.length()) { r->_tempObject = (void*)(intptr_t)3; return; }

      File f = LittleFS.open(CFG_PATH, "w");
      if (!f) { lastErr = "Speichern fehlgeschlagen"; r->_tempObject = (void*)(intptr_t)3; return; }
      serializeJson(in, f);
      f.close();
      r->_tempObject = (void*)(intptr_t)1;
      restartPending = true;
      restartAt = millis() + 1500;
    });

  web.on("/api/status", HTTP_GET, [](AsyncWebServerRequest* r) {
    DynamicJsonDocument s(1024);
    s["uptime_s"] = millis() / 1000;
    s["heap"] = ESP.getFreeHeap();
    s["wifi_connected"] = WiFi.status() == WL_CONNECTED;
    s["ip"] = WiFi.localIP().toString();
    s["rssi"] = WiFi.RSSI();
    s["mqtt_connected"] = mqttReady();
    s["frames_rx"] = framesRx;
    s["frames_decoded"] = framesDecoded;
    s["msgs_published"] = msgsPublished;
    s["sd_logging"] = sdOk;
    s["sd_file"] = logName;
  s["ap_active"] = apActive;
  s["ap_ssid"] = apSsid;
    String out;
    serializeJson(s, out);
    r->send(200, "application/json", out);
  });

  web.on("/api/pins", HTTP_GET, [](AsyncWebServerRequest* r) {
    String own[40];
    buildPins(cfg.as<JsonObjectConst>(), own);
    DynamicJsonDocument d(3072);
    JsonArray a = d.to<JsonArray>();
    for (int p = 0; p < 40; p++) {
      if (!validPin(p) && own[p] != "reserviert") continue;
      JsonObject o = a.createNestedObject();
      o["pin"] = p;
      o["owner"] = own[p];
      o["input_only"] = inputOnly(p);
      o["adc"] = adcPin(p);
    }
    String out;
    serializeJson(d, out);
    r->send(200, "application/json", out);
  });

  web.on("/api/gpio", HTTP_GET, [](AsyncWebServerRequest* r) {
    DynamicJsonDocument d(4096);
    JsonArray a = d.to<JsonArray>();
    JsonArray g = cfg["gpio"].as<JsonArray>();
    size_t i = 0;
    for (JsonObject s : g) {
      if (i >= MAX_SENS) break;
      size_t idx = i++;
      String t = String(s["type"] | "digital_in");
      JsonObject o = a.createNestedObject();
      o["name"] = String(s["name"] | "");
      o["pin"] = s["pin"] | -1;
      o["type"] = t;
      o["unit"] = String(s["unit"] | "");
      if (t == "digital_out") o["value"] = outState[idx];
      else o["value"] = sensorVal[idx];
    }
    String out;
    serializeJson(d, out);
    r->send(200, "application/json", out);
  });

  web.on("/api/out", HTTP_POST, [](AsyncWebServerRequest* r) {
    if (!r->hasParam("name") || !r->hasParam("value")) {
      r->send(400, "text/plain", "name und value fehlen");
      return;
    }
    bool on = r->getParam("value")->value() == "1";
    if (!setOutputByName(r->getParam("name")->value(), on)) {
      r->send(404, "text/plain", "Ausgang nicht gefunden");
      return;
    }
    r->send(200, "text/plain", "ok");
  });

  web.on("/api/sd/list", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (!sdOk) { r->send(503, "text/plain", "SD-Logging nicht aktiv"); return; }
    DynamicJsonDocument d(4096);
    JsonArray files = d.createNestedArray("files");
    File root = SD.open("/");
    File entry = root.openNextFile();
    while (entry) {
      if (!entry.isDirectory()) {
        JsonObject o = files.createNestedObject();
        o["name"] = String(entry.name());
        o["size"] = entry.size();
      }
      entry = root.openNextFile();
    }
    root.close();
    String out;
    serializeJson(d, out);
    r->send(200, "application/json", out);
  });

  web.on("/api/sd/download", HTTP_GET, [](AsyncWebServerRequest* r) {
    if (!sdOk || !r->hasParam("f")) { r->send(400, "text/plain", "Parameter fehlt"); return; }
    String path = r->getParam("f")->value();
    if (!path.startsWith("/") || path.indexOf("..") >= 0 || !SD.exists(path)) {
      r->send(404, "text/plain", "Nicht gefunden");
      return;
    }
    r->send(SD, path, "text/csv", true);
  });

  web.onNotFound([](AsyncWebServerRequest* r) { r->send(404, "text/plain", "Nicht gefunden"); });
}

// ---------- Access Point (Fallback fuer Erstkonfiguration) ----------
void startAp() {
  if (apActive) return;
  if (!apSsid.length()) {
    uint8_t mac[6];
    WiFi.macAddress(mac);
    char buf[32];
    snprintf(buf, sizeof buf, "N2K-Gateway-%02X%02X", mac[4], mac[5]);
    apSsid = buf;
  }
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(apSsid.c_str(), AP_PASS);
  apActive = true;
  Serial.println("AP aktiv: " + apSsid + " / " + WiFi.softAPIP().toString());
}

void stopAp() {
  if (!apActive) return;
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  apActive = false;
  Serial.println("AP beendet, WLAN verbunden");
}

void wifiLoop() {
  if (WiFi.status() == WL_CONNECTED) {
    lastWifiOkMs = millis();
    if (apActive) stopAp();
  } else if (!apActive && millis() - lastWifiOkMs > AP_TIMEOUT_MS) {
    startAp();
  }
}

// ---------- Setup / Loop ----------
void setup() {
  Serial.begin(115200);
  if (!LittleFS.begin(true)) Serial.println("LittleFS-Fehler");
  loadConfig();

  String own[40];
  String cfgErr = buildPins(cfg.as<JsonObjectConst>(), own);
  if (cfgErr.length()) Serial.println("Konfigurationsfehler: " + cfgErr);

  WiFi.mode(WIFI_STA);
  if (!(cfg["wifi"]["dhcp"] | true)) {
    IPAddress ip, gw, mask, dns;
    String sIp = String(cfg["wifi"]["ip"] | "");
    String sGw = String(cfg["wifi"]["gw"] | "");
    String sMask = String(cfg["wifi"]["mask"] | "");
    String sDns = String(cfg["wifi"]["dns"] | "");
    if (ip.fromString(sIp) && gw.fromString(sGw) && mask.fromString(sMask)) {
      if (!dns.fromString(sDns)) dns = gw;
      WiFi.config(ip, gw, mask, dns);
    }
  }
  WiFi.begin(String(cfg["wifi"]["ssid"] | "").c_str(), String(cfg["wifi"]["pass"] | "").c_str());
  WiFi.setAutoReconnect(true);
  lastWifiOkMs = millis();
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");   // fuer TLS-Zertifikatspruefung

  setupRoutes();
  web.begin();
  mqttSetup();
  canSetup();
  gpioSetup();
  sdSetup();
  Serial.println("Gateway bereit. Web-UI unter http://<IP>/");
}

void loop() {
  wifiLoop();
  mqttLoop();
  canPoll();
  gpioLoop();
  if (sdOk && millis() - lastFlush > 1000) {
    logFile.flush();
    lastFlush = millis();
  }
  if (restartPending && millis() > restartAt) ESP.restart();
  delay(1);
}
