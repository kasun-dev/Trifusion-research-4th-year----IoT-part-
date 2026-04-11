// ===== M2: PUBLISHER (UART RX -> AWS MQTT + SIM800L TIME + SD LOGGER) =====
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <SD.h>
#include <SPI.h>
#include <math.h>
#include <Preferences.h>
#include <ArduinoJson.h>
Preferences prefs;

// ---------- WIFI ----------
#define WIFI_SSID "Iphone"
#define WIFI_PASS "0760853136"

// ---------- AWS ----------
#define AWS_ENDPOINT "a2mlrmhn7n3wcj-ats.iot.eu-north-1.amazonaws.com"
#define AWS_PORT 8883
#define AWS_TOPIC "heycarb/vacum_blower/001"

//---------config/request topics (not used in this example, but you can extend to support dynamic config)---------
#define CONFIG_TOPIC "sensor/config/M2"
#define REQUEST_TOPIC "sensor/request/M2"

// take config loop intervals
#define CONFIG_REFRESH_INTERVAL 60000  // 1 minute
uint32_t lastConfigRequest = 0;

// ---------- UART from M1 ----------
HardwareSerial uartLink(1);
#define LINK_RX 16
#define LINK_TX 17
#define LINK_BAUD 921600

// ---------- SIM800L ----------
HardwareSerial sim800(2);
#define SIM_RX 26
#define SIM_TX 25
#define SIM_BAUD 9600

// ---------- SD ----------
#define SD_CS 5
// SPI pins are default on ESP32: SCK 18, MISO 19, MOSI 23

// ---------- SYSTEM ----------
#define MAX_NODES 10
#define NODE_TIMEOUT_MS 3000
#define PUBLISH_INTERVAL_MS 1000
#define QUEUE_FILE "/queue.log"

// ---------- STATUS SIGNAL ----------
#define BUZZER_PIN 27
#define STATUS_LED 2

//wifi retry
uint32_t lastWifiAttempt = 0;
#define WIFI_RETRY_INTERVAL 10000  // 10 sec

// ---------- CONFIG (thresholds, phone numbers, etc) ----------
#define MAX_THRESHOLDS 20
#define MAX_PHONES 5

// ---------- SMS QUEUE ----------
#define SMS_QUEUE_SIZE 20


uint32_t lastSMSSent = 0;

#define ALERT_COOLDOWN_MS 60000  // 1 minute
uint32_t lastAlertTime[MAX_NODES + 1][6] = {0};
bool alertActive[MAX_NODES + 1][6] = {false};

struct Threshold {
  int sub;
  int sensor;
  float upper;
  float lower;
  String key;
  String unit;
};

Threshold thresholds[MAX_THRESHOLDS];
int thresholdCount = 0;

String phones[MAX_PHONES];
int phoneCount = 0;

struct SMSItem {
  String number;
  String message;
};

SMSItem smsQueue[SMS_QUEUE_SIZE];
int smsHead = 0;
int smsTail = 0;

void enqueueSMS(String number, String message) {
  int next = (smsTail + 1) % SMS_QUEUE_SIZE;

  if (next == smsHead) {
    Serial.println("⚠️ SMS queue full");
    return;
  }

  smsQueue[smsTail].number = number;
  smsQueue[smsTail].message = message;
  smsTail = next;
}

// ---- Certs (paste your real ones) ----
static const char AWS_ROOT_CA[] PROGMEM = R"EOF(
-----BEGIN CERTIFICATE-----
MIIDQTCCAimgAwIBAgITBmyfz5m/jAo54vB4ikPmljZbyjANBgkqhkiG9w0BAQsF
ADA5MQswCQYDVQQGEwJVUzEPMA0GA1UEChMGQW1hem9uMRkwFwYDVQQDExBBbWF6
b24gUm9vdCBDQSAxMB4XDTE1MDUyNjAwMDAwMFoXDTM4MDExNzAwMDAwMFowOTEL
MAkGA1UEBhMCVVMxDzANBgNVBAoTBkFtYXpvbjEZMBcGA1UEAxMQQW1hem9uIFJv
b3QgQ0EgMTCCASIwDQYJKoZIhvcNAQEBBQADggEPADCCAQoCggEBALJ4gHHKeNXj
ca9HgFB0fW7Y14h29Jlo91ghYPl0hAEvrAIthtOgQ3pOsqTQNroBvo3bSMgHFzZM
9O6II8c+6zf1tRn4SWiw3te5djgdYZ6k/oI2peVKVuRF4fn9tBb6dNqcmzU5L/qw
IFAGbHrQgLKm+a/sRxmPUDgH3KKHOVj4utWp+UhnMJbulHheb4mjUcAwhmahRWa6
VOujw5H5SNz/0egwLX0tdHA114gk957EWW67c4cX8jJGKLhD+rcdqsq08p8kDi1L
93FcXmn/6pUCyziKrlA4b9v7LWIbxcceVOF34GfID5yHI9Y/QCB/IIDEgEw+OyQm
jgSubJrIqg0CAwEAAaNCMEAwDwYDVR0TAQH/BAUwAwEB/zAOBgNVHQ8BAf8EBAMC
AYYwHQYDVR0OBBYEFIQYzIU07LwMlJQuCFmcx7IQTgoIMA0GCSqGSIb3DQEBCwUA
A4IBAQCY8jdaQZChGsV2USggNiMOruYou6r4lK5IpDB/G/wkjUu0yKGX9rbxenDI
U5PMCCjjmCXPI6T53iHTfIUJrU6adTrCC2qJeHZERxhlbI1Bjjt/msv0tadQ1wUs
N+gDS63pYaACbvXy8MWy7Vu33PqUXHeeE6V/Uq2V8viTO96LXFvKWlJbYK8U90vv
o/ufQJVtMVT8QtPHRh8jrdkPSHCa2XV4cdFyQzR1bldZwgJcJmApzyMZFo6IQ6XU
5MsI+yMRQ+hDKXJioaldXgjUkK642M4UwtBV8ob2xJNDd2ZhwLnoQdeXeGADbkpy
rqXRfboQnoZsG4q5WTP468SQvvG5
-----END CERTIFICATE-----
)EOF";

static const char AWS_CERT[] PROGMEM = R"EOF(
-----BEGIN CERTIFICATE-----
MIIDWTCCAkGgAwIBAgIURh9bRfXbX9M0d79LMIo1btdtJSEwDQYJKoZIhvcNAQEL
BQAwTTFLMEkGA1UECwxCQW1hem9uIFdlYiBTZXJ2aWNlcyBPPUFtYXpvbi5jb20g
SW5jLiBMPVNlYXR0bGUgU1Q9V2FzaGluZ3RvbiBDPVVTMB4XDTI2MDEwMzIzNDA0
N1oXDTQ5MTIzMTIzNTk1OVowHjEcMBoGA1UEAwwTQVdTIElvVCBDZXJ0aWZpY2F0
ZTCCASIwDQYJKoZIhvcNAQEBBQADggEPADCCAQoCggEBAK0DwcouG1MXc61UrVzn
EEM8BsZ6dGmCmfkWF+iryHWEeoiTp00KVGN9FUds2BB7S+4gN2VwGrTvmNA0V0L9
cqbshmPE9ycvs28qKY73//TEfGn8VhTBroR2Q516uR0MDyAH8ICrqMrkNISJJxwI
z13qsTN7PS8EtGYFGMOlpYM2jdVux5d7i5q1Q/MiHtyHsmkcEQsUYwlaIeONj8eC
v5rYCrZSUduDYDiKRRKEFyLssExIyq903HdoEpb8/JnjbBkXRp/yQbme00jASHuZ
icdC/hknWQc7frEtUnZw8IcCsmiVQ/d7h902aXHzXCyXUWsYRsxlMiiaV2Yk9EwZ
fuMCAwEAAaNgMF4wHwYDVR0jBBgwFoAUTM5/QHDAKImgN3UDLMQ3d2yW7AswHQYD
VR0OBBYEFPN7WKxBYLypvpaS5wwbJhs9UJYDMAwGA1UdEwEB/wQCMAAwDgYDVR0P
AQH/BAQDAgeAMA0GCSqGSIb3DQEBCwUAA4IBAQA3Orj4fGnqEgm/udrdGEPeLZEu
MZjfZCw9yhaDEqm3aK8vO7M1FCFTmtVak5MBdJgbY475Xrdy5zX1gxIevTGUp632
YWP+UdI5w/8GBB7P9jB15eI+sqyK1zxeuhqkYVwgJl5Cut6JshUCE3C6QU2ATRlD
7j2y39YEjY1QLA4gqrjonz6JRg1Ng42utRcF374UasYbsY6vTzupIUC9mh8VLfv7
O6NQLw2levh/ylmUfmZIIqccWGBfmScW9cgzXy/RVqzE6bgDgTh/A8hSqi6bYzs6
1M0MTuS4jZQnOgU5wZ0z965sZQKWV9jO080ftuyAJYUfBpYPG9cEHicHxQz4
-----END CERTIFICATE-----
)EOF";

static const char AWS_PRIVATE_KEY[] PROGMEM = R"EOF(
-----BEGIN RSA PRIVATE KEY-----
MIIEowIBAAKCAQEArQPByi4bUxdzrVStXOcQQzwGxnp0aYKZ+RYX6KvIdYR6iJOn
TQpUY30VR2zYEHtL7iA3ZXAatO+Y0DRXQv1ypuyGY8T3Jy+zbyopjvf/9MR8afxW
FMGuhHZDnXq5HQwPIAfwgKuoyuQ0hIknHAjPXeqxM3s9LwS0ZgUYw6WlgzaN1W7H
l3uLmrVD8yIe3IeyaRwRCxRjCVoh442Px4K/mtgKtlJR24NgOIpFEoQXIuywTEjK
r3Tcd2gSlvz8meNsGRdGn/JBuZ7TSMBIe5mJx0L+GSdZBzt+sS1SdnDwhwKyaJVD
93uH3TZpcfNcLJdRaxhGzGUyKJpXZiT0TBl+4wIDAQABAoIBACFf0igQENFMetH6
vZ5oLCjsEVqEEKSxvsXfzyjgykBxF7n00Zb44SJ35HzssBktz43VxRnaMCyq801m
a1bO0SkGAz6Hpi129CQDfBTKHiO3K1C+jlResC15Kr3cCI1j4B8LqQcJFfxdXQwb
8OFliarSNPB7W2gQfkQXw5kqAO14bU1001YAr/yM9xayeXYVFBr/XdtcZBeKtkAq
/n8Nkh114X3MLnzox54CZU3N3Opjqc1jx7AOmvEvJjtLj8sq3K6qUTOFyeGwAw7V
NoVzZX9DflLz3sEpNH1KhFFZLV1F+HCg9D6r2og7MFrrdSyJr3lXDSq0w9WUwPRN
vACKHIECgYEA2v6SLxktXXeJugfsrPIHDFrQUQw1Yh8DVHInqoyZsC4yxbCpE0mU
tlDo2nOZLam7/UCoBHnvyomsNIKRb9EnMEsgXr352WbeY81WJrY+Ah0Sqsj3p+3n
KQaf5CsXkGH/1sGeG9CBG28X61AX5jjT7CqACdPrNLzgXksDwQSYCSECgYEAykAo
rdHv7+eI8FmUdGAQGHdxwxlvHQYQs4uyoRu5XkHBmaxn6YnjO2ew5r+9S2WoVRB0
uqEfRgQMJnGyFCkcoGAbw2+eeCD6vYIhz+g6yWxdpzhT8fV84dOO+k4nYlzqHk2N
zIIumoRwshdpffild0EHj+tbHjf/A7xtSyDTc4MCgYBMML+JVVgcKaeoKnOkY/wh
x0Ksv/OetK2C5sh4JLyfuCL/9ouMY1Ay8glhX1COu3vlC2apUAcmTymzhy20Wm8o
9SpI7A2OHqUG0fzEMSl3sMe61XqcWT/QXTapunhTSlUpUWmBwdP5SHho7Q+zkFfi
1ZKAWNN/IKtrAuxGbiO7IQKBgDVzT0zgtrCIWEBs7Db1TEurBX2yMxNQjwlkWgkJ
8qteZXPfhHbL4inI9Y+GDNjoPNx+RNstyb4PQ8bFNXLuioo33B6CWTcWQC3lPlpb
3W1uHjIbSNQhNKfZ6WdtUCtGsvjfNiJeJULgzYfDeDW6iMBDh2QZpzMNSXALVDcO
rdNRAoGBAIZmwtonMBBABbT5CbSdt2Doro3Ygrwj3G7CDYQE8oepJfHAEJJ0QIht
rxW6j2nIIX0U0MwqOp8++ZyZcPUSyHZENmAECfMDPHO7/IILcdBIyTHiw1ybcJI5
atvXilM+hsDBIDcao3tZ7+7WRXJnWRnDrG/RoJRcmJ/12Mhp5XFW
-----END RSA PRIVATE KEY-----
)EOF";

// ---- Shared packet types ----
typedef struct __attribute__((packed)) {
  uint8_t  nodeId;
  uint16_t seq;
  float    v[6];
} NodePacket;

struct NodeStatus {
  bool online;
  uint32_t lastSeenMs;
  NodePacket last;
};

NodeStatus nodes[MAX_NODES + 1];

// ---------- MQTT ----------
WiFiClientSecure net;
PubSubClient mqtt(net);

void mqttCallback(char* topic, byte* payload, unsigned int length);

// ---------- CRC16 ----------
static uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

// ---------- Wi-Fi + AWS ----------
static void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("WiFi connecting");
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }
  Serial.println("\n✅ WiFi connected");
}

static void connectAWS() {
  net.setCACert(AWS_ROOT_CA);
  net.setCertificate(AWS_CERT);
  net.setPrivateKey(AWS_PRIVATE_KEY);

  mqtt.setServer(AWS_ENDPOINT, AWS_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(2048);

  Serial.print("AWS connecting");

  while (!mqtt.connected()) {
    if (mqtt.connect("M2_PUBLISHER")) {
      Serial.println("\n✅ AWS connected");

      if (mqtt.subscribe(CONFIG_TOPIC)) {
        Serial.println("📡 Subscribed OK");
      } else {
        Serial.println("❌ Subscribe failed");
      }

      delay(500);

      mqtt.publish(REQUEST_TOPIC, "{\"machine_id\":\"M2\"}");
      Serial.println("📤 Requested config");

      for (int i = 0; i < 10; i++) {
        mqtt.loop();
        delay(100);
      }

    } else {
      Serial.print(".");
      delay(1000);
    }
  }
}

// ---------- SIM800L helpers ----------
static bool simSendCmd(const char* cmd, const char* expect, uint32_t timeoutMs = 1200) {
  while (sim800.available()) sim800.read();
  sim800.println(cmd);

  uint32_t start = millis();
  String buf;
  while (millis() - start < timeoutMs) {
    while (sim800.available()) {
      char c = (char)sim800.read();
      buf += c;
      if (expect && buf.indexOf(expect) >= 0) return true;
    }
  }
  return false;
}

// Returns epoch seconds if available; else 0.
// NOTE: SIM time needs network + correct format; keep it simple for now.
static uint32_t getEpochFromSIM800L() {
  // Ensure time zone auto update (sometimes helps)
  simSendCmd("AT+CLTS=1", "OK", 1500);
  simSendCmd("AT&W", "OK", 1500);

  // Request clock
  while (sim800.available()) sim800.read();
  sim800.println("AT+CCLK?");
  uint32_t start = millis();
  String s;
  while (millis() - start < 1500) {
    while (sim800.available()) s += (char)sim800.read();
  }

  // Example response: +CCLK: "26/02/13,01:23:45+22"
  int q1 = s.indexOf('"');
  int q2 = s.indexOf('"', q1 + 1);
  if (q1 < 0 || q2 < 0) return 0;

  String t = s.substring(q1 + 1, q2); // yy/MM/dd,hh:mm:ss+zz
  if (t.length() < 17) return 0;

  int yy = t.substring(0, 2).toInt();
  int MM = t.substring(3, 5).toInt();
  int dd = t.substring(6, 8).toInt();
  int hh = t.substring(9, 11).toInt();
  int mm = t.substring(12, 14).toInt();
  int ss = t.substring(15, 17).toInt();

  // Convert naive to epoch (UTC-ish). For project logging, this is fine.
  // If you want exact TZ handling, we can extend later.
  struct tm tmv {};
  tmv.tm_year = 2000 + yy - 1900;
  tmv.tm_mon  = MM - 1;
  tmv.tm_mday = dd;
  tmv.tm_hour = hh;
  tmv.tm_min  = mm;
  tmv.tm_sec  = ss;

  time_t epoch = mktime(&tmv);
  if (epoch < 0) return 0;
  return (uint32_t)epoch;
}

// Maintain an epoch baseline (epochAtSync + millisAtSync)
uint32_t epochAtSync = 0;
uint32_t millisAtSync = 0;

static uint32_t nowEpoch() {
  if (epochAtSync == 0) return 0;
  uint32_t delta = (millis() - millisAtSync) / 1000;
  return epochAtSync + delta;
}

// ---------- SD queue ----------
static bool sdReady = false;

static void queueToSD(const String& line) {
  if (!sdReady) return;
  File f = SD.open(QUEUE_FILE, FILE_APPEND);
  if (!f) return;
  f.println(line);
  f.close();
}

static void replayQueueIfAny() {
  if (!sdReady) return;
  if (!mqtt.connected()) return;

  File f = SD.open(QUEUE_FILE, FILE_READ);
  if (!f) return;

  // Copy to a temp file after successful publishes
  File tmp = SD.open("/queue.tmp", FILE_WRITE);
  if (!tmp) { f.close(); return; }

  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) continue;

    if (mqtt.publish(AWS_TOPIC, line.c_str())) {
      // published OK -> drop it
    } else {
      // failed again -> keep it
      tmp.println(line);
      break; // stop replay to avoid long blocking
    }
    mqtt.loop();
    delay(10);
  }

  // Copy remaining lines as well (if any)
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length()) tmp.println(line);
  }

  f.close();
  tmp.close();

  SD.remove(QUEUE_FILE);
  SD.rename("/queue.tmp", QUEUE_FILE);
}

// ---------- UART batch parser ----------
/*
Frame:
AA 55 TYPE LEN_L LEN_H PAYLOAD CRC_L CRC_H
TYPE=0x01 batch
PAYLOAD: uint32_t batchTsMs, uint8_t count, NodePacket[count]
*/
enum RxState { WAIT_AA, WAIT_55, WAIT_TYPE, WAIT_LEN1, WAIT_LEN2, WAIT_PAYLOAD, WAIT_CRC1, WAIT_CRC2 };
RxState rxState = WAIT_AA;

uint8_t rxType = 0;
uint16_t rxLen = 0;
uint16_t rxCrcRead = 0;
uint16_t payloadPos = 0;
uint8_t payloadBuf[1100];

static void handleBatch(const uint8_t* payload, uint16_t len, uint16_t crcRead) {
  uint16_t crc = crc16_ccitt(payload, len);
  if (crc != crcRead) {
    Serial.println("❌ UART CRC mismatch");
    return;
  }

  if (len < 5) return;
  uint32_t batchTsMs = 0;
  memcpy(&batchTsMs, payload, 4);
  uint8_t count = payload[4];

  size_t expected = 5 + (size_t)count * sizeof(NodePacket);
  if (len < expected) return;

  const uint8_t* p = payload + 5;
  uint32_t now = millis();

  for (uint8_t i = 0; i < count; i++) {
    NodePacket pkt;
    memcpy(&pkt, p, sizeof(pkt));
    p += sizeof(pkt);

    if (pkt.nodeId < 1 || pkt.nodeId > MAX_NODES) continue;

    nodes[pkt.nodeId].online = true;
    nodes[pkt.nodeId].lastSeenMs = now;
    nodes[pkt.nodeId].last = pkt;
  }

  Serial.printf("📥 Batch received (%u nodes)\n", count);
}

static void uartReadLoop() {
  while (uartLink.available()) {
    uint8_t b = (uint8_t)uartLink.read();

    switch (rxState) {
      case WAIT_AA:   rxState = (b == 0xAA) ? WAIT_55 : WAIT_AA; break;
      case WAIT_55:   rxState = (b == 0x55) ? WAIT_TYPE : WAIT_AA; break;
      case WAIT_TYPE: rxType = b; rxState = WAIT_LEN1; break;
      case WAIT_LEN1: rxLen = b; rxState = WAIT_LEN2; break;
      case WAIT_LEN2:
        rxLen |= (uint16_t)b << 8;
        if (rxLen > sizeof(payloadBuf)) { rxState = WAIT_AA; break; }
        payloadPos = 0;
        rxState = WAIT_PAYLOAD;
        break;
      case WAIT_PAYLOAD:
        payloadBuf[payloadPos++] = b;
        if (payloadPos >= rxLen) rxState = WAIT_CRC1;
        break;
      case WAIT_CRC1: rxCrcRead = b; rxState = WAIT_CRC2; break;
      case WAIT_CRC2:
        rxCrcRead |= (uint16_t)b << 8;
        if (rxType == 0x01) handleBatch(payloadBuf, rxLen, rxCrcRead);
        rxState = WAIT_AA;
        break;
    }
  }
}

// ---------- Publish combined JSON ----------
static String floatToJson(float x) {
  if (isnan(x)) return "null";
  // keep small
  return String(x, 4);
}

static String buildJson() {
  uint32_t ts = nowEpoch(); // 0 if SIM time not ready
  uint32_t now = millis();

  String s = "{";
  s += "\"gateway\":\"M2\",";
  if (ts != 0) s += "\"timestamp\":" + String(ts) + ",";
  s += "\"nodes\":[";

  bool first = true;
  for (int id = 1; id <= MAX_NODES; id++) {
    if (nodes[id].lastSeenMs == 0) continue;
    bool active = (now - nodes[id].lastSeenMs) <= NODE_TIMEOUT_MS;

    if (!first) s += ",";
    first = false;

    s += "{";
    s += "\"id\":" + String(id) + ",";
    s += "\"seq\":" + String(nodes[id].last.seq) + ",";
    s += "\"online\":" + String(active ? "true" : "false") + ",";
    s += "\"v\":[";
    for (int k = 0; k < 6; k++) {
      if (k) s += ",";
      s += floatToJson(nodes[id].last.v[k]);
    }
    s += "]";
    s += "}";
  }

  s += "]}";
  return s;
}

uint32_t lastPublish = 0;

void publishSignal() {
  digitalWrite(STATUS_LED, HIGH);
  tone(BUZZER_PIN, 2500);
  delay(80);
  noTone(BUZZER_PIN);
  digitalWrite(STATUS_LED, LOW);
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {

  // ✅ FILTER ONLY CONFIG TOPIC
  if (String(topic) != CONFIG_TOPIC) {
    Serial.println("⚠️ Ignored unknown topic");
    return;
  }

  Serial.print("📩 Message arrived on topic: ");
  Serial.println(topic);

  String msg;
  for (unsigned int i = 0; i < length; i++) {
    msg += (char)payload[i];
  }

  Serial.println("Payload:");
  Serial.println(msg);

  StaticJsonDocument<2048> doc;

DeserializationError err = deserializeJson(doc, msg);
if (err) {
  Serial.println("❌ JSON parse failed");
  return;
}

// Clear old
thresholdCount = 0;
phoneCount = 0;

// Thresholds
for (JsonObject t : doc["thresholds"].as<JsonArray>()) {
  if (thresholdCount >= MAX_THRESHOLDS) break;

  thresholds[thresholdCount].sub = t["sub_unit_id"];
  thresholds[thresholdCount].sensor = t["sensor_id"];
  thresholds[thresholdCount].upper = t["upper_limit"];
  thresholds[thresholdCount].lower = t["lower_limit"];
  thresholds[thresholdCount].key = (const char*)t["sensor_key"];
  thresholds[thresholdCount].unit = (const char*)t["unit"];

  thresholdCount++;
}

// Phones
for (const char* p : doc["phones"].as<JsonArray>()) {
  if (phoneCount >= MAX_PHONES) break;
  phones[phoneCount++] = String(p);
}

Serial.printf("✅ Config updated: %d thresholds, %d phones\n", thresholdCount, phoneCount);

// Save to flash
saveConfig();
}

void saveConfig() {
  prefs.begin("config", false);
  prefs.clear(); // clear old config to avoid stale entries if counts decrease

  prefs.putInt("tCount", thresholdCount);
  for (int i = 0; i < thresholdCount; i++) {
    prefs.putInt(("sub" + String(i)).c_str(), thresholds[i].sub);
    prefs.putInt(("sen" + String(i)).c_str(), thresholds[i].sensor);
    prefs.putFloat(("up" + String(i)).c_str(), thresholds[i].upper);
    prefs.putFloat(("low" + String(i)).c_str(), thresholds[i].lower);
    prefs.putString(("key" + String(i)).c_str(), thresholds[i].key);
    prefs.putString(("unit" + String(i)).c_str(), thresholds[i].unit);
  }

  prefs.putInt("pCount", phoneCount);
  for (int i = 0; i < phoneCount; i++) {
    prefs.putString(("ph" + String(i)).c_str(), phones[i]);
  }

  prefs.end();
}

void loadConfig() {
  prefs.begin("config", true);

  thresholdCount = prefs.getInt("tCount", 0);
  for (int i = 0; i < thresholdCount; i++) {
    thresholds[i].sub = prefs.getInt(("sub" + String(i)).c_str());
    thresholds[i].sensor = prefs.getInt(("sen" + String(i)).c_str());
    thresholds[i].upper = prefs.getFloat(("up" + String(i)).c_str());
    thresholds[i].lower = prefs.getFloat(("low" + String(i)).c_str());
    thresholds[i].key = prefs.getString(("key" + String(i)).c_str());
    thresholds[i].unit = prefs.getString(("unit" + String(i)).c_str());
  }

  phoneCount = prefs.getInt("pCount", 0);
  for (int i = 0; i < phoneCount; i++) {
    phones[i] = prefs.getString(("ph" + String(i)).c_str());
  }

  prefs.end();
}

void checkThresholdsAndAlert() {

  if (thresholdCount == 0 || phoneCount == 0) return;

  uint32_t now = millis();

  for (int i = 0; i < thresholdCount; i++) {

    int sub = thresholds[i].sub;
    int sensor = thresholds[i].sensor;

    if (sub < 1 || sub > MAX_NODES) continue;
    if (sensor < 0 || sensor >= 6) continue;
    if (nodes[sub].lastSeenMs == 0) continue;

    float value = nodes[sub].last.v[sensor];

    bool outOfRange = (value > thresholds[i].upper || value < thresholds[i].lower);

    if (outOfRange) {

      // 🔥 cooldown protection
      if (!alertActive[sub][sensor] || (now - lastAlertTime[sub][sensor] > ALERT_COOLDOWN_MS)) {

        alertActive[sub][sensor] = true;
        lastAlertTime[sub][sensor] = now;

        String level = (value > thresholds[i].upper) ? "HIGH" : "LOW";

        // 🔥 build ONE clean message
        String msg = "ALERT:\n";
        msg += thresholds[i].key;
        msg += ": ";
        msg += String(value, 1);
        msg += thresholds[i].unit;
        msg += " (";
        msg += level;
        msg += ")";

        // 🔥 send to all phones
        for (int p = 0; p < phoneCount; p++) {
          enqueueSMS(phones[p], msg);
        }
      }

    } else {
      // reset when back to normal
      alertActive[sub][sensor] = false;
    }
  }
}

// ---------- SMS STATE MACHINE ----------
enum SMSState {
  SMS_IDLE,
  SMS_WAIT_TEXT_MODE,
  SMS_WAIT_PROMPT,
  SMS_WAIT_DONE
};

SMSState smsState = SMS_IDLE;

SMSItem currentSMS;
uint32_t smsTimer = 0;

void processSMS() {

  switch (smsState) {

    case SMS_IDLE:
      if (smsHead != smsTail && millis() - lastSMSSent > 5000) {
        currentSMS = smsQueue[smsHead];
        smsHead = (smsHead + 1) % SMS_QUEUE_SIZE;

        sim800.println("AT+CMGF=1"); // text mode
        smsTimer = millis();
        smsState = SMS_WAIT_TEXT_MODE;
      }
      break;

    case SMS_WAIT_TEXT_MODE:
      if (millis() - smsTimer > 500) {
        sim800.print("AT+CMGS=\"");
        sim800.print(currentSMS.number);
        sim800.println("\"");

        smsTimer = millis();
        smsState = SMS_WAIT_PROMPT;
      }
      break;

    case SMS_WAIT_PROMPT:
      if (millis() - smsTimer > 500) {
        sim800.print(currentSMS.message);
        sim800.write(26); // CTRL+Z

        smsTimer = millis();
        smsState = SMS_WAIT_DONE;
      }
      break;

    case SMS_WAIT_DONE:
      if (millis() - smsTimer > 4000) {
        Serial.println("📨 SMS sent (non-blocking)");
        lastSMSSent = millis();
        smsState = SMS_IDLE;
      }
      break;
  }
}

void setup() {
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(STATUS_LED, OUTPUT);

  // Power ON indicator
  digitalWrite(STATUS_LED, HIGH);

  Serial.begin(115200);
  delay(600);

  // UART from M1
  uartLink.begin(LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);
  Serial.println("✅ UART ready (from M1)");

  // SIM800L
  sim800.begin(SIM_BAUD, SERIAL_8N1, SIM_RX, SIM_TX);
  Serial.println("✅ SIM800L UART ready");

  // SD
  if (SD.begin(SD_CS)) {
    sdReady = true;
    Serial.println("✅ SD ready");
  } else {
    Serial.println("⚠ SD not ready (offline queue disabled)");
  }

  // Wi-Fi + AWS
  connectWiFi();
  connectAWS();

  // Initialization finished
  digitalWrite(STATUS_LED, LOW);

  loadConfig();
Serial.printf("📂 Loaded config: %d thresholds, %d phones\n", thresholdCount, phoneCount);

  // Sync time from SIM (best-effort)
  epochAtSync = getEpochFromSIM800L();
  millisAtSync = millis();
  if (epochAtSync) Serial.printf("✅ SIM time synced: %u\n", epochAtSync);
  else Serial.println("⚠ SIM time not available yet (timestamp=0)");
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWifiAttempt > WIFI_RETRY_INTERVAL) {
      lastWifiAttempt = millis();
      Serial.println("🔄 Reconnecting WiFi...");
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }
  if (!mqtt.connected()) {
    if (WiFi.status() == WL_CONNECTED) {
      connectAWS();
    }
  }
  mqtt.loop();
  processSMS();

  if (millis() - lastConfigRequest > CONFIG_REFRESH_INTERVAL) {
  lastConfigRequest = millis();

    delay(200); // ✅ small buffer

    mqtt.publish(REQUEST_TOPIC, "{\"machine_id\":\"M2\"}");
    Serial.println("🔄 Requested config refresh");
  }

  // Read data from M1
  uartReadLoop();

  checkThresholdsAndAlert(); //always run 
  

  // Mark offline
  uint32_t now = millis();
  for (int id = 1; id <= MAX_NODES; id++) {
    if (nodes[id].lastSeenMs == 0) continue;
    if (nodes[id].online && (now - nodes[id].lastSeenMs > NODE_TIMEOUT_MS)) {
      nodes[id].online = false;
    }
  }

  // Publish every 1 second
  if (now - lastPublish >= PUBLISH_INTERVAL_MS) {
    lastPublish = now;

    // refresh SIM time occasionally (optional)
    if (epochAtSync == 0 || (now - millisAtSync) > 60000) {
      uint32_t e = getEpochFromSIM800L();
      if (e) { epochAtSync = e; millisAtSync = now; }
    }

    String payload = buildJson();

    bool ok = mqtt.publish(AWS_TOPIC, payload.c_str());
    if (ok) {
      Serial.println("☁️ Published batch");
      publishSignal();      
      replayQueueIfAny(); // try to drain backlog
    } else {
      Serial.println("❌ Publish failed -> queued to SD");
      queueToSD(payload);
    }
  }
}
