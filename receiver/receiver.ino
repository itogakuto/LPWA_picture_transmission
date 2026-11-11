#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>

#include "../common/LoRaImageProtocol.h"
#include "receiver_secrets.h"

// E32配線
constexpr int E32_RX_PIN = 16;
constexpr int E32_TX_PIN = 17;
constexpr int M0 = 25;
constexpr int M1 = 26;
constexpr int AUX = 27;

HardwareSerial radio(2);

uint8_t jpeg[MAX_IMAGE_BYTES];
bool got[MAX_PACKETS];

bool active = false;
bool radioReady = false;

uint16_t id = 0;
uint16_t total = 0;
size_t size = 0;
uint32_t sum = 0;
uint32_t lastAt = 0;

// ---- LoRa送信時間制御：ACK / NACK / ABORT用 ----
constexpr uint32_t MAX_CONTINUOUS_TX_MS = 350;
constexpr uint32_t REST_MULTIPLIER = 10;
constexpr uint32_t REST_MARGIN_MS = 100;

constexpr uint32_t DUTY_WINDOW_MS = 60UL * 60UL * 1000UL;
constexpr uint32_t MAX_TX_PER_HOUR_MS = 360UL * 1000UL;

constexpr uint32_t E32_AIR_RATE_BPS = 4800;
constexpr uint32_t AIRTIME_MARGIN_MS = 180;

struct TxRecord {
  uint32_t sentAt;
  uint16_t airtimeMs;
};

constexpr uint16_t TX_HISTORY_SIZE = 4096;
TxRecord txHistory[TX_HISTORY_SIZE];
uint16_t txHistoryHead = 0;
uint16_t txHistoryCount = 0;

uint32_t estimateAirtimeMs(size_t frameBytes) {
  uint32_t dataTimeMs =
    (frameBytes * 8UL * 1000UL + E32_AIR_RATE_BPS - 1)
    / E32_AIR_RATE_BPS;

  return dataTimeMs + AIRTIME_MARGIN_MS;
}

uint32_t usedAirtimeLastHour() {
  const uint32_t now = millis();
  uint32_t totalAirtime = 0;

  for (uint16_t i = 0; i < txHistoryCount; i++) {
    uint16_t index =
      (txHistoryHead + TX_HISTORY_SIZE - txHistoryCount + i)
      % TX_HISTORY_SIZE;

    if (now - txHistory[index].sentAt < DUTY_WINDOW_MS) {
      totalAirtime += txHistory[index].airtimeMs;
    }
  }

  return totalAirtime;
}

void waitForHourlyLimit(uint32_t nextAirtimeMs) {
  while (usedAirtimeLastHour() + nextAirtimeMs > MAX_TX_PER_HOUR_MS) {
    Serial.println("Receiver hourly TX limit: waiting...");
    delay(1000);
  }
}

void recordTransmission(uint32_t airtimeMs) {
  txHistory[txHistoryHead] = {
    millis(),
    static_cast<uint16_t>(airtimeMs)
  };

  txHistoryHead = (txHistoryHead + 1) % TX_HISTORY_SIZE;

  if (txHistoryCount < TX_HISTORY_SIZE) {
    txHistoryCount++;
  }
}

bool sendFrameWithDutyControl(
  HardwareSerial &serial,
  int auxPin,
  uint8_t type,
  uint16_t imageId,
  uint16_t sequence,
  uint16_t packetTotal,
  const uint8_t *payload,
  uint8_t length
) {
  const size_t frameBytes = 13 + length;
  const uint32_t airtimeMs = estimateAirtimeMs(frameBytes);

  if (airtimeMs > MAX_CONTINUOUS_TX_MS) {
    Serial.printf(
      "Receiver TX blocked: %lu ms exceeds burst limit\n",
      static_cast<unsigned long>(airtimeMs)
    );
    return false;
  }

  waitForHourlyLimit(airtimeMs);

  if (!sendFrame(
    serial, auxPin, type, imageId, sequence, packetTotal, payload, length
  )) {
    return false;
  }

  recordTransmission(airtimeMs);

  const uint32_t restMs =
    airtimeMs * REST_MULTIPLIER + REST_MARGIN_MS;

  Serial.printf(
    "Receiver TX %.3f s -> rest %.3f s\n",
    airtimeMs / 1000.0f,
    restMs / 1000.0f
  );

  delay(restMs);
  return true;
}

// ---- Google Drive アップロード ----

String base64Encode(const uint8_t *data, size_t length) {
  static const char table[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

  String out;
  out.reserve(4 * ((length + 2) / 3));

  for (size_t i = 0; i < length; i += 3) {
    uint32_t value = uint32_t(data[i]) << 16;

    bool second = i + 1 < length;
    bool third = i + 2 < length;

    if (second) value |= uint32_t(data[i + 1]) << 8;
    if (third) value |= data[i + 2];

    out += table[(value >> 18) & 63];
    out += table[(value >> 12) & 63];
    out += second ? table[(value >> 6) & 63] : '=';
    out += third ? table[value & 63] : '=';
  }

  return out;
}

bool connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return true;

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  uint32_t started = millis();

  while (
    WiFi.status() != WL_CONNECTED &&
    millis() - started < 20000
  ) {
    delay(250);
  }

  return WiFi.status() == WL_CONNECTED;
}

bool uploadToDrive() {
  if (!connectWiFi()) {
    Serial.println("Drive upload failed: Wi-Fi");
    return false;
  }

  String body =
    "{\"token\":\"" + String(UPLOAD_TOKEN) +
    "\",\"imageId\":" + String(id) +
    ",\"crc32\":" + String(sum) +
    ",\"jpegBase64\":\"" + base64Encode(jpeg, size) + "\"}";

  const char *responseHeaders[] = {"Location"};

  WiFiClientSecure postClient;
  postClient.setInsecure();

  HTTPClient postHttp;
  postHttp.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
  postHttp.collectHeaders(responseHeaders, 1);

  if (!postHttp.begin(postClient, APPS_SCRIPT_URL)) {
    Serial.println("Drive upload failed: HTTPS start");
    return false;
  }

  postHttp.addHeader("Content-Type", "application/json");

  int postStatus = postHttp.POST(
    reinterpret_cast<uint8_t *>(const_cast<char *>(body.c_str())),
    body.length()
  );

  String redirectUrl = postHttp.header("Location");
  String directResponse = postHttp.getString();

  postHttp.end();

  if (postStatus == 200) {
    Serial.printf("Drive HTTP 200: %s\n", directResponse.c_str());
    return directResponse.indexOf("\"ok\":true") >= 0;
  }

  if (
    (postStatus != 301 && postStatus != 302 &&
     postStatus != 303 && postStatus != 307) ||
    redirectUrl.length() == 0
  ) {
    Serial.printf(
      "Drive POST HTTP %d: %s\n",
      postStatus,
      directResponse.c_str()
    );
    return false;
  }

  WiFiClientSecure resultClient;
  resultClient.setInsecure();

  HTTPClient resultHttp;

  if (!resultHttp.begin(resultClient, redirectUrl)) {
    Serial.println("Drive upload failed: redirect HTTPS start");
    return false;
  }

  int resultStatus = resultHttp.GET();
  String resultResponse = resultHttp.getString();

  resultHttp.end();

  Serial.printf(
    "Drive HTTP %d: %s\n",
    resultStatus,
    resultResponse.c_str()
  );

  return resultStatus == 200 &&
         resultResponse.indexOf("\"ok\":true") >= 0;
}

// ---- LoRa画像受信 ----

void abortImage(uint8_t why) {
  sendFrameWithDutyControl(
    radio, AUX, ABORT, id, 0, total, &why, 1
  );

  active = false;
}

void sendNack() {
  uint8_t payload[17];
  uint8_t missingCount = 0;

  for (uint16_t sequence = 0;
       sequence < total && missingCount < 8;
       sequence++) {
    if (!got[sequence]) {
      write16(payload + 1 + 2 * missingCount, sequence);
      missingCount++;
    }
  }

  if (missingCount == 0) return;

  payload[0] = missingCount;

  sendFrameWithDutyControl(
    radio, AUX, NACK, id, 0, total,
    payload, 1 + 2 * missingCount
  );
}

void finishImage() {
  for (uint16_t sequence = 0; sequence < total; sequence++) {
    if (!got[sequence]) {
      sendNack();
      return;
    }
  }

  bool jpegValid =
    crc32(jpeg, size) == sum &&
    size >= 4 &&
    jpeg[0] == 0xFF &&
    jpeg[1] == 0xD8 &&
    jpeg[size - 2] == 0xFF &&
    jpeg[size - 1] == 0xD9;

  if (!jpegValid) {
    abortImage(6);
    return;
  }

  // Drive保存より先に、LoRa転送完了を送信側へ知らせる
  sendFrameWithDutyControl(
    radio, AUX, ACK_COMPLETE, id, 0, total, nullptr, 0
  );

  bool saved = uploadToDrive();

  Serial.println(saved ? "Drive saved" : "Drive save failed");

  active = false;
}

void handleFrame(const Frame &f) {
  if (f.type == IMAGE_START) {
    if (f.length != 8) return;

    size = read32(f.payload);
    total = f.total;
    id = f.id;
    sum = read32(f.payload + 4);

    if (
      size == 0 ||
      size > MAX_IMAGE_BYTES ||
      total == 0 ||
      total > MAX_PACKETS ||
      total != (size + 31) / 32
    ) {
      abortImage(1);
      return;
    }

    memset(got, 0, sizeof(got));

    active = true;
    lastAt = millis();

    return;
  }

  if (!active || f.id != id || f.total != total) return;

  if (f.type == IMAGE_DATA) {
    if (f.sequence >= total) {
      abortImage(3);
      return;
    }

    size_t offset = size_t(f.sequence) * CHUNK_BYTES;
    uint8_t expectedLength = static_cast<uint8_t>(
      min(size_t(CHUNK_BYTES), size - offset)
    );

    if (f.length != expectedLength) {
      abortImage(3);
      return;
    }

    memcpy(jpeg + offset, f.payload, f.length);

    got[f.sequence] = true;
    lastAt = millis();

  } else if (f.type == IMAGE_END) {
    finishImage();
  }
}

void setup() {
  pinMode(M0, OUTPUT);
  pinMode(M1, OUTPUT);
  pinMode(AUX, INPUT);

  digitalWrite(M0, LOW);
  digitalWrite(M1, LOW);

  Serial.begin(115200);

  radio.begin(
    9600,
    SERIAL_8N1,
    E32_RX_PIN,
    E32_TX_PIN
  );

  radioReady = configureE32JapanProfile(radio, M0, M1, AUX);

  Serial.println(
    radioReady
      ? "Receiver ready: 921 MHz / 4.8 kbps / Drive upload enabled"
      : "E32 configuration failed; radio disabled"
  );
}

void loop() {
  if (!radioReady) {
    delay(100);
    return;
  }

  Frame frame;

  if (readFrame(radio, frame)) {
    handleFrame(frame);
  }

  if (active && millis() - lastAt > 60000) {
    abortImage(4);
  }

  delay(1);
}