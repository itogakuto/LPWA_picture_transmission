#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>

#include "../common/LoRaImageProtocol.h"
#include "receiver_secrets.h"

#if __has_include("receiver_control_config.h")
  #include "receiver_control_config.h"
  #define CLOUD_CONTROL_ENABLED 1
#else
  #define CLOUD_CONTROL_ENABLED 0
#endif

// E32配線
constexpr int E32_RX_PIN = 16;
constexpr int E32_TX_PIN = 17;
constexpr int M0 = 25;
constexpr int M1 = 26;
constexpr int AUX = 27;
constexpr size_t RADIO_RX_BUFFER_BYTES = 2048;

HardwareSerial radio(2);

uint8_t jpeg[MAX_IMAGE_BYTES];
// Drive保存時だけにEXIF Orientation (反時計回り90度) を付加する作業用バッファ。
// JPEGを復号・再圧縮しないため、画質とLoRa受信CRCには影響しない。
constexpr size_t EXIF_ORIENTATION_BYTES = 36;
uint8_t jpegForDrive[MAX_IMAGE_BYTES + EXIF_ORIENTATION_BYTES];
bool got[MAX_PACKETS];

bool active = false;
bool radioReady = false;

uint16_t id = 0;
uint16_t total = 0;
size_t size = 0;
uint32_t sum = 0;
uint32_t lastAt = 0;
uint8_t imageQuality = 0;

enum CloudRequestAction : uint8_t {
  CLOUD_REQUEST_NONE,
  CLOUD_REQUEST_CANCEL,
  CLOUD_REQUEST_DISCARD_STALE,
};

// ---- Cloudflare capture control ----
constexpr uint32_t CONTROL_POLL_INTERVAL_MS = 5000;
constexpr uint32_t CONTROL_CANCEL_POLL_INTERVAL_MS = 2000;
constexpr uint32_t CONTROL_PIR_POLL_INTERVAL_MS = 5000;
constexpr uint32_t CONTROL_FLASH_POLL_INTERVAL_MS = 5000;
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 60000;
constexpr uint32_t HEARTBEAT_ACK_TIMEOUT_MS = 15000;
constexpr uint32_t CAPTURE_ACK_TIMEOUT_MS = 8000;
constexpr uint8_t CAPTURE_REQUEST_MAX_ATTEMPTS = 3;
uint32_t lastControlPollAt = 0;
uint32_t lastCancelPollAt = 0;
uint32_t lastPirPollAt = 0;
uint32_t lastFlashPollAt = 0;
uint32_t lastHeartbeatAt = 0;
uint32_t heartbeatDeadlineAt = 0;
uint16_t captureCommandId = 1;
uint16_t captureAwaitingId = 0;
uint8_t captureCommandAttempts = 0;
bool captureAckWaiting = false;
uint32_t captureAckDeadlineAt = 0;
String cloudRequestId;
String cloudFileName;
String lastDriveImageUrl;
uint16_t receivedPackets = 0;
uint16_t lastReportedPackets = 0;
bool pirSettingKnown = false;
bool lastPirEnabled = false;
bool flashSettingKnown = false;
bool lastFlashEnabled = true;
bool heartbeatWaiting = false;
uint16_t nextHeartbeatId = 1;
uint16_t heartbeatAwaitingId = 0;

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

// A smallest possible frame is estimated at 202 ms, so 2048 records still
// cover the 360 s/hour cap while saving 16 KiB of ESP32 RAM.
constexpr uint16_t TX_HISTORY_SIZE = 2048;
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
  const size_t frameBytes = FRAME_HEADER_BYTES + length;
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

// EXIF Orientation=8 は「反時計回りに90度回転して表示」を表す。
// SOI (FF D8) の直後へAPP1/EXIFセグメントを挿入する。画素データは変更しない。
bool makeCounterclockwise90JpegForDrive(size_t &uploadSize) {
  if (size < 2 || jpeg[0] != 0xFF || jpeg[1] != 0xD8) return false;

  static const uint8_t exifOrientationClockwise90[] = {
    0xFF, 0xE1, 0x00, 0x22,              // APP1, segment length = 34
    'E', 'x', 'i', 'f', 0x00, 0x00,
    'M', 'M', 0x00, 0x2A, 0x00, 0x00, 0x00, 0x08,
    0x00, 0x01,                          // IFD entry count
    0x01, 0x12,                          // Orientation tag
    0x00, 0x03,                          // type: SHORT
    0x00, 0x00, 0x00, 0x01,              // one value
    0x00, 0x08, 0x00, 0x00,              // value 8 = 90° counterclockwise
    0x00, 0x00, 0x00, 0x00               // next IFD offset
  };

  static_assert(
    sizeof(exifOrientationClockwise90) == EXIF_ORIENTATION_BYTES,
    "EXIF buffer size must match EXIF_ORIENTATION_BYTES"
  );

  memcpy(jpegForDrive, jpeg, 2);
  memcpy(jpegForDrive + 2, exifOrientationClockwise90,
         sizeof(exifOrientationClockwise90));
  memcpy(jpegForDrive + 2 + sizeof(exifOrientationClockwise90),
         jpeg + 2, size - 2);
  uploadSize = size + sizeof(exifOrientationClockwise90);
  return true;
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

#if CLOUD_CONTROL_ENABLED
String cloudRequestIdFromJson(const String &body) {
  const String key = "\"requestId\":\"";
  const int start = body.indexOf(key);
  if (start < 0) return "";
  const int valueStart = start + key.length();
  const int valueEnd = body.indexOf('"', valueStart);
  return valueEnd < 0 ? "" : body.substring(valueStart, valueEnd);
}

String cloudFileNameFromJson(const String &body) {
  const String key = "\"fileName\":\"";
  const int start = body.indexOf(key);
  if (start < 0) return "";
  const int valueStart = start + key.length();
  const int valueEnd = body.indexOf('"', valueStart);
  return valueEnd < 0 ? "" : body.substring(valueStart, valueEnd);
}

bool postCloudStatus(const char *status, const char *detail, const String &imageUrl = "", int received = -1, int packetTotal = -1, int imageBytes = -1, int quality = -1) {
  if (cloudRequestId.length() == 0 || !connectWiFi()) return false;
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  if (!http.begin(client, String(CONTROL_API_URL) + "/api/receiver/status")) return false;
  http.setTimeout(3500);
  http.addHeader("Authorization", "Bearer " + String(CONTROL_DEVICE_TOKEN));
  http.addHeader("Content-Type", "application/json");
  String body;
  body.reserve(256);
  body = "{\"requestId\":\"" + cloudRequestId +
                "\",\"status\":\"" + status +
                "\",\"detail\":\"" + detail + "\"}";
  if (imageUrl.length() > 0) {
    body.remove(body.length() - 1);
    body += ",\"imageUrl\":\"" + imageUrl + "\"}";
  }
  if (received >= 0 && packetTotal >= 0 && imageBytes >= 0) {
    body.remove(body.length() - 1);
    body += ",\"receivedPackets\":" + String(received) +
            ",\"totalPackets\":" + String(packetTotal) +
            ",\"imageBytes\":" + String(imageBytes) + "}";
  }
  if (quality >= 0) {
    body.remove(body.length() - 1);
    body += ",\"imageQuality\":" + String(quality) + "}";
  }
  const int result = http.POST(body);
  http.end();
  return result == 200;
}

bool sendCloudCaptureCommand() {
  if (cloudRequestId.length() == 0 || captureCommandAttempts >= CAPTURE_REQUEST_MAX_ATTEMPTS) {
    return false;
  }

  ++captureCommandAttempts;
  if (!sendFrameWithDutyControl(radio, AUX, CAPTURE_REQUEST, captureAwaitingId, 0, 1, nullptr, 0)) {
    return false;
  }

  captureAckWaiting = true;
  captureAckDeadlineAt = millis() + CAPTURE_ACK_TIMEOUT_MS;
  postCloudStatus(
    "lora_command_sent",
    (String("capture command sent; awaiting camera acknowledgement (") +
     String(captureCommandAttempts) + "/" + String(CAPTURE_REQUEST_MAX_ATTEMPTS) + ")").c_str()
  );
  Serial.printf("Cloud capture command sent: %s (attempt %u/%u)\n",
                cloudRequestId.c_str(), captureCommandAttempts, CAPTURE_REQUEST_MAX_ATTEMPTS);
  return true;
}

void pollCloudCaptureRequest() {
  if (cloudRequestId.length() > 0 || active || !connectWiFi()) return;
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  if (!http.begin(client, String(CONTROL_API_URL) + "/api/receiver/poll")) return;
  http.addHeader("Authorization", "Bearer " + String(CONTROL_DEVICE_TOKEN));
  const int result = http.GET();
  const String body = http.getString();
  http.end();
  if (result != 200 || body.indexOf("\"capture\":true") < 0) return;

  cloudRequestId = cloudRequestIdFromJson(body);
  cloudFileName = cloudFileNameFromJson(body);
  if (cloudRequestId.length() == 0) return;
  const uint16_t commandId = captureCommandId++;
  if (captureCommandId == 0) captureCommandId = 1;
  captureAwaitingId = commandId;
  captureCommandAttempts = 0;
  captureAckWaiting = false;
  if (!sendCloudCaptureCommand()) {
    postCloudStatus("failed", "could not send capture command over LoRa");
    cloudRequestId = "";
    cloudFileName = "";
  }
}

CloudRequestAction cloudRequestAction() {
  if (cloudRequestId.length() == 0 || !connectWiFi()) return CLOUD_REQUEST_NONE;
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  const String url = String(CONTROL_API_URL) + "/api/receiver/cancel?id=" + cloudRequestId;
  if (!http.begin(client, url)) return CLOUD_REQUEST_NONE;
  http.addHeader("Authorization", "Bearer " + String(CONTROL_DEVICE_TOKEN));
  const int result = http.GET();
  const String body = http.getString();
  http.end();
  if (result != 200) return CLOUD_REQUEST_NONE;
  if (body.indexOf("\"cancel\":true") >= 0) return CLOUD_REQUEST_CANCEL;
  if (body.indexOf("\"discard\":true") >= 0) return CLOUD_REQUEST_DISCARD_STALE;
  return CLOUD_REQUEST_NONE;
}

bool cloudPirEnabled(bool &enabled) {
  if (!connectWiFi()) return false;
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  if (!http.begin(client, String(CONTROL_API_URL) + "/api/receiver/pir")) return false;
  http.addHeader("Authorization", "Bearer " + String(CONTROL_DEVICE_TOKEN));
  const int result = http.GET();
  const String body = http.getString();
  http.end();
  if (result != 200) return false;
  if (body.indexOf("\"enabled\":true") >= 0) { enabled = true; return true; }
  if (body.indexOf("\"enabled\":false") >= 0) { enabled = false; return true; }
  return false;
}

void acknowledgePirSetting() {
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  if (!http.begin(client, String(CONTROL_API_URL) + "/api/receiver/pir/applied")) return;
  http.addHeader("Authorization", "Bearer " + String(CONTROL_DEVICE_TOKEN));
  http.POST(String("{}"));
  http.end();
}

void pollCloudPirSetting() {
  if (active) return;  // Never inject a command while the image stream is active.
  bool wanted = false;
  if (!cloudPirEnabled(wanted)) return;
  if (pirSettingKnown && wanted == lastPirEnabled) return;
  const uint8_t payload[] = { static_cast<uint8_t>(wanted ? 1 : 0) };
  if (sendFrameWithDutyControl(radio, AUX, PIR_CONTROL, 0, 0, 1, payload, sizeof(payload))) {
    pirSettingKnown = true;
    lastPirEnabled = wanted;
    acknowledgePirSetting();
    Serial.printf("Cloud PIR control sent: %s\n", wanted ? "enabled" : "disabled");
  }
}

bool cloudFlashEnabled(bool &enabled) {
  if (!connectWiFi()) return false;
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  if (!http.begin(client, String(CONTROL_API_URL) + "/api/receiver/flash")) return false;
  http.addHeader("Authorization", "Bearer " + String(CONTROL_DEVICE_TOKEN));
  const int result = http.GET();
  const String body = http.getString();
  http.end();
  if (result != 200) return false;
  if (body.indexOf("\"enabled\":true") >= 0) { enabled = true; return true; }
  if (body.indexOf("\"enabled\":false") >= 0) { enabled = false; return true; }
  return false;
}

void acknowledgeFlashSetting() {
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  if (!http.begin(client, String(CONTROL_API_URL) + "/api/receiver/flash/applied")) return;
  http.addHeader("Authorization", "Bearer " + String(CONTROL_DEVICE_TOKEN));
  http.POST(String("{}"));
  http.end();
}

void pollCloudFlashSetting() {
  if (active) return;
  bool wanted = true;
  if (!cloudFlashEnabled(wanted)) return;
  if (flashSettingKnown && wanted == lastFlashEnabled) return;
  const uint8_t payload[] = { static_cast<uint8_t>(wanted ? 1 : 0) };
  if (sendFrameWithDutyControl(radio, AUX, FLASH_CONTROL, 0, 0, 1, payload, sizeof(payload))) {
    flashSettingKnown = true;
    lastFlashEnabled = wanted;
    acknowledgeFlashSetting();
    Serial.printf("Cloud flash control sent: %s\n", wanted ? "enabled" : "disabled");
  }
}

void postCloudHeartbeat(int senderOnline = -1) {
  if (!connectWiFi()) return;
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  if (!http.begin(client, String(CONTROL_API_URL) + "/api/receiver/heartbeat")) return;
  http.addHeader("Authorization", "Bearer " + String(CONTROL_DEVICE_TOKEN));
  http.addHeader("Content-Type", "application/json");
  String body = "{}";
  if (senderOnline >= 0) {
    body = String("{\"senderOnline\":") + (senderOnline ? "true" : "false") + "}";
  }
  http.POST(body);
  http.end();
}

void cancelCloudCapture() {
  Serial.println("Cloud cancellation received; sending LoRa ABORT");
  // id=0 is a capture-wide cancellation, including the short gap before IMAGE_START.
  sendFrameWithDutyControl(radio, AUX, ABORT, 0, 0, 0, nullptr, 0);
  active = false;
  captureAckWaiting = false;
  captureCommandAttempts = 0;
  postCloudStatus("cancelled", "cancelled from smartphone dashboard");
  cloudRequestId = "";
  cloudFileName = "";
}

void discardStaleCloudCapture() {
  // A terminal request (for example, the dashboard's 20 minute timeout)
  // must not keep this receiver from polling later queued requests.
  Serial.printf("Discarding stale cloud request: %s\n", cloudRequestId.c_str());
  cloudRequestId = "";
  cloudFileName = "";
  captureAckWaiting = false;
  captureCommandAttempts = 0;
}
#endif

void rememberDriveImageUrl(const String &response) {
#if CLOUD_CONTROL_ENABLED
  lastDriveImageUrl = "";
  const String key = "\"fileId\":\"";
  const int start = response.indexOf(key);
  if (start < 0) return;
  const int valueStart = start + key.length();
  const int valueEnd = response.indexOf('"', valueStart);
  if (valueEnd < 0) return;
  const String fileId = response.substring(valueStart, valueEnd);
  lastDriveImageUrl = "https://drive.google.com/thumbnail?id=" + fileId + "&sz=w1200";
#endif
}

bool uploadToDrive() {
#if CLOUD_CONTROL_ENABLED
  lastDriveImageUrl = "";
#endif
  if (!connectWiFi()) {
    Serial.println("Drive upload failed: Wi-Fi");
    return false;
  }

  size_t uploadSize = 0;
  if (!makeCounterclockwise90JpegForDrive(uploadSize)) {
    Serial.println("Drive upload failed: JPEG orientation wrapper");
    return false;
  }

  String body;
  const String fileName = cloudFileName.length() > 0
    ? cloudFileName
    : String("lora_image_") + String(id) + ".jpg";
  body.reserve(180 + fileName.length() + 4 * ((uploadSize + 2) / 3));
  body =
    "{\"token\":\"" + String(UPLOAD_TOKEN) +
    "\",\"imageId\":" + String(id) +
    ",\"crc32\":" + String(sum) +
    ",\"filename\":\"" + fileName + "\""
    ",\"jpegBase64\":\"" + base64Encode(jpegForDrive, uploadSize) + "\"}";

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
    rememberDriveImageUrl(directResponse);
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
  rememberDriveImageUrl(resultResponse);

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

#if CLOUD_CONTROL_ENABLED
  if (cloudRequestId.length() > 0) {
    if (!saved) {
      postCloudStatus("failed", "LoRa image received but Drive upload failed");
      cloudRequestId = "";
      cloudFileName = "";
    } else {
      postCloudStatus("completed", "original camera image saved to Drive", lastDriveImageUrl, receivedPackets, total, size, imageQuality);
      cloudRequestId = "";
      cloudFileName = "";
    }
  }
#endif

  active = false;
}

void handleFrame(const Frame &f) {
  if (f.type == IMAGE_START) {
    if (f.length != 8 && f.length != 9) return;

    size = read32(f.payload);
    total = f.total;
    id = f.id;
    sum = read32(f.payload + 4);
    imageQuality = f.length == 9 ? f.payload[8] : 0;
    // The image itself proves the camera accepted the command, even if its
    // small CAPTURE_ACK frame was lost.
    captureAckWaiting = false;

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

    receivedPackets = 0;
    lastReportedPackets = 0;

    active = true;
    lastAt = millis();

#if CLOUD_CONTROL_ENABLED
    if (cloudRequestId.length() > 0) {
      postCloudStatus("receiving", "LoRa image transfer started", "", 0, total, size, imageQuality);
    }
#endif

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

    if (!got[f.sequence]) {
      got[f.sequence] = true;
      ++receivedPackets;
#if CLOUD_CONTROL_ENABLED
      if (cloudRequestId.length() > 0 &&
          (receivedPackets - lastReportedPackets >= 10 || receivedPackets == total)) {
        postCloudStatus("receiving", "LoRa image transfer in progress", "", receivedPackets, total, size, imageQuality);
        lastReportedPackets = receivedPackets;
        Serial.printf("[RX] %u/%u packet (%.1f%%)\n", receivedPackets, total,
                      100.0f * receivedPackets / total);
      }
#endif
    }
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

  radio.setRxBufferSize(RADIO_RX_BUFFER_BYTES);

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
    if (frame.type == HEARTBEAT_ACK && heartbeatWaiting && frame.id == heartbeatAwaitingId) {
      heartbeatWaiting = false;
      Serial.println("[HEARTBEAT] Sender replied");
#if CLOUD_CONTROL_ENABLED
      postCloudHeartbeat(1);
#endif
    } else if (frame.type == CAPTURE_ACK && captureAckWaiting && frame.id == captureAwaitingId) {
      captureAckWaiting = false;
#if CLOUD_CONTROL_ENABLED
      postCloudStatus("camera_command_received", "camera acknowledged capture request; preparing image");
#endif
      Serial.println("[CAPTURE] Camera acknowledged request; waiting for image transfer");
    } else {
      handleFrame(frame);
    }
  }

  if (active && millis() - lastAt > 60000) {
    abortImage(4);
  }

#if CLOUD_CONTROL_ENABLED
  if (cloudRequestId.length() > 0 && millis() - lastCancelPollAt >= CONTROL_CANCEL_POLL_INTERVAL_MS) {
    lastCancelPollAt = millis();
    const CloudRequestAction action = cloudRequestAction();
    if (action == CLOUD_REQUEST_CANCEL) {
      cancelCloudCapture();
    } else if (action == CLOUD_REQUEST_DISCARD_STALE) {
      discardStaleCloudCapture();
    }
  }
  if (captureAckWaiting && !active &&
      uint32_t(millis() - captureAckDeadlineAt) < 0x80000000UL) {
    captureAckWaiting = false;
    if (captureCommandAttempts < CAPTURE_REQUEST_MAX_ATTEMPTS) {
      Serial.println("[CAPTURE] Camera acknowledgement timed out; retrying command");
      if (!sendCloudCaptureCommand()) {
        postCloudStatus("failed", "could not retry capture command over LoRa");
        cloudRequestId = "";
        cloudFileName = "";
      }
    } else {
      postCloudStatus("failed", "camera did not acknowledge capture command after 3 attempts");
      Serial.println("[CAPTURE] Camera acknowledgement failed after 3 attempts");
      cloudRequestId = "";
      cloudFileName = "";
    }
  }
  if (millis() - lastControlPollAt >= CONTROL_POLL_INTERVAL_MS) {
    lastControlPollAt = millis();
    pollCloudCaptureRequest();
  }
  if (millis() - lastPirPollAt >= CONTROL_PIR_POLL_INTERVAL_MS) {
    lastPirPollAt = millis();
    pollCloudPirSetting();
  }
  if (millis() - lastFlashPollAt >= CONTROL_FLASH_POLL_INTERVAL_MS) {
    lastFlashPollAt = millis();
    pollCloudFlashSetting();
  }
  if (!active && !heartbeatWaiting && millis() - lastHeartbeatAt >= HEARTBEAT_INTERVAL_MS) {
    const uint16_t heartbeatId = nextHeartbeatId++;
    if (nextHeartbeatId == 0) nextHeartbeatId = 1;
    if (sendFrameWithDutyControl(radio, AUX, HEARTBEAT, heartbeatId, 0, 1, nullptr, 0)) {
      heartbeatAwaitingId = heartbeatId;
      heartbeatWaiting = true;
      heartbeatDeadlineAt = millis() + HEARTBEAT_ACK_TIMEOUT_MS;
      lastHeartbeatAt = millis();
      postCloudHeartbeat();
      Serial.println("[HEARTBEAT] Checking sender...");
    }
  }
  if (heartbeatWaiting && uint32_t(millis() - heartbeatDeadlineAt) < 0x80000000UL) {
    heartbeatWaiting = false;
    lastHeartbeatAt = millis();
    postCloudHeartbeat(0);
    Serial.println("[HEARTBEAT] Sender did not reply");
  }
#endif

  delay(1);
}
