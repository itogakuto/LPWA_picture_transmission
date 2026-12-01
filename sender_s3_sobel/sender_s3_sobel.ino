// ESP32-S3-CAM / 303ESPCAM01 + E32-900T20D + SB412A
// SB412A detects motion (VOUT -> GPIO2).  The current experiment sends only
// one original QVGA colour JPEG per trigger or remote capture command.

#include <Arduino.h>
#include "esp32-hal-rgb-led.h"
#include "esp_camera.h"
#include "img_converters.h"
#include "esp_heap_caps.h"
#include "../common/LoRaImageProtocol.h"

// 303ESPCAM01 / ESP32CAM_V1.1 (OV2640)
#define CAM_PWDN  -1
#define CAM_RESET -1
#define CAM_XCLK  15
#define CAM_SIOD  4
#define CAM_SIOC  5
#define CAM_D7    16
#define CAM_D6    17
#define CAM_D5    18
#define CAM_D4    12
#define CAM_D3    10
#define CAM_D2    8
#define CAM_D1    9
#define CAM_D0    11
#define CAM_VSYNC 6
#define CAM_HREF  7
#define CAM_PCLK  13

// E32-900T20D
constexpr int E32_RX_PIN  = 41; // ESP RX <- E32 TXD
constexpr int E32_TX_PIN  = 42; // ESP TX -> E32 RXD
constexpr int E32_M0_PIN  = 14;
constexpr int E32_M1_PIN  = 21;
constexpr int E32_AUX_PIN = 45;

// 303ESPCAM01 / GOOUUU-style board: onboard RGB/flash LED is GPIO48.
// White is produced by driving all three RGB channels equally.
constexpr int FLASH_LED_PIN = 48;
constexpr uint8_t FLASH_BRIGHTNESS = 180;
constexpr uint32_t FLASH_WARMUP_MS = 300;
bool flashEnabled = true;

// SB412A: VDD -> 3V3, VOUT -> GPIO2, GND -> GND
constexpr int PIR_PIN = 2;
// Default is disabled.  The smartphone dashboard changes this state through
// the receiver and a LoRa PIR_CONTROL command; no firmware change is needed.
bool pirTriggerEnabled = false;
constexpr uint32_t PIR_SETTLE_MS = 15000; // Ignore unstable output just after boot.
// A false HIGH must never start a transfer.  The PIR must first remain LOW
// continuously before it is armed, then remain HIGH continuously to trigger.
constexpr uint32_t PIR_LOW_STABLE_MS = 5000;
constexpr uint32_t PIR_HIGH_CONFIRM_MS = 500;
constexpr uint32_t PIR_REARM_MS = 3000;

// fmt2jpg() uses the conventional JPEG scale: 100 is the highest image quality
// (least compression), while smaller values increase compression.
constexpr uint8_t JPEG_QUALITY_START = 100;
constexpr uint8_t JPEG_QUALITY_MAX = 20;
constexpr uint8_t JPEG_QUALITY_STEP = 5;
constexpr uint16_t SOBEL_THRESHOLD = 180;
// Temporarily send only the original image. Set true to restore the Sobel comparison transfer.
constexpr bool SEND_SOBEL_IMAGE = false;

// Conditions used for the permitted experiment.
constexpr uint32_t E32_AIR_RATE_BPS = 4800;
constexpr uint32_t AIRTIME_MARGIN_MS = 180;
constexpr uint32_t MAX_CONTINUOUS_TX_MS = 350;
constexpr uint32_t REST_MULTIPLIER = 10;
constexpr uint32_t REST_MARGIN_MS = 100;
constexpr uint32_t ACK_TIMEOUT_MS = 20000;
constexpr uint32_t DUTY_WINDOW_MS = 3600000UL;
constexpr uint32_t MAX_TX_PER_HOUR_MS = 360000UL;

constexpr uint32_t PIR_STATUS_INTERVAL_MS = 1000;

HardwareSerial radio(1);
bool radioReady = false;
bool cameraReady = false;
bool transferInProgress = false;
bool cancelRequested = false;
uint16_t nextImageId = 1;
bool pirArmed = false;
uint32_t pirLowSince = 0;
uint32_t pirHighSince = 0;

void setFlash(bool enabled) {
  const uint8_t level = enabled ? FLASH_BRIGHTNESS : 0;
  rgbLedWrite(FLASH_LED_PIN, level, level, level);
}

struct TxHistoryRecord { uint32_t startedAt; uint16_t airtimeMs; };
// Minimum conservative estimate is 202 ms, so 2048 records cover the 360 s/h cap.
constexpr size_t TX_HISTORY_CAPACITY = 2048;
TxHistoryRecord txHistory[TX_HISTORY_CAPACITY];
size_t txHead = 0;
size_t txCount = 0;

struct TransferMetrics {
  uint16_t dataPackets = 0;
  uint16_t retriedPackets = 0;
  uint16_t allFrames = 0;
  uint32_t estimatedTxMs = 0;
  uint32_t restMs = 0;
  uint32_t elapsedMs = 0;
};

// Frames received during the mandatory post-TX rest must not be discarded.
// This is especially important for NACK and ACK_COMPLETE, which can arrive
// just after IMAGE_END has been sent.
constexpr uint8_t DEFERRED_FRAME_CAPACITY = 8;
Frame deferredFrames[DEFERRED_FRAME_CAPACITY];
uint8_t deferredFrameHead = 0;
uint8_t deferredFrameCount = 0;

bool deferFrame(const Frame &frame) {
  if (deferredFrameCount >= DEFERRED_FRAME_CAPACITY) {
    Serial.println("[LORA] Deferred-frame queue full; frame dropped");
    return false;
  }
  const uint8_t index = (deferredFrameHead + deferredFrameCount) % DEFERRED_FRAME_CAPACITY;
  deferredFrames[index] = frame;
  ++deferredFrameCount;
  return true;
}

bool readQueuedOrRadioFrame(Frame &frame) {
  if (deferredFrameCount > 0) {
    frame = deferredFrames[deferredFrameHead];
    deferredFrameHead = (deferredFrameHead + 1) % DEFERRED_FRAME_CAPACITY;
    --deferredFrameCount;
    return true;
  }
  return readFrame(radio, frame);
}

uint16_t newImageId() {
  uint16_t id = nextImageId;
  if (++nextImageId == 0) nextImageId = 1;
  return id;
}

uint32_t estimatedAirtimeMs(size_t applicationFrameBytes) {
  // byte x 8 -> bit; divide by bit/s -> s; multiply by 1000 -> ms.
  const uint32_t rawMs = (uint32_t(applicationFrameBytes) * 8000UL + E32_AIR_RATE_BPS - 1) /
                         E32_AIR_RATE_BPS;
  return rawMs + AIRTIME_MARGIN_MS;
}

void pruneTxHistory(uint32_t now) {
  while (txCount > 0 && uint32_t(now - txHistory[txHead].startedAt) >= DUTY_WINDOW_MS) {
    txHead = (txHead + 1) % TX_HISTORY_CAPACITY;
    --txCount;
  }
}

uint32_t usedAirtimeInWindow() {
  uint32_t used = 0;
  for (size_t i = 0; i < txCount; ++i) used += txHistory[(txHead + i) % TX_HISTORY_CAPACITY].airtimeMs;
  return used;
}

void waitForHourlyBudget(uint32_t nextAirtimeMs) {
  while (true) {
    const uint32_t now = millis();
    pruneTxHistory(now);
    if (usedAirtimeInWindow() + nextAirtimeMs <= MAX_TX_PER_HOUR_MS) return;
    const uint32_t expiresAt = txHistory[txHead].startedAt + DUTY_WINDOW_MS;
    const uint32_t waitMs = uint32_t(expiresAt - now);
    Serial.printf("[DUTY] Hourly TX limit reached; waiting %.1f s\n", waitMs / 1000.0f);
    delay(waitMs > 1000 ? 1000 : waitMs);
  }
}

void recordAirtime(uint32_t startedAt, uint32_t airtimeMs) {
  if (txCount >= TX_HISTORY_CAPACITY) {
    Serial.println("[DUTY] TX history full; frame refused");
    return;
  }
  txHistory[(txHead + txCount) % TX_HISTORY_CAPACITY] = {
    startedAt, static_cast<uint16_t>(airtimeMs)
  };
  ++txCount;
}

bool checkAbortDuringTransfer(uint16_t activeId) {
  Frame command;
  bool cancelled = false;
  while (readFrame(radio, command)) {
    if (command.type == ABORT && (command.id == 0 || command.id == activeId)) {
      cancelRequested = true;
      cancelled = true;
      Serial.printf("[REMOTE] ABORT received for image id=%u\n", activeId);
    } else {
      deferFrame(command);
    }
  }
  return cancelled;
}

bool waitRestOrAbort(uint32_t waitMs, uint16_t activeId) {
  const uint32_t startedAt = millis();
  while (millis() - startedAt < waitMs) {
    if (checkAbortDuringTransfer(activeId)) return false;
    delay(10);
  }
  return !cancelRequested;
}

bool sendFrameDutied(uint8_t type, uint16_t id, uint16_t sequence, uint16_t total,
                     const uint8_t *payload, uint8_t length, struct TransferMetrics &m) {
  if (cancelRequested) return false;
  const uint32_t txMs = estimatedAirtimeMs(FRAME_HEADER_BYTES + length);
  if (txMs > MAX_CONTINUOUS_TX_MS) {
    Serial.printf("[DUTY] Refused: %lu ms exceeds %lu ms\n",
                  static_cast<unsigned long>(txMs),
                  static_cast<unsigned long>(MAX_CONTINUOUS_TX_MS));
    return false;
  }
  waitForHourlyBudget(txMs);
  const uint32_t startedAt = millis();
  if (!sendFrame(radio, E32_AUX_PIN, type, id, sequence, total, payload, length)) {
    Serial.println("[LORA] sendFrame failed");
    return false;
  }
  recordAirtime(startedAt, txMs);
  const uint32_t waitMs = txMs * REST_MULTIPLIER + REST_MARGIN_MS;
  ++m.allFrames;
  m.estimatedTxMs += txMs;
  m.restMs += waitMs;
  return waitRestOrAbort(waitMs, id); // Also listens for a dashboard ABORT while resting.
}

bool sendJpeg(const char *label, const uint8_t *jpeg, size_t jpegBytes,
              uint16_t id, uint8_t quality, struct TransferMetrics &m) {
  if (jpegBytes == 0 || jpegBytes > MAX_IMAGE_BYTES) {
    Serial.printf("[%s] Rejected JPEG: %u byte\n", label, static_cast<unsigned>(jpegBytes));
    return false;
  }
  const uint16_t total = (jpegBytes + CHUNK_BYTES - 1) / CHUNK_BYTES;
  const uint32_t sum = crc32(jpeg, jpegBytes);
  uint8_t start[9];
  write32(start, jpegBytes);
  write32(start + 4, sum);
  start[8] = quality;
  const uint32_t startedAt = millis();

  Serial.printf("[%s] Start: id=%u, JPEG=%u byte, quality=%u, packets=%u, CRC32=%08lX\n",
                label, id, static_cast<unsigned>(jpegBytes), quality, total,
                static_cast<unsigned long>(sum));
  if (!sendFrameDutied(IMAGE_START, id, 0, total, start, sizeof(start), m)) return false;

  for (uint16_t sequence = 0; sequence < total; ++sequence) {
    const size_t offset = size_t(sequence) * CHUNK_BYTES;
    const size_t left = jpegBytes - offset;
    const uint8_t length = left > CHUNK_BYTES ? CHUNK_BYTES : left;

    if (!sendFrameDutied(
          IMAGE_DATA,
          id,
          sequence,
          total,
          jpeg + offset,
          length,
          m
        )) {
      return false;
    }

    ++m.dataPackets;

    const uint16_t completed = sequence + 1;

    // 最初・10パケットごと・最後に表示
    if (completed == 1 ||
        completed % 10 == 0 ||
        completed == total) {

      const uint32_t elapsedMs = millis() - startedAt;
      const uint32_t sentBytes =
        min(size_t(completed) * CHUNK_BYTES, jpegBytes);

      const float progress =
        100.0f * completed / total;

      const uint32_t remainingPackets =
        total - completed;

      const uint32_t estimatedRemainingMs =
        completed > 0
          ? uint32_t(
              uint64_t(elapsedMs) * remainingPackets / completed
            )
          : 0;

      Serial.printf(
        "[%s] TX %u/%u packets (%.1f%%), "
        "%lu/%u byte, elapsed=%.1f s, ETA=%.1f s\n",
        label,
        completed,
        total,
        progress,
        static_cast<unsigned long>(sentBytes),
        static_cast<unsigned>(jpegBytes),
        elapsedMs / 1000.0f,
        estimatedRemainingMs / 1000.0f
      );
    }
  }

  for (uint8_t round = 0; round < 4; ++round) {
    if (!sendFrameDutied(IMAGE_END, id, 0, total, nullptr, 0, m)) return false;
    const uint32_t deadline = millis() + ACK_TIMEOUT_MS;
    while (uint32_t(millis() - deadline) > 0x80000000UL) {
      Frame reply;
      if (!readQueuedOrRadioFrame(reply)) { delay(1); continue; }
      if (reply.type == ABORT && (reply.id == 0 || reply.id == id)) {
        cancelRequested = true;
        Serial.printf("[REMOTE] ABORT received while awaiting image id=%u acknowledgement\n", id);
        m.elapsedMs = millis() - startedAt;
        return false;
      }
      if (reply.id != id) continue;
      if (reply.type == ACK_COMPLETE) {
        m.elapsedMs = millis() - startedAt;
        return true;
      }
      if (reply.type != NACK || reply.length < 3 || reply.payload[0] > 8 ||
          reply.length != 1 + reply.payload[0] * 2) continue;

      Serial.printf("[%s] NACK: %u packet(s)\n", label, reply.payload[0]);
      for (uint8_t i = 0; i < reply.payload[0]; ++i) {
        const uint16_t sequence = read16(reply.payload + 1 + i * 2);
        if (sequence >= total) continue;
        const size_t offset = size_t(sequence) * CHUNK_BYTES;
        const size_t left = jpegBytes - offset;
        const uint8_t length = left > CHUNK_BYTES ? CHUNK_BYTES : left;
        if (!sendFrameDutied(IMAGE_DATA, id, sequence, total, jpeg + offset, length, m)) return false;
        ++m.retriedPackets;
      }
      break; // Send IMAGE_END again after re-sending NACK packets.
    }
  }
  m.elapsedMs = millis() - startedAt;
  return false;
}

uint8_t *psramBuffer(size_t length) {
  uint8_t *p = static_cast<uint8_t *>(heap_caps_malloc(length, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (p == nullptr) p = static_cast<uint8_t *>(heap_caps_malloc(length, MALLOC_CAP_8BIT));
  return p;
}

bool makeJpeg(uint8_t *source, size_t sourceBytes, uint16_t width, uint16_t height,
              pixformat_t format, const char *label, uint8_t *&jpeg, size_t &jpegBytes,
              uint8_t &qualityUsed, uint32_t &encodeMs) {
  jpeg = nullptr;
  jpegBytes = 0;
  const uint32_t startedAt = millis();
  for (uint8_t quality = JPEG_QUALITY_START; quality >= JPEG_QUALITY_MAX;
       quality = uint8_t(quality - JPEG_QUALITY_STEP)) {
    uint8_t *candidate = nullptr;
    size_t candidateBytes = 0;
    if (fmt2jpg(source, sourceBytes, width, height, format, quality,
                &candidate, &candidateBytes) && candidate != nullptr &&
        candidateBytes > 0 && candidateBytes <= MAX_IMAGE_BYTES) {
      jpeg = candidate;
      jpegBytes = candidateBytes;
      qualityUsed = quality;
      encodeMs = millis() - startedAt;
      Serial.printf("[%s] JPEG=%u byte, quality=%u, encode=%lu ms\n", label,
                    static_cast<unsigned>(jpegBytes), qualityUsed,
                    static_cast<unsigned long>(encodeMs));
      return true;
    }
    free(candidate);
  }
  encodeMs = millis() - startedAt;
  Serial.printf("[%s] Cannot encode below %u byte\n", label,
                static_cast<unsigned>(MAX_IMAGE_BYTES));
  return false;
}

uint8_t lumaFromRgb565(const uint8_t *source) {
  const uint16_t rgb = (uint16_t(source[0]) << 8) | source[1];
  const uint8_t r = ((rgb >> 11) & 0x1F) * 255 / 31;
  const uint8_t g = ((rgb >> 5) & 0x3F) * 255 / 63;
  const uint8_t b = (rgb & 0x1F) * 255 / 31;
  return uint8_t((77U * r + 150U * g + 29U * b) >> 8);
}

bool makeSobel(const camera_fb_t *frame, uint8_t *&edges, uint32_t &filterMs,
               uint32_t &whitePixels) {
  const uint16_t width = frame->width;
  const uint16_t height = frame->height;
  const size_t pixels = size_t(width) * height;
  uint8_t *gray = psramBuffer(pixels);
  uint8_t *blurred = psramBuffer(pixels);
  edges = psramBuffer(pixels);
  if (gray == nullptr || blurred == nullptr || edges == nullptr) {
    Serial.println("[SOBEL] PSRAM allocation failed");
    free(gray); free(blurred); free(edges); edges = nullptr;
    return false;
  }

  const uint32_t startedAt = millis();
  for (size_t i = 0; i < pixels; ++i) gray[i] = lumaFromRgb565(frame->buf + i * 2);

  // 3x3 blur before Sobel prevents small sensor noise becoming an edge.
  memset(blurred, 0, pixels);
  for (uint16_t y = 1; y + 1 < height; ++y) {
    for (uint16_t x = 1; x + 1 < width; ++x) {
      uint16_t sum = 0;
      for (int8_t dy = -1; dy <= 1; ++dy)
        for (int8_t dx = -1; dx <= 1; ++dx) sum += gray[(y + dy) * width + x + dx];
      blurred[y * width + x] = sum / 9;
    }
  }

  memset(edges, 0, pixels);
  whitePixels = 0;
  for (uint16_t y = 1; y + 1 < height; ++y) {
    for (uint16_t x = 1; x + 1 < width; ++x) {
      const int p00 = blurred[(y - 1) * width + x - 1], p01 = blurred[(y - 1) * width + x];
      const int p02 = blurred[(y - 1) * width + x + 1], p10 = blurred[y * width + x - 1];
      const int p12 = blurred[y * width + x + 1], p20 = blurred[(y + 1) * width + x - 1];
      const int p21 = blurred[(y + 1) * width + x], p22 = blurred[(y + 1) * width + x + 1];
      const int gx = -p00 + p02 - 2 * p10 + 2 * p12 - p20 + p22;
      const int gy = -p00 - 2 * p01 - p02 + p20 + 2 * p21 + p22;
      if (uint16_t(abs(gx) + abs(gy)) >= SOBEL_THRESHOLD) {
        edges[y * width + x] = 255;
        ++whitePixels;
      }
    }
  }
  free(gray);
  free(blurred);
  filterMs = millis() - startedAt;
  return true;
}

void logResult(const char *label, uint16_t id, size_t bytes, uint8_t quality,
               uint32_t filterMs, uint32_t encodeMs, const struct TransferMetrics &m, bool ok) {
  Serial.printf(
    "RESULT,%s,id=%u,status=%s,jpeg=%uB,quality=%u,filter=%lums,encode=%lums,"
    "dataPackets=%u,retries=%u,allFrames=%u,estimatedTX=%.3fs,rest=%.3fs,elapsed=%.3fs\n",
    label, id, ok ? "OK" : "FAILED", static_cast<unsigned>(bytes), quality,
    static_cast<unsigned long>(filterMs), static_cast<unsigned long>(encodeMs),
    m.dataPackets, m.retriedPackets, m.allFrames, m.estimatedTxMs / 1000.0f,
    m.restMs / 1000.0f, m.elapsedMs / 1000.0f);
}

bool initialiseCamera() {
  if (!psramFound()) {
    Serial.println("PSRAM was not detected; Sobel mode requires it");
    return false;
  }
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = CAM_D0; c.pin_d1 = CAM_D1; c.pin_d2 = CAM_D2; c.pin_d3 = CAM_D3;
  c.pin_d4 = CAM_D4; c.pin_d5 = CAM_D5; c.pin_d6 = CAM_D6; c.pin_d7 = CAM_D7;
  c.pin_xclk = CAM_XCLK; c.pin_pclk = CAM_PCLK; c.pin_vsync = CAM_VSYNC; c.pin_href = CAM_HREF;
  c.pin_sccb_sda = CAM_SIOD; c.pin_sccb_scl = CAM_SIOC;
  c.pin_pwdn = CAM_PWDN; c.pin_reset = CAM_RESET;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_RGB565;
  c.frame_size = FRAMESIZE_QVGA;
  c.fb_count = 1;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  const esp_err_t result = esp_camera_init(&c);
  if (result != ESP_OK) {
    Serial.printf("Camera init failed: 0x%X\n", result);
    return false;
  }
  return true;
}

void captureAndTransmitBoth() {
  cancelRequested = false;
  const uint32_t runStartedAt = millis();

  if (flashEnabled) {
    Serial.println("[FLASH] ON: stabilising exposure");
    setFlash(true);
    delay(FLASH_WARMUP_MS);
  }

  camera_fb_t *frame = esp_camera_fb_get();
  setFlash(false);
  if (frame == nullptr) { Serial.println("[CAM] Capture failed"); return; }
  if (flashEnabled) Serial.println("[FLASH] OFF");
  const uint16_t width = frame->width, height = frame->height;
  Serial.printf("[CAM] RGB565: %u byte, %ux%u\n", static_cast<unsigned>(frame->len), width, height);

  // Original JPEG is created and sent first, from this one raw camera frame.
  uint8_t *original = nullptr; size_t originalBytes = 0; uint8_t originalQuality = 0; uint32_t originalEncodeMs = 0;
  const bool originalMade = makeJpeg(frame->buf, frame->len, width, height, PIXFORMAT_RGB565,
                                     "ORIGINAL", original, originalBytes, originalQuality, originalEncodeMs);
  if (originalMade) {
    const uint16_t id = newImageId();
    TransferMetrics m;
    const bool ok = sendJpeg("ORIGINAL", original, originalBytes, id, originalQuality, m);
    logResult("ORIGINAL", id, originalBytes, originalQuality, 0, originalEncodeMs, m, ok);
    free(original);
    if (cancelRequested) {
      Serial.println("[REMOTE] Original transfer cancelled; Sobel transfer skipped");
      esp_camera_fb_return(frame);
      return;
    }
  }

  if (!SEND_SOBEL_IMAGE) {
    esp_camera_fb_return(frame);
    Serial.printf("[RUN] original-only total=%.3f s\n", (millis() - runStartedAt) / 1000.0f);
    return;
  }

  // Sobel is made from exactly the same captured data, then sent second.
  uint8_t *edges = nullptr; uint32_t filterMs = 0, whitePixels = 0;
  const bool sobelMade = makeSobel(frame, edges, filterMs, whitePixels);
  esp_camera_fb_return(frame);
  if (!sobelMade) return;
  const size_t pixels = size_t(width) * height;
  Serial.printf("[SOBEL] threshold=%u, white=%.2f%%, filter=%lu ms\n", SOBEL_THRESHOLD,
                100.0f * whitePixels / pixels, static_cast<unsigned long>(filterMs));

  uint8_t *sobel = nullptr; size_t sobelBytes = 0; uint8_t sobelQuality = 0; uint32_t sobelEncodeMs = 0;
  const bool sobelJpegMade = makeJpeg(edges, pixels, width, height, PIXFORMAT_GRAYSCALE,
                                      "SOBEL", sobel, sobelBytes, sobelQuality, sobelEncodeMs);
  free(edges);
  if (!sobelJpegMade) return;
  if (originalMade && originalBytes > 0) {
    Serial.printf("[SOBEL] Size reduction from original: %.1f%%\n",
                  100.0f * (1.0f - float(sobelBytes) / originalBytes));
  }
  const uint16_t id = newImageId();
  TransferMetrics m;
  const bool ok = sendJpeg("SOBEL", sobel, sobelBytes, id, sobelQuality, m);
  logResult("SOBEL", id, sobelBytes, sobelQuality, filterMs, sobelEncodeMs, m, ok);
  free(sobel);
  if (cancelRequested) Serial.println("[REMOTE] Sobel transfer cancelled");
  Serial.printf("[RUN] total=%.3f s\n", (millis() - runStartedAt) / 1000.0f);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("[BOOT] Start");

  pinMode(E32_M0_PIN, OUTPUT);
  pinMode(E32_M1_PIN, OUTPUT);
  pinMode(E32_AUX_PIN, INPUT);

  digitalWrite(E32_M0_PIN, LOW);
  digitalWrite(E32_M1_PIN, LOW);

  pinMode(PIR_PIN, INPUT);
  setFlash(false);

  radio.begin(9600, SERIAL_8N1, E32_RX_PIN, E32_TX_PIN);

  Serial.println("[BOOT] Configuring E32...");
  radioReady = configureE32JapanProfile(
    radio,
    E32_M0_PIN,
    E32_M1_PIN,
    E32_AUX_PIN
  );
  Serial.printf("[BOOT] E32: %s\n", radioReady ? "ready" : "FAILED");

  Serial.println("[BOOT] Initialising camera...");
  cameraReady = initialiseCamera();
  Serial.printf(
    "[BOOT] Camera: %s\n",
    cameraReady ? "ready" : "FAILED"
  );

  Serial.println(
    radioReady && cameraReady
      ? "LoRa camera sender ready"
      : "Startup failed"
  );

  if (pirTriggerEnabled) {
    Serial.printf("[PIR] GPIO%d. Stabilising for %lu s\n", PIR_PIN,
                  static_cast<unsigned long>(PIR_SETTLE_MS / 1000));
  } else {
    Serial.println("[PIR] Trigger disabled: remote capture only");
  }
}

void loop() {
  static uint32_t lastTriggerAt = 0;
  static uint32_t lastStatusAt = 0;

  if (!radioReady || !cameraReady) {
    delay(100);
    return;
  }

  const uint32_t now = millis();
  const bool pirHigh = digitalRead(PIR_PIN) == HIGH;

  if (pirTriggerEnabled && millis() - lastStatusAt >= PIR_STATUS_INTERVAL_MS) {
    lastStatusAt = millis();

    Serial.printf(
      "[PIR] GPIO%d = %s%s\n",
      PIR_PIN,
      pirHigh ? "HIGH (motion)" : "LOW (idle)",
      transferInProgress ? " / transfer in progress" :
      (pirArmed ? " / armed" : " / waiting for stable LOW")
    );
  }

  // 起動時やノイズでHIGHになっていても、LOWが5秒続くまでは
  // 絶対に送信を開始しない。送信後も同じ条件で再アームする。
  if (pirTriggerEnabled && !pirHigh) {
    if (pirLowSince == 0) pirLowSince = now;
    pirHighSince = 0;
    if (!pirArmed && now >= PIR_SETTLE_MS &&
        now - pirLowSince >= PIR_LOW_STABLE_MS) {
      pirArmed = true;
      Serial.println("[PIR] LOW stable: armed for one confirmed motion");
    }
  } else if (pirTriggerEnabled) {
    pirLowSince = 0;
    if (pirArmed && pirHighSince == 0) {
      pirHighSince = now;
      Serial.println("[PIR] HIGH detected: confirming...");
    }
  }

  // A receiver can request an on-demand capture through Cloudflare.  The
  // command uses the same LoRa link as images; it is ignored while an image
  // transfer is in progress.
  if (!transferInProgress && radio.available() > 0) {
    Serial.printf("[REMOTE] UART received %d byte(s) from E32\n", radio.available());
    Frame command;
    if (readQueuedOrRadioFrame(command)) {
      Serial.printf("[REMOTE] Valid frame: type=%u id=%u sequence=%u/%u length=%u\n",
                    command.type, command.id, command.sequence, command.total, command.length);
      if (command.type == CAPTURE_REQUEST) {
        TransferMetrics acknowledgementMetrics;
        const bool acknowledged = sendFrameDutied(
          CAPTURE_ACK, command.id, 0, 1, nullptr, 0, acknowledgementMetrics
        );
        Serial.printf("[REMOTE] Capture acknowledgement: %s\n", acknowledged ? "sent" : "failed");
        transferInProgress = true;
        lastTriggerAt = millis();
        Serial.println("[REMOTE] Capture request received: original-image transfer begins");
        captureAndTransmitBoth();
        transferInProgress = false;
        Serial.println("[REMOTE] Transfer sequence finished; listening for next request");
        return;
      }
      if (command.type == PIR_CONTROL && command.length == 1) {
        pirTriggerEnabled = command.payload[0] != 0;
        pirArmed = false;
        pirLowSince = 0;
        pirHighSince = 0;
        Serial.printf("[PIR] Remote control: %s\n", pirTriggerEnabled ? "ENABLED" : "DISABLED");
        return;
      }
      if (command.type == FLASH_CONTROL && command.length == 1) {
        flashEnabled = command.payload[0] != 0;
        setFlash(false);
        Serial.printf("[FLASH] Remote control: %s\n", flashEnabled ? "ENABLED" : "DISABLED");
        return;
      }
      if (command.type == HEARTBEAT) {
        TransferMetrics heartbeatMetrics;
        const bool replied = sendFrameDutied(
          HEARTBEAT_ACK, command.id, 0, 1, nullptr, 0, heartbeatMetrics
        );
        Serial.printf("[HEARTBEAT] Receiver check: %s\n", replied ? "replied" : "failed");
        return;
      }
    }
  }

  if (pirTriggerEnabled &&
      pirArmed &&
      !transferInProgress &&
      pirHigh &&
      pirHighSince != 0 &&
      now - pirHighSince >= PIR_HIGH_CONFIRM_MS &&
      now - lastTriggerAt >= PIR_REARM_MS) {

    transferInProgress = true;
    pirArmed = false;  // A new LOW-stable interval is required after this run.
    lastTriggerAt = millis();

    Serial.println("[PIR] >>> CONFIRMED MOTION DETECTED <<<");
    Serial.println("[PIR] Original-image transfer begins");

    // この関数が終了するまでloop()へ戻らない。
    // そのため送信中のPIR検知は意図的に無視される。
    captureAndTransmitBoth();

    transferInProgress = false;
    Serial.println("[PIR] Transfer finished; waiting for stable LOW before re-arming");
  }

  delay(10);
}
