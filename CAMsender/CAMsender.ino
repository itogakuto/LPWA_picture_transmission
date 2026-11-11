#include <Arduino.h>
#include <esp_camera.h>

#include "../common/LoRaImageProtocol.h"

// ============================================================
// ESP32-S3-CAM 303ESPCAM01 / OV2640 camera pins
// ============================================================
constexpr int CAM_PIN_PWDN  = -1;
constexpr int CAM_PIN_RESET = -1;
constexpr int CAM_PIN_XCLK  = 15;
constexpr int CAM_PIN_SIOD  = 4;
constexpr int CAM_PIN_SIOC  = 5;

constexpr int CAM_PIN_D0 = 11;
constexpr int CAM_PIN_D1 = 9;
constexpr int CAM_PIN_D2 = 8;
constexpr int CAM_PIN_D3 = 10;
constexpr int CAM_PIN_D4 = 12;
constexpr int CAM_PIN_D5 = 18;
constexpr int CAM_PIN_D6 = 17;
constexpr int CAM_PIN_D7 = 16;

constexpr int CAM_PIN_VSYNC = 6;
constexpr int CAM_PIN_HREF  = 7;
constexpr int CAM_PIN_PCLK  = 13;

// ============================================================
// E32 pins
// ============================================================
// E32 TXD → ESP32 GPIO41
// E32 RXD ← ESP32 GPIO42
constexpr int E32_RX_PIN = 41;
constexpr int E32_TX_PIN = 42;
constexpr int E32_M0_PIN = 14;
constexpr int E32_M1_PIN = 21;
constexpr int E32_AUX_PIN = 46;

HardwareSerial radio(1);


// ============================================================
// Image settings
// ============================================================
constexpr framesize_t CAMERA_FRAME_SIZE = FRAMESIZE_QVGA;
constexpr int JPEG_QUALITY_START = 20;
constexpr int JPEG_QUALITY_MAX = 40;
constexpr int JPEG_QUALITY_STEP = 4;

uint8_t jpeg[MAX_IMAGE_BYTES];
uint16_t imageId = 1;

bool cameraReady = false;
bool radioReady = false;

// ============================================================
// Duty-cycle control
// Continuous TX: less than 0.35 s
// Rest: TX time × 10 + 0.1 s
// Maximum TX time per rolling hour: 360 s
// ============================================================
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

constexpr uint16_t TX_HISTORY_SIZE = 2048;

TxRecord txHistory[TX_HISTORY_SIZE];
uint16_t txHistoryHead = 0;
uint16_t txHistoryCount = 0;

const char *packetTypeName(uint8_t type) {
  switch (type) {
    case IMAGE_START:  return "START";
    case IMAGE_DATA:   return "DATA";
    case IMAGE_END:    return "END";
    case NACK:         return "NACK";
    case ACK_COMPLETE: return "ACK";
    case ABORT:        return "ABORT";
    default:           return "UNKNOWN";
  }
}

uint32_t estimateAirtimeMs(size_t frameBytes) {
  uint32_t dataTimeMs =
    (frameBytes * 8UL * 1000UL + E32_AIR_RATE_BPS - 1)
    / E32_AIR_RATE_BPS;

  return dataTimeMs + AIRTIME_MARGIN_MS;
}

uint32_t usedAirtimeLastHour() {
  uint32_t now = millis();
  uint32_t used = 0;

  for (uint16_t i = 0; i < txHistoryCount; i++) {
    uint16_t index =
      (txHistoryHead + TX_HISTORY_SIZE - txHistoryCount + i)
      % TX_HISTORY_SIZE;

    if (now - txHistory[index].sentAt < DUTY_WINDOW_MS) {
      used += txHistory[index].airtimeMs;
    }
  }

  return used;
}

void waitForHourlyLimit(uint32_t nextAirtimeMs) {
  while (usedAirtimeLastHour() + nextAirtimeMs > MAX_TX_PER_HOUR_MS) {
    Serial.println("[DUTY] Hourly limit reached; waiting...");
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

// START / END / retransmission packets use this function.
bool sendFrameWithDutyControl(
  uint8_t type,
  uint16_t sequence,
  uint16_t total,
  const uint8_t *payload,
  uint8_t length
) {
  uint32_t airtimeMs = estimateAirtimeMs(13 + length);

  if (airtimeMs > MAX_CONTINUOUS_TX_MS) {
    Serial.printf(
      "[BLOCK] %s: %lu ms exceeds %lu ms\n",
      packetTypeName(type),
      static_cast<unsigned long>(airtimeMs),
      static_cast<unsigned long>(MAX_CONTINUOUS_TX_MS)
    );
    return false;
  }

  waitForHourlyLimit(airtimeMs);

  Serial.printf(
    "[TX] %s, air %.3f s\n",
    packetTypeName(type),
    airtimeMs / 1000.0f
  );

  if (!sendFrame(
    radio, E32_AUX_PIN, type, imageId,
    sequence, total, payload, length
  )) {
    Serial.printf("[ERROR] %s send failed\n", packetTypeName(type));
    return false;
  }

  recordTransmission(airtimeMs);

  uint32_t restMs =
    airtimeMs * REST_MULTIPLIER + REST_MARGIN_MS;

  Serial.printf("[WAIT] %.3f s\n", restMs / 1000.0f);
  delay(restMs);

  return true;
}

// Two IMAGE_DATA frames are treated as one duty-cycle burst.
bool sendDataBurst(
  uint16_t firstSequence,
  uint8_t frameCount,
  uint16_t totalPackets,
  size_t imageSize
) {
  if (frameCount == 0 || frameCount > 2) return false;

  size_t burstFrameBytes = 0;

  for (uint8_t i = 0; i < frameCount; i++) {
    uint16_t sequence = firstSequence + i;

    if (sequence >= totalPackets) return false;

    size_t offset = size_t(sequence) * CHUNK_BYTES;
    uint8_t payloadLength = static_cast<uint8_t>(
      min(size_t(CHUNK_BYTES), imageSize - offset)
    );

    burstFrameBytes += 13 + payloadLength;
  }

  uint32_t airtimeMs = estimateAirtimeMs(burstFrameBytes);

  if (airtimeMs > MAX_CONTINUOUS_TX_MS) {
    Serial.printf(
      "[BLOCK] DATA %u-%u: %lu ms exceeds %lu ms\n",
      firstSequence + 1,
      firstSequence + frameCount,
      static_cast<unsigned long>(airtimeMs),
      static_cast<unsigned long>(MAX_CONTINUOUS_TX_MS)
    );
    return false;
  }

  waitForHourlyLimit(airtimeMs);

  Serial.printf(
    "[BURST] DATA %u-%u/%u, air %.3f s\n",
    firstSequence + 1,
    firstSequence + frameCount,
    totalPackets,
    airtimeMs / 1000.0f
  );

  for (uint8_t i = 0; i < frameCount; i++) {
    uint16_t sequence = firstSequence + i;
    size_t offset = size_t(sequence) * CHUNK_BYTES;

    uint8_t payloadLength = static_cast<uint8_t>(
      min(size_t(CHUNK_BYTES), imageSize - offset)
    );

    if (!sendFrame(
      radio, E32_AUX_PIN, IMAGE_DATA,
      imageId, sequence, totalPackets,
      jpeg + offset, payloadLength
    )) {
      Serial.printf("[ERROR] DATA %u send failed\n", sequence + 1);
      return false;
    }
  }

  recordTransmission(airtimeMs);

  uint32_t restMs =
    airtimeMs * REST_MULTIPLIER + REST_MARGIN_MS;

  Serial.printf("[WAIT] %.3f s\n", restMs / 1000.0f);
  delay(restMs);

  return true;
}

// ============================================================
// Camera
// ============================================================
bool initCamera() {
  camera_config_t config = {};

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  config.pin_d0 = CAM_PIN_D0;
  config.pin_d1 = CAM_PIN_D1;
  config.pin_d2 = CAM_PIN_D2;
  config.pin_d3 = CAM_PIN_D3;
  config.pin_d4 = CAM_PIN_D4;
  config.pin_d5 = CAM_PIN_D5;
  config.pin_d6 = CAM_PIN_D6;
  config.pin_d7 = CAM_PIN_D7;

  config.pin_xclk = CAM_PIN_XCLK;
  config.pin_pclk = CAM_PIN_PCLK;
  config.pin_vsync = CAM_PIN_VSYNC;
  config.pin_href = CAM_PIN_HREF;

  config.pin_sccb_sda = CAM_PIN_SIOD;
  config.pin_sccb_scl = CAM_PIN_SIOC;

  config.pin_pwdn = CAM_PIN_PWDN;
  config.pin_reset = CAM_PIN_RESET;

  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = CAMERA_FRAME_SIZE;
  config.jpeg_quality = JPEG_QUALITY_START;
  config.fb_count = 1;

  esp_err_t result = esp_camera_init(&config);

  if (result != ESP_OK) {
    Serial.printf(
      "Camera init failed: 0x%X\n",
      static_cast<unsigned int>(result)
    );
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();

  if (sensor == nullptr) {
    Serial.println("Camera sensor not found");
    return false;
  }

  sensor->set_framesize(sensor, CAMERA_FRAME_SIZE);
  sensor->set_quality(sensor, JPEG_QUALITY_START);

  return true;
}

bool captureJpeg(size_t &imageSize, uint32_t &imageCrc) {
  sensor_t *sensor = esp_camera_sensor_get();

  for (
    int quality = JPEG_QUALITY_START;
    quality <= JPEG_QUALITY_MAX;
    quality += JPEG_QUALITY_STEP
  ) {
    sensor->set_quality(sensor, quality);
    delay(100);

    camera_fb_t *frame = esp_camera_fb_get();

    if (frame == nullptr) {
      Serial.println("Camera capture failed");
      return false;
    }

    size_t frameLength = frame->len;

    Serial.printf(
      "[CAM] QVGA JPEG: %u byte, quality=%d\n",
      static_cast<unsigned int>(frameLength),
      quality
    );

    if (
      frame->format == PIXFORMAT_JPEG &&
      frameLength > 0 &&
      frameLength <= MAX_IMAGE_BYTES
    ) {
      memcpy(jpeg, frame->buf, frameLength);

      esp_camera_fb_return(frame);

      imageSize = frameLength;
      imageCrc = crc32(jpeg, imageSize);

      return true;
    }

    esp_camera_fb_return(frame);
  }

  Serial.printf(
    "[CAM] JPEG exceeds %u byte; transmission cancelled\n",
    static_cast<unsigned int>(MAX_IMAGE_BYTES)
  );

  return false;
}

// ============================================================
// LoRa image transfer
// ============================================================
bool transferImage(size_t imageSize, uint32_t imageCrc) {
  uint16_t totalPackets =
    static_cast<uint16_t>((imageSize + CHUNK_BYTES - 1) / CHUNK_BYTES);

  uint8_t startPayload[8];
  write32(startPayload, imageSize);
  write32(startPayload + 4, imageCrc);

  uint32_t startedAt = millis();

  Serial.println();
  Serial.println("===== LoRa image transfer start =====");
  Serial.printf("Image ID : %u\n", imageId);
  Serial.printf("JPEG size: %u byte\n", static_cast<unsigned int>(imageSize));
  Serial.printf("Packets  : %u x max 32 byte\n", totalPackets);
  Serial.println("Burst    : up to 2 DATA packets");
  Serial.println("=====================================");

  if (!sendFrameWithDutyControl(
    IMAGE_START, 0, totalPackets, startPayload, sizeof(startPayload)
  )) {
    return false;
  }

  // Initial transmission: two data frames per burst.
  for (uint16_t sequence = 0; sequence < totalPackets; ) {
    uint8_t frameCount =
      (totalPackets - sequence >= 2) ? 2 : 1;

    if (!sendDataBurst(
      sequence, frameCount, totalPackets, imageSize
    )) {
      return false;
    }

    sequence += frameCount;
  }

  // Receiver can request missing frames up to three times.
  for (uint8_t round = 0; round <= 3; round++) {
    if (!sendFrameWithDutyControl(
      IMAGE_END, 0, totalPackets, nullptr, 0
    )) {
      return false;
    }

    uint32_t deadline = millis() + 15000;

    while (millis() < deadline) {
      Frame frame;

      if (!readFrame(radio, frame)) {
        delay(1);
        continue;
      }

      if (frame.id != imageId) continue;

      if (frame.type == ACK_COMPLETE) {
        uint32_t elapsedMs = millis() - startedAt;

        Serial.printf(
          "[DONE] LoRa transfer: %lu.%03lu s\n",
          static_cast<unsigned long>(elapsedMs / 1000),
          static_cast<unsigned long>(elapsedMs % 1000)
        );

        return true;
      }

      if (frame.type == ABORT) {
        Serial.println("[ERROR] Receiver aborted transfer");
        return false;
      }

      if (
        frame.type == NACK &&
        frame.length >= 3 &&
        frame.payload[0] <= 8 &&
        frame.length == 1 + 2 * frame.payload[0]
      ) {
        Serial.printf(
          "[RETRY] Receiver requested %u packets\n",
          frame.payload[0]
        );

        for (uint8_t i = 0; i < frame.payload[0]; i++) {
          uint16_t sequence = read16(frame.payload + 1 + 2 * i);

          if (sequence >= totalPackets) continue;

          size_t offset = size_t(sequence) * CHUNK_BYTES;

          uint8_t payloadLength = static_cast<uint8_t>(
            min(size_t(CHUNK_BYTES), imageSize - offset)
          );

          // Retransmissions are sent individually.
          if (!sendFrameWithDutyControl(
            IMAGE_DATA,
            sequence,
            totalPackets,
            jpeg + offset,
            payloadLength
          )) {
            return false;
          }
        }

        break;
      }
    }
  }

  Serial.println("[ERROR] Receiver ACK timeout");
  return false;
}

// ============================================================
// Setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);

  pinMode(E32_M0_PIN, OUTPUT);
  pinMode(E32_M1_PIN, OUTPUT);
  pinMode(E32_AUX_PIN, INPUT);

  digitalWrite(E32_M0_PIN, LOW);
  digitalWrite(E32_M1_PIN, LOW);

  radio.begin(
    9600,
    SERIAL_8N1,
    E32_RX_PIN,
    E32_TX_PIN
  );

  radioReady = configureE32JapanProfile(
    radio,
    E32_M0_PIN,
    E32_M1_PIN,
    E32_AUX_PIN
  );

  cameraReady = initCamera();

  Serial.println(
    radioReady
      ? "E32 ready: 921 MHz / 4.8 kbps"
      : "E32 configuration failed"
  );

  Serial.println(
    cameraReady
      ? "Camera ready: press GPIO1 button to capture"
      : "Camera unavailable"
  );
}

void loop() {
  static bool sentOnce = false;

  if (!radioReady || !cameraReady) {
    delay(100);
    return;
  }

  if (sentOnce) {
    delay(1000);
    return;
  }

  sentOnce = true;

  // カメラ・E32の安定化待ち
  delay(2000);

  size_t imageSize = 0;
  uint32_t imageCrc = 0;

  if (captureJpeg(imageSize, imageCrc)) {
    bool success = transferImage(imageSize, imageCrc);

    Serial.println(
      success
        ? "===== RESULT: LoRa transfer complete ====="
        : "===== RESULT: LoRa transfer failed ====="
    );

    if (++imageId == 0) imageId = 1;
  }
}