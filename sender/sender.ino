#include "../common/LoRaImageProtocol.h"
// ---- 送信時間制御 ----
// 許可条件: 連続送信 0.4秒未満、送信後は送信時間の10倍以上を休止
constexpr uint32_t MAX_CONTINUOUS_TX_MS = 350;  // 0.4秒より余裕を持たせる
constexpr uint32_t REST_MULTIPLIER = 10;
constexpr uint32_t REST_MARGIN_MS = 100;

// 許可条件: 直近1時間の送信時間合計は360秒以下
constexpr uint32_t DUTY_WINDOW_MS = 60UL * 60UL * 1000UL;
constexpr uint32_t MAX_TX_PER_HOUR_MS = 360UL * 1000UL;

// E32の現在の無線速度と、安全側に倒すためのマージン
constexpr uint32_t E32_AIR_RATE_BPS = 4800;
constexpr uint32_t AIRTIME_MARGIN_MS = 180;

uint32_t transferStartedAt = 0;

// 1時間分の送信履歴。最大でも約32 KB程度。
struct TxRecord {
  uint32_t sentAt;
  uint16_t airtimeMs;
};

constexpr uint16_t TX_HISTORY_SIZE = 4096;
TxRecord txHistory[TX_HISTORY_SIZE];
uint16_t txHistoryHead = 0;
uint16_t txHistoryCount = 0;

uint32_t estimateAirtimeMs(size_t frameBytes) {
  uint32_t serialTimeMs =
    (frameBytes * 8UL * 1000UL + E32_AIR_RATE_BPS - 1) / E32_AIR_RATE_BPS;

  return serialTimeMs + AIRTIME_MARGIN_MS;
}

uint32_t usedAirtimeLastHour() {
  const uint32_t now = millis();
  uint32_t total = 0;

  for (uint16_t i = 0; i < txHistoryCount; i++) {
    uint16_t index =
      (txHistoryHead + TX_HISTORY_SIZE - txHistoryCount + i)
      % TX_HISTORY_SIZE;

    if (now - txHistory[index].sentAt < DUTY_WINDOW_MS) {
      total += txHistory[index].airtimeMs;
    }
  }
  return total;
}

void waitForHourlyLimit(uint32_t nextAirtimeMs) {
  while (usedAirtimeLastHour() + nextAirtimeMs > MAX_TX_PER_HOUR_MS) {
    Serial.println("Hourly TX limit: waiting...");

    // 履歴が1時間範囲外になるまで、1秒単位で再判定する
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

bool sendFrameWithDutyControl(
  HardwareSerial &serial,
  int auxPin,
  uint8_t type,
  uint16_t imageId,
  uint16_t sequence,
  uint16_t total,
  const uint8_t *payload,
  uint8_t length
) {
  const size_t frameBytes = 13 + length;
  const uint32_t airtimeMs = estimateAirtimeMs(frameBytes);

  if (airtimeMs > MAX_CONTINUOUS_TX_MS) {
    Serial.printf(
      "[BLOCK] %s: estimated %lu ms exceeds %lu ms limit\n",
      packetTypeName(type),
      static_cast<unsigned long>(airtimeMs),
      static_cast<unsigned long>(MAX_CONTINUOUS_TX_MS)
    );
    return false;
  }

  if (type == IMAGE_DATA) {
    uint32_t percent = (uint32_t(sequence + 1) * 100UL) / total;

    Serial.printf(
      "[TX] DATA %u/%u (%lu%%), %u byte, air %.3f s\n",
      sequence + 1,
      total,
      static_cast<unsigned long>(percent),
      length,
      airtimeMs / 1000.0f
    );
  } else {
    Serial.printf(
      "[TX] %s, image=%u, %u byte, air %.3f s\n",
      packetTypeName(type),
      imageId,
      length,
      airtimeMs / 1000.0f
    );
  }

  waitForHourlyLimit(airtimeMs);

  if (!sendFrame(
    serial, auxPin, type, imageId, sequence, total, payload, length
  )) {
    Serial.printf("[ERROR] %s transmission failed\n", packetTypeName(type));
    return false;
  }

  recordTransmission(airtimeMs);

  const uint32_t restMs =
    airtimeMs * REST_MULTIPLIER + REST_MARGIN_MS;

  Serial.printf(
    "[WAIT] %.3f s\n",
    restMs / 1000.0f
  );

  delay(restMs);
  return true;
}

constexpr int E32_RX_PIN=16, E32_TX_PIN=17, M0=25, M1=26, AUX=27;
HardwareSerial radio(2);
uint8_t jpeg[MAX_IMAGE_BYTES]; uint16_t imageId=1;
bool radioReady=false;

bool readExact(uint8_t *p,size_t n,uint32_t timeout) { 

  size_t i=0; 

  uint32_t last=millis(); 

  while(i<n) { 
    if(Serial.available()) {
      p[i++]=Serial.read();
      last=millis();
    } 
    else if(millis()-last>timeout) return false; 
    else delay(1); 
  } 
  return true; 
}

bool getJpeg(size_t &size,uint32_t &sum) {

  static uint8_t prev=0;

  while(Serial.available()) { 

    uint8_t b=Serial.read(); 

    if(prev=='J' && b=='P') { 
      uint8_t h[8]; 
      if(!readExact(h,8,3000)) return false; 

      size=read32(h);
      sum=read32(h+4); 

      return size>0 && size<=MAX_IMAGE_BYTES && readExact(jpeg,size,10000) && crc32(jpeg,size)==sum; 
    } prev=b; 
  }
  return false;
}
bool transfer(size_t size, uint32_t sum) {
  transferStartedAt = millis();
  uint16_t total = (size + 31) / 32;
  Serial.println();
  Serial.println("===== LoRa image transfer start =====");
  Serial.printf("Image ID : %u\n", imageId);
  Serial.printf("JPEG size: %u byte\n", unsigned(size));
  Serial.printf("Packets  : %u x max 32 byte\n", total);
  Serial.printf("Air rate : %lu bps\n",
                static_cast<unsigned long>(E32_AIR_RATE_BPS));
  Serial.println("=====================================");
  uint8_t start[8];

  write32(start, size);
  write32(start + 4, sum);

  if (!sendFrameWithDutyControl(
    radio, AUX, IMAGE_START, imageId, 0, total, start, 8
  )) return false;

  for (uint16_t s = 0; s < total; s++) {
    size_t off = size_t(s) * 32;
    uint8_t n = min(size_t(32), size - off);

    if (!sendFrameWithDutyControl(
      radio, AUX, IMAGE_DATA, imageId, s, total, jpeg + off, n
    )) return false;
  }

  for (uint8_t round = 0; round <= 3; round++) {
    if (!sendFrameWithDutyControl(
      radio, AUX, IMAGE_END, imageId, 0, total, nullptr, 0
    )) return false;

    uint32_t until = millis() + 5000;

    while (millis() < until) {
      Frame f;

      if (!readFrame(radio, f)) {
        delay(1);
        continue;
      }

      if (f.id != imageId) continue;
      if (f.type == ACK_COMPLETE) {
        uint32_t elapsedMs = millis() - transferStartedAt;

        Serial.printf(
          "[DONE] LoRa transfer elapsed: %lu.%03lu s\n",
          static_cast<unsigned long>(elapsedMs / 1000),
          static_cast<unsigned long>(elapsedMs % 1000)
        );

        return true;
      }
      if (f.type == ABORT) return false;

      if (
        f.type == NACK &&
        f.length >= 3 &&
        f.payload[0] <= 8 &&
        f.length == 1 + 2 * f.payload[0]
      ) {
        for (uint8_t i = 0; i < f.payload[0]; i++) {
          uint16_t s = read16(f.payload + 1 + 2 * i);
          if (s >= total) continue;

          size_t off = size_t(s) * 32;
          uint8_t n = min(size_t(32), size - off);

          if (!sendFrameWithDutyControl(
            radio, AUX, IMAGE_DATA, imageId, s, total, jpeg + off, n
          )) return false;
        }
        break;
      }
    }
  }

  return false;
}

void setup() { 
  pinMode(M0,OUTPUT);
  pinMode(M1,OUTPUT);
  pinMode(AUX,INPUT);
  digitalWrite(M0,LOW);
  digitalWrite(M1,LOW);
  Serial.begin(115200);
  radio.begin(9600,SERIAL_8N1,E32_RX_PIN,E32_TX_PIN); 
  radioReady=configureE32JapanProfile(radio,M0,M1,AUX); 
  Serial.println(radioReady ? "Sender ready: 921 MHz, 10 mW" : "E32 configuration failed; transmission disabled"); 
}

void loop() { 
  if(!radioReady) { 
    delay(100); 
    return; 
  } 

  size_t n;
  uint32_t c; 
  
  if(getJpeg(n,c)) { 
    Serial.printf("JPEG: %u bytes\n",unsigned(n)); 
    Serial.println(transfer(n,c)?"complete":"failed"); 

    if(++imageId==0) imageId=1; 
  } 
  delay(1); 
}
