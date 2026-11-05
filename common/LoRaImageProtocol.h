#pragma once
#include <Arduino.h>

constexpr size_t MAX_IMAGE_BYTES = 8192;
constexpr size_t CHUNK_BYTES = 32;
constexpr size_t MAX_PACKETS = MAX_IMAGE_BYTES / CHUNK_BYTES;
constexpr uint8_t LI0 = 0x4C, LI1 = 0x49, VERSION = 1;
// Regulatory profile for this experiment.  E32 power levels are 20/17/14/10 dBm;
// 10 dBm (10 mW) is the highest selectable level that is not above 20 mW.
constexpr uint8_t E32_CHANNEL_921_MHZ = 0x3B;  // 862 MHz + 0x3B = 921 MHz
constexpr uint8_t E32_SPED_9600_2400 = 0x1A;  // 8N1, UART 9600, air rate 2.4 kbps
constexpr uint8_t E32_OPTION_10_DBM = 0x43;   // push-pull I/O, 10 dBm
constexpr uint32_t MIN_FRAME_START_INTERVAL_MS = 1000;
enum PacketType : uint8_t { IMAGE_START=1, IMAGE_DATA=2, IMAGE_END=3, NACK=4, ACK_COMPLETE=5, ABORT=6 };
struct Frame { uint8_t type, length, payload[CHUNK_BYTES]; uint16_t id, sequence, total; };

inline uint16_t read16(const uint8_t *p) { return (uint16_t(p[0]) << 8) | p[1]; }
inline uint32_t read32(const uint8_t *p) { return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3]; }
inline void write16(uint8_t *p, uint16_t v) { p[0]=v>>8; p[1]=v; }
inline void write32(uint8_t *p, uint32_t v) { p[0]=v>>24; p[1]=v>>16; p[2]=v>>8; p[3]=v; }
inline uint16_t crc16(const uint8_t *d, size_t n, uint16_t c=0xffff) {
  while(n--) { c ^= uint16_t(*d++) << 8; for(uint8_t i=0;i<8;i++) c=(c&0x8000)?(c<<1)^0x1021:c<<1; } return c;
}
inline uint32_t crc32(const uint8_t *d, size_t n) {
  uint32_t c=0xffffffff; while(n--) { c^=*d++; for(uint8_t i=0;i<8;i++) c=(c&1)?(c>>1)^0xedb88320UL:c>>1; } return ~c;
}
inline bool auxReady(int aux) {
  uint32_t t=millis(); while(digitalRead(aux)==LOW) { if(millis()-t>3000) return false; delay(1); } return true;
}
// Writes the E32's persistent configuration. Both devices must use this profile.
// M1=M0=HIGH selects configuration mode; M1=M0=LOW returns to normal mode.
inline bool configureE32JapanProfile(HardwareSerial &radio, int m0, int m1, int aux) {
  digitalWrite(m0, HIGH); digitalWrite(m1, HIGH);
  if (!auxReady(aux)) return false;
  const uint8_t command[] = {0xC0, 0x00, 0x00, E32_SPED_9600_2400,
                             E32_CHANNEL_921_MHZ, E32_OPTION_10_DBM};
  radio.write(command, sizeof(command)); radio.flush();
  if (!auxReady(aux)) return false;
  while (radio.available()) radio.read();
  const uint8_t readCommand[] = {0xC1, 0xC1, 0xC1};
  radio.write(readCommand, sizeof(readCommand)); radio.flush();
  uint8_t response[6]; size_t received = 0; uint32_t started = millis();
  while (received < sizeof(response) && millis() - started < 1000) {
    if (radio.available()) response[received++] = radio.read(); else delay(1);
  }
  digitalWrite(m0, LOW); digitalWrite(m1, LOW);
  if (!auxReady(aux)) return false;
  return received == sizeof(response) && response[0] == 0xC0 &&
         response[3] == E32_SPED_9600_2400 && response[4] == E32_CHANNEL_921_MHZ &&
         response[5] == E32_OPTION_10_DBM;
}
inline bool sendFrame(HardwareSerial &radio, int aux, uint8_t type, uint16_t id, uint16_t seq, uint16_t total, const uint8_t *data, uint8_t len) {
  static uint32_t previousFrameStartedAt = 0;
  if (previousFrameStartedAt != 0) {
    uint32_t elapsed = millis() - previousFrameStartedAt;
    if (elapsed < MIN_FRAME_START_INTERVAL_MS) delay(MIN_FRAME_START_INTERVAL_MS - elapsed);
  }
  if(len>CHUNK_BYTES || !auxReady(aux)) return false;
  uint8_t r[13+CHUNK_BYTES]={LI0,LI1,VERSION,type};
  write16(r+4,id); write16(r+6,seq); write16(r+8,total); r[10]=len;
  if(len) memcpy(r+13,data,len);
  uint16_t c=crc16(r+2,9); c=crc16(r+13,len,c); write16(r+11,c);
  previousFrameStartedAt = millis();
  radio.write(r,13+len); radio.flush(); return true;
}
inline bool readFrame(HardwareSerial &radio, Frame &f) {
  static uint8_t r[13+CHUNK_BYTES]; static size_t got=0, need=0;
  while(radio.available()) {
    uint8_t b=radio.read();
    if(got==0) { if(b==LI0) {r[0]=b;got=1;} continue; }
    if(got==1) { if(b==LI1) {r[1]=b;got=2;} else got=(b==LI0)?1:0; continue; }
    r[got++]=b;
    if(got==13) { if(r[2]!=VERSION || r[10]>CHUNK_BYTES) {got=0;continue;} need=13+r[10]; }
    if(need && got==need) {
      uint16_t c=crc16(r+2,9); c=crc16(r+13,r[10],c); uint16_t wanted=read16(r+11); got=need=0;
      if(c!=wanted) continue;
      f.type=r[3]; f.id=read16(r+4); f.sequence=read16(r+6); f.total=read16(r+8); f.length=r[10];
      if(f.length) memcpy(f.payload,r+13,f.length); return true;
    }
  } return false;
}
