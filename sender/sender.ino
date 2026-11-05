#include "../common/LoRaImageProtocol.h"
constexpr int E32_RX_PIN=16, E32_TX_PIN=17, M0=25, M1=26, AUX=27;
HardwareSerial radio(2);
uint8_t jpeg[MAX_IMAGE_BYTES]; uint16_t imageId=1;
bool radioReady=false;

bool readExact(uint8_t *p,size_t n,uint32_t timeout) { size_t i=0; uint32_t last=millis(); while(i<n) { if(Serial.available()) {p[i++]=Serial.read();last=millis();} else if(millis()-last>timeout) return false; else delay(1); } return true; }
bool getJpeg(size_t &size,uint32_t &sum) {
  static uint8_t prev=0;
  while(Serial.available()) { uint8_t b=Serial.read(); if(prev=='J' && b=='P') { uint8_t h[8]; if(!readExact(h,8,3000)) return false; size=read32(h);sum=read32(h+4); return size>0 && size<=MAX_IMAGE_BYTES && readExact(jpeg,size,10000) && crc32(jpeg,size)==sum; } prev=b; }
  return false;
}
bool transfer(size_t size,uint32_t sum) {
  uint16_t total=(size+31)/32; uint8_t start[8]; write32(start,size);write32(start+4,sum);
  if(!sendFrame(radio,AUX,IMAGE_START,imageId,0,total,start,8)) return false;
  for(uint16_t s=0;s<total;s++) { size_t off=size_t(s)*32; uint8_t n=min(size_t(32),size-off); if(!sendFrame(radio,AUX,IMAGE_DATA,imageId,s,total,jpeg+off,n)) return false; }
  for(uint8_t round=0;round<=3;round++) {
    if(!sendFrame(radio,AUX,IMAGE_END,imageId,0,total,nullptr,0)) return false;
    uint32_t until=millis()+5000;
    while(millis()<until) { Frame f; if(!readFrame(radio,f)) {delay(1);continue;} if(f.id!=imageId) continue; if(f.type==ACK_COMPLETE) return true; if(f.type==ABORT) return false;
      if(f.type==NACK && f.length>=3 && f.payload[0]<=8 && f.length==1+2*f.payload[0]) { for(uint8_t i=0;i<f.payload[0];i++) { uint16_t s=read16(f.payload+1+2*i); if(s>=total) continue; size_t off=size_t(s)*32; uint8_t n=min(size_t(32),size-off); if(!sendFrame(radio,AUX,IMAGE_DATA,imageId,s,total,jpeg+off,n)) return false; } break; }
    }
  } return false;
}
void setup() { pinMode(M0,OUTPUT);pinMode(M1,OUTPUT);pinMode(AUX,INPUT);digitalWrite(M0,LOW);digitalWrite(M1,LOW);Serial.begin(115200);radio.begin(9600,SERIAL_8N1,E32_RX_PIN,E32_TX_PIN); radioReady=configureE32JapanProfile(radio,M0,M1,AUX); Serial.println(radioReady ? "Sender ready: 921 MHz, 10 mW" : "E32 configuration failed; transmission disabled"); }
void loop() { if(!radioReady) { delay(100); return; } size_t n;uint32_t c; if(getJpeg(n,c)) { Serial.printf("JPEG: %u bytes\n",unsigned(n)); Serial.println(transfer(n,c)?"complete":"failed"); if(++imageId==0) imageId=1; } delay(1); }
