#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include "../common/LoRaImageProtocol.h"
#include "receiver_secrets.h"

constexpr int E32_RX_PIN=16, E32_TX_PIN=17, M0=25, M1=26, AUX=27;
HardwareSerial radio(2);
uint8_t jpeg[MAX_IMAGE_BYTES]; bool got[MAX_PACKETS];
bool active=false, radioReady=false; uint16_t id=0,total=0; size_t size=0; uint32_t sum=0,lastAt=0;

String base64Encode(const uint8_t *data, size_t length) {
  static const char table[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  String out; out.reserve(4*((length+2)/3));
  for(size_t i=0;i<length;i+=3) {
    uint32_t value=uint32_t(data[i])<<16;
    bool second=i+1<length, third=i+2<length;
    if(second) value|=uint32_t(data[i+1])<<8; if(third) value|=data[i+2];
    out+=table[(value>>18)&63]; out+=table[(value>>12)&63];
    out+=second?table[(value>>6)&63]:'='; out+=third?table[value&63]:'=';
  } return out;
}

bool connectWiFi() {
  if(WiFi.status()==WL_CONNECTED) return true;
  WiFi.mode(WIFI_STA); WiFi.begin(WIFI_SSID,WIFI_PASSWORD);
  uint32_t started=millis();
  while(WiFi.status()!=WL_CONNECTED && millis()-started<20000) delay(250);
  return WiFi.status()==WL_CONNECTED;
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

  const char* responseHeaders[] = {"Location"};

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
    reinterpret_cast<uint8_t*>(const_cast<char*>(body.c_str())),
    body.length()
  );

  String redirectUrl = postHttp.header("Location");
  String directResponse = postHttp.getString();
  postHttp.end();

  if (postStatus == 200) {
    Serial.printf("Drive HTTP 200: %s\n", directResponse.c_str());
    return directResponse.indexOf("\"ok\":true") >= 0;
  }

  if ((postStatus != 301 && postStatus != 302 &&
       postStatus != 303 && postStatus != 307) ||
      redirectUrl.length() == 0) {
    Serial.printf("Drive POST HTTP %d: %s\n",
                  postStatus, directResponse.c_str());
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

  Serial.printf("Drive HTTP %d: %s\n",
                resultStatus, resultResponse.c_str());

  return resultStatus == 200 &&
         resultResponse.indexOf("\"ok\":true") >= 0;
}

void abortImage(uint8_t why) { sendFrame(radio,AUX,ABORT,id,0,total,&why,1); active=false; }
void sendNack() { uint8_t p[17],n=0; for(uint16_t s=0;s<total&&n<8;s++) if(!got[s]) {write16(p+1+2*n,s);n++;} if(n) {p[0]=n;sendFrame(radio,AUX,NACK,id,0,total,p,1+2*n);} }
void finishImage() {
  for(uint16_t s=0;s<total;s++) if(!got[s]) {sendNack();return;}
  if(crc32(jpeg,size)!=sum || size<4 || jpeg[0]!=0xff || jpeg[1]!=0xd8 || jpeg[size-2]!=0xff || jpeg[size-1]!=0xd9) {abortImage(6);return;}
  sendFrame(radio,AUX,ACK_COMPLETE,id,0,total,nullptr,0);
  bool saved=uploadToDrive(); Serial.println(saved?"Drive saved":"Drive save failed");
  active=false;
}
void handleFrame(const Frame &f) {
  if(f.type==IMAGE_START) { if(f.length!=8) return; size=read32(f.payload);total=f.total;id=f.id;sum=read32(f.payload+4);
    if(size==0||size>MAX_IMAGE_BYTES||total==0||total>MAX_PACKETS||total!=(size+31)/32) {abortImage(1);return;}
    memset(got,0,sizeof(got));active=true;lastAt=millis();return;
  }
  if(!active||f.id!=id||f.total!=total) return;
  if(f.type==IMAGE_DATA) { if(f.sequence>=total) {abortImage(3);return;} size_t off=size_t(f.sequence)*32,n=min(size_t(32),size-off);
    if(f.length!=n) {abortImage(3);return;} memcpy(jpeg+off,f.payload,n);got[f.sequence]=true;lastAt=millis();
  } else if(f.type==IMAGE_END) finishImage();
}
void setup() {
  pinMode(M0,OUTPUT);pinMode(M1,OUTPUT);pinMode(AUX,INPUT);digitalWrite(M0,LOW);digitalWrite(M1,LOW);
  Serial.begin(115200);radio.begin(9600,SERIAL_8N1,E32_RX_PIN,E32_TX_PIN);
  radioReady=configureE32JapanProfile(radio,M0,M1,AUX);
  Serial.println(radioReady?"Receiver ready: Drive upload enabled":"E32 configuration failed; radio disabled");
}
void loop() {
  if (!radioReady) {
    delay(100);
    return;
  }

  Frame f;
  if (readFrame(radio, f)) {
    handleFrame(f);
  }

  if (active && millis() - lastAt > 60000) {
    abortImage(4);
  }

  delay(1);
}
