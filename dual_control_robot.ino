/*************************************************************************
 *  LinkX Dual Control Robot — BLE + WiFi Simultaneous Control
 *  Board   : Gbro STEM AI Robotics ESP32-S3 (LinkX Dev Board)
 *
 *  FEATURES
 *   - WiFi AP dashboard @ 192.168.4.1 with WebSocket live control
 *   - Simultaneous BLE UART-style service (Nordic UART Service UUIDs,
 *     compatible with generic "BLE UART/Serial" phone apps and nRF Connect)
 *   - Whichever source sends a command last becomes "active control source",
 *     shown live on the dashboard and via RGB (green=WiFi, blue=BLE)
 *   - "WiFi Only" lock toggle to ignore BLE commands on demand
 *   - Event logging to LittleFS + OTA updates
 *
 *  BLE COMMAND PROTOCOL (send as plain ASCII bytes to the RX characteristic):
 *   'F' = forward   'B' = backward   'L' = left   'R' = right   'S' = stop
 *   Any generic "BLE Serial"/"UART" app pointed at the Nordic UART Service
 *   (6E400001-...) writing to the RX characteristic (6E400002-...) works.
 *
 *  LIBRARIES REQUIRED: ESPAsyncWebServer, AsyncTCP, ArduinoJson, LittleFS,
 *                       ArduinoOTA, ESP32 BLE Arduino (bundled with core)
 *  SETUP: Upload /data to LittleFS BEFORE flashing this sketch.
 *************************************************************************/

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <ArduinoOTA.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ================= WIFI CONFIG =================
const char* AP_SSID     = "LinkX-DualBot";
const char* AP_PASSWORD = "12345678";
const char* STA_SSID     = "";
const char* STA_PASSWORD = "";

// ================= MOTOR PINS =================
#define IN1 11
#define IN2 10
#define PWMA 12
#define IN3 46
#define IN4 13
#define PWMB 3

// ================= RGB + BUZZER =================
#define RED_PIN   45
#define GREEN_PIN 48
#define BLUE_PIN  47
#define BUZZER    14

const int pwmFreq = 5000;
const int pwmResolution = 8;

// ================= BLE UUIDs (Nordic UART Service) =================
#define SERVICE_UUID        "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

BLEServer* bleServer = nullptr;
BLECharacteristic* txChar = nullptr;
bool bleDeviceConnected = false;

// ================= STATE =================
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

String activeSource = "wifi";     // "wifi" or "ble" - whoever commanded last
String currentMotion = "stop";
bool wifiOnlyLock = false;        // when true, BLE commands are ignored

unsigned long lastCmdTime = 0;
const unsigned long DEADMAN_MS = 800;
unsigned long lastBroadcast = 0;
const unsigned long BROADCAST_INTERVAL_MS = 500;

// ================= RGB / BUZZER =================
void setRGB(int r,int g,int b){ ledcWrite(RED_PIN,r); ledcWrite(GREEN_PIN,g); ledcWrite(BLUE_PIN,b); }
void rgbWifi(){ setRGB(0,60,0); }     // green = WiFi active
void rgbBle(){ setRGB(0,0,80); }      // blue = BLE active
void rgbBoot(){ setRGB(80,0,80); }
void beep(int times,int onMs,int offMs){
  for(int i=0;i<times;i++){ digitalWrite(BUZZER,HIGH); delay(onMs); digitalWrite(BUZZER,LOW); if(i<times-1) delay(offMs); }
}

// ================= MOTOR FUNCTIONS =================
void motorForward(){ digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorBackward(){ digitalWrite(IN1,LOW);digitalWrite(IN2,HIGH);digitalWrite(IN3,LOW);digitalWrite(IN4,HIGH); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorLeft(){ digitalWrite(IN1,LOW);digitalWrite(IN2,HIGH);digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorRight(){ digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);digitalWrite(IN3,LOW);digitalWrite(IN4,HIGH); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorStop(){ digitalWrite(IN1,LOW);digitalWrite(IN2,LOW);digitalWrite(IN3,LOW);digitalWrite(IN4,LOW); ledcWrite(PWMA,0);ledcWrite(PWMB,0); }

void applyMotion(const String &cmd, const String &source){
  currentMotion = cmd;
  lastCmdTime = millis();
  activeSource = source;
  (source=="ble") ? rgbBle() : rgbWifi();
  if(cmd=="forward") motorForward();
  else if(cmd=="backward") motorBackward();
  else if(cmd=="left") motorLeft();
  else if(cmd=="right") motorRight();
  else motorStop();
}

// ================= LOGGING =================
void logEvent(const String &text){
  File f = LittleFS.open("/log.csv","a");
  if(!f) return;
  if(f.size() > 200000){
    f.close();
    LittleFS.remove("/log_old.csv");
    LittleFS.rename("/log.csv","/log_old.csv");
    f = LittleFS.open("/log.csv","a");
  }
  f.printf("%lu,%s\n", millis(), text.c_str());
  f.close();
}
void broadcastEvent(const String &text){
  logEvent(text);
  StaticJsonDocument<160> doc;
  doc["event"] = text;
  String out; serializeJson(doc, out);
  ws.textAll(out);
}

// ================= BLE CALLBACKS =================
class ServerCallbacks: public BLEServerCallbacks {
  void onConnect(BLEServer* s) override {
    bleDeviceConnected = true;
    beep(2,50,60);
    broadcastEvent("BLE device connected");
  }
  void onDisconnect(BLEServer* s) override {
    bleDeviceConnected = false;
    broadcastEvent("BLE device disconnected");
    BLEDevice::startAdvertising();  // keep advertising for reconnects
  }
};

class RxCallbacks: public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    if(wifiOnlyLock) return;   // BLE locked out
    String v = c->getValue().c_str();
    if(v.length() == 0) return;
    char cmd = toupper(v[0]);
    switch(cmd){
      case 'F': applyMotion("forward","ble"); break;
      case 'B': applyMotion("backward","ble"); break;
      case 'L': applyMotion("left","ble"); break;
      case 'R': applyMotion("right","ble"); break;
      case 'S': applyMotion("stop","ble"); break;
      default: return;
    }
    broadcastEvent(String("BLE cmd: ") + cmd);
  }
};

// ================= WEBSOCKET =================
void handleWsMessage(AsyncWebSocketClient *client, void *arg, uint8_t *data, size_t len){
  AwsFrameInfo *info = (AwsFrameInfo*)arg;
  if(!(info->final && info->index==0 && info->len==len && info->opcode==WS_TEXT)) return;

  StaticJsonDocument<192> doc;
  if(deserializeJson(doc, data, len)) return;
  const char* cmd = doc["cmd"] | "";

  if(!strcmp(cmd,"forward")||!strcmp(cmd,"backward")||!strcmp(cmd,"left")||!strcmp(cmd,"right")||!strcmp(cmd,"stop")){
    applyMotion(String(cmd), "wifi");
  } else if(!strcmp(cmd,"setLock")){
    wifiOnlyLock = doc["value"] | false;
    broadcastEvent(wifiOnlyLock ? "BLE locked out (WiFi only)" : "BLE + WiFi both enabled");
  }
}
void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len){
  if(type==WS_EVT_DATA) handleWsMessage(client, arg, data, len);
}

// ================= SETUP =================
void setup(){
  Serial.begin(115200);
  delay(200);

  pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT); pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  pinMode(BUZZER,OUTPUT);

  ledcAttach(PWMA,pwmFreq,pwmResolution);
  ledcAttach(PWMB,pwmFreq,pwmResolution);
  ledcAttach(RED_PIN,pwmFreq,pwmResolution);
  ledcAttach(GREEN_PIN,pwmFreq,pwmResolution);
  ledcAttach(BLUE_PIN,pwmFreq,pwmResolution);

  rgbBoot();
  motorStop();

  if(!LittleFS.begin(true)) Serial.println("[ERR] LittleFS mount failed");
  else if(!LittleFS.exists("/log.csv")){
    File f = LittleFS.open("/log.csv","w");
    if(f){ f.println("millis,event"); f.close(); }
  }

  // ---- WiFi ----
  WiFi.mode(strlen(STA_SSID) ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.print("[AP] IP: "); Serial.println(WiFi.softAPIP());
  if(strlen(STA_SSID)){
    WiFi.begin(STA_SSID, STA_PASSWORD);
    unsigned long start = millis();
    while(WiFi.status()!=WL_CONNECTED && millis()-start<8000) delay(300);
  }

  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.serveStatic("/log.csv", LittleFS, "/log.csv");
  server.onNotFound([](AsyncWebServerRequest *r){ r->send(404,"text/plain","Not found"); });
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.begin();

  // ---- BLE ----
  BLEDevice::init("LinkX-DualBot-BLE");
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());
  BLEService* svc = bleServer->createService(SERVICE_UUID);

  BLECharacteristic* rxChar = svc->createCharacteristic(
      CHARACTERISTIC_UUID_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rxChar->setCallbacks(new RxCallbacks());

  txChar = svc->createCharacteristic(
      CHARACTERISTIC_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());

  svc->start();
  BLEDevice::getAdvertising()->addServiceUUID(SERVICE_UUID);
  BLEDevice::getAdvertising()->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("[BLE] advertising as LinkX-DualBot-BLE");

  // ---- OTA ----
  ArduinoOTA.setHostname("linkx-dualbot");
  ArduinoOTA.onStart([](){ rgbBoot(); });
  ArduinoOTA.begin();

  beep(2,60,80);
  rgbWifi();
  logEvent("Boot complete");
  Serial.println("Connect to WiFi \"LinkX-DualBot\" and open http://192.168.4.1, or pair BLE \"LinkX-DualBot-BLE\"");
}

// ================= LOOP =================
void loop(){
  ArduinoOTA.handle();
  ws.cleanupClients();
  unsigned long now = millis();

  // Dead-man safety: stop if moving and no command refreshed recently, regardless of source
  if(currentMotion != "stop" && (now - lastCmdTime > DEADMAN_MS)){
    applyMotion("stop", activeSource);
    broadcastEvent("Safety auto-stop (no signal)");
  }

  if(now - lastBroadcast >= BROADCAST_INTERVAL_MS){
    lastBroadcast = now;
    StaticJsonDocument<192> doc;
    doc["source"] = activeSource;
    doc["motion"] = currentMotion;
    doc["bleConnected"] = bleDeviceConnected;
    doc["locked"] = wifiOnlyLock;
    String out; serializeJson(doc, out);
    ws.textAll(out);
  }
}
