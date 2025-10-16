// XIAO nRF52840 – HOST / Central with OLED + Host Battery Read
#include <bluefruit.h>
#include <Wire.h>
#include <U8g2lib.h>
#include "nrf_gpio.h"

U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

bool blinkHeld=false;
unsigned long boxHoldUntil=0;
bool boxFlashPhase=false;
unsigned long lastOledUpdate=0, boxFlashTimer=0;
const uint16_t OLED_UPDATE_INTERVAL=100;

const int POWER_BTN = D6;

#define ACTIVE_LOW 1
static inline void LED_ON(uint8_t pin){ digitalWrite(pin, ACTIVE_LOW ? LOW : HIGH); }
static inline void LED_OFF(uint8_t pin){ digitalWrite(pin, ACTIVE_LOW ? HIGH : LOW); }
static inline void RGB(bool r,bool g,bool b){
  r ? LED_ON(LED_RED)   : LED_OFF(LED_RED);
  g ? LED_ON(LED_GREEN) : LED_OFF(LED_GREEN);
  b ? LED_ON(LED_BLUE)  : LED_OFF(LED_BLUE);
}
const int BTN_BLINK = D3;
const int BTN_SOLID = D2;

BLEClientBas  clientBas;
BLEClientDis  clientDis;
BLEClientUart clientUart;

volatile float clientBatteryPct = 0.0f;
volatile bool  clientCharging   = false;

#define PIN_VBAT        (32)
#define PIN_VBAT_ENABLE (14)
#define PIN_CHG         (23)

struct Vp { float v; uint8_t pct; };
static const Vp LIPO_OCV[] = {
  {4.20,100},{4.06,90},{3.98,80},{3.92,70},{3.87,60},
  {3.82,50},{3.79,40},{3.77,30},{3.74,20},{3.68,10},{3.30,0}
};
static inline uint8_t clampPct(int x){ return x<0?0:(x>100?100:x); }

static inline void hostBatteryADCInit(){
  pinMode(PIN_VBAT_ENABLE, OUTPUT);
  digitalWrite(PIN_VBAT_ENABLE, LOW);
  pinMode(PIN_CHG, INPUT_PULLUP);    
  analogReadResolution(12);
}
static float hostReadVBAT(){
  digitalWrite(PIN_VBAT_ENABLE, LOW);
  delayMicroseconds(50);
  uint32_t s=0; for(int i=0;i<8;i++){ s += analogRead(PIN_VBAT); delay(2); }
  float a=s/8.0f;
  float vA=(a/4095.0f)*3.6f;
  return 2.961f*vA;
}
static uint8_t vbatToPct(float v){
  if (v >= LIPO_OCV[0].v) return 100;
  const size_t N=sizeof(LIPO_OCV)/sizeof(LIPO_OCV[0]);
  if (v <= LIPO_OCV[N-1].v) return 0;
  for(size_t i=1;i<N;i++){
    if (v >= LIPO_OCV[i].v){
      float v1=LIPO_OCV[i-1].v, v2=LIPO_OCV[i].v;
      float p1=LIPO_OCV[i-1].pct, p2=LIPO_OCV[i].pct;
      float t=(v - v2)/(v1 - v2);
      return clampPct((int)(p2 + t*(p1 - p2) + 0.5f));
    }
  }
  return 0;
}
float getHostBatteryPercent(){
  static float filt=0.0f;
  float v=hostReadVBAT();
  if(filt==0.0f) filt=v;
  filt=0.85f*filt+0.15f*v;
  return (float)vbatToPct(filt);
}
bool isHostCharging(){ return digitalRead(PIN_CHG)==LOW; }

enum { SOF=0xAA };
enum { T_CMD=0x01, T_CLIENT_STAT=0xB3 };

struct RxState { uint8_t st=0,type=0,len=0,idx=0,buf[16]; } rx;
static inline void rx_reset(){ rx={}; }
static inline void send_frame(uint8_t type, const void* payload, uint8_t len){
  uint8_t hdr[3]={SOF,type,len};
  clientUart.write(hdr,3);
  if(len && payload) clientUart.write((const uint8_t*)payload,len);
}
static void handle_frame(uint8_t type, uint8_t len, uint8_t* data){
  if(type==T_CLIENT_STAT && len==5){
    float pct; memcpy(&pct,data,4);
    uint8_t chg=data[4];
    noInterrupts(); clientBatteryPct=pct; clientCharging=(chg!=0); interrupts();
  }
}
static void parse_rx(){
  while(clientUart.available()){
    uint8_t b=(uint8_t)clientUart.read();
    switch(rx.st){
      case 0: if(b==SOF) rx.st=1; break;
      case 1: rx.type=b; rx.st=2; break;
      case 2: rx.len=b; rx.idx=0; if(rx.len>sizeof(rx.buf)) rx_reset(); else rx.st=3; break;
      case 3: rx.buf[rx.idx++]=b; if(rx.idx>=rx.len){ handle_frame(rx.type,rx.len,rx.buf); rx_reset(); } break;
      default: rx_reset(); break;
    }
  }
}

const uint8_t epd_bitmap_wristband_icon[] = {
  0x38,0x7c,0x7c,0x7c,0x7c,0xfe,0x82,0x82,0x82,0x82,0x82,0x82,0xfe,0x7c,0x7c,0x7c,0x7c,0x38
};
const uint8_t epd_bitmap_remote_icon[] = {
  0xfe,0x82,0x82,0x82,0xfe,0xfe,0xfe,0xee,0xd6,0xee,0xfe,0xfe
};
const uint8_t epd_bitmap_link_discon[] = {
  0x10,0x04,0x00,0x08,0x08,0x00,0x04,0x10,0x00,0x02,0x20,0x00,0x01,0x40,0x00,0x00,
  0x80,0x00,0x01,0x40,0x00,0x02,0x20,0x00,0x04,0x10,0x00,0x08,0x08,0x00,0x10,0x04,
  0x00,0x01,0xc0,0x00,0x01,0xc0,0x00,0x01,0xc0,0x00
};
const uint8_t epd_bitmap_link_ok[] = {
  0x1f,0xfc,0x00,0x3f,0xfe,0x00,0x60,0x03,0x00,0xc0,0x01,0x80,0x8f,0xf8,0x80,0x1f,
  0xfc,0x00,0x30,0x06,0x00,0x20,0x02,0x00,0x07,0xf0,0x00,0x0f,0xf8,0x00,0x08,0x08,
  0x00,0x01,0xc0,0x00,0x01,0xc0,0x00,0x01,0xc0,0x00
};
static inline uint8_t bitrev(uint8_t b){
  b=(b>>4)|(b<<4); b=((b&0xCC)>>2)|((b&0x33)<<2); b=((b&0xAA)>>1)|((b&0x55)<<1); return b;
}
static void drawMSBBitmap(int x,int y,uint8_t w,uint8_t h,const uint8_t* p){
  const uint8_t bpr=(w+7)/8; const uint16_t sz=(uint16_t)bpr*h; static uint8_t buf[64];
  if(sz>sizeof(buf)) return; for(uint16_t i=0;i<sz;i++) buf[i]=bitrev(p[i]); u8g2.drawXBMP(x,y,w,h,buf);
}

volatile bool isConnected=false;
static void bleuart_rx_callback(BLEClientUart&){ parse_rx(); }
static void scan_callback(ble_gap_evt_adv_report_t* report){
  if(Bluefruit.Scanner.checkReportForService(report, clientUart)) Bluefruit.Central.connect(report);
  else Bluefruit.Scanner.resume();
}
static void connect_callback(uint16_t conn_handle){
  isConnected=true; RGB(false,true,false);
  clientDis.discover(conn_handle);
  clientBas.discover(conn_handle);
  if(clientUart.discover(conn_handle)){
    clientUart.setRxCallback(bleuart_rx_callback);
    clientUart.enableTXD();
  }else{
    Bluefruit.disconnect(conn_handle);
  }
}
static void disconnect_callback(uint16_t, uint8_t){ isConnected=false; RGB(false,false,false); }

struct Edge { int pin; int last; unsigned long t; };
static bool edgeChanged(Edge &e, unsigned long dms=25){
  int r=digitalRead(e.pin); unsigned long now=millis();
  bool ch=(r!=e.last && (now - e.t)>=dms);
  if(r!=e.last){ e.t=now; e.last=r; }
  return ch;
}
Edge eBlink{BTN_BLINK, HIGH, 0};
Edge eSolid{BTN_SOLID, HIGH, 0};

enum PwrState { PWR_BOOT_LOCK, PWR_IDLE, PWR_WAIT_RELEASE_TO_OFF };
struct { PwrState st=PWR_BOOT_LOCK; } pwr;
static inline bool btn_down(){ return digitalRead(POWER_BTN)==LOW; }
static inline void enterSystemOffHost(){
  u8g2.clearBuffer(); u8g2.drawStr(10,32,"Powering off..."); u8g2.sendBuffer(); delay(80);
  uint16_t h=Bluefruit.connHandle(); if(h!=BLE_CONN_HANDLE_INVALID) Bluefruit.disconnect(h);
  Bluefruit.Scanner.stop();
  u8g2.setPowerSave(1);
  RGB(false,false,false);
  digitalWrite(PIN_VBAT_ENABLE, HIGH);
  pinMode(POWER_BTN, INPUT_PULLUP);
  nrf_gpio_cfg_sense_input(digitalPinToPinName(POWER_BTN),
                           NRF_GPIO_PIN_PULLUP,
                           NRF_GPIO_PIN_SENSE_LOW);
  delay(5);
  sd_power_system_off();
}

static void renderUI(){
  u8g2.clearBuffer();
  const int xIcon=5;

  u8g2.drawXBMP(xIcon, 4,  8,18, epd_bitmap_wristband_icon);
  u8g2.drawXBMP(xIcon, 28, 8,12, epd_bitmap_remote_icon);

  if(isConnected){ drawMSBBitmap(xIcon,50,17,14,epd_bitmap_link_ok); u8g2.drawStr(26,60,"Connected"); }
  else           { drawMSBBitmap(xIcon,50,17,14,epd_bitmap_link_discon); u8g2.drawStr(26,60,"Disconnected"); }

  bool showSolid = (!blinkHeld && (long)(boxHoldUntil - millis()) > 0);
  if (blinkHeld){
    if (millis() - boxFlashTimer >= 166){ boxFlashTimer = millis(); boxFlashPhase = !boxFlashPhase; }
    if (boxFlashPhase) u8g2.drawBox(60,5,56,35); else u8g2.drawFrame(60,5,56,35);
  } else if (showSolid) u8g2.drawBox(60,5,56,35);
  else u8g2.drawFrame(60,5,56,35);

  char buf[24];
  {
    float hp=getHostBatteryPercent(); bool hc=isHostCharging();
    snprintf(buf,sizeof(buf),"%.0f%%%s", hp, hc?"+":"");
    u8g2.drawStr(18,37,buf);
  }
  {
    float cp; bool cc; noInterrupts(); cp=clientBatteryPct; cc=clientCharging; interrupts();
    snprintf(buf,sizeof(buf),"%.0f%%%s", cp, cc?"+":"");
    u8g2.drawStr(18,16,buf);
  }
  u8g2.sendBuffer();
}

unsigned long advBlinkT=0; bool advAlt=false;

void setup(){
  pinMode(LED_RED,OUTPUT); pinMode(LED_GREEN,OUTPUT); pinMode(LED_BLUE,OUTPUT);
  RGB(false,false,false);

  pinMode(POWER_BTN, INPUT_PULLUP);
  pwr.st = btn_down() ? PWR_BOOT_LOCK : PWR_IDLE;

  pinMode(BTN_BLINK, INPUT_PULLUP);
  pinMode(BTN_SOLID, INPUT_PULLUP);

  u8g2.begin();
  u8g2.setI2CAddress(0x3C<<1);
  u8g2.setFont(u8g2_font_6x12_tf);

  hostBatteryADCInit();

  Bluefruit.autoConnLed(false);
  Bluefruit.begin(0,1);
  Bluefruit.setName("XIAO-Host");
  Bluefruit.setConnLedInterval(250);

  clientBas.begin(); clientDis.begin(); clientUart.begin();
  Bluefruit.Central.setConnectCallback(connect_callback);
  Bluefruit.Central.setDisconnectCallback(disconnect_callback);
  Bluefruit.Scanner.setRxCallback(scan_callback);
  Bluefruit.Scanner.restartOnDisconnect(true);
  Bluefruit.Scanner.setInterval(160,80);
  Bluefruit.Scanner.useActiveScan(false);
  Bluefruit.Scanner.start(0);
}

void loop(){
  switch (pwr.st){
    case PWR_BOOT_LOCK:
      if (!btn_down()) pwr.st = PWR_IDLE;
      break;
    case PWR_IDLE:
      if (btn_down()){ delay(20); if (btn_down()) pwr.st = PWR_WAIT_RELEASE_TO_OFF; }
      break;
    case PWR_WAIT_RELEASE_TO_OFF:
      if (!btn_down()){ enterSystemOffHost(); }
      break;
  }

  if(Bluefruit.Central.connected()){
    if(edgeChanged(eBlink)){
      bool pressed=(digitalRead(BTN_BLINK)==LOW);
      blinkHeld=pressed;
      uint8_t cmd[2]={1,(uint8_t)(pressed?1:0)};
      send_frame(T_CMD, cmd, 2);
    }
    if(edgeChanged(eSolid)){
      bool pressed=(digitalRead(BTN_SOLID)==LOW);
      if(pressed){ boxHoldUntil=millis()+5000UL; uint8_t cmd[2]={2,1}; send_frame(T_CMD, cmd, 2); }
    }
    parse_rx();
  }else{
    if(millis()-advBlinkT>=300){ advBlinkT=millis(); advAlt=!advAlt; RGB(advAlt,false,!advAlt); }
    blinkHeld=false;
  }

  if(millis()-lastOledUpdate>=OLED_UPDATE_INTERVAL){
    lastOledUpdate=millis();
    renderUI();
  }
}
