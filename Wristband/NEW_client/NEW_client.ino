// XIAO nRF52840 – Client / Peripheral 
#include <bluefruit.h>
#include <stdint.h>
#include "nrf_gpio.h"

#define PIN_VBAT        (32)
#define PIN_VBAT_ENABLE (14)  
#define PIN_HICHG       (22) 
#define PIN_CHG         (23) 

#define ACTIVE_LOW 1
static inline void LED_ON(uint8_t pin){ digitalWrite(pin, ACTIVE_LOW ? LOW : HIGH); }
static inline void LED_OFF(uint8_t pin){ digitalWrite(pin, ACTIVE_LOW ? HIGH : LOW); }
static inline void RGB(bool r,bool g,bool b){
  r ? LED_ON(LED_RED)   : LED_OFF(LED_RED);
  g ? LED_ON(LED_GREEN) : LED_OFF(LED_GREEN);
  b ? LED_ON(LED_BLUE)  : LED_OFF(LED_BLUE);
}

const int LED_OUT   = D1; 
const int POWER_BTN = D6;  

BLEDfu  bledfu;
BLEDis  bledis;
BLEUart bleuart;

enum PwrState { PWR_BOOT_LOCK, PWR_IDLE, PWR_WAIT_RELEASE_TO_OFF };
struct { PwrState st=PWR_BOOT_LOCK; } pwr;

static inline bool btn_down(){ return digitalRead(POWER_BTN) == LOW; }
static inline void armWakeOnPinLow(uint32_t pin){
  pinMode(pin, INPUT_PULLUP);
  nrf_gpio_cfg_sense_input(digitalPinToPinName(pin),
                           NRF_GPIO_PIN_PULLUP,
                           NRF_GPIO_PIN_SENSE_LOW);
}
static inline void enterSystemOff(){
  uint16_t h = Bluefruit.connHandle();
  if (h != BLE_CONN_HANDLE_INVALID) Bluefruit.disconnect(h);
  Bluefruit.Advertising.stop();
  digitalWrite(LED_OUT, LOW);
  RGB(false,false,false);
  pinMode(PIN_VBAT_ENABLE, OUTPUT);
  digitalWrite(PIN_VBAT_ENABLE, HIGH);  
  armWakeOnPinLow(POWER_BTN);            
  delay(5);
  sd_power_system_off();                
}

bool blinkMode=false, ledLevel=false;
unsigned long blinkTimer=0, solidUntil=0;

enum { SOF=0xAA };
enum { T_CMD=0x01, T_CLIENT_STAT=0xB3 };

struct RxState { uint8_t st=0,type=0,len=0,idx=0,buf[16]; } rx;
static inline void rx_reset(){ rx = {}; }
static inline void send_frame(uint8_t type, const void* payload, uint8_t len){
  uint8_t hdr[3]={SOF,type,len};
  bleuart.write(hdr,3);
  if(len && payload) bleuart.write((const uint8_t*)payload,len);
}
static void handle_frame(uint8_t type, uint8_t len, uint8_t* data){
  if(type==T_CMD && len==2){
    uint8_t kind=data[0], state=data[1];
    if(kind==1){ 
      if(state){ blinkMode=true; blinkTimer=millis(); }
      else { blinkMode=false; ledLevel=false; digitalWrite(LED_OUT,LOW); }
    }else if(kind==2){
      solidUntil=millis()+5000UL;
    }
  }
}
static void parse_rx(){
  while(bleuart.available()){
    uint8_t b=(uint8_t)bleuart.read();
    switch(rx.st){
      case 0: if(b==SOF) rx.st=1; break;
      case 1: rx.type=b; rx.st=2; break;
      case 2: rx.len=b; rx.idx=0; if(rx.len>sizeof(rx.buf)) rx_reset(); else rx.st=3; break;
      case 3: rx.buf[rx.idx++]=b; if(rx.idx>=rx.len){ handle_frame(rx.type,rx.len,rx.buf); rx_reset(); } break;
      default: rx_reset(); break;
    }
  }
}

static inline void adc_init(){ analogReadResolution(12); } 
static float readVBAT_V(){
  pinMode(PIN_VBAT_ENABLE, OUTPUT);
  digitalWrite(PIN_VBAT_ENABLE, LOW);       
  delayMicroseconds(50);
  uint32_t acc=0; for(int i=0;i<8;i++){ acc += analogRead(PIN_VBAT); }
  digitalWrite(PIN_VBAT_ENABLE, HIGH);      
  float adc = acc/8.0f;
  return 2.961f * 3.6f * (adc/4096.0f);    
}
static float vbat_to_percent(float v){
  const float V_MIN=3.30f, V_MAX=4.20f;
  float t=(v-V_MIN)/(V_MAX-V_MIN); if(t<0)t=0; if(t>1)t=1; return t*100.0f;
}
static float getClientBatteryPercent(){
  static float filt=0.0f;
  float p = vbat_to_percent(readVBAT_V());
  if(filt==0.0f) filt=p; filt = 0.85f*filt + 0.15f*p;
  return filt;
}
static bool isClientCharging(){ pinMode(PIN_CHG, INPUT_PULLUP); return digitalRead(PIN_CHG)==LOW; }

static void startAdv(){
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(bleuart);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32,244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

volatile bool isConnected=false;
static void connect_callback(uint16_t){ isConnected=true;  RGB(false,true,false); }
static void disconnect_callback(uint16_t, uint8_t){ isConnected=false; RGB(false,false,false); }

unsigned long lastTx=0, advBlinkT=0; bool advAlt=false;

void setup(){
  pinMode(POWER_BTN, INPUT_PULLUP);
  pwr.st = btn_down() ? PWR_BOOT_LOCK : PWR_IDLE;

  pinMode(LED_OUT,OUTPUT); digitalWrite(LED_OUT,HIGH);
  pinMode(LED_RED,OUTPUT); pinMode(LED_GREEN,OUTPUT); pinMode(LED_BLUE,OUTPUT);
  RGB(false,false,false);

  delay(1000);

  digitalWrite(LED_OUT, LOW);

  pinMode(PIN_VBAT_ENABLE, OUTPUT); digitalWrite(PIN_VBAT_ENABLE, HIGH);
  pinMode(PIN_HICHG, OUTPUT); digitalWrite(PIN_HICHG, LOW);
  pinMode(PIN_CHG, INPUT_PULLUP);
  adc_init();

  Bluefruit.autoConnLed(false);
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

  bledfu.begin();
  bledis.setManufacturer("XIAO nRF52840");
  bledis.setModel("LED-Client");
  bledis.begin();

  bleuart.begin();
  startAdv();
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
      if (!btn_down()){ enterSystemOff(); }
      break;
  }

  parse_rx();

  if(blinkMode){
    if(millis()-blinkTimer>=100){ blinkTimer=millis(); ledLevel=!ledLevel; digitalWrite(LED_OUT, ledLevel?HIGH:LOW); }
  }else if((long)(solidUntil - millis())>0){
    digitalWrite(LED_OUT,HIGH);
  }else{
    digitalWrite(LED_OUT,LOW);
  }

  if(!isConnected){
    if(millis()-advBlinkT>=300){ advBlinkT=millis(); advAlt=!advAlt; RGB(advAlt,false,!advAlt); }
  }

  if(millis()-lastTx>=1000){
    lastTx=millis();
    float pct = getClientBatteryPercent();
    uint8_t chg = isClientCharging() ? 1 : 0;
    uint8_t payload[5]; memcpy(payload, &pct, 4); payload[4]=chg;
    send_frame(T_CLIENT_STAT, payload, sizeof(payload));
  }
}
