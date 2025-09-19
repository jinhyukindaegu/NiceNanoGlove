/* TCA9548A_CH0_7_MPU6050_Collector_ALT_bitbang.ino
   - MCU  : nRF52840 (Adafruit nRF52 core)
   - USB  : Tools → USB Stack = TinyUSB (권장), CDC On Boot = Enabled
   - I2C  : ALT bus → SDA=P1.13, SCL=P1.15 (Wire 미사용, 비트뱅)
   - 기능 : TCA9548A(0x70~0x77) 자동 검색 → CH0~CH7 검사
           · 채널 선택 + 짧은 지연
           · MPU6050(0x68/0x69) WHO 확인 및 preWake
           · 14바이트 읽기 성공 시 활성 채널로 등록
           loop()에서 활성 채널들 라운드로빈으로 값 출력
*/

#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include "nrf_gpio.h"   // ★ 반드시 포함

// ===== ALT I2C 핀 =====
#define SDA_PIN  NRF_GPIO_PIN_MAP(1,13)   // P1.13
#define SCL_PIN  NRF_GPIO_PIN_MAP(1,15)   // P1.15

// ===== 타이밍(안정 우선) =====
static inline void i2c_delay(){ delayMicroseconds(12); }   // ≈40~50kHz
static const uint16_t CH_SETTLE_MS = 3;                    // 채널 전환 안정 지연
static bool waitSCL(uint32_t to_us=6000){
  uint32_t t0=micros();
  nrf_gpio_cfg_input(SCL_PIN, NRF_GPIO_PIN_PULLUP);
  while(!nrf_gpio_pin_read(SCL_PIN)){ if(micros()-t0>to_us) return false; }
  return true;
}

// ===== Open-drain 에뮬 =====
static inline void SDA_HI(){ nrf_gpio_cfg_input(SDA_PIN, NRF_GPIO_PIN_PULLUP); }
static inline void SDA_LO(){ nrf_gpio_cfg_output(SDA_PIN); nrf_gpio_pin_write(SDA_PIN, 0); }
static inline void SCL_HI(){ nrf_gpio_cfg_input(SCL_PIN, NRF_GPIO_PIN_PULLUP); }
static inline void SCL_LO(){ nrf_gpio_cfg_output(SCL_PIN); nrf_gpio_pin_write(SCL_PIN, 0); }
static inline int  SDA_RD(){ return nrf_gpio_pin_read(SDA_PIN); }

// ===== 기본 I2C 시퀀스 =====
static bool i2c_start(){ SDA_HI(); SCL_HI(); i2c_delay(); if(!waitSCL()) return false; SDA_LO(); i2c_delay(); SCL_LO(); i2c_delay(); return true; }
static bool i2c_stop(){  SDA_LO(); i2c_delay(); if(!waitSCL()) return false; i2c_delay(); SDA_HI(); i2c_delay(); return true; }
static bool i2c_writeBit(int b){ if(b) SDA_HI(); else SDA_LO(); i2c_delay(); if(!waitSCL()) return false; i2c_delay(); SCL_LO(); i2c_delay(); return true; }
static bool i2c_readBit(int &bit){ SDA_HI(); i2c_delay(); if(!waitSCL()) return false; bit=SDA_RD(); SCL_LO(); i2c_delay(); return true; }
static bool i2c_writeByte(uint8_t v, bool &ack){
  for(int i=7;i>=0;--i) if(!i2c_writeBit((v>>i)&1)) return false;
  SDA_HI(); i2c_delay(); if(!waitSCL()) return false;
  ack = (SDA_RD()==0); SCL_LO(); i2c_delay(); return true;
}
static bool i2c_readByte(uint8_t &v, bool ack_after){
  v=0; for(int i=7;i>=0;--i){ int b=1; if(!i2c_readBit(b)) return false; v|=(b<<i); }
  if(!i2c_writeBit(ack_after?0:1)) return false; return true;
}

// ===== 레지스터 R/W (RS/SS 모두 제공) =====
static bool i2c_write8(uint8_t addr, uint8_t reg, uint8_t val){
  bool ack;
  if(!i2c_start()) return false;
  if(!i2c_writeByte((addr<<1)|0x00, ack)||!ack){ i2c_stop(); return false; }
  if(!i2c_writeByte(reg, ack)         ||!ack){ i2c_stop(); return false; }
  if(!i2c_writeByte(val, ack)         ||!ack){ i2c_stop(); return false; }
  i2c_stop(); return true;
}
static bool i2c_read8_RS(uint8_t addr, uint8_t reg, uint8_t &val){
  bool ack;
  if(!i2c_start()) return false;
  if(!i2c_writeByte((addr<<1)|0x00, ack)||!ack){ i2c_stop(); return false; }
  if(!i2c_writeByte(reg, ack)         ||!ack){ i2c_stop(); return false; }
  if(!i2c_start()) return false;
  if(!i2c_writeByte((addr<<1)|0x01, ack)||!ack){ i2c_stop(); return false; }
  if(!i2c_readByte(val, false)) return false;
  i2c_stop(); return true;
}
static bool i2c_read8_SS(uint8_t addr, uint8_t reg, uint8_t &val){
  bool ack;
  if(!i2c_start()) return false;
  if(!i2c_writeByte((addr<<1)|0x00, ack)||!ack){ i2c_stop(); return false; }
  if(!i2c_writeByte(reg, ack)         ||!ack){ i2c_stop(); return false; }
  if(!i2c_stop()) return false;
  if(!i2c_start()) return false;
  if(!i2c_writeByte((addr<<1)|0x01, ack)||!ack){ i2c_stop(); return false; }
  if(!i2c_readByte(val, false)) return false;
  i2c_stop(); return true;
}
static bool i2c_readN_RS(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n){
  bool ack;
  if(!i2c_start()) return false;
  if(!i2c_writeByte((addr<<1)|0x00, ack)||!ack){ i2c_stop(); return false; }
  if(!i2c_writeByte(reg, ack)         ||!ack){ i2c_stop(); return false; }
  if(!i2c_start()) return false;
  if(!i2c_writeByte((addr<<1)|0x01, ack)||!ack){ i2c_stop(); return false; }
  for(uint8_t i=0;i<n;i++){ if(!i2c_readByte(buf[i], (i<n-1))) return false; }
  i2c_stop(); return true;
}
static bool i2c_readN_SS(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n){
  bool ack;
  if(!i2c_start()) return false;
  if(!i2c_writeByte((addr<<1)|0x00, ack)||!ack){ i2c_stop(); return false; }
  if(!i2c_writeByte(reg, ack)         ||!ack){ i2c_stop(); return false; }
  if(!i2c_stop()) return false;
  if(!i2c_start()) return false;
  if(!i2c_writeByte((addr<<1)|0x01, ack)||!ack){ i2c_stop(); return false; }
  for(uint8_t i=0;i<n;i++){ if(!i2c_readByte(buf[i], (i<n-1))) return false; }
  i2c_stop(); return true;
}

// ===== TCA9548A =====
static uint8_t g_tca = 0x00;
static uint8_t scanTCA(){
  bool ack;
  for(uint8_t a=0x70; a<=0x77; a++){
    if(!i2c_start()) continue;
    bool ok = i2c_writeByte((a<<1)|0x00, ack);
    i2c_stop();
    if(ok && ack) return a;
  }
  return 0x00;
}
static bool tcaSelect(uint8_t ch){ if(ch>7) return false; return i2c_write8(g_tca, 0x00, (uint8_t)(1<<ch)); }
static void tcaDisable(){ i2c_write8(g_tca, 0x00, 0x00); }

// ===== MPU6050 =====
#define MPU_68 0x68
#define MPU_69 0x69
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_INT_ENABLE    0x38
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

static void preWake(uint8_t a){
  i2c_write8(a, REG_PWR_MGMT_1, 0x00); delay(10);
  i2c_write8(a, REG_PWR_MGMT_1, 0x01); delay(10);
}
static bool readWHO(uint8_t a, uint8_t &who){
  if(i2c_read8_RS(a, REG_WHO_AM_I, who)) return true;
  if(i2c_read8_SS(a, REG_WHO_AM_I, who)) return true;
  return false;
}
static bool mpuInit_bb(uint8_t a){
  if(!i2c_write8(a, REG_PWR_MGMT_1, 0x01)) return false; delay(10);
  if(!i2c_write8(a, REG_CONFIG,       0x03)) return false; // ~44 Hz
  if(!i2c_write8(a, REG_SMPLRT_DIV,   0x04)) return false; // 200 Hz
  if(!i2c_write8(a, REG_ACCEL_CONFIG, 0x00)) return false; // ±2 g
  if(!i2c_write8(a, REG_GYRO_CONFIG,  0x00)) return false; // ±250 dps
  if(!i2c_write8(a, REG_INT_ENABLE,   0x00)) return false;
  return true;
}
static bool mpuRead14_bb(uint8_t a, uint8_t *buf){
  if(i2c_readN_RS(a, REG_ACCEL_XOUT_H, buf, 14)) return true;
  if(i2c_readN_SS(a, REG_ACCEL_XOUT_H, buf, 14)) return true;
  return false;
}

// ===== 활성 채널 관리 =====
struct ChanInfo { uint8_t ch; uint8_t addr; };
ChanInfo g_list[8];  // 최대 8채널
uint8_t  g_count = 0;
uint8_t  g_idx   = 0;

static void waitSerial(uint32_t ms=2000){
  Serial.begin(115200);
  uint32_t t0=millis(); while(!Serial && (millis()-t0<ms)) delay(10);
}

void setup(){
  SDA_HI(); SCL_HI();
  waitSerial(2000);
  Serial.println(F("\n== TCA CH0~CH7 scan & stream (ALT: SDA=P1.13, SCL=P1.15) =="));

  g_tca = scanTCA();
  if(!g_tca){ Serial.println(F("TCA9548A not found (0x70~0x77 NO-ACK).")); return; }
  Serial.print(F("TCA9548A @0x")); Serial.println(g_tca, HEX);

  // 채널 스캔 → 활성 채널 등록
  g_count = 0;
  for(uint8_t ch=0; ch<8; ch++){
    if(!tcaSelect(ch)){ tcaDisable(); continue; }
    delay(CH_SETTLE_MS);

    // 0x68 → 0x69 순으로 WHO 검사 + preWake 후 재확인
    uint8_t addr = 0, who=0xFF; bool ok=false;
    if(readWHO(MPU_68, who) && who==0x68){ addr=MPU_68; ok=true; }
    if(!ok){ preWake(MPU_68); if(readWHO(MPU_68, who) && who==0x68){ addr=MPU_68; ok=true; } }
    if(!ok){
      if(readWHO(MPU_69, who) && who==0x68){ addr=MPU_69; ok=true; }
      if(!ok){ preWake(MPU_69); if(readWHO(MPU_69, who) && who==0x68){ addr=MPU_69; ok=true; } }
    }
    // WHO가 0x68이 아니어도, 14B 읽기 성공하면 활성으로 보자(클론/변종 대비)
    if(!ok){
      uint8_t tmp[14];
      if(mpuRead14_bb(MPU_68, tmp)){ addr=MPU_68; ok=true; }
      else if(mpuRead14_bb(MPU_69, tmp)){ addr=MPU_69; ok=true; }
    }

    if(ok && addr){
      if(mpuInit_bb(addr)){
        g_list[g_count++] = { ch, addr };
        Serial.print(F("CH")); Serial.print(ch);
        Serial.print(F(" → ACTIVE @0x")); Serial.println(addr, HEX);
      } else {
        Serial.print(F("CH")); Serial.print(ch); Serial.println(F(" → init FAIL"));
      }
    } else {
      Serial.print(F("CH")); Serial.print(ch); Serial.println(F(" → no sensor"));
    }

    tcaDisable();
    delay(4);
  }

  Serial.print(F("Active channels: ")); Serial.println(g_count);
  if(g_count==0) Serial.println(F("No active channels found."));
}

void loop(){
  if(!g_tca || g_count==0){ delay(250); return; }

  // 라운드로빈으로 한 채널씩 읽어 출력
  ChanInfo ci = g_list[g_idx];
  g_idx = (g_idx + 1) % g_count;

  if(!tcaSelect(ci.ch)){ tcaDisable(); delay(10); return; }
  delayMicroseconds(400);

  uint8_t buf[14];
  if(mpuRead14_bb(ci.addr, buf)){
    int16_t ax=(buf[0]<<8)|buf[1];
    int16_t ay=(buf[2]<<8)|buf[3];
    int16_t az=(buf[4]<<8)|buf[5];
    int16_t gx=(buf[8]<<8)|buf[9];
    int16_t gy=(buf[10]<<8)|buf[11];
    int16_t gz=(buf[12]<<8)|buf[13];

    const float ACC=16384.0f, GYR=131.0f; // ±2g, ±250 dps
    Serial.print(F("CH")); Serial.print(ci.ch); Serial.print(F(" | ACC[g] "));
    Serial.print(ax/ACC,3); Serial.print(' ');
    Serial.print(ay/ACC,3); Serial.print(' ');
    Serial.print(az/ACC,3); Serial.print(F(" | GYR[dps] "));
    Serial.print(gx/GYR,2); Serial.print(' ');
    Serial.print(gy/GYR,2); Serial.print(' ');
    Serial.println(gz/GYR,2);
  } else {
    Serial.print(F("CH")); Serial.print(ci.ch); Serial.println(F(" read failed"));
  }

  tcaDisable();
  delay(20); // 채널 수에 맞춰 총 주기가 결정됨
}
