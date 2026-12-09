#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <INA226.h>
#include <LovyanGFX.hpp>
#include <esp_task_wdt.h>

// ================= НАСТРОЙКИ ПИНОВ =================
#define PIN_RELAY_CHG   1
#define PIN_RELAY_DIS   2

// Инвертированное управление реле (inverted: true)
#define RELAY_ON        LOW
#define RELAY_OFF       HIGH

// Шина I2C #1 (Wire1) для INA226
#define INA_SDA         7
#define INA_SCL         15

// Шина I2C #0 (LovyanGFX) для тачскрина FT6336U (0x38)
#define CTP_SDA         18
#define CTP_SCL         3
#define CTP_RST         8
#define CTP_INT         17

// UART #2 для Sinilink XY6530S через MAX13487 (GPIO 41 / 42)
#define PSU_TX_PIN      41
#define PSU_RX_PIN      42

// Дисплей ST7796 (480x320)
#define LCD_CS          14
#define LCD_RST         13
#define LCD_DC          12
#define LCD_MOSI        11
#define LCD_SCK         10
#define LCD_MISO        9

// ================= КОНФИГУРАЦИЯ LOVYANGFX =================
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7796  _panel_instance;
  lgfx::Bus_SPI       _bus_instance;
  lgfx::Touch_FT5x06  _touch_instance;

public:
  LGFX(void) {
    {
      auto cfg = _bus_instance.config();
      cfg.spi_host = SPI2_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read  = 16000000;
      cfg.spi_3wire  = false;
      cfg.use_lock   = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = LCD_SCK;
      cfg.pin_mosi = LCD_MOSI;
      cfg.pin_miso = LCD_MISO;
      cfg.pin_dc   = LCD_DC;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }
    {
      auto cfg = _panel_instance.config();
      cfg.pin_cs           = LCD_CS;
      cfg.pin_rst          = LCD_RST;
      cfg.pin_busy         = -1;
      cfg.panel_width      = 320;
      cfg.panel_height     = 480;
      cfg.offset_x         = 0;
      cfg.offset_y         = 0;
      cfg.offset_rotation  = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits  = 1;
      cfg.readable         = true;
      cfg.invert           = true;
      cfg.rgb_order        = false;
      cfg.dlen_16bit       = false;
      cfg.bus_shared       = false;
      _panel_instance.config(cfg);
    }
    {
      auto cfg = _touch_instance.config();
      cfg.x_min      = 0;
      cfg.x_max      = 319;
      cfg.y_min      = 0;
      cfg.y_max      = 479;
      cfg.pin_int    = CTP_INT;
      cfg.pin_rst    = CTP_RST;
      cfg.bus_shared = false;
      cfg.offset_rotation = 0;
      cfg.i2c_port   = 0;
      cfg.i2c_addr   = 0x38;
      cfg.pin_sda    = CTP_SDA;
      cfg.pin_scl    = CTP_SCL;
      cfg.freq       = 400000;
      _touch_instance.config(cfg);
      _panel_instance.setTouch(&_touch_instance);
    }
    setPanel(&_panel_instance);
  }
};

LGFX lcd;
INA226 INA(0x40, &Wire1);
Preferences prefs;

// ================= КАЛИБРОВКА И ПАРАМЕТРЫ =================
const uint32_t BAUD_LIST[5] = {9600, 19200, 38400, 57600, 115200};

struct Settings {
  float shunt_mOhm = 1.500f;   // Шунт 50А / 75мВ = 1.5 мОм
  float v_cal      = 1.000f;   // Коррекция напряжения
  float wire_mOhm  = 2.000f;   // Сопротивление проводов и контактов (мОм)
  float v_max_chg  = 2.70f;    // Напряжение отсечки заряда тестером (В)
  float i_stop_chg = 0.10f;    // Ток отсечки заряда в режиме CV (А)
  float v_win_hi   = 2.50f;    // Верхняя граница окна замера емкости (В)
  float v_win_lo   = 1.00f;    // Нижняя граница окна замера емкости (В)

  // Параметры Sinilink XY6530S (Modbus RTU)
  float psu_v_set  = 2.85f;    // Потолок напряжения БП (В)
  float psu_i_set  = 20.00f;   // Начальный ток заряда (ступень 1 до 2.0В)
  uint8_t psu_id   = 1;        // Modbus Slave ID
  uint8_t baud_idx = 4;        // Индекс в BAUD_LIST (4 = 115200)
} cfg;

// ================= АРХИВ ИЗМЕРЕНИЙ (10 ЗАПИСЕЙ ВО FLASH) =================
#define MAX_ARCHIVE 10
struct ArchiveEntry {
  uint32_t id;
  char modeCode[5]; // CHG, DIS, ANL, ESR
  float cap_chg;
  float cap_dis;
  float esr;
  float eff;
  uint16_t duration;
};

ArchiveEntry archiveList[MAX_ARCHIVE];
int archiveCount = 0;
uint32_t nextRecordId = 1;

// ================= СОСТОЯНИЯ И ДАННЫЕ =================
enum Mode { MODE_IDLE, MODE_CHARGE, MODE_DISCHARGE, MODE_ANALYZE, MODE_IR_ONLY };
enum AnalyzeStage { STAGE_NONE, STAGE_CHG, STAGE_REST, STAGE_DIS };

Mode currentMode = MODE_IDLE;
AnalyzeStage analyzeStage = STAGE_NONE;
int activeTab = 0; // 0 = TEST, 1 = SETUP, 2 = PSU, 3 = REPORT, 4 = ARCH

bool inaFound = false;
bool relayFault = false;
String statusMsg = "READY";

// Статус и данные Sinilink XY6530S
bool psuOnline = false;
bool psuOutputOn = false;
float psu_out_v = 0.0f;
float psu_out_i = 0.0f;
int currentChargeStep = 0; // 1=(<2.0В: 20А), 2=(2.0..2.4В: 10А), 3=(2.4..2.45В: 5А), 4=(>2.45В: 2А)

// Живые измерения INA226
float v_raw = 0, v_real = 0, current_A = 0;
float esr_mOhm = 0, v_leak_drop = 0, v_rest_start = 0;

// Счетчики ЗАРЯДА в окне
float cap_chg_F = 0, energy_chg_mWh = 0;
bool chgWinActive = false;
double chg_As = 0, chg_Ws = 0;
float v_chg_win_start = 0;

// Счетчики РАЗРЯДА в окне + удержание 10 сек
float cap_dis_F = 0, energy_dis_mWh = 0, energy_dis_J = 0;
bool disWinActive = false;
bool disWinCompleted = false;
bool disHoldActive = false;
unsigned long disHoldStartMs = 0;
double dis_As = 0, dis_Ws = 0;
float v_dis_win_start = 0;

// Замер ESR для механических реле
float v_before_relay = 0;
bool esrStepPending = false;
unsigned long relaySwitchMs = 0;

// Таймеры и фильтры помех
unsigned long lastSampleMs = 0;
unsigned long testStartMs = 0;
unsigned long testDurationSec = 0;
unsigned long restStartMs = 0;
int lowCurrentTicks = 0;
int highVoltTicks = 0;

// График напряжения (220 точек)
#define GRAPH_POINTS 220
float graphData[GRAPH_POINTS];
int graphCount = 0;
unsigned long lastGraphMs = 0;

int selectedSetupParam = 0;
int selectedPsuParam = 0;

// ================= РАБОТА С АРХИВОМ =================
void loadArchive() {
  prefs.begin("cap_arch", true);
  archiveCount = prefs.getInt("cnt", 0);
  nextRecordId = prefs.getUInt("nxt", 1);
  if (archiveCount > MAX_ARCHIVE) archiveCount = MAX_ARCHIVE;
  if (archiveCount > 0) {
    prefs.getBytes("data", archiveList, sizeof(ArchiveEntry) * archiveCount);
  }
  prefs.end();
}

void saveArchive() {
  prefs.begin("cap_arch", false);
  prefs.putInt("cnt", archiveCount);
  prefs.putUInt("nxt", nextRecordId);
  if (archiveCount > 0) {
    prefs.putBytes("data", archiveList, sizeof(ArchiveEntry) * archiveCount);
  }
  prefs.end();
}

void addArchiveRecord(const char* mCode) {
  int limit = min(archiveCount, MAX_ARCHIVE - 1);
  for (int i = limit; i > 0; i--) {
    archiveList[i] = archiveList[i - 1];
  }
  if (archiveCount < MAX_ARCHIVE) archiveCount++;

  archiveList[0].id = nextRecordId++;
  strncpy(archiveList[0].modeCode, mCode, 4);
  archiveList[0].modeCode[4] = '\0';
  archiveList[0].cap_chg = cap_chg_F;
  archiveList[0].cap_dis = cap_dis_F;
  archiveList[0].esr = esr_mOhm;
  archiveList[0].eff = (energy_chg_mWh > 0.01f && energy_dis_mWh > 0.01f) ? (energy_dis_mWh / energy_chg_mWh) * 100.0f : 0.0f;
  archiveList[0].duration = (uint16_t)testDurationSec;

  saveArchive();
}

void clearArchive() {
  archiveCount = 0;
  nextRecordId = 1;
  saveArchive();
}

// ================= MODBUS RTU ДЛЯ SINILINK XY6530S =================
uint16_t modbusCRC(const uint8_t* buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t pos = 0; pos < len; pos++) {
    crc ^= (uint16_t)buf[pos];
    for (int i = 8; i != 0; i--) {
      if ((crc & 0x0001) != 0) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

bool modbusWriteReg(uint16_t reg, uint16_t val) {
  for (int attempt = 0; attempt < 3; attempt++) {
    while (Serial2.available()) Serial2.read();
    uint8_t frame[8];
    frame[0] = cfg.psu_id;
    frame[1] = 0x06;
    frame[2] = (reg >> 8) & 0xFF;
    frame[3] = reg & 0xFF;
    frame[4] = (val >> 8) & 0xFF;
    frame[5] = val & 0xFF;
    uint16_t crc = modbusCRC(frame, 6);
    frame[6] = crc & 0xFF;
    frame[7] = (crc >> 8) & 0xFF;

    Serial2.write(frame, 8);
    Serial2.flush();

    uint8_t resp[8];
    size_t rlen = Serial2.readBytes(resp, 8);
    if (rlen == 8 && resp[0] == cfg.psu_id && resp[1] == 0x06) {
      uint16_t rcrc = modbusCRC(resp, 6);
      if ((resp[6] == (rcrc & 0xFF)) && (resp[7] == ((rcrc >> 8) & 0xFF))) {
        psuOnline = true;
        return true;
      }
    }
    delay(15);
  }
  psuOnline = false;
  return false;
}

bool modbusReadRegs(uint16_t startReg, uint16_t count, uint16_t* outRegs) {
  while (Serial2.available()) Serial2.read();
  uint8_t frame[8];
  frame[0] = cfg.psu_id;
  frame[1] = 0x03;
  frame[2] = (startReg >> 8) & 0xFF;
  frame[3] = startReg & 0xFF;
  frame[4] = (count >> 8) & 0xFF;
  frame[5] = count & 0xFF;
  uint16_t crc = modbusCRC(frame, 6);
  frame[6] = crc & 0xFF;
  frame[7] = (crc >> 8) & 0xFF;

  Serial2.write(frame, 8);
  Serial2.flush();

  size_t expected = 5 + count * 2;
  uint8_t resp[64];
  size_t rlen = Serial2.readBytes(resp, expected);
  if (rlen == expected && resp[0] == cfg.psu_id && resp[1] == 0x03) {
    uint16_t rcrc = modbusCRC(resp, expected - 2);
    if ((resp[expected - 2] == (rcrc & 0xFF)) && (resp[expected - 1] == ((rcrc >> 8) & 0xFF))) {
      for (uint16_t i = 0; i < count; i++) {
        outRegs[i] = ((uint16_t)resp[3 + i * 2] << 8) | resp[4 + i * 2];
      }
      psuOnline = true;
      return true;
    }
  }
  psuOnline = false;
  return false;
}

void setPsuCurrentLimit(float targetCurrentA) {
  float clamped = constrain(targetCurrentA, 0.05f, 30.0f);
  uint16_t i_raw_reg = (uint16_t)round(clamped * 100.0f);
  modbusWriteReg(0x0001, i_raw_reg);
}

void syncPsuSetpoints(float customCurrentA = -1.0f) {
  uint16_t v_raw_reg = (uint16_t)round(cfg.psu_v_set * 100.0f);
float i_use = (customCurrentA > 0.0f) ? customCurrentA : cfg.psu_i_set;
uint16_t i_raw_reg = (uint16_t)round(i_use * 100.0f);
modbusWriteReg(0x0000, v_raw_reg);
delay(15);
modbusWriteReg(0x0001, i_raw_reg);
}
void setPsuOutput(bool on) {
if (modbusWriteReg(0x0012, on ? 1 : 0)) {
psuOutputOn = on;
}
}
void pollPsuTelemetry() {
uint16_t regs[4];
if (modbusReadRegs(0x0000, 4, regs)) {
psu_out_v = regs[2] * 0.01f;
psu_out_i = regs[3] * 0.01f;
}
uint16_t stateReg[1];
if (modbusReadRegs(0x0012, 1, stateReg)) {
psuOutputOn = (stateReg[0] == 1);
}
}
void initModbusUART() {
Serial2.begin(BAUD_LIST[cfg.baud_idx], SERIAL_8N1, PSU_RX_PIN, PSU_TX_PIN);
Serial2.setTimeout(60);
}
// ================= НАСТРОЙКИ ВО FLASH =================
void loadSettings() {
prefs.begin("cap_tester", true);
cfg.shunt_mOhm = prefs.getFloat("shunt", 1.500f);
cfg.v_cal      = prefs.getFloat("vcal", 1.000f);
cfg.wire_mOhm  = prefs.getFloat("wire", 2.000f);
cfg.v_max_chg  = prefs.getFloat("vmax", 2.70f);
cfg.i_stop_chg = prefs.getFloat("istop", 0.10f);
cfg.v_win_hi   = prefs.getFloat("whi", 2.50f);
cfg.v_win_lo   = prefs.getFloat("wlo", 1.00f);
cfg.psu_v_set  = prefs.getFloat("psuv", 2.85f);
cfg.psu_i_set  = prefs.getFloat("psui", 20.00f);
cfg.psu_id     = prefs.getUChar("psuid", 1);
cfg.baud_idx   = prefs.getUChar("psubaud", 4);
if (cfg.baud_idx > 4) cfg.baud_idx = 4;
prefs.end();
}
void saveSettings() {
prefs.begin("cap_tester", false);
prefs.putFloat("shunt", cfg.shunt_mOhm);
prefs.putFloat("vcal", cfg.v_cal);
prefs.putFloat("wire", cfg.wire_mOhm);
prefs.putFloat("vmax", cfg.v_max_chg);
prefs.putFloat("istop", cfg.i_stop_chg);
prefs.putFloat("whi", cfg.v_win_hi);
prefs.putFloat("wlo", cfg.v_win_lo);
prefs.putFloat("psuv", cfg.psu_v_set);
prefs.putFloat("psui", cfg.psu_i_set);
prefs.putUChar("psuid", cfg.psu_id);
prefs.putUChar("psubaud", cfg.baud_idx);
prefs.end();
if (inaFound) {
INA.setMaxCurrentShunt(50.0, cfg.shunt_mOhm / 1000.0f);
}
initModbusUART();
}
void setRelays(bool chg, bool dis) {
if (chg && dis) { chg = false; dis = false; }
digitalWrite(PIN_RELAY_CHG, chg ? RELAY_ON : RELAY_OFF);
digitalWrite(PIN_RELAY_DIS, dis ? RELAY_ON : RELAY_OFF);
}
void stopAll(bool showReport = false, const char* archiveCode = nullptr) {
if (digitalRead(PIN_RELAY_CHG) == RELAY_ON) {
setPsuOutput(false);
delay(120);
}
setRelays(false, false);
if (currentMode != MODE_IDLE) {
testDurationSec = (millis() - testStartMs) / 1000;
}
if (archiveCode != nullptr) {
addArchiveRecord(archiveCode);
}
currentMode = MODE_IDLE;
analyzeStage = STAGE_NONE;
currentChargeStep = 0;
chgWinActive = false;
disWinActive = false;
disWinCompleted = false;
disHoldActive = false;
esrStepPending = false;
if (showReport) {
activeTab = 3;
}
}
float readVoltage() {
if (!inaFound) return 0.0f;
float v = INA.getBusVoltage() * cfg.v_cal;
if (isnan(v) || v < -0.5f || v > 40.0f) return v_raw;
return v;
}
float readCurrent() {
if (!inaFound) return 0.0f;
float shunt_V = INA.getShuntVoltage();
float curr = shunt_V / (cfg.shunt_mOhm / 1000.0f);
if (isnan(curr) || fabs(curr) > 65.0f) return current_A;
return (fabs(curr) < 0.015f) ? 0.0f : curr;
}
void measureMechanicalRelayESR() {
if (!inaFound) { statusMsg = "NO INA226"; return; }
bool wasChg = (digitalRead(PIN_RELAY_CHG) == RELAY_ON);
bool wasDis = (digitalRead(PIN_RELAY_DIS) == RELAY_ON);
setRelays(false, false);
delay(150);
float sum_esr = 0;
int valid_samples = 0;
for (int k = 0; k < 3; k++) {
esp_task_wdt_reset();
float v0 = readVoltage();
setRelays(false, true);
delay(150);
float v1 = readVoltage();
float i1 = fabs(readCurrent());
setRelays(false, false);
delay(150);
if (i1 > 0.05f && v0 > v1) {
float r_tot_mOhm = ((v0 - v1) / i1) * 1000.0f;
sum_esr += max(0.0f, r_tot_mOhm - cfg.wire_mOhm);
valid_samples++;
}
}
setRelays(wasChg, wasDis);
if (valid_samples > 0) {
esr_mOhm = sum_esr / valid_samples;
}
}
void pushGraphPoint(float v) {
if (graphCount < GRAPH_POINTS) {
graphData[graphCount++] = v;
} else {
for (int i = 1; i < GRAPH_POINTS; i++) graphData[i - 1] = graphData[i];
graphData[GRAPH_POINTS - 1] = v;
}
}
int getTargetChargeStep(float v) {
if (v >= 2.45f) return 4; // > 2.45 В -> 2.0 А
if (v >= 2.40f) return 3; // 2.40 .. 2.45 В -> 5.0 А
if (v >= 2.00f) return 2; // 2.00 .. 2.40 В -> 10.0 А
return 1;                 // < 2.00 В -> Полный ток (cfg.psu_i_set, например 20.0 А)
}
float getStepCurrentA(int step) {
switch (step) {
case 1: return cfg.psu_i_set;
case 2: return min(cfg.psu_i_set, 10.0f);
case 3: return min(cfg.psu_i_set, 5.0f);
case 4: return min(cfg.psu_i_set, 2.0f);
default: return cfg.psu_i_set;
}
}
void beginChargeWithPsu(float startV) {
int initStep = getTargetChargeStep(startV);
float initCurr = getStepCurrentA(initStep);
setPsuOutput(false);
syncPsuSetpoints(initCurr);
setRelays(true, false);
delay(100);
v_before_relay = readVoltage();
setPsuOutput(true);
currentChargeStep = initStep;
esrStepPending = true;
relaySwitchMs = millis();
}
void startMode(Mode m) {
stopAll(false, nullptr);
if (!inaFound) { statusMsg = "NO INA226!"; return; }
delay(250);
if (fabs(readCurrent()) > 0.05f) {
relayFault = true;
statusMsg = "RELAY STUCK FAULT!";
return;
}
relayFault = false;
float v_check = readVoltage();
if ((m == MODE_DISCHARGE || m == MODE_IR_ONLY) && v_check < 0.15f) {
statusMsg = "NO CAP DETECTED!";
return;
}
esr_mOhm = 0; v_leak_drop = 0;
graphCount = 0;
lowCurrentTicks = 0;
highVoltTicks = 0;
testStartMs = millis();
lastSampleMs = millis();
lastGraphMs = 0;
if (m == MODE_IR_ONLY) {
statusMsg = "MEASURING ESR...";
measureMechanicalRelayESR();
statusMsg = "ESR DONE";
testDurationSec = 1;
addArchiveRecord("ESR");
activeTab = 3;
} else if (m == MODE_CHARGE) {
cap_chg_F = 0; energy_chg_mWh = 0; chg_As = 0; chg_Ws = 0; chgWinActive = false;
currentMode = MODE_CHARGE;
beginChargeWithPsu(v_check);
statusMsg = "CHG STEP " + String(currentChargeStep);
} else if (m == MODE_DISCHARGE) {
cap_dis_F = 0; energy_dis_mWh = 0; energy_dis_J = 0; dis_As = 0; dis_Ws = 0;
disWinActive = false; disWinCompleted = false; disHoldActive = false;
v_before_relay = v_check;
esrStepPending = true;
relaySwitchMs = millis();
currentMode = MODE_DISCHARGE;
statusMsg = "DISCHARGING...";
setRelays(false, true);
} else if (m == MODE_ANALYZE) {
cap_chg_F = 0; energy_chg_mWh = 0; chg_As = 0; chg_Ws = 0; chgWinActive = false;
cap_dis_F = 0; energy_dis_mWh = 0; energy_dis_J = 0; dis_As = 0; dis_Ws = 0;
disWinActive = false; disWinCompleted = false; disHoldActive = false;
currentMode = MODE_ANALYZE;
analyzeStage = STAGE_CHG;
beginChargeWithPsu(v_check);
statusMsg = "ANL 1.CHG S" + String(currentChargeStep);
}
}
// ================= ОТРИСОВКА ИНТЕРФЕЙСА =================
void drawButton(int x, int y, int w, int h, const char* label, uint16_t color, uint16_t textColor = TFT_WHITE) {
lcd.fillRoundRect(x, y, w, h, 5, color);
lcd.drawRoundRect(x, y, w, h, 5, TFT_WHITE);
lcd.setTextColor(textColor, color);
lcd.setTextDatum(MC_DATUM);
lcd.setFont(&fonts::FreeSansBold9pt7b);
lcd.drawString(label, x + w / 2, y + h / 2);
}
void drawGraphBox() {
int gx = 245, gy = 48, gw = 230, gh = 135;
lcd.fillRect(gx, gy, gw, gh, 0x0841);
lcd.drawRect(gx, gy, gw, gh, TFT_DARKGREY);
float maxV = max(3.0f, cfg.v_max_chg + 0.2f);
int y_hi = gy + gh - (int)((cfg.v_win_hi / maxV) * (gh - 6)) - 3;
int y_lo = gy + gh - (int)((cfg.v_win_lo / maxV) * (gh - 6)) - 3;
if (y_hi > gy && y_hi < gy + gh) lcd.drawFastHLine(gx + 1, y_hi, gw - 2, 0x03E0);
if (y_lo > gy && y_lo < gy + gh) lcd.drawFastHLine(gx + 1, y_lo, gw - 2, 0x8000);
if (graphCount > 1) {
for (int i = 1; i < graphCount; i++) {
int x0 = gx + 4 + ((i - 1) * (gw - 8)) / GRAPH_POINTS;
int x1 = gx + 4 + (i * (gw - 8)) / GRAPH_POINTS;
int y0 = gy + gh - 3 - (int)(constrain(graphData[i - 1] / maxV, 0.0f, 1.0f) * (gh - 6));
int y1 = gy + gh - 3 - (int)(constrain(graphData[i] / maxV, 0.0f, 1.0f) * (gh - 6));
lcd.drawLine(x0, y0, x1, y1, TFT_YELLOW);
}
}
}
void drawUI() {
lcd.fillScreen(TFT_BLACK);
drawButton(4,   5, 88, 34, "TEST",   activeTab == 0 ? TFT_BLUE : TFT_DARKGREY);
drawButton(98,  5, 88, 34, "SETUP",  activeTab == 1 ? TFT_BLUE : TFT_DARKGREY);
drawButton(192, 5, 88, 34, "PSU",    activeTab == 2 ? TFT_BLUE : TFT_DARKGREY);
drawButton(286, 5, 92, 34, "REPORT", activeTab == 3 ? TFT_BLUE : TFT_DARKGREY);
drawButton(384, 5, 92, 34, "ARCH",   activeTab == 4 ? TFT_BLUE : TFT_DARKGREY);
if (activeTab == 0) {
lcd.drawRect(5, 48, 230, 135, TFT_DARKGREY);
drawGraphBox();
drawButton(5,   192, 110, 50, "CHARGE",  currentMode == MODE_CHARGE ? TFT_GREEN : 0x03E0);
drawButton(125, 192, 110, 50, "DISCH",   currentMode == MODE_DISCHARGE ? TFT_ORANGE : 0x8200);
drawButton(245, 192, 110, 50, "ANALYZE", currentMode == MODE_ANALYZE ? TFT_CYAN : 0x0410, TFT_BLACK);
drawButton(365, 192, 110, 50, "IR TEST", 0x4208);
drawButton(5,   250, 470, 62, "STOP / RESET", TFT_RED);
}
else if (activeTab == 1) {
const char* names[7] = {
"1. Shunt (mOhm):",
"2. Volt Calib:",
"3. Wire R (mOhm):",
"4. Max Charge (V):",
"5. Stop Curr (A):",
"6. Cap Start (V):",
"7. Cap End (V):"
};
float vals[7] = {cfg.shunt_mOhm, cfg.v_cal, cfg.wire_mOhm, cfg.v_max_chg, cfg.i_stop_chg, cfg.v_win_hi, cfg.v_win_lo};
lcd.setFont(&fonts::FreeSans9pt7b);
lcd.setTextDatum(ML_DATUM);
for (int i = 0; i < 7; i++) {
int y = 55 + i * 33;
uint16_t bg = (selectedSetupParam == i) ? 0x001F : TFT_BLACK;
lcd.fillRect(5, y - 14, 305, 30, bg);
lcd.setTextColor(TFT_WHITE, bg);
lcd.drawString(names[i], 10, y);
char buf[20];
snprintf(buf, sizeof(buf), "%.3f", vals[i]);
lcd.drawString(buf, 205, y);
}
drawButton(320, 48,  70, 45, "-0.1", TFT_DARKGREY);
drawButton(400, 48,  75, 45, "+0.1", TFT_DARKGREY);
drawButton(320, 102, 70, 45, "-0.01", TFT_DARKGREY);
drawButton(400, 102, 75, 45, "+0.01", TFT_DARKGREY);
drawButton(320, 156, 70, 45, "-0.001", TFT_DARKGREY);
drawButton(400, 156, 75, 45, "+0.001", TFT_DARKGREY);
drawButton(320, 215, 155, 92, "SAVE TO FLASH", TFT_DARKGREEN);
}
else if (activeTab == 2) {
lcd.drawRect(5, 48, 305, 48, TFT_DARKGREY);
const char* pNames[4] = {
"1. PSU V-Set (V):",
"2. PSU Max I (A):",
"3. Modbus ID:",
"4. Baud Rate:"
};
lcd.setFont(&fonts::FreeSans9pt7b);
lcd.setTextDatum(ML_DATUM);
for (int i = 0; i < 4; i++) {
int y = 118 + i * 36;
uint16_t bg = (selectedPsuParam == i) ? 0x001F : TFT_BLACK;
lcd.fillRect(5, y - 15, 305, 32, bg);
lcd.setTextColor(TFT_WHITE, bg);
lcd.drawString(pNames[i], 10, y);
char buf[24];
if (i == 0) snprintf(buf, sizeof(buf), "%.2f V", cfg.psu_v_set);
else if (i == 1) snprintf(buf, sizeof(buf), "%.2f A", cfg.psu_i_set);
else if (i == 2) snprintf(buf, sizeof(buf), "%d", cfg.psu_id);
else snprintf(buf, sizeof(buf), "%lu", BAUD_LIST[cfg.baud_idx]);
lcd.drawString(buf, 195, y);
}
drawButton(320, 48,  70, 48, "-1.0", TFT_DARKGREY);
drawButton(400, 48,  75, 48, "+1.0", TFT_DARKGREY);
drawButton(320, 104, 70, 48, "-0.1", TFT_DARKGREY);
drawButton(400, 104, 75, 48, "+0.1", TFT_DARKGREY);
drawButton(320, 160, 70, 48, "-0.01", TFT_DARKGREY);
drawButton(400, 160, 75, 48, "+0.01", TFT_DARKGREY);
drawButton(5,   252, 225, 60, psuOutputOn ? "PSU OUT: ON" : "PSU OUT: OFF", psuOutputOn ? TFT_GREEN : 0x8000);
drawButton(240, 252, 235, 60, "SAVE & SEND TO PSU", TFT_DARKGREEN);
}
else if (activeTab == 3) {
lcd.drawRect(5, 48, 470, 195, TFT_CYAN);
lcd.setTextDatum(TL_DATUM);
lcd.setFont(&fonts::FreeSansBold12pt7b);
lcd.setTextColor(TFT_CYAN, TFT_BLACK);
lcd.drawString("SUMMARY REPORT & EFFICIENCY", 18, 54);
char buf[68];
lcd.setTextColor(TFT_GREEN, TFT_BLACK);
snprintf(buf, sizeof(buf), "C_chg: %.1f F   |   C_dis: %.1f F", cap_chg_F, cap_dis_F);
lcd.drawString(buf, 18, 86);
lcd.setTextColor(TFT_ORANGE, TFT_BLACK);
snprintf(buf, sizeof(buf), "DC-ESR: %.2f mOhm", esr_mOhm);
lcd.drawString(buf, 18, 118);
float eff = (energy_chg_mWh > 0.01f && energy_dis_mWh > 0.01f) ? (energy_dis_mWh / energy_chg_mWh) * 100.0f : 0.0f;
lcd.setTextColor(TFT_YELLOW, TFT_BLACK);
snprintf(buf, sizeof(buf), "EFF (KPD): %.1f %%", eff);
lcd.drawString(buf, 260, 118);
lcd.setFont(&fonts::FreeSans9pt7b);
lcd.setTextColor(TFT_WHITE, TFT_BLACK);
snprintf(buf, sizeof(buf), "E_chg: %.2f mWh  |  E_dis: %.2f mWh (%.1f J)", energy_chg_mWh, energy_dis_mWh, energy_dis_J);
lcd.drawString(buf, 18, 154);
snprintf(buf, sizeof(buf), "Window: %.2f <-> %.2f V   Time: %lu s", cfg.v_win_lo, cfg.v_win_hi, testDurationSec);
lcd.drawString(buf, 18, 182);
snprintf(buf, sizeof(buf), "Self-Disch (5s rest): %.3f V", v_leak_drop);
lcd.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
lcd.drawString(buf, 18, 210);
drawButton(5, 250, 470, 62, "BACK TO TESTER", TFT_BLUE);
}
else if (activeTab == 4) {
lcd.drawRect(5, 46, 470, 212, TFT_DARKGREY);
lcd.setTextDatum(TL_DATUM);
lcd.setFont(&fonts::FreeSans9pt7b);
lcd.setTextColor(TFT_CYAN, TFT_BLACK);
lcd.drawString("#  MODE   C_chg    C_dis    ESR    EFF   TIME", 12, 50);
lcd.drawFastHLine(6, 70, 468, TFT_DARKGREY);
if (archiveCount == 0) {
lcd.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
lcd.drawString("Archive is empty. Complete a test to log data.", 55, 140);
} else {
for (int i = 0; i < archiveCount && i < 9; i++) {
int y = 75 + i * 20;
char row[80];
snprintf(row, sizeof(row), "%-2lu %-4s %6.1fF  %6.1fF %5.1fmR %4.0f%%  %3us",
archiveList[i].id % 100,
archiveList[i].modeCode,
archiveList[i].cap_chg,
archiveList[i].cap_dis,
archiveList[i].esr,
archiveList[i].eff,
archiveList[i].duration);
lcd.setTextColor((i == 0) ? TFT_GREEN : TFT_WHITE, TFT_BLACK);
lcd.drawString(row, 12, y);
}
}
drawButton(5,   264, 225, 48, "CLEAR ARCHIVE", 0x8000);
drawButton(240, 264, 235, 48, "BACK TO TESTER", TFT_BLUE);
}
}
void updateLiveValues() {
char buf[56];
if (activeTab == 0) {
lcd.setTextDatum(TL_DATUM);
lcd.setFont(&fonts::FreeSansBold12pt7b);
lcd.setTextColor(TFT_YELLOW, TFT_BLACK);
snprintf(buf, sizeof(buf), "U: %.3f V  ", v_real);
lcd.drawString(buf, 12, 54);
lcd.setTextColor(TFT_CYAN, TFT_BLACK);
snprintf(buf, sizeof(buf), "I: %.2f A   ", current_A);
lcd.drawString(buf, 12, 82);
lcd.setFont(&fonts::FreeSans9pt7b);
lcd.setTextColor(TFT_GREEN, TFT_BLACK);
snprintf(buf, sizeof(buf), "Cch:%.1fF  Cds:%.1fF ", cap_chg_F, cap_dis_F);
lcd.drawString(buf, 12, 112);
lcd.setTextColor(TFT_ORANGE, TFT_BLACK);
snprintf(buf, sizeof(buf), "ESR: %.1fmR  E:%.1fmWh", esr_mOhm, (digitalRead(PIN_RELAY_CHG) == RELAY_ON) ? energy_chg_mWh : energy_dis_mWh);
lcd.drawString(buf, 12, 138);
lcd.setTextColor(relayFault ? TFT_RED : TFT_WHITE, TFT_BLACK);
snprintf(buf, sizeof(buf), "%s            ", statusMsg.c_str());
lcd.drawString(buf, 12, 162);
} else if (activeTab == 2) {
lcd.setTextDatum(ML_DATUM);
lcd.setFont(&fonts::FreeSans9pt7b);
lcd.setTextColor(psuOnline ? TFT_GREEN : TFT_RED, TFT_BLACK);
snprintf(buf, sizeof(buf), "XY6530S: %.2fV %.2fA [%s] ", psu_out_v, psu_out_i, psuOnline ? "OK" : "OFFLINE");
lcd.drawString(buf, 12, 72);
}
}
void adjustSetupParam(float delta) {
switch (selectedSetupParam) {
case 0: cfg.shunt_mOhm = max(0.01f, cfg.shunt_mOhm + delta); break;
case 1: cfg.v_cal      = max(0.50f, cfg.v_cal + delta); break;
case 2: cfg.wire_mOhm  = max(0.00f, cfg.wire_mOhm + delta); break;
case 3: cfg.v_max_chg  = max(0.50f, cfg.v_max_chg + delta); break;
case 4: cfg.i_stop_chg = max(0.01f, cfg.i_stop_chg + delta); break;
case 5: cfg.v_win_hi   = max(0.20f, cfg.v_win_hi + delta); break;
case 6: cfg.v_win_lo   = max(0.05f, cfg.v_win_lo + delta); break;
}
drawUI();
}
void adjustPsuParam(float delta) {
int dir = (delta > 0) ? 1 : -1;
switch (selectedPsuParam) {
case 0: cfg.psu_v_set = constrain(cfg.psu_v_set + delta, 0.0f, 65.0f); break;
case 1: cfg.psu_i_set = constrain(cfg.psu_i_set + delta, 0.0f, 30.0f); break;
case 2: cfg.psu_id    = constrain((int)cfg.psu_id + dir, 1, 247); break;
case 3: cfg.baud_idx  = constrain((int)cfg.baud_idx + dir, 0, 4); break;
}
drawUI();
}
void handleTouch() {
uint16_t x, y;
if (!lcd.getTouch(&x, &y)) return;
if (y < 42) {
int newTab = x / 96;
if (newTab > 4) newTab = 4;
if (activeTab != newTab) {
activeTab = newTab;
if (activeTab == 2) pollPsuTelemetry();
drawUI();
}
delay(200);
return;
}
if (activeTab == 0) {
if (y >= 192 && y <= 242) {
if (x < 120) startMode(MODE_CHARGE);
else if (x < 240) startMode(MODE_DISCHARGE);
else if (x < 360) startMode(MODE_ANALYZE);
else startMode(MODE_IR_ONLY);
drawUI();
} else if (y >= 250) {
stopAll(false, nullptr);
relayFault = false;
statusMsg = "STOPPED";
drawUI();
}
}
else if (activeTab == 1) {
if (x < 310 && y >= 42 && y <= 275) {
selectedSetupParam = (y - 42) / 33;
if (selectedSetupParam > 6) selectedSetupParam = 6;
drawUI();
} else if (x >= 320) {
if (y >= 48 && y <= 93)         adjustSetupParam(x < 395 ? -0.1f : 0.1f);
else if (y >= 102 && y <= 147) adjustSetupParam(x < 395 ? -0.01f : 0.01f);
else if (y >= 156 && y <= 201) adjustSetupParam(x < 395 ? -0.001f : 0.001f);
else if (y >= 215) {
saveSettings();
activeTab = 0;
drawUI();
}
}
}
else if (activeTab == 2) {
if (x < 310 && y >= 100 && y <= 245) {
selectedPsuParam = (y - 100) / 36;
if (selectedPsuParam > 3) selectedPsuParam = 3;
drawUI();
} else if (x >= 320 && y < 245) {
if (y >= 48 && y <= 96)         adjustPsuParam(x < 395 ? -1.0f : 1.0f);
else if (y >= 104 && y <= 152) adjustPsuParam(x < 395 ? -0.1f : 0.1f);
else if (y >= 160 && y <= 208) adjustPsuParam(x < 395 ? -0.01f : 0.01f);
} else if (y >= 252) {
if (x < 235) {
setPsuOutput(!psuOutputOn);
pollPsuTelemetry();
drawUI();
} else {
saveSettings();
syncPsuSetpoints();
pollPsuTelemetry();
drawUI();
}
}
}
else if (activeTab == 3) {
if (y >= 250) {
activeTab = 0;
drawUI();
}
}
else if (activeTab == 4) {
if (y >= 264) {
if (x < 235) {
clearArchive();
drawUI();
} else {
activeTab = 0;
drawUI();
}
}
}
delay(180);
}
void setup() {
Serial.begin(115200);
pinMode(PIN_RELAY_CHG, OUTPUT);
pinMode(PIN_RELAY_DIS, OUTPUT);
setRelays(false, false);
// Подключаем стандартный сторожевой таймер без сброса периферии ядра
esp_task_wdt_add(NULL);
loadSettings();
loadArchive();
initModbusUART();
pinMode(CTP_SDA, INPUT_PULLUP);
pinMode(CTP_SCL, INPUT_PULLUP);
lcd.init();
lcd.setRotation(1);
pinMode(INA_SDA, INPUT_PULLUP);
pinMode(INA_SCL, INPUT_PULLUP);
Wire1.begin(INA_SDA, INA_SCL, 400000);
Wire1.setTimeOut(30);
Wire1.beginTransmission(0x40);
if (Wire1.endTransmission() == 0) {
inaFound = true;
INA.begin();
INA.setMaxCurrentShunt(50.0, cfg.shunt_mOhm / 1000.0f);
statusMsg = "READY";
} else {
inaFound = false;
statusMsg = "NO INA226!";
}
pollPsuTelemetry();
drawUI();
}
void loop() {
esp_task_wdt_reset();
handleTouch();
unsigned long now = millis();
float dt = (now - lastSampleMs) / 1000.0f;
if (dt > 1.0f || dt < 0.0f) dt = 0.05f;
lastSampleMs = now;
v_raw = readVoltage();
current_A = readCurrent();
// Автоматический расчет ESR через 180 мс после включения нагрузки/заряда
if (esrStepPending && (now - relaySwitchMs >= 180)) {
esrStepPending = false;
float i_abs = fabs(current_A);
if (i_abs > 0.05f) {
float dv = fabs(v_raw - v_before_relay);
float r_tot_mOhm = (dv / i_abs) * 1000.0f;
esr_mOhm = max(0.0f, r_tot_mOhm - cfg.wire_mOhm);
}
}
// Компенсация падения на проводах с учетом знака тока
v_real = v_raw + current_A * (cfg.wire_mOhm / 1000.0f);
if (currentMode != MODE_IDLE && (now - lastGraphMs >= 500)) {
lastGraphMs = now;
pushGraphPoint(v_real);
if (activeTab == 0) drawGraphBox();
}
// ================= МНОГОСТУПЕНЧАТЫЙ ПРОЦЕСС ЗАРЯДА =================
if (digitalRead(PIN_RELAY_CHG) == RELAY_ON) {
float i_abs = fabs(current_A);
int neededStep = getTargetChargeStep(v_real);
if (neededStep > currentChargeStep) {
currentChargeStep = neededStep;
float nextI = getStepCurrentA(currentChargeStep);
setPsuCurrentLimit(nextI);
statusMsg = (currentMode == MODE_ANALYZE)
? ("ANL CHG S" + String(currentChargeStep) + " " + String((int)nextI) + "A")
: ("CHG S" + String(currentChargeStep) + " -> " + String((int)nextI) + "A");
}
if (!chgWinActive && v_real >= cfg.v_win_lo && v_real < cfg.v_win_hi) {
chgWinActive = true;
v_chg_win_start = v_real;
chg_As = 0;
chg_Ws = 0;
}
if (chgWinActive && v_real <= cfg.v_win_hi) {
chg_As += i_abs * dt;
chg_Ws += v_real * i_abs * dt;
float dV = v_real - v_chg_win_start;
if (dV > 0.02f) {
cap_chg_F = chg_As / dV;
energy_chg_mWh = chg_Ws / 3.6f;
}
}
bool chargeFinished = false;
if (v_real >= cfg.v_max_chg) {
highVoltTicks++;
if (highVoltTicks >= 5) chargeFinished = true;
} else {
highVoltTicks = 0;
}
if ((now - testStartMs > 5000) && (v_real >= cfg.v_max_chg - 0.15f) && i_abs <= cfg.i_stop_chg) {
lowCurrentTicks++;
if (lowCurrentTicks >= 50) chargeFinished = true;
} else {
lowCurrentTicks = 0;
}
if (chargeFinished) {
if (currentMode == MODE_CHARGE) {
statusMsg = "CHARGE DONE";
stopAll(true, "CHG");
drawUI();
} else if (currentMode == MODE_ANALYZE && analyzeStage == STAGE_CHG) {
setPsuOutput(false);
delay(120);
setRelays(false, false);
analyzeStage = STAGE_REST;
restStartMs = now;
v_rest_start = v_real;
statusMsg = "ANALYZE: 2.REST";
}
}
}
// Пауза стабилизации в режиме ANALYZE
if (currentMode == MODE_ANALYZE && analyzeStage == STAGE_REST) {
if (now - restStartMs >= 5000) {
v_leak_drop = max(0.0f, v_rest_start - v_real);
measureMechanicalRelayESR();
analyzeStage = STAGE_DIS;
statusMsg = "ANALYZE: 3.DISCH";
v_before_relay = readVoltage();
esrStepPending = true;
relaySwitchMs = millis();
setRelays(false, true);
}
}
// ================= ПРОЦЕСС РАЗРЯДА + УДЕРЖАНИЕ 10 СЕКУНД =================
if (digitalRead(PIN_RELAY_DIS) == RELAY_ON) {
float i_abs = fabs(current_A);
if (!disWinActive && !disWinCompleted && v_real <= cfg.v_win_hi && v_real > cfg.v_win_lo) {
disWinActive = true;
v_dis_win_start = v_real;
dis_As = 0;
dis_Ws = 0;
}
if (disWinActive && !disWinCompleted) {
dis_As += i_abs * dt;
dis_Ws += v_real * i_abs * dt;
float dV = v_dis_win_start - v_real;
if (dV > 0.02f) {
cap_dis_F = dis_As / dV;
energy_dis_J = dis_Ws;
energy_dis_mWh = dis_Ws / 3.6f;
}
}
if (!disHoldActive && v_real <= cfg.v_win_lo) {
disWinCompleted = true;
disHoldActive = true;
disHoldStartMs = now;
}
if (disHoldActive) {
unsigned long elapsedHold = (now - disHoldStartMs) / 1000;
if (elapsedHold < 10) {
statusMsg = "HOLD DISCH: " + String(10 - elapsedHold) + "s";
} else {
statusMsg = "TEST COMPLETE";
stopAll(true, (currentMode == MODE_ANALYZE) ? "ANL" : "DIS");
drawUI();
}
}
}
static unsigned long lastPsuPollMs = 0;
if (activeTab == 2 && (now - lastPsuPollMs > 800)) {
lastPsuPollMs = now;
pollPsuTelemetry();
}
static unsigned long lastUiMs = 0;
if (now - lastUiMs > 200) {
lastUiMs = now;
updateLiveValues();
}
}