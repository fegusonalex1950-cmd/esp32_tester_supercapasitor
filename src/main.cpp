#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <INA226.h>
#include <LovyanGFX.hpp>

// ================= НАСТРОЙКИ ПИНОВ (ИЗ РАБОЧЕГО КОНФИГА) =================
#define PIN_RELAY_CHG   1
#define PIN_RELAY_DIS   2

// Инвертированное управление реле (inverted: true)
#define RELAY_ON        LOW
#define RELAY_OFF       HIGH

// Шина I2C #1 (Wire1) для INA226
#define INA_SDA         7
#define INA_SCL         15

// Шина I2C #0 (LovyanGFX) для тачскрина FT6336U (адрес 0x38)
#define CTP_SDA         18
#define CTP_SCL         3
#define CTP_RST         8
#define CTP_INT         17

// Дисплей ST7796 (480x320)
#define LCD_CS          14
#define LCD_RST         13
#define LCD_DC          12
#define LCD_MOSI        11
#define LCD_SCK         10
#define LCD_MISO        9

// ================= КОНФИГУРАЦИЯ LOVYANGFX (ST7796 + FT6336U) =================
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7796  _panel_instance;
  lgfx::Bus_SPI       _bus_instance;
  lgfx::Touch_FT5x06  _touch_instance; // FT6336U полностью совместим с FT5x06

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
      cfg.invert           = true;  // invert_colors: true из вашего конфига
      cfg.rgb_order        = false; // color_order: bgr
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
      cfg.i2c_addr   = 0x38; // Точный адрес FT6336U из вашего конфига!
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
struct Settings {
  float shunt_mOhm = 1.500f;   // Шунт 50А / 75мВ = 1.5 мОм
  float v_cal      = 1.000f;   // Коррекция напряжения
  float wire_mOhm  = 15.0f;    // Сопротивление проводов и контактов (мОм)
  float v_max_chg  = 2.70f;    // Напряжение отсечки заряда (В)
  float i_stop_chg = 0.10f;    // Ток отсечки заряда в режиме CV (А)
  float v_win_hi   = 2.50f;    // Верхняя граница окна замера емкости (В)
  float v_win_lo   = 1.00f;    // Нижняя граница окна замера емкости (В)
} cfg;

// ================= ЛОГИКА OPEN GREEN ENERGY =================
enum Mode { MODE_IDLE, MODE_CHARGE, MODE_DISCHARGE, MODE_ANALYZE, MODE_IR_ONLY };
enum AnalyzeStage { STAGE_NONE, STAGE_CHG, STAGE_REST, STAGE_DIS, STAGE_DONE };

Mode currentMode = MODE_IDLE;
AnalyzeStage analyzeStage = STAGE_NONE;
int activeTab = 0; // 0 = Главный экран, 1 = Настройки, 2 = Итоговый отчет

bool inaFound = false;
String statusMsg = "READY";

// Измерения
float v_raw = 0, v_real = 0, current_A = 0;
float cap_F = 0, esr_mOhm = 0, energy_mWh = 0, energy_J = 0;
float v_rest_start = 0, v_leak_drop = 0;
bool windowActive = false;
double charge_As = 0;
double energy_Ws = 0;
float v_win_actual_start = 0;
unsigned long lastSampleMs = 0;
unsigned long testStartMs = 0;
unsigned long testDurationSec = 0;
unsigned long restStartMs = 0;
int lowCurrentTicks = 0;

// График кривой напряжения (220 точек)
#define GRAPH_POINTS 220
float graphData[GRAPH_POINTS];
int graphCount = 0;
unsigned long lastGraphMs = 0;

int selectedParam = 0;

void loadSettings() {
  prefs.begin("cap_tester", true);
  cfg.shunt_mOhm = prefs.getFloat("shunt", 1.500f);
  cfg.v_cal      = prefs.getFloat("vcal", 1.000f);
  cfg.wire_mOhm  = prefs.getFloat("wire", 15.0f);
  cfg.v_max_chg  = prefs.getFloat("vmax", 2.70f);
  cfg.i_stop_chg = prefs.getFloat("istop", 0.10f);
  cfg.v_win_hi   = prefs.getFloat("whi", 2.50f);
  cfg.v_win_lo   = prefs.getFloat("wlo", 1.00f);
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
  prefs.end();
  if (inaFound) {
    INA.setMaxCurrentShunt(50.0, cfg.shunt_mOhm / 1000.0f);
  }
}

void setRelays(bool chg, bool dis) {
  if (chg && dis) { chg = false; dis = false; }
  digitalWrite(PIN_RELAY_CHG, chg ? RELAY_ON : RELAY_OFF);
  digitalWrite(PIN_RELAY_DIS, dis ? RELAY_ON : RELAY_OFF);
}

void stopAll(bool showReport = false) {
  setRelays(false, false);
  if (currentMode != MODE_IDLE) {
    testDurationSec = (millis() - testStartMs) / 1000;
  }
  currentMode = MODE_IDLE;
  analyzeStage = STAGE_NONE;
  windowActive = false;
  if (showReport) {
    activeTab = 2;
  }
}

float readVoltage() {
  if (!inaFound) return 0.0f;
  return INA.getBusVoltage() * cfg.v_cal;
}

float readCurrent() {
  if (!inaFound) return 0.0f;
  float shunt_V = INA.getShuntVoltage();
  float curr = shunt_V / (cfg.shunt_mOhm / 1000.0f);
  return (fabs(curr) < 0.015f) ? 0.0f : curr;
}

// Усредненный многоимпульсный замер DC-ESR (5 импульсов по методике OGE)
void measureMultiPulseESR() {
  if (!inaFound) { statusMsg = "NO INA226"; return; }
  bool wasChg = (digitalRead(PIN_RELAY_CHG) == RELAY_ON);
  bool wasDis = (digitalRead(PIN_RELAY_DIS) == RELAY_ON);
  setRelays(false, false);
  delay(40);

  float sum_esr = 0;
  int valid_samples = 0;

  for (int k = 0; k < 5; k++) {
    float v0 = readVoltage();
    setRelays(false, true);
    delay(8);
    float v1 = readVoltage();
    float i1 = fabs(readCurrent());
    setRelays(false, false);
    delay(25);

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

void startMode(Mode m) {
  stopAll(false);
  float v_check = readVoltage();

  if ((m == MODE_DISCHARGE || m == MODE_IR_ONLY) && v_check < 0.15f) {
    statusMsg = "NO CAP DETECTED!";
    return;
  }

  cap_F = 0; esr_mOhm = 0; energy_mWh = 0; energy_J = 0; v_leak_drop = 0;
  charge_As = 0; energy_Ws = 0;
  windowActive = false;
  graphCount = 0;
  lowCurrentTicks = 0;
  testStartMs = millis();
  lastSampleMs = millis();
  lastGraphMs = 0;

  if (m == MODE_IR_ONLY) {
    statusMsg = "MEASURING ESR...";
    measureMultiPulseESR();
    statusMsg = "ESR DONE";
    activeTab = 2;
  } else if (m == MODE_CHARGE) {
    currentMode = MODE_CHARGE;
    statusMsg = "CHARGING...";
    setRelays(true, false);
  } else if (m == MODE_DISCHARGE) {
    statusMsg = "DISCHARGING...";
    measureMultiPulseESR();
    currentMode = MODE_DISCHARGE;
    setRelays(false, true);
  } else if (m == MODE_ANALYZE) {
    currentMode = MODE_ANALYZE;
    analyzeStage = STAGE_CHG;
    statusMsg = "ANALYZE: 1.CHG";
    setRelays(true, false);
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
  drawButton(5,   5, 150, 34, "TESTER", activeTab == 0 ? TFT_BLUE : TFT_DARKGREY);
  drawButton(165, 5, 150, 34, "SETUP",  activeTab == 1 ? TFT_BLUE : TFT_DARKGREY);
  drawButton(325, 5, 150, 34, "REPORT", activeTab == 2 ? TFT_BLUE : TFT_DARKGREY);

  if (activeTab == 0) {
    lcd.drawRect(5, 48, 230, 135, TFT_DARKGREY);
    drawGraphBox();
    drawButton(5,   192, 110, 50, "CHARGE",  currentMode == MODE_CHARGE ? TFT_GREEN : 0x03E0);
drawButton(125, 192, 110, 50, "DISCH",   currentMode == MODE_DISCHARGE ? TFT_ORANGE : 0x8200);
drawButton(245, 192, 110, 50, "ANALYZE", currentMode == MODE_ANALYZE ? TFT_CYAN : 0x0410, TFT_BLACK);
drawButton(365, 192, 110, 50, "IR TEST", 0x4208);
drawButton(5,   250, 470, 62, "STOP / RESET", TFT_RED);
} else if (activeTab == 1) {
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
uint16_t bg = (selectedParam == i) ? 0x001F : TFT_BLACK;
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
} else if (activeTab == 2) {
lcd.drawRect(5, 48, 470, 195, TFT_CYAN);
lcd.setTextDatum(TL_DATUM);
lcd.setFont(&fonts::FreeSansBold12pt7b);
lcd.setTextColor(TFT_CYAN, TFT_BLACK);
lcd.drawString("TEST COMPLETED - SUMMARY REPORT", 18, 56);
char buf[64];
lcd.setTextColor(TFT_GREEN, TFT_BLACK);
snprintf(buf, sizeof(buf), "Capacity:    %.2f F", cap_F);
lcd.drawString(buf, 18, 92);
lcd.setTextColor(TFT_ORANGE, TFT_BLACK);
snprintf(buf, sizeof(buf), "DC-ESR:      %.2f mOhm", esr_mOhm);
lcd.drawString(buf, 18, 124);
lcd.setFont(&fonts::FreeSans9pt7b);
lcd.setTextColor(TFT_WHITE, TFT_BLACK);
snprintf(buf, sizeof(buf), "Energy: %.2f mWh (%.1f J)   Window: %.2f -> %.2f V", energy_mWh, energy_J, cfg.v_win_hi, cfg.v_win_lo);
lcd.drawString(buf, 18, 160);
snprintf(buf, sizeof(buf), "Duration: %lu sec   Self-Disch (5s): %.3f V", testDurationSec, v_leak_drop);
lcd.drawString(buf, 18, 188);
snprintf(buf, sizeof(buf), "Touch: FT6336U (0x38)   INA226: %s", inaFound ? "OK" : "NOT FOUND");
lcd.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
lcd.drawString(buf, 18, 214);
drawButton(5, 250, 470, 62, "BACK TO TESTER", TFT_BLUE);
}
}
void updateLiveValues() {
if (activeTab != 0) return;
lcd.setTextDatum(TL_DATUM);
lcd.setFont(&fonts::FreeSansBold12pt7b);
char buf[40];
lcd.setTextColor(TFT_YELLOW, TFT_BLACK);
snprintf(buf, sizeof(buf), "U: %.3f V  ", v_real);
lcd.drawString(buf, 12, 54);
lcd.setTextColor(TFT_CYAN, TFT_BLACK);
snprintf(buf, sizeof(buf), "I: %.2f A   ", current_A);
lcd.drawString(buf, 12, 82);
lcd.setTextColor(TFT_GREEN, TFT_BLACK);
snprintf(buf, sizeof(buf), "C: %.2f F   ", cap_F);
lcd.drawString(buf, 12, 110);
lcd.setFont(&fonts::FreeSans9pt7b);
lcd.setTextColor(TFT_ORANGE, TFT_BLACK);
snprintf(buf, sizeof(buf), "ESR: %.1fmR  E:%.1fmWh", esr_mOhm, energy_mWh);
lcd.drawString(buf, 12, 140);
lcd.setTextColor(TFT_WHITE, TFT_BLACK);
snprintf(buf, sizeof(buf), "%s            ", statusMsg.c_str());
lcd.drawString(buf, 12, 162);
}
void adjustParam(float delta) {
switch (selectedParam) {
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
void handleTouch() {
uint16_t x, y;
if (!lcd.getTouch(&x, &y)) return;
if (y < 42) {
if (x < 160 && activeTab != 0) { activeTab = 0; drawUI(); }
else if (x >= 160 && x < 320 && activeTab != 1) { activeTab = 1; drawUI(); }
else if (x >= 320 && activeTab != 2) { activeTab = 2; drawUI(); }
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
stopAll(false);
statusMsg = "STOPPED";
drawUI();
}
} else if (activeTab == 1) {
if (x < 310 && y >= 42 && y <= 275) {
selectedParam = (y - 42) / 33;
if (selectedParam > 6) selectedParam = 6;
drawUI();
} else if (x >= 320) {
if (y >= 48 && y <= 93)         adjustParam(x < 395 ? -0.1f : 0.1f);
else if (y >= 102 && y <= 147) adjustParam(x < 395 ? -0.01f : 0.01f);
else if (y >= 156 && y <= 201) adjustParam(x < 395 ? -0.001f : 0.001f);
else if (y >= 215) {
saveSettings();
activeTab = 0;
drawUI();
}
}
} else if (activeTab == 2) {
if (y >= 250) {
activeTab = 0;
drawUI();
}
}
delay(180);
}
void setup() {
Serial.begin(115200);
pinMode(PIN_RELAY_CHG, OUTPUT);
pinMode(PIN_RELAY_DIS, OUTPUT);
setRelays(false, false);
loadSettings();
// Внутренние подтяжки для тачскрина FT6336U (как в конфиге ESPHome)
pinMode(CTP_SDA, INPUT_PULLUP);
pinMode(CTP_SCL, INPUT_PULLUP);
lcd.init();
lcd.setRotation(1);
// Инициализация INA226 на шине Wire1 (GPIO 7, 15) с внутренними подтяжками
pinMode(INA_SDA, INPUT_PULLUP);
pinMode(INA_SCL, INPUT_PULLUP);
Wire1.begin(INA_SDA, INA_SCL, 400000);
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
drawUI();
}
void loop() {
handleTouch();
unsigned long now = millis();
float dt = (now - lastSampleMs) / 1000.0f;
lastSampleMs = now;
v_raw = readVoltage();
current_A = readCurrent();
// Компенсация падения напряжения на проводах
if (digitalRead(PIN_RELAY_DIS) == RELAY_ON) {
v_real = v_raw + fabs(current_A) * (cfg.wire_mOhm / 1000.0f);
} else if (digitalRead(PIN_RELAY_CHG) == RELAY_ON) {
v_real = v_raw - fabs(current_A) * (cfg.wire_mOhm / 1000.0f);
} else {
v_real = v_raw;
}
if (currentMode != MODE_IDLE && (now - lastGraphMs >= 500)) {
lastGraphMs = now;
pushGraphPoint(v_real);
if (activeTab == 0) drawGraphBox();
}
// Логика заряда (отсечка по напряжению ИЛИ снижению тока в режиме CV)
bool chargeFinished = false;
if (digitalRead(PIN_RELAY_CHG) == RELAY_ON) {
if (v_real >= cfg.v_max_chg) {
chargeFinished = true;
} else if ((now - testStartMs > 3000) && fabs(current_A) <= cfg.i_stop_chg) {
lowCurrentTicks++;
if (lowCurrentTicks >= 25) chargeFinished = true;
} else {
lowCurrentTicks = 0;
}
}
if (currentMode == MODE_CHARGE && chargeFinished) {
statusMsg = "CHARGE DONE";
stopAll(true);
drawUI();
}
else if (currentMode == MODE_ANALYZE) {
if (analyzeStage == STAGE_CHG && chargeFinished) {
setRelays(false, false);
analyzeStage = STAGE_REST;
restStartMs = now;
v_rest_start = v_real;
statusMsg = "ANALYZE: 2.REST";
} else if (analyzeStage == STAGE_REST && (now - restStartMs >= 5000)) {
v_leak_drop = max(0.0f, v_rest_start - v_real);
measureMultiPulseESR();
analyzeStage = STAGE_DIS;
statusMsg = "ANALYZE: 3.DISCH";
setRelays(false, true);
}
}
// Интегрирование емкости и энергии при разряде в заданном окне напряжений
if (digitalRead(PIN_RELAY_DIS) == RELAY_ON) {
float i_abs = fabs(current_A);
if (!windowActive && v_real <= cfg.v_win_hi && v_real > cfg.v_win_lo) {
windowActive = true;
v_win_actual_start = v_real;
charge_As = 0;
energy_Ws = 0;
}
if (windowActive) {
charge_As += i_abs * dt;
energy_Ws += v_real * i_abs * dt;
float dV = v_win_actual_start - v_real;
if (dV > 0.02f) {
cap_F = charge_As / dV;
energy_J = energy_Ws;
energy_mWh = energy_Ws / 3.6f;
}
}
if (v_real <= cfg.v_win_lo) {
statusMsg = "TEST COMPLETE";
stopAll(true);
drawUI();
}
}
static unsigned long lastUiMs = 0;
if (now - lastUiMs > 200) {
lastUiMs = now;
updateLiveValues();
}
}
