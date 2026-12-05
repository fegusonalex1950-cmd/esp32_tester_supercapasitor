#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <INA226.h>
#include <LovyanGFX.hpp>

// ================= ПИН-КОНФИГУРАЦИЯ (ВАШЕ ЖЕЛЕЗО) =================
#define PIN_RELAY_CHG   1
#define PIN_RELAY_DIS   2
#define RELAY_ON        LOW
#define RELAY_OFF       HIGH

#define INA_SDA         7
#define INA_SCL         15

#define CTP_SDA         18
#define CTP_SCL         3
#define CTP_RST         8
#define CTP_INT         17

#define LCD_CS          14
#define LCD_RST         13
#define LCD_DC          12
#define LCD_MOSI        11
#define LCD_SCK         10
#define LCD_MISO        9

// ================= КОНФИГУРАЦИЯ ДИСПЛЕЯ ST7796 + GT911 =================
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7796  _panel_instance;
  lgfx::Bus_SPI       _bus_instance;
  lgfx::Touch_GT911   _touch_instance;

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
      cfg.invert           = false;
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
      cfg.pin_rst    = -1;
      cfg.bus_shared = false;
      cfg.offset_rotation = 0;
      cfg.i2c_port   = 0;
      cfg.i2c_addr   = 0x5D; // При отсутствии отклика заменить на 0x14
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

// ================= НАСТРОЙКИ КАЛИБРОВКИ И ОКНА РАСЧЕТА =================
struct Settings {
  float shunt_mOhm = 1.500f;   // Шунт 50А / 75мВ = 1.500 мОм
  float v_cal      = 1.000f;   // Коррекция напряжения
  float wire_mOhm  = 15.0f;    // Сопротивление проводов и контактов (мОм)
  float v_max_chg  = 2.70f;    // Напряжение окончания заряда (В)
  float v_win_hi   = 2.50f;    // Верхняя граница окна измерения емкости (В)
  float v_win_lo   = 1.00f;    // Нижняя граница окна измерения емкости (В)
} cfg;

// ================= КОНЕЧНЫЙ АВТОМАТ (ЛОГИКА OPEN GREEN ENERGY) =================
enum SystemState {
  STATE_MENU,            // Выбор режима / ожидание
  STATE_NO_CAP,          // Ионистор не подключен (U < 0.05V при разряде/IR)
  STATE_CHARGE,          // Режим CHARGE
  STATE_DISCHARGE,       // Режим DISCHARGE
  STATE_ANALYZE_CHG,     // Режим ANALYZE: Стадия 1 - Заряд до V_max
  STATE_ANALYZE_REST,    // Режим ANALYZE: Стадия 2 - Пауза стабилизации (5 сек)
  STATE_ANALYZE_DIS,     // Режим ANALYZE: Стадия 3 - Замер ESR и разряд
  STATE_IR_TEST,         // Режим IR TEST (многоимпульсный замер)
  STATE_SUMMARY,         // Итоговый экран отчета с фиксацией результата
  STATE_CALIBRATION      // Вкладка калибровки и настроек
};

SystemState sysState = STATE_MENU;
SystemState lastActiveMode = STATE_MENU;

// ================= ПЕРЕМЕННЫЕ ИЗМЕРЕНИЙ И ГРАФИКА =================
float v_raw = 0.0f;
float v_real = 0.0f;
float current_A = 0.0f;
float cap_F = 0.0f;
float esr_mOhm = 0.0f;
float energy_mWh = 0.0f;
float selfDischarge_mV = 0.0f;

bool windowActive = false;
float v_win_actual_start = 0.0f;
double charge_As = 0.0;
double energy_Ws = 0.0;
unsigned long testStartTimeMs = 0;
unsigned long stageStartTimeMs = 0;
unsigned long lastSampleMs = 0;
float v_rest_start = 0.0f;

// Буфер графика напряжения в реальном времени (220 точек по ширине графика)
#define GRAPH_POINTS 220
float graphBuf[GRAPH_POINTS];
int graphCount = 0;
unsigned long lastGraphSampleMs = 0;

int selectedParam = 0;

// ================= РАБОТА С ПАМЯТЬЮ И ДАТЧИКАМИ =================
void loadSettings() {
  prefs.begin("sc_oge", true);
  cfg.shunt_mOhm = prefs.getFloat("shunt", 1.500f);
  cfg.v_cal      = prefs.getFloat("vcal", 1.000f);
  cfg.wire_mOhm  = prefs.getFloat("wire", 15.0f);
  cfg.v_max_chg  = prefs.getFloat("vmax", 2.70f);
  cfg.v_win_hi   = prefs.getFloat("whi", 2.50f);
  cfg.v_win_lo   = prefs.getFloat("wlo", 1.00f);
  prefs.end();
}

void saveSettings() {
  prefs.begin("sc_oge", false);
  prefs.putFloat("shunt", cfg.shunt_mOhm);
  prefs.putFloat("vcal", cfg.v_cal);
  prefs.putFloat("wire", cfg.wire_mOhm);
  prefs.putFloat("vmax", cfg.v_max_chg);
  prefs.putFloat("whi", cfg.v_win_hi);
  prefs.putFloat("wlo", cfg.v_win_lo);
  prefs.end();
  INA.setMaxCurrentShunt(50.0, cfg.shunt_mOhm / 1000.0f);
}

void setRelays(bool chg, bool dis) {
  if (chg && dis) { chg = false; dis = false; } // Аппаратная блокировка сквозного тока
  digitalWrite(PIN_RELAY_CHG, chg ? RELAY_ON : RELAY_OFF);
  digitalWrite(PIN_RELAY_DIS, dis ? RELAY_ON : RELAY_OFF);
}

float readVoltage() {
  return INA.getBusVoltage() * cfg.v_cal;
}

float readCurrent() {
  float shunt_V = INA.getShuntVoltage();
  return shunt_V / (cfg.shunt_mOhm / 1000.0f);
}

void updateCompensatedVoltage() {
  v_raw = readVoltage();
  current_A = readCurrent();
  float i_abs = fabs(current_A);
  if (digitalRead(PIN_RELAY_DIS) == RELAY_ON) {
    v_real = v_raw + i_abs * (cfg.wire_mOhm / 1000.0f);
  } else if (digitalRead(PIN_RELAY_CHG) == RELAY_ON) {
    v_real = max(0.0f, v_raw - i_abs * (cfg.wire_mOhm / 1000.0f));
  } else {
    v_real = v_raw;
  }
}

void resetGraph() {
  graphCount = 0;
  for (int i = 0; i < GRAPH_POINTS; i++) graphBuf[i] = 0.0f;
  lastGraphSampleMs = millis();
}

void pushGraphPoint(float v) {
  if (graphCount < GRAPH_POINTS) {
    graphBuf[graphCount++] = v;
  } else {
    for (int i = 1; i < GRAPH_POINTS; i++) {
      graphBuf[i - 1] = graphBuf[i];
    }
    graphBuf[GRAPH_POINTS - 1] = v;
  }
}

// ================= МНОГОИМПУЛЬСНЫЙ ЗАМЕР ESR (МЕТОДИКА OGE) =================
float measureMultiPulseESR() {
  bool wasChg = (digitalRead(PIN_RELAY_CHG) == RELAY_ON);
  bool wasDis = (digitalRead(PIN_RELAY_DIS) == RELAY_ON);
  setRelays(false, false);
  delay(30);

  const int PULSES = 5;
  float sum_esr = 0.0f;
  int valid_pulses = 0;

  for (int p = 0; p < PULSES; p++) {
    float v_open = readVoltage();
    if (v_open < 0.15f) break; // Слишком низкое напряжение для импульса

    setRelays(false, true);
    delay(8); // Короткий импульс нагрузки 8 мс
    float v_load = readVoltage();
    float i_load = fabs(readCurrent());
    setRelays(false, false);
    delay(25); // Пауза восстановления между импульсами

    if (i_load > 0.05f && v_open > v_load) {
      float r_tot_mOhm = ((v_open - v_load) / i_load) * 1000.0f;
      float r_clean = max(0.0f, r_tot_mOhm - cfg.wire_mOhm);
      sum_esr += r_clean;
      valid_pulses++;
    }
  }

  setRelays(wasChg, wasDis);
  if (valid_pulses > 0) {
    return sum_esr / valid_pulses;
  }
  return 0.0f;
}

// ================= ИНТЕРФЕЙС ПОЛЬЗОВАТЕЛЯ (ST7796 480x320) =================
void drawButton(int x, int y, int w, int h, const char* label, uint16_t color, uint16_t textColor = TFT_WHITE) {
  lcd.fillRoundRect(x, y, w, h, 6, color);
  lcd.drawRoundRect(x, y, w, h, 6, TFT_WHITE);
  lcd.setTextColor(textColor, color);
  lcd.setTextDatum(MC_DATUM);
  lcd.setFont(&fonts::FreeSansBold9pt7b);
  lcd.drawString(label, x + w / 2, y + h / 2);
}

void drawGraphBox() {
  // Область графика справа: X=245..475 (ширина 230), Y=50..225 (высота 175)
  int gx = 245, gy = 50, gw = 230, gh = 175;
  lcd.fillRect(gx, gy, gw, gh, 0x0841);
  lcd.drawRect(gx, gy, gw, gh, TFT_DARKGREY);

  // Сетка
  for (int i = 1; i < 4; i++) {
    int y_line = gy + (gh * i) / 4;
    lcd.drawFastHLine(gx + 1, y_line, gw - 2, 0x2104);
  }
  for (int i = 1; i < 4; i++) {
    int x_line = gx + (gw * i) / 4;
    lcd.drawFastVLine(x_line, gy + 1, gh - 2, 0x2104);
  }

  // Линии окна расчета (v_win_hi и v_win_lo)
  float v_scale_max = max(cfg.v_max_chg, 3.0f);
  int y_hi = gy + gh - (int)((cfg.v_win_hi / v_scale_max) * gh);
  int y_lo = gy + gh - (int)((cfg.v_win_lo / v_scale_max) * gh);
  y_hi = constrain(y_hi, gy + 2, gy + gh - 2);
  y_lo = constrain(y_lo, gy + 2, gy + gh - 2);
  lcd.drawFastHLine(gx + 1, y_hi, gw - 2, TFT_DARKGREEN);
  lcd.drawFastHLine(gx + 1, y_lo, gw - 2, 0x7800);

  // Отрисовка кривой напряжения
  if (graphCount > 1) {
    for (int i = 1; i < graphCount; i++) {
      int x0 = gx + 5 + i - 1;
      int x1 = gx + 5 + i;
      int y0 = gy + gh - (int)((constrain(graphBuf[i - 1], 0.0f, v_scale_max) / v_scale_max) * (gh - 6)) - 3;
      int y1 = gy + gh - (int)((constrain(graphBuf[i],     0.0f, v_scale_max) / v_scale_max) * (gh - 6)) - 3;
      lcd.drawLine(x0, y0, x1, y1, TFT_YELLOW);
    }
  }
}

void drawMainScreen() {
  lcd.fillScreen(TFT_BLACK);

  // Верхняя строка: Заголовок и кнопка настроек
  lcd.fillRect(0, 0, 480, 40, 0x0015);
  lcd.setTextColor(TFT_WHITE, 0x0015);
  lcd.setTextDatum(ML_DATUM);
  lcd.setFont(&fonts::FreeSansBold9pt7b);
  lcd.drawString("OGE SUPERCAP TESTER", 10, 20);

  if (sysState == STATE_MENU || sysState == STATE_SUMMARY || sysState == STATE_NO_CAP) {
    drawButton(340, 4, 135, 32, "CALIB / SETUP", TFT_DARKGREY);
  } else {
    drawButton(340, 4, 135, 32, "STOP TEST", TFT_RED);
  }

  if (sysState == STATE_SUMMARY) {
    // ЭКРАН ИТОГОВОГО ОТЧЕТА (как в OGE, с фиксацией результатов)
    lcd.drawRoundRect(10, 48, 460, 205, 8, TFT_GREEN);
    lcd.fillRect(12, 50, 456, 32, 0x0320);
    lcd.setTextColor(TFT_WHITE, 0x0320);
    lcd.setTextDatum(MC_DATUM);
    lcd.setFont(&fonts::FreeSansBold12pt7b);
    lcd.drawString("TEST COMPLETED - REPORT", 240, 66);

    lcd.setTextDatum(TL_DATUM);
    lcd.setFont(&fonts::FreeSansBold12pt7b);
    char buf[64];

    lcd.setTextColor(TFT_GREEN, TFT_BLACK);
    snprintf(buf, sizeof(buf), "Capacity:    %.2f F", cap_F);
    lcd.drawString(buf, 25, 95);

    lcd.setTextColor(TFT_ORANGE, TFT_BLACK);
    snprintf(buf, sizeof(buf), "DC-ESR:      %.2f mOhm", esr_mOhm);
    lcd.drawString(buf, 25, 130);

    lcd.setTextColor(TFT_CYAN, TFT_BLACK);
    snprintf(buf, sizeof(buf), "Energy:      %.2f mWh (%.1f J)", energy_mWh, (float)(energy_Ws));
    lcd.drawString(buf, 25, 165);

    lcd.setFont(&fonts::FreeSans9pt7b);
    lcd.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    unsigned long durSec = (millis() - testStartTimeMs) / 1000;
    snprintf(buf, sizeof(buf), "Window: %.2fV -> %.2fV | Wire R: %.1fmR | Time: %lus",
             cfg.v_win_hi, cfg.v_win_lo, cfg.wire_mOhm, durSec);
    lcd.drawString(buf, 25, 205);

    if (lastActiveMode == STATE_ANALYZE_DIS) {
      snprintf(buf, sizeof(buf), "5s Rest Drop (Leakage): %.1f mV", selfDischarge_mV);
      lcd.drawString(buf, 25, 228);
    }

    drawButton(10, 262, 460, 50, "DONE / BACK TO MENU", TFT_BLUE);
    return;
  }

  if (sysState == STATE_NO_CAP) {
    lcd.drawRoundRect(20, 70, 440, 150, 8, TFT_RED);
    lcd.setTextColor(TFT_RED, TFT_BLACK);
    lcd.setTextDatum(MC_DATUM);
    lcd.setFont(&fonts::FreeSansBold12pt7b);
    lcd.drawString("NO CAPACITOR DETECTED!", 240, 115);
    lcd.setFont(&fonts::FreeSans9pt7b);
    lcd.setTextColor(TFT_WHITE, TFT_BLACK);
    lcd.drawString("Voltage too low (< 0.05V) for Discharge/IR", 240, 155);
    drawButton(120, 240, 240, 55, "OK / MENU", TFT_DARKGREY);
    return;
  }

  // Левая панель телеметрии
  lcd.drawRect(5, 50, 232, 175, TFT_DARKGREY);
  drawGraphBox();

  // Нижняя панель кнопок режимов (4 режима как в оригинале OGE)
  drawButton(5,   235, 112, 78, "CHARGE",    sysState == STATE_CHARGE ? TFT_GREEN : 0x03E0);
  drawButton(124, 235, 112, 78, "DISCHARGE", sysState == STATE_DISCHARGE ? TFT_ORANGE : 0x8200);
  drawButton(243, 235, 112, 78, "ANALYZE",   (sysState >= STATE_ANALYZE_CHG && sysState <= STATE_ANALYZE_DIS) ? TFT_CYAN : 0x0410, TFT_BLACK);
  drawButton(362, 235, 113, 78, "IR TEST",   sysState == STATE_IR_TEST ? TFT_MAGENTA : 0x4208);
}

void drawCalibrationScreen() {
  lcd.fillScreen(TFT_BLACK);
  lcd.fillRect(0, 0, 480, 40, 0x0015);
  lcd.setTextColor(TFT_WHITE, 0x0015);
  lcd.setTextDatum(ML_DATUM);
  lcd.setFont(&fonts::FreeSansBold9pt7b);
  lcd.drawString("CALIBRATION & WINDOW SETUP", 10, 20);

  const char* names[6] = {
    "1. Shunt (mOhm):",
    "2. Volt Calib:",
    "3. Wire R (mOhm):",
    "4. Max Charge (V):",
    "5. Cap Start (V):",
    "6. Cap End (V):"
  };
  float vals[6] = {cfg.shunt_mOhm, cfg.v_cal, cfg.wire_mOhm, cfg.v_max_chg, cfg.v_win_hi, cfg.v_win_lo};

  lcd.setFont(&fonts::FreeSans9pt7b);
  lcd.setTextDatum(ML_DATUM);
  for (int i = 0; i < 6; i++) {
    int y = 62 + i * 38;
    uint16_t bg = (selectedParam == i) ? 0x001F : TFT_BLACK;
    lcd.fillRect(5, y - 16, 305, 34, bg);
    lcd.drawRect(5, y - 16, 305, 34, TFT_DARKGREY);
    lcd.setTextColor(TFT_WHITE, bg);
    lcd.drawString(names[i], 12, y);
    char buf[20];
    snprintf(buf, sizeof(buf), "%.3f", vals[i]);
    lcd.drawString(buf, 210, y);
  }

  drawButton(320, 46,  72, 48, "-0.1", TFT_DARKGREY);
  drawButton(400, 46,  75, 48, "+0.1", TFT_DARKGREY);
  drawButton(320, 102, 72, 48, "-0.01", TFT_DARKGREY);
  drawButton(400, 102, 75, 48, "+0.01", TFT_DARKGREY);
  drawButton(320, 158, 72, 48, "-0.001", TFT_DARKGREY);
  drawButton(400, 158, 75, 48, "+0.001", TFT_DARKGREY);

  drawButton(320, 218, 155, 92, "SAVE & EXIT", TFT_DARKGREEN);
}

void updateLiveTelemetry() {
  if (sysState == STATE_SUMMARY || sysState == STATE_NO_CAP || sysState == STATE_CALIBRATION) return;

  lcd.setTextDatum(TL_DATUM);
  char buf[48];

  // Статус текущего этапа
  const char* statusTxt = "READY (SELECT MODE)";
  uint16_t stColor = TFT_LIGHTGREY;
  if (sysState == STATE_CHARGE)       { statusTxt = "MODE: CHARGING..."; stColor = TFT_GREEN; }
  if (sysState == STATE_DISCHARGE)    { statusTxt = "MODE: DISCHARGING"; stColor = TFT_ORANGE; }
  if (sysState == STATE_ANALYZE_CHG)  { statusTxt = "ANALYZE [1/3]: CHG"; stColor = TFT_CYAN; }
  if (sysState == STATE_ANALYZE_REST) { statusTxt = "ANALYZE [2/3]: REST"; stColor = TFT_YELLOW; }
  if (sysState == STATE_ANALYZE_DIS)  { statusTxt = "ANALYZE [3/3]: DIS"; stColor = TFT_CYAN; }

  lcd.setFont(&fonts::FreeSansBold9pt7b);
  lcd.setTextColor(stColor, TFT_BLACK);
  snprintf(buf, sizeof(buf), "%-21s", statusTxt);
  lcd.drawString(buf, 12, 56);

  // Напряжение (с компенсацией проводов) и Ток
  lcd.setFont(&fonts::FreeSansBold12pt7b);
  lcd.setTextColor(TFT_YELLOW, TFT_BLACK);
  snprintf(buf, sizeof(buf), "U: %.3f V   ", v_real);
  lcd.drawString(buf, 12, 82);

  lcd.setTextColor(TFT_CYAN, TFT_BLACK);
  snprintf(buf, sizeof(buf), "I: %.2f A    ", current_A);
  lcd.drawString(buf, 12, 112);

  // Емкость и ESR
  lcd.setTextColor(TFT_GREEN, TFT_BLACK);
  snprintf(buf, sizeof(buf), "C: %.2f F    ", cap_F);
  lcd.drawString(buf, 12, 144);

  lcd.setTextColor(TFT_ORANGE, TFT_BLACK);
  snprintf(buf, sizeof(buf), "ESR: %.1f mR  ", esr_mOhm);
  lcd.drawString(buf, 12, 174);

  // Окно и время
  lcd.setFont(&fonts::FreeSans9pt7b);
  lcd.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  unsigned long sec = (sysState == STATE_MENU) ? 0 : (millis() - testStartTimeMs) / 1000;
  snprintf(buf, sizeof(buf), "Win:%.1f-%.1fV  T:%lus  ", cfg.v_win_hi, cfg.v_win_lo, sec);
  lcd.drawString(buf, 12, 203);
}

// ================= УПРАВЛЕНИЕ РЕЖИМАМИ =================
void startTestMode(SystemState targetMode) {
  setRelays(false, false);
  updateCompensatedVoltage();

  if ((targetMode == STATE_DISCHARGE || targetMode == STATE_IR_TEST) && v_real < 0.05f) {
    sysState = STATE_NO_CAP;
    drawMainScreen();
    return;
  }

  cap_F = 0.0f;
  esr_mOhm = 0.0f;
  energy_mWh = 0.0f;
  selfDischarge_mV = 0.0f;
  charge_As = 0.0;
  energy_Ws = 0.0;
  windowActive = false;
  testStartTimeMs = millis();
  stageStartTimeMs = millis();
  lastSampleMs = millis();
  resetGraph();
  pushGraphPoint(v_real);

  if (targetMode == STATE_IR_TEST) {
    sysState = STATE_IR_TEST;
    drawMainScreen();
    esr_mOhm = measureMultiPulseESR();
    lastActiveMode = STATE_IR_TEST;
    sysState = STATE_SUMMARY;
    drawMainScreen();
  } 
  else if (targetMode == STATE_CHARGE) {
    sysState = STATE_CHARGE;
    lastActiveMode = STATE_CHARGE;
    setRelays(true, false);
    drawMainScreen();
  } 
  else if (targetMode == STATE_DISCHARGE) {
    esr_mOhm = measureMultiPulseESR();
    sysState = STATE_DISCHARGE;
    lastActiveMode = STATE_DISCHARGE;
    setRelays(false, true);
    drawMainScreen();
  } 
  else if (targetMode == STATE_ANALYZE_CHG) {
    sysState = STATE_ANALYZE_CHG;
    lastActiveMode = STATE_ANALYZE_CHG;
    setRelays(true, false);
    drawMainScreen();
  }
}

void adjustParam(float delta) {
  switch (selectedParam) {
    case 0: cfg.shunt_mOhm = max(0.01f, cfg.shunt_mOhm + delta); break;
    case 1: cfg.v_cal      = max(0.5f,  cfg.v_cal + delta); break;
    case 2: cfg.wire_mOhm  = max(0.0f,  cfg.wire_mOhm + delta); break;
    case 3: cfg.v_max_chg  = max(0.5f,  cfg.v_max_chg + delta); break;
    case 4: cfg.v_win_hi   = max(0.2f,  cfg.v_win_hi + delta); break;
    case 5: cfg.v_win_lo   = max(0.05f, cfg.v_win_lo + delta); break;
  }
  drawCalibrationScreen();
}

void handleTouch() {
  uint16_t x, y;
  if (!lcd.getTouch(&x, &y)) return;

  if (sysState == STATE_CALIBRATION) {
    if (x < 310 && y >= 45 && y <= 275) {
      selectedParam = constrain((y - 45) / 38, 0, 5);
      drawCalibrationScreen();
    } else if (x >= 320) {
      if (y >= 46 && y <= 94)        adjustParam(x < 395 ? -0.1f : 0.1f);
      else if (y >= 102 && y <= 150) adjustParam(x < 395 ? -0.01f : 0.01f);
      else if (y >= 158 && y <= 206) adjustParam(x < 395 ? -0.001f : 0.001f);
      else if (y >= 218) {
        saveSettings();
        sysState = STATE_MENU;
        drawMainScreen();
      }
    }
    delay(180);
    return;
  }

  if (sysState == STATE_SUMMARY || sysState == STATE_NO_CAP) {
    if (y >= 230) {
      sysState = STATE_MENU;
      drawMainScreen();
      delay(200);
    }
    return;
  }

  // Верхняя правая кнопка (CALIB/SETUP в меню или STOP TEST во время работы)
  if (y <= 42 && x >= 335) {
    setRelays(false, false);
    if (sysState == STATE_MENU) {
      sysState = STATE_CALIBRATION;
      drawCalibrationScreen();
    } else {
      sysState = STATE_MENU;
      drawMainScreen();
    }
    delay(200);
    return;
  }

  // Нижние 4 кнопки выбора режима (доступны только из меню)
  if (sysState == STATE_MENU && y >= 235) {
    if (x < 120)      startTestMode(STATE_CHARGE);
    else if (x < 240) startTestMode(STATE_DISCHARGE);
    else if (x < 360) startTestMode(STATE_ANALYZE_CHG);
    else              startTestMode(STATE_IR_TEST);
    delay(200);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_RELAY_CHG, OUTPUT);
  pinMode(PIN_RELAY_DIS, OUTPUT);
  setRelays(false, false);

  loadSettings();

  Wire1.begin(INA_SDA, INA_SCL);
  INA.begin();
  INA.setMaxCurrentShunt(50.0, cfg.shunt_mOhm / 1000.0f);

  pinMode(CTP_SDA, INPUT_PULLUP);
  pinMode(CTP_SCL, INPUT_PULLUP);
  pinMode(CTP_INT, OUTPUT);
  pinMode(CTP_RST, OUTPUT);
  digitalWrite(CTP_RST, LOW);
  digitalWrite(CTP_INT, LOW);
  delay(20);
  digitalWrite(CTP_RST, HIGH);
  delay(10);
  pinMode(CTP_INT, INPUT);
  delay(60);
  lcd.init();
  lcd.setRotation(1);
  drawMainScreen();
}

void loop() {
  handleTouch();

  unsigned long now = millis();
  float dt = (now - lastSampleMs) / 1000.0f;
  lastSampleMs = now;

  updateCompensatedVoltage();

  // Обновление кривой графика каждые 500 мс во время активного теста
  if (sysState == STATE_CHARGE || sysState == STATE_DISCHARGE ||
      (sysState >= STATE_ANALYZE_CHG && sysState <= STATE_ANALYZE_DIS)) {
    if (now - lastGraphSampleMs >= 500) {
      lastGraphSampleMs = now;
      pushGraphPoint(v_real);
      drawGraphBox();
    }
  }

  // Обработка стадий конечного автомата (логика OGE)
  if (sysState == STATE_CHARGE) {
    if (v_real >= cfg.v_max_chg) {
      setRelays(false, false);
      esr_mOhm = measureMultiPulseESR();
      sysState = STATE_SUMMARY;
      drawMainScreen();
    }
  } 
  else if (sysState == STATE_ANALYZE_CHG) {
    if (v_real >= cfg.v_max_chg) {
      setRelays(false, false);
      v_rest_start = v_real;
      stageStartTimeMs = now;
      sysState = STATE_ANALYZE_REST;
    }
  } 
  else if (sysState == STATE_ANALYZE_REST) {
    // 5-секундная пауза стабилизации как в OGE Analyze Mode + оценка утечки
    if (now - stageStartTimeMs >= 5000) {
      selfDischarge_mV = max(0.0f, (v_rest_start - v_real) * 1000.0f);
      esr_mOhm = measureMultiPulseESR();
      lastActiveMode = STATE_ANALYZE_DIS;
      sysState = STATE_ANALYZE_DIS;
      setRelays(false, true);
    }
  } 
  else if (sysState == STATE_DISCHARGE || sysState == STATE_ANALYZE_DIS) {
    float i_abs = fabs(current_A);

    // Вход в заданное окно напряжений (например 2.5В -> 1.0В)
    if (!windowActive && v_real <= cfg.v_win_hi && v_real > cfg.v_win_lo) {
      windowActive = true;
      v_win_actual_start = v_real;
      charge_As = 0.0;
      energy_Ws = 0.0;
    }

    if (windowActive) {
      charge_As += i_abs * dt;
      energy_Ws += v_real * i_abs * dt;
      float dV = v_win_actual_start - v_real;
      if (dV > 0.02f) {
        cap_F = charge_As / dV;
        energy_mWh = energy_Ws / 3.6f;
      }

      if (v_real <= cfg.v_win_lo) {
        setRelays(false, false);
        sysState = STATE_SUMMARY;
        drawMainScreen();
      }
    }
  }

  static unsigned long lastUiMs = 0;
  if (now - lastUiMs >= 200) {
    lastUiMs = now;
    updateLiveTelemetry();
  }
}
