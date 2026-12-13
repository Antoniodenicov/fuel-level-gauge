// Датчик рівня палива: STM32F411CE (Black Pill) + ST7789V2 240x280 + поплавковий датчик ~100 Ом
// Дільник: 3V3 --[R_REF]--+--[датчик]-- GND ; вузол (+) -> PA1 (АЦП)
// Кнопки на GND (внутрішній підтяг): MODE=PB12, +=PB13, -=PB14
// Дисплей (апаратний SPI1): CS=PA4, DC=PB0, MOSI(DIN)=PA7, SCK(CLK)=PA5, RST=PB1, BL->3V3
//
// Калібрування по ТОЧКАХ (Ом -> літри), до 8 точок, лінійна інтерполяція між ними.
// Мова інтерфейсу: English / Українська (вибір зберігається у Flash).
//
// Меню MODE (коротке натискання):
//   РОБОЧИЙ ЕКРАН -> LOG -> МОВА -> КАЛІБР. 1/2 (об'єм бака) -> КАЛІБР. 2/2 (точки) -> РОБОЧИЙ ЕКРАН
//   Утримання MODE ~1 с на екранах LOG та МОВА = одразу на робочий екран.
//   У списку точок:  MODE = вибрати наступну точку,  + = додати точку,
//                    утримання - (~0,5 с) = видалити вибрану,  утримання MODE (~1 с) = зберегти і вийти
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <U8g2_for_Adafruit_GFX.h>
#include <math.h>

// ===== Піни =====
#define PIN_ADC    PA1      // PA0 не використовуємо: на Black Pill там кнопка KEY
#define TFT_CS     PA4
#define TFT_DC     PB0
#define TFT_RST    PB1
#define BTN_MODE   PB12
#define BTN_PLUS   PB13
#define BTN_MINUS  PB14

// ===== Параметри =====
constexpr float    R_REF        = 100.0f;   // опорний резистор, Ом (впиши виміряне мультиметром)
constexpr float    ADC_MAX      = 4095.0f;
constexpr float    ALPHA_SLOW   = 0.01f;    // ~2 с усереднення (гасить хлюпання палива)
constexpr float    ALPHA_FAST   = 0.15f;    // для екрана додавання точки
constexpr float    TRIM_OHM     = 0.5f;     // крок +/- в Омах
constexpr float    TRIM_L       = 0.5f;     // крок +/- в літрах (одне натискання)
constexpr float    TRIM_L_FAST  = 5.0f;     // крок в літрах при утриманні кнопки
constexpr float    DEFAULT_CAP  = 50.0f;    // об'єм бака за замовчуванням, л
constexpr int      MAXP         = 8;        // максимум точок калібрування
constexpr uint32_t CAL_ADDR     = 0x08060000UL;  // Flash сектор 7 (останні 128 КБ)
constexpr uint32_t CAL_MAGIC    = 0xF0E10004UL;  // + мова
constexpr uint32_t CAL_MAGIC_V3 = 0xF0E10003UL;  // точки без мови
constexpr uint32_t CAL_MAGIC_V2 = 0xF0E10002UL;  // пороги + літри
constexpr uint32_t CAL_MAGIC_V1 = 0xF0E10001UL;  // тільки пороги
constexpr size_t   CAL_WORDS_V3 = 19;
constexpr uint32_t LANG_DEFAULT = 1;             // 0 = English, 1 = Українська

// ===== Тексти (EN / UK) =====
#define STRING_LIST(X) \
  X(S_NONE,      "",                      "") \
  X(S_T_RUN,     "FUEL LEVEL",            "РІВЕНЬ ПАЛИВА") \
  X(S_T_LOG,     "LOG (debug)",           "ЖУРНАЛ (відладка)") \
  X(S_T_LANG,    "LANGUAGE",              "МОВА") \
  X(S_T_CAP,     "CAL 1/2: TANK",         "КАЛІБРУВАННЯ 1/2: БАК") \
  X(S_T_LIST,    "CAL 2/2: POINTS",       "КАЛІБРУВАННЯ 2/2: ТОЧКИ") \
  X(S_T_ADDR,    "ADD POINT: OHM",        "НОВА ТОЧКА: ОМИ") \
  X(S_T_ADDL,    "ADD POINT: LITERS",     "НОВА ТОЧКА: ЛІТРИ") \
  X(S_U_OHM,     "ohm",                   "ом") \
  X(S_U_L,       "L",                     "л") \
  X(S_MENU,      "MODE: menu",            "MODE: меню") \
  X(S_NOCAL,     "NO CAL: MODE>menu",     "Не відкалібровано") \
  X(S_SAVED,     "Saved",                 "Збережено") \
  X(S_MAXP,      "Max 8 points!",         "Макс. 8 точок!") \
  X(S_L_R,       "R",                     "R") \
  X(S_L_RFAST,   "Rfast",                 "R швидк.") \
  X(S_L_ADC,     "ADC",                   "АЦП") \
  X(S_L_TANK,    "Tank",                  "Бак") \
  X(S_L_POINTS,  "Points",                "Точок") \
  X(S_L_LEVEL,   "Level",                 "Рівень") \
  X(S_L_SENSOR,  "Sensor",                "Датчик") \
  X(S_OK,        "OK",                    "ОК") \
  X(S_FAULT,     "FAULT",                 "ПОМИЛКА") \
  X(S_NOCAL_S,   "no cal",                "немає калібр.") \
  X(S_LOG_FOOT,  "MODE: calibrate",       "MODE: калібрувати") \
  X(S_HOLD_EXIT, "Hold MODE: exit",       "Утримуй MODE: вихід") \
  X(S_CAP_L1,    "liters",                "літрів") \
  X(S_CAP_L2,    "Full tank volume",      "Об'єм повного бака") \
  X(S_HOLD_FAST, "Hold +/- = fast",       "Утримуй +/- = швидко") \
  X(S_FOOT_NEXT, "+/-:trim MODE:next",    "+/-:зміна MODE:далі") \
  X(S_FOOT_ADD,  "+/-:trim MODE:add",     "+/-:зміна MODE:додати") \
  X(S_NOPTS,     "No points yet",         "Точок ще немає") \
  X(S_LIST_HINT, "+:add  hold -:delete",  "+:додати  утр.-:видалити") \
  X(S_LIST_FOOT, "MODE:next  hold:save",  "MODE:вибір  утр.:зберегти") \
  X(S_FOLLOW,    "(follows live)",        "(стежить за датчиком)") \
  X(S_MANUAL,    "(manual)",              "(вручну)") \
  X(S_LIVE,      "Live",                  "Зараз") \
  X(S_SETHAND,   "+/-: set by hand",      "+/-: задати вручну") \
  X(S_LITERS_NOW,"liters in tank now",    "літрів у баку зараз") \
  X(S_AT,        "at",                    "при") \
  X(S_LANG_HINT, "+/-:change MODE:next",  "+/-:змінити MODE:далі")

enum Str {
#define X(id, en, uk) id,
  STRING_LIST(X)
#undef X
  S_COUNT
};
const char* const TXT_EN[S_COUNT] = {
#define X(id, en, uk) en,
  STRING_LIST(X)
#undef X
};
const char* const TXT_UK[S_COUNT] = {
#define X(id, en, uk) uk,
  STRING_LIST(X)
#undef X
};
const char* const* const TXT[2] = { TXT_EN, TXT_UK };

// ===== Калібрування =====
struct CalData {
  uint32_t magic;
  uint32_t n;          // кількість точок
  float    capL;       // об'єм бака, л (верхня межа показань)
  float    r[MAXP];    // Ом (у порядку додавання)
  float    l[MAXP];    // літри
  uint32_t lang;       // 0 = English, 1 = Українська
};
constexpr size_t CAL_WORDS = sizeof(CalData) / 4;
CalData cal;

inline const char* T(Str id) { return TXT[cal.lang ? 1 : 0][id]; }

float sr[MAXP], sl[MAXP];   // ті ж точки, відсортовані за R
int   sn = 0;

enum Mode { RUN, LOG, LANG, CAL_CAP, CAL_LIST, CAL_ADD_R, CAL_ADD_L };
Mode  mode = RUN;
float setVal = 0, tmpR = 0;
bool  follow = true;               // на кроці «Ом» значення слідкує за датчиком, поки не натиснуто +/-
bool  langDirty = false;           // мову змінено, але ще не збережено у Flash
Str   msgId = S_NONE;

constexpr uint32_t TFT_SPI_HZ = 8000000;   // 8 МГц надійно; можна спробувати 16000000 / 24000000
SPIClass mySPI(PA7, PA6, PA5);             // MOSI, MISO, SCK = SPI1
Adafruit_ST7789 tft(&mySPI, TFT_CS, TFT_DC, TFT_RST);
U8G2_FOR_ADAFRUIT_GFX u8g;         // кириличні шрифти поверх Adafruit GFX

float rLive = NAN, rFast = NAN, adcAvg = 0;
bool  fault = false;
bool  needClear = true, needRedraw = true;
uint32_t tSample = 0, tDraw = 0;

// ===== Точки =====
void rebuildSorted() {
  sn = (int)cal.n;
  for (int i = 0; i < sn; i++) { sr[i] = cal.r[i]; sl[i] = cal.l[i]; }
  for (int i = 1; i < sn; i++) {
    float kr = sr[i], kl = sl[i];
    int j = i - 1;
    while (j >= 0 && sr[j] > kr) { sr[j + 1] = sr[j]; sl[j + 1] = sl[j]; j--; }
    sr[j + 1] = kr; sl[j + 1] = kl;
  }
}

// Літри за опором: інтерполяція між точками, за межами - екстраполяція крайніх відрізків
bool litersFromR(float r, float& out) {
  if (sn < 2 || isnan(r)) return false;
  int i = 0;
  while (i < sn - 2 && r > sr[i + 1]) i++;
  float dr = sr[i + 1] - sr[i];
  if (fabsf(dr) < 0.01f) return false;
  float L = sl[i] + (r - sr[i]) * (sl[i + 1] - sl[i]) / dr;
  out = L < 0.0f ? 0.0f : (L > cal.capL ? cal.capL : L);
  return true;
}

int  selIdx = 0;          // вибрана точка у списку (за відсортованим порядком)
bool delArmed = false;    // видалення спрацьовує лише при утриманні «-»

void selectNearest(float r) {
  int best = 0; float bd = 1e9f;
  for (int i = 0; i < sn; i++) { float d = fabsf(sr[i] - r); if (d < bd) { bd = d; best = i; } }
  selIdx = best;
}

void addPoint(float r, float l) {
  for (int i = 0; i < (int)cal.n; i++) {
    if (fabsf(cal.r[i] - r) < 0.5f) {                 // та сама точка - оновлюємо літри
      cal.l[i] = l; rebuildSorted(); selectNearest(cal.r[i]); return;
    }
  }
  if (cal.n >= MAXP) { msgId = S_MAXP; return; }
  cal.r[cal.n] = r; cal.l[cal.n] = l; cal.n++;
  rebuildSorted();
  selectNearest(r);
}

// Видаляє вибрану точку (будь-яку, не лише останню)
void deleteSelected() {
  if (sn <= 0) return;
  int k = selIdx < sn ? selIdx : sn - 1;
  int j = -1;
  for (int i = 0; i < (int)cal.n; i++) {
    if (cal.r[i] == sr[k] && cal.l[i] == sl[k]) { j = i; break; }
  }
  if (j < 0) return;
  for (int i = j; i < (int)cal.n - 1; i++) { cal.r[i] = cal.r[i + 1]; cal.l[i] = cal.l[i + 1]; }
  cal.n--;
  rebuildSorted();
  if (selIdx >= sn) selIdx = sn > 0 ? sn - 1 : 0;
}

// ===== Flash =====
void setDefaults() {
  memset(&cal, 0, sizeof cal);
  cal.magic = CAL_MAGIC; cal.capL = DEFAULT_CAP; cal.lang = LANG_DEFAULT;
}

void loadCal() {
  setDefaults();
  const uint32_t* f = reinterpret_cast<const uint32_t*>(CAL_ADDR);
  if (f[0] == CAL_MAGIC) {
    memcpy(&cal, f, sizeof cal);
  } else if (f[0] == CAL_MAGIC_V3) {                // точки зберігаємо, мова за замовчуванням
    memcpy(&cal, f, CAL_WORDS_V3 * 4);
    cal.lang = LANG_DEFAULT;
  } else if (f[0] == CAL_MAGIC_V2 || f[0] == CAL_MAGIC_V1) {   // старі пороги -> 2 точки
    float re, rf, cp = DEFAULT_CAP;
    memcpy(&re, f + 1, 4); memcpy(&rf, f + 2, 4);
    if (f[0] == CAL_MAGIC_V2) memcpy(&cp, f + 3, 4);
    cal.capL = cp; cal.n = 2;
    cal.r[0] = re; cal.l[0] = 0.0f;
    cal.r[1] = rf; cal.l[1] = cp;
  }
  bool ok = isfinite(cal.capL) && cal.capL >= 1.0f && cal.n <= (uint32_t)MAXP;
  for (uint32_t i = 0; ok && i < cal.n; i++) ok = isfinite(cal.r[i]) && isfinite(cal.l[i]);
  if (!ok) setDefaults();
  if (cal.lang > 1) cal.lang = LANG_DEFAULT;
  rebuildSorted();
}

void saveCal() {
  cal.magic = CAL_MAGIC;
  uint32_t w[CAL_WORDS];
  memcpy(w, &cal, sizeof w);
  HAL_FLASH_Unlock();
  FLASH_EraseInitTypeDef e = {};
  e.TypeErase    = FLASH_TYPEERASE_SECTORS;
  e.Sector       = FLASH_SECTOR_7;
  e.NbSectors    = 1;
  e.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  uint32_t err = 0;
  if (HAL_FLASHEx_Erase(&e, &err) == HAL_OK) {
    for (size_t i = 0; i < CAL_WORDS; i++)
      HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CAL_ADDR + 4 * i, w[i]);
  }
  HAL_FLASH_Lock();
}

// ===== Кнопки =====
// Антидребезг із захистом від наведень: стан змінюється, лише коли сигнал однаковий
// у двох зчитуваннях поспіль і тримається не менше DEBOUNCE_MS.
constexpr uint32_t DEBOUNCE_MS = 40;
constexpr uint32_t REPEAT_DELAY_MS = 700;   // через скільки утримання починається автоповтор
constexpr uint32_t REPEAT_MS = 150;         // інтервал автоповтору
struct Btn { uint32_t pin; bool raw; bool stable; bool prev; uint32_t tChange; uint32_t tRep; uint32_t tPress; };
Btn bMode{BTN_MODE, false, false, false, 0, 0};
Btn bPlus{BTN_PLUS, false, false, false, 0, 0};
Btn bMinus{BTN_MINUS, false, false, false, 0, 0};

bool btnUpdate(Btn& b) {            // true = кнопка стабільно натиснута
  bool r = (digitalRead(b.pin) == LOW);
  uint32_t now = millis();
  if (r != b.raw) { b.raw = r; b.tChange = now; }
  else if (now - b.tChange >= DEBOUNCE_MS) b.stable = r;
  return b.stable;
}

// 0 = нічого, 1 = натискання, 2 = автоповтор при утриманні
int btnEvent(Btn& b, bool repeat) {
  bool s = btnUpdate(b);
  uint32_t now = millis();
  if (s && !b.prev)  { b.prev = true; b.tPress = now; b.tRep = now + REPEAT_DELAY_MS; return 1; }
  if (!s && b.prev)  { b.prev = false; return 0; }
  if (s && repeat && (int32_t)(now - b.tRep) >= 0) { b.tRep = now + REPEAT_MS; return 2; }
  return 0;
}

// MODE: коротке натискання (1) спрацьовує при відпусканні, довге (2, >=1 с) - один раз при утриманні
int modeEvent() {
  static bool longFired = false;
  static uint32_t tPress = 0;
  bool s = btnUpdate(bMode);
  uint32_t now = millis();
  if (s && !bMode.prev) { bMode.prev = true; longFired = false; tPress = now; return 0; }
  if (s && bMode.prev && !longFired && now - tPress >= 1000) { longFired = true; return 2; }
  if (!s && bMode.prev) { bMode.prev = false; return longFired ? 0 : 1; }
  return 0;
}

// ===== Вимірювання =====
void sampleSensor() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(PIN_ADC);
  adcAvg = sum / 16.0f;
  if (adcAvg < 3.0f || adcAvg > ADC_MAX - 3.0f) { fault = true; return; }   // КЗ або обрив
  fault = false;
  float r = R_REF * adcAvg / (ADC_MAX - adcAvg);
  rLive = isnan(rLive) ? r : rLive + ALPHA_SLOW * (r - rLive);
  rFast = isnan(rFast) ? r : rFast + ALPHA_FAST * (r - rFast);
  if (mode == CAL_ADD_R && follow) setVal = rFast;
}

// ===== Логіка кнопок =====
void onMode() {
  needClear = true; msgId = S_NONE;
  float est;
  switch (mode) {
    case RUN:
      mode = LOG;
      break;
    case LOG:
      mode = LANG;
      break;
    case LANG:
      if (langDirty) { saveCal(); langDirty = false; }
      mode = CAL_CAP; setVal = cal.capL;
      break;
    case CAL_CAP:
      cal.capL = setVal;
      mode = CAL_LIST; selIdx = 0;
      break;
    case CAL_LIST:
      needClear = false;                         // тільки рухаємо виділення, без повного перемальовування
      if (sn > 0) selIdx = (selIdx + 1) % sn;
      break;
    case CAL_ADD_R:
      tmpR = setVal;
      mode = CAL_ADD_L;
      setVal = litersFromR(tmpR, est) ? roundf(est * 2.0f) / 2.0f : cal.capL / 2.0f;   // підказка з поточної кривої
      break;
    case CAL_ADD_L:
      addPoint(tmpR, setVal);
      mode = CAL_LIST;
      break;
  }
  needRedraw = true;
}

// Довге утримання MODE: з LOG / МОВА одразу на робочий екран
void onModeLong() {
  if (mode == CAL_LIST) {                        // зберегти калібрування і вийти
    saveCal();
    msgId = S_SAVED; mode = RUN;
    needClear = true; needRedraw = true;
    return;
  }
  if (mode != LOG && mode != LANG) return;
  if (langDirty) { saveCal(); langDirty = false; }
  mode = RUN; msgId = S_NONE;
  needClear = true; needRedraw = true;
}

// Крок залежить від тривалості утримання (0 = одне натискання): спочатку точно, далі швидше
float stepL(uint32_t held)   { return held < 1500 ? TRIM_L   : (held < 3000 ? TRIM_L * 4.0f : TRIM_L * 10.0f); }
float stepOhm(uint32_t held) { return held < 1500 ? TRIM_OHM : (held < 3000 ? TRIM_OHM * 2.0f : TRIM_OHM * 5.0f); }

void onTrim(int dir, uint32_t held) {
  bool rep = held > 0;
  switch (mode) {
    case LANG:
      if (rep) return;
      cal.lang ^= 1;
      langDirty = true;
      needClear = true;
      break;
    case CAL_CAP:
    case CAL_ADD_L: {
      float lo = (mode == CAL_CAP) ? 1.0f : 0.0f;
      setVal = fminf(fmaxf(setVal + dir * stepL(held), lo), 999.0f);
      break;
    }
    case CAL_ADD_R:
      follow = false;
      setVal = fminf(fmaxf(setVal + dir * stepOhm(held), 0.0f), 500.0f);
      break;
    case CAL_LIST:
      if (dir > 0) {
        if (rep) return;
        msgId = S_NONE;
        mode = CAL_ADD_R; follow = true;
        setVal = isnan(rFast) ? 50.0f : rFast;
        needClear = true;
      } else {
        if (!rep) { delArmed = true; return; }   // просте натискання лише «озброює»
        if (!delArmed) return;                   // видаляємо один раз за одне утримання
        delArmed = false;
        msgId = S_NONE;
        deleteSelected();
      }
      break;
    default:
      return;
  }
  needRedraw = true;
}

// ===== Дисплей =====
constexpr int LINE_H   = 18;   // висота рядка тексту (шрифт Unifont 16 px)
constexpr int FONT_ASC = 13;   // відступ базової лінії від верху рядка

// Кеш виведених написів: перемальовуємо тільки те, що змінилося (програмний SPI повільний)
struct TxtCache { int16_t x, y; uint16_t col; char s[72]; };
TxtCache tc[24];
int tcN = 0;
int barPct = -1;
uint16_t barCol = 0;

TxtCache* tcSlot(int x, int y) {
  for (int i = 0; i < tcN; i++) if (tc[i].x == x && tc[i].y == y) return &tc[i];
  if (tcN >= 24) tcN = 0;
  TxtCache* e = &tc[tcN++];
  e->x = x; e->y = y; e->col = 0; e->s[0] = '\x01'; e->s[1] = 0;
  return e;
}

// Звичайний текст (кирилиця + латиниця), x/y - лівий верхній кут
void putText(int x, int y, const char* s, uint16_t col) {
  TxtCache* e = tcSlot(x, y);
  if (e->col == col && strcmp(e->s, s) == 0) return;
  strncpy(e->s, s, sizeof e->s - 1); e->s[sizeof e->s - 1] = 0; e->col = col;
  tft.fillRect(x, y, 240 - x, LINE_H, ST77XX_BLACK);
  u8g.setForegroundColor(col);
  u8g.drawUTF8(x, y + FONT_ASC, s);
}

// Великі цифри вбудованим шрифтом Adafruit (тільки ASCII)
void putBig(int x, int y, int size, const char* s, uint16_t col) {
  TxtCache* e = tcSlot(x, y);
  if (e->col == col && strcmp(e->s, s) == 0) return;
  strncpy(e->s, s, sizeof e->s - 1); e->s[sizeof e->s - 1] = 0; e->col = col;
  tft.setTextSize(size);
  tft.setTextColor(col, ST77XX_BLACK);
  tft.setCursor(x, y);
  tft.print(s);
}

void drawBar(int pct, uint16_t col) {
  const int x = 20, y = 150, w = 200, h = 44;
  if (pct == barPct && col == barCol) return;
  if (barPct < 0) tft.drawRect(x, y, w, h, ST77XX_WHITE);
  int fw = (w - 4) * pct / 100;
  tft.fillRect(x + 2, y + 2, fw, h - 4, col);
  tft.fillRect(x + 2 + fw, y + 2, w - 4 - fw, h - 4, ST77XX_BLACK);
  barPct = pct; barCol = col;
}

void draw() {
  needRedraw = false;
  if (needClear) { tft.fillScreen(ST77XX_BLACK); tcN = 0; barPct = -1; needClear = false; }
  char b[80];
  tft.setTextWrap(false);

  // заголовок
  Str title = S_T_RUN;
  switch (mode) {
    case LOG:       title = S_T_LOG;  break;
    case LANG:      title = S_T_LANG; break;
    case CAL_CAP:   title = S_T_CAP;  break;
    case CAL_LIST:  title = S_T_LIST; break;
    case CAL_ADD_R: title = S_T_ADDR; break;
    case CAL_ADD_L: title = S_T_ADDL; break;
    default: break;
  }
  putText(8, 8, T(title), ST77XX_CYAN);

  if (mode == RUN) {
    bool bad = fault || isnan(rLive);
    float liters = 0;
    bool calOk = !bad && litersFromR(rLive, liters);
    int pct = calOk ? (int)lroundf(liters / cal.capL * 100.0f) : 0;
    uint16_t col = bad ? ST77XX_RED
                 : !calOk ? ST77XX_WHITE
                 : (pct <= 15 ? ST77XX_RED : (pct <= 30 ? ST77XX_YELLOW : ST77XX_GREEN));

    if (bad) snprintf(b, sizeof b, "ERR  ");
    else if (!calOk) snprintf(b, sizeof b, "--.- ");
    else snprintf(b, sizeof b, "%5.1f", liters);
    putBig(8, 45, 6, b, col);
    putText(196, 75, T(S_U_L), col);

    if (!calOk) snprintf(b, sizeof b, "---    "); else snprintf(b, sizeof b, "%3d %%  ", pct);
    putBig(8, 108, 3, b, col);

    drawBar(pct, col);

    putText(8, 250, msgId != S_NONE ? T(msgId) : ((!calOk && !bad) ? T(S_NOCAL) : T(S_MENU)), ST77XX_YELLOW);

  } else if (mode == LOG) {
    uint16_t W = ST77XX_WHITE;
    snprintf(b, sizeof b, "%s: %.1f %s", T(S_L_R), rLive, T(S_U_OHM));        putText(8, 36, b, W);
    snprintf(b, sizeof b, "%s: %.1f %s", T(S_L_RFAST), rFast, T(S_U_OHM));    putText(8, 62, b, W);
    snprintf(b, sizeof b, "%s: %.0f", T(S_L_ADC), adcAvg);                    putText(8, 88, b, W);
    snprintf(b, sizeof b, "%s: %.1f %s", T(S_L_TANK), cal.capL, T(S_U_L));    putText(8, 114, b, W);
    snprintf(b, sizeof b, "%s: %d", T(S_L_POINTS), (int)cal.n);               putText(8, 140, b, W);
    float liters = 0;
    if (litersFromR(rLive, liters))
      snprintf(b, sizeof b, "%s: %.1f %s (%d%%)", T(S_L_LEVEL), liters, T(S_U_L), (int)lroundf(liters / cal.capL * 100.0f));
    else
      snprintf(b, sizeof b, "%s: %s", T(S_L_LEVEL), T(S_NOCAL_S));
    putText(8, 166, b, W);
    snprintf(b, sizeof b, "%s: %s", T(S_L_SENSOR), (fault || isnan(rLive)) ? T(S_FAULT) : T(S_OK)); putText(8, 192, b, W);
    putText(8, 226, T(S_HOLD_EXIT), ST77XX_CYAN);
    putText(8, 250, T(S_LOG_FOOT), ST77XX_YELLOW);

  } else if (mode == LANG) {
    putText(8, 60,  cal.lang == 0 ? "> English"    : "  English",    cal.lang == 0 ? ST77XX_YELLOW : ST77XX_WHITE);
    putText(8, 90,  cal.lang == 1 ? "> Українська" : "  Українська", cal.lang == 1 ? ST77XX_YELLOW : ST77XX_WHITE);
    putText(8, 226, T(S_HOLD_EXIT), ST77XX_CYAN);
    putText(8, 250, T(S_LANG_HINT), ST77XX_YELLOW);

  } else if (mode == CAL_CAP) {
    snprintf(b, sizeof b, "%6.1f", setVal);
    putBig(8, 50, 5, b, ST77XX_YELLOW);
    putText(8, 100, T(S_CAP_L1), ST77XX_WHITE);
    putText(8, 135, T(S_CAP_L2), ST77XX_WHITE);
    putText(8, 165, T(S_HOLD_FAST), ST77XX_WHITE);
    putText(8, 250, T(S_FOOT_NEXT), ST77XX_CYAN);

  } else if (mode == CAL_LIST) {
    for (int i = 0; i < MAXP; i++) {
      uint16_t rc = ST77XX_WHITE;
      if (i < sn) {
        snprintf(b, sizeof b, "%c%d: %5.1f %s  %5.1f %s", i == selIdx ? '>' : ' ', i + 1, sr[i], T(S_U_OHM), sl[i], T(S_U_L));
        if (i == selIdx) rc = ST77XX_YELLOW;
      }
      else if (i == 0) snprintf(b, sizeof b, "%s", T(S_NOPTS));
      else b[0] = 0;
      putText(8, 36 + i * 22, b, rc);
    }
    putText(8, 215, msgId != S_NONE ? T(msgId) : T(S_LIST_HINT), ST77XX_CYAN);
    putText(8, 250, T(S_LIST_FOOT), ST77XX_YELLOW);

  } else if (mode == CAL_ADD_R) {
    snprintf(b, sizeof b, "%6.1f", setVal);
    putBig(8, 50, 5, b, ST77XX_YELLOW);
    snprintf(b, sizeof b, "%s %s", T(S_U_OHM), follow ? T(S_FOLLOW) : T(S_MANUAL));
    putText(8, 100, b, ST77XX_WHITE);
    if (fault || isnan(rFast)) snprintf(b, sizeof b, "%s: ---", T(S_LIVE));
    else snprintf(b, sizeof b, "%s: %.1f %s", T(S_LIVE), rFast, T(S_U_OHM));
    putText(8, 135, b, ST77XX_WHITE);
    putText(8, 175, T(S_SETHAND), ST77XX_WHITE);
    putText(8, 250, T(S_FOOT_NEXT), ST77XX_CYAN);

  } else {   // CAL_ADD_L
    snprintf(b, sizeof b, "%6.1f", setVal);
    putBig(8, 50, 5, b, ST77XX_YELLOW);
    putText(8, 100, T(S_LITERS_NOW), ST77XX_WHITE);
    snprintf(b, sizeof b, "%s %.1f %s", T(S_AT), tmpR, T(S_U_OHM));
    putText(8, 135, b, ST77XX_WHITE);
    putText(8, 165, T(S_HOLD_FAST), ST77XX_WHITE);
    putText(8, 250, T(S_FOOT_ADD), ST77XX_CYAN);
  }
}

// ===== Arduino =====
void setup() {
  pinMode(BTN_MODE,  INPUT_PULLUP);
  pinMode(BTN_PLUS,  INPUT_PULLUP);
  pinMode(BTN_MINUS, INPUT_PULLUP);
  analogReadResolution(12);

  tft.init(240, 280);
  tft.setSPISpeed(TFT_SPI_HZ);
  tft.setRotation(0);
  tft.fillScreen(ST77XX_BLACK);

  u8g.begin(tft);
  u8g.setFont(u8g2_font_unifont_t_cyrillic);   // 16 px, латиниця + кирилиця (включно з і, ї, є, ґ)
  u8g.setFontMode(1);                          // прозорий фон (фон малюємо самі)
  u8g.setFontDirection(0);

  loadCal();
}

void loop() {
  int me = modeEvent();
  if (me == 1) onMode();
  else if (me == 2) onModeLong();
  int p = btnEvent(bPlus, true);   if (p) onTrim(+1, p == 2 ? millis() - bPlus.tPress : 0);
  int m = btnEvent(bMinus, true);  if (m) onTrim(-1, m == 2 ? millis() - bMinus.tPress : 0);

  uint32_t now = millis();
  if (now - tSample >= 20) { tSample = now; sampleSensor(); }
  uint32_t period = (mode == LOG) ? 700 : 150;
  if (needRedraw || now - tDraw >= period) { tDraw = now; draw(); }
}
