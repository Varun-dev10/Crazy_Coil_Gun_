/*
  3-stage coilgun controller - I2C 16x2 LCD + button settings menu

  Library: "LiquidCrystal I2C" by Frank de Brabander (Library Manager)

  PINOUT (Arduino Nano)
  --------------------------------------------------------
  D2  - Trigger button        (INPUT_PULLUP, active LOW)
  D3  - Charge button         (INPUT_PULLUP, active LOW)
  D4  - Coil 1 IGBT gate      D5 - Coil 2    D6 - Coil 3
  D7  - Bleed resistor gate   D8 - Boost converter EN
  D9  - LED charging  D10 - LED ready  D11 - LED firing  D12 - LED error
  A0  - Battery sense (10k/3.3k)
  A1..A3 - Cap bank 1..3 sense (890k/10k)
  A4  - LCD SDA     A5 - LCD SCL      (5V + GND to LCD backpack)
  A7  - Settings buttons (resistor ladder, see below)
  --------------------------------------------------------

  SETTINGS BUTTONS - 3 buttons on ONE pin (A7 is analog-only, so no pin to spare otherwise)
      5V --[10k]--+-- A7
                  +-- [1k]   -- UP   button -- GND
                  +-- [3.3k] -- DOWN button -- GND
                  +-- [10k]  -- MENU button -- GND
  The 10k pull-up to 5V is REQUIRED (A7 has no internal pull-up).

  USING THE MENU (only from IDLE, never while charged/ready/firing)
    MENU  = next item      UP/DOWN = change value (hold to repeat)
    Last item "Save+Exit": press UP/DOWN. Auto-saves after 20s idle.
    Settings are stored in EEPROM and survive power-off.
*/

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>

// ---------- PIN DEFS ----------
#define PIN_TRIG     2
#define PIN_CHG_BTN  3
#define PIN_COIL1    4
#define PIN_COIL2    5
#define PIN_COIL3    6
#define PIN_BLEED    7
#define PIN_BOOST    8
#define LED_CHG      9
#define LED_RDY      10
#define LED_FIRE     11
#define LED_ERR      12
#define PIN_BAT      A0
#define PIN_CAP1     A1
#define PIN_CAP2     A2
#define PIN_CAP3     A3
#define PIN_PAD      A7

// ---------- LCD ----------
#define LCD_ADDR     0x27      // try 0x3F if the screen stays blank
#define LCD_MS       250       // status refresh period
LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);

// ---------- DEFAULT / LIMITS FOR MENU SETTINGS ----------
#define CFG_MAGIC    0xA6
#define MS_MIN       1
#define MS_MAX       15
#define V_TARGET_MIN 250
#define V_TARGET_MAX 400       // keep this BELOW your capacitor voltage rating
#define V_TARGET_DEF 390
#define MENU_TIMEOUT 20000UL

// ---------- FIXED PARAMS ----------
#define V_OVERVOLT      450.0  // emergency dump if any bank hits this
#define V_BAT_LOW       10.5
#define CHARGE_TIMEOUT  15000
#define BLEED_MS        6000
#define V_SAFE          50.0   // bleed is "done" below this
#define BAT_DIV         4.030
#define CAP_DIV         90.0   // calibrate against a multimeter (LCD shows the reading)
#define VREF            5.00
#define DEBOUNCE        55

// Fire/refill thresholds follow the target voltage (390 -> 350 / 365, same as before)
#define V_MIN_FIRE   (cfg.vTarget - 40)
#define V_SAG_REFILL (cfg.vTarget - 25)

// ---------- SETTINGS (EEPROM) ----------
struct Settings {
  uint8_t  magic;
  uint8_t  ms[3];       // coil on-times
  uint8_t  d12, d23;    // inter-stage delays
  uint8_t  autoBleed;   // 1 = dump caps after every shot
  uint16_t vTarget;
} cfg;

void defaultSettings() {
  cfg.magic = CFG_MAGIC;
  cfg.ms[0] = 8; cfg.ms[1] = 7; cfg.ms[2] = 6;
  cfg.d12 = 5;   cfg.d23 = 4;
  cfg.autoBleed = 0;
  cfg.vTarget = V_TARGET_DEF;
}

void loadSettings() {
  EEPROM.get(0, cfg);
  bool ok = cfg.magic == CFG_MAGIC && cfg.autoBleed <= 1 &&
            cfg.vTarget >= V_TARGET_MIN && cfg.vTarget <= V_TARGET_MAX &&
            cfg.d12 >= MS_MIN && cfg.d12 <= MS_MAX &&
            cfg.d23 >= MS_MIN && cfg.d23 <= MS_MAX;
  for (int i = 0; i < 3; i++) ok = ok && cfg.ms[i] >= MS_MIN && cfg.ms[i] <= MS_MAX;
  if (!ok) defaultSettings();   // blank/corrupt EEPROM -> safe defaults
}

void saveSettings() { EEPROM.put(0, cfg); }   // put() only writes changed bytes

// ---------- STATE MACHINE ----------
#define ST_IDLE      0
#define ST_CHARGING  1
#define ST_READY     2
#define ST_FIRING    3
#define ST_BLEEDING  4
int sys_state = ST_IDLE;

float bat_v = 0, cap1_v = 0, cap2_v = 0, cap3_v = 0;

unsigned long t_charge_start = 0;
unsigned long t_bleed_start  = 0;
unsigned long t_last_lcd     = 0;
unsigned long t_step         = 0;   // micros() timestamp of current fire sub-step
unsigned long t_msg_until    = 0;   // popup message on LCD until this time
unsigned long t_err_led      = 0;
int  fstep = 0;
char bleed_reason[11] = "";

// menu state
bool in_menu = false;
uint8_t menu_item = 0;
unsigned long t_menu_act = 0;

// ---------- VOLTAGE HELPERS ----------
float readBat() {
  return (analogRead(PIN_BAT) * (VREF / 1023.0)) * BAT_DIV;
}

float readCap(int pin) {
  long sum = 0;
  for (int i = 0; i < 4; i++) { sum += analogRead(pin); delayMicroseconds(150); }
  return (sum / 4.0) * (VREF / 1023.0) * CAP_DIV;
}

void readAllVolts() {
  bat_v  = readBat();
  cap1_v = readCap(PIN_CAP1);
  cap2_v = readCap(PIN_CAP2);
  cap3_v = readCap(PIN_CAP3);
}

float minCap() { return min(cap1_v, min(cap2_v, cap3_v)); }
float maxCap() { return max(cap1_v, max(cap2_v, cap3_v)); }

// ---------- LCD HELPERS ----------
char lcdShown[2][17];   // cache: only rewrite a row when its text changed (I2C is slow)

void lcdLine(uint8_t row, const char* txt) {
  char buf[17];
  uint8_t i = 0;
  while (i < 16 && txt[i]) { buf[i] = txt[i]; i++; }
  while (i < 16) buf[i++] = ' ';
  buf[16] = 0;
  if (strcmp(buf, lcdShown[row]) != 0) {
    lcd.setCursor(0, row);
    lcd.print(buf);
    strcpy(lcdShown[row], buf);
  }
}

// Popup message that overrides the status screen for `ms` milliseconds (non-blocking)
void showMsg(const char* a, const char* b, unsigned int ms) {
  lcdLine(0, a);
  lcdLine(1, b);
  t_msg_until = millis() + ms;
}

// ---------- MENU ----------
enum { M_C1, M_C2, M_C3, M_D12, M_D23, M_VT, M_ABL, M_DIS, M_EXIT, M_COUNT };
const char* const MENU_NAME[M_COUNT] = {
  "Coil1 ms", "Coil2 ms", "Coil3 ms", "Dly1-2 ms", "Dly2-3 ms",
  "Target V", "AutoBleed", "Discharge", "Save+Exit"
};

void menuValue(char* v) {
  switch (menu_item) {
    case M_C1: case M_C2: case M_C3: snprintf(v, 8, "%d", cfg.ms[menu_item]); break;
    case M_D12:  snprintf(v, 8, "%d", cfg.d12);      break;
    case M_D23:  snprintf(v, 8, "%d", cfg.d23);      break;
    case M_VT:   snprintf(v, 8, "%d", cfg.vTarget);  break;
    case M_ABL:  strcpy(v, cfg.autoBleed ? "ON" : "OFF"); break;
    case M_DIS:  strcpy(v, "UP=go");   break;
    default:     strcpy(v, "UP=exit"); break;
  }
}

void enterMenu() {
  in_menu = true;
  menu_item = 0;
  t_menu_act = millis();
  t_msg_until = 0;
}

void exitMenu() {
  in_menu = false;
  saveSettings();
  showMsg("Settings saved", "", 1000);
}

// ---------- LED / COIL / POWER HELPERS ----------
void ledsOff() {
  digitalWrite(LED_CHG, LOW);
  digitalWrite(LED_RDY, LOW);
  digitalWrite(LED_FIRE, LOW);
  digitalWrite(LED_ERR, LOW);
}

void coilsOff() {
  digitalWrite(PIN_COIL1, LOW);
  digitalWrite(PIN_COIL2, LOW);
  digitalWrite(PIN_COIL3, LOW);
}

// Safe discharge from ANY state
void doBleed(const char* reason) {
  coilsOff();
  digitalWrite(PIN_BOOST, LOW);
  delay(5);                       // let IGBT fully close before switching
  digitalWrite(PIN_BLEED, HIGH);
  t_bleed_start = millis();
  sys_state = ST_BLEEDING;
  in_menu = false;
  ledsOff();
  strncpy(bleed_reason, reason, 10);
  bleed_reason[10] = 0;
}

// ---------- BUTTONS (edge-detected, debounced) ----------
struct Btn { bool stable, lastRaw; unsigned long tChange, tDown, tRep; };
Btn b_trig, b_chg, b_menu, b_up, b_down;
bool ev_trig, ev_chg, ev_menu, ev_up, ev_down;   // one-shot press events for this loop pass

// Returns true ONCE per press (and on auto-repeat if repeat=true while held)
bool btnUpdate(Btn &b, bool raw, bool repeat) {
  unsigned long now = millis();
  if (raw != b.lastRaw) { b.lastRaw = raw; b.tChange = now; }
  if (now - b.tChange >= DEBOUNCE && raw != b.stable) {
    b.stable = raw;
    if (raw) { b.tDown = b.tRep = now; return true; }
  }
  if (repeat && b.stable && now - b.tDown > 500 && now - b.tRep > 120) {
    b.tRep = now;
    return true;
  }
  return false;
}

// 0 = none, 1 = UP, 2 = DOWN, 3 = MENU  (resistor ladder on A7, 10k pull-up)
uint8_t readPad() {
  analogRead(PIN_PAD);            // discard first read after mux switch
  int a = analogRead(PIN_PAD);
  if (a > 900) return 0;
  if (a < 170) return 1;          // ~93  (1k)
  if (a < 380) return 2;          // ~254 (3.3k)
  if (a < 700) return 3;          // ~512 (10k)
  return 0;
}

void pollButtons() {
  uint8_t pad = readPad();
  ev_trig = btnUpdate(b_trig, digitalRead(PIN_TRIG)    == LOW, false);
  ev_chg  = btnUpdate(b_chg,  digitalRead(PIN_CHG_BTN) == LOW, false);
  ev_menu = btnUpdate(b_menu, pad == 3, false);
  ev_up   = btnUpdate(b_up,   pad == 1, true);
  ev_down = btnUpdate(b_down, pad == 2, true);
}

void initButtons() {   // treat buttons already held at boot as "not pressed"
  uint8_t pad = readPad();
  bool r[5] = { digitalRead(PIN_TRIG) == LOW, digitalRead(PIN_CHG_BTN) == LOW,
                pad == 3, pad == 1, pad == 2 };
  Btn* bs[5] = { &b_trig, &b_chg, &b_menu, &b_up, &b_down };
  for (int i = 0; i < 5; i++) { bs[i]->stable = bs[i]->lastRaw = r[i]; bs[i]->tChange = millis(); }
}

// ---------- LCD STATUS SCREENS ----------
void lcdUpdate() {
  if ((long)(t_msg_until - millis()) > 0) return;   // popup still showing

  char a[20], b[20];
  int bv = (int)(bat_v * 10 + 0.5);
  int c1 = (int)cap1_v, c2 = (int)cap2_v, c3 = (int)cap3_v, cm = (int)maxCap();

  if (in_menu) {
    char v[8];
    menuValue(v);
    snprintf(a, sizeof a, "SETTINGS     %d/%d", menu_item + 1, M_COUNT);
    snprintf(b, sizeof b, "%-10s%6s", MENU_NAME[menu_item], v);
  } else {
    switch (sys_state) {
      case ST_IDLE:
        snprintf(a, sizeof a, "IDLE  Bat:%d.%dV", bv / 10, bv % 10);
        if (cm > V_SAFE)                   snprintf(b, sizeof b, "Cap%3dV *HOT*", cm);
        else if ((millis() / 2500) % 2)    strcpy(b, "MENU = settings");
        else                               snprintf(b, sizeof b, "Cap%3dV CHG=arm", cm);
        break;
      case ST_CHARGING:
        snprintf(a, sizeof a, "CHARGING  %2d/%2ds",
                 (int)((millis() - t_charge_start) / 1000), CHARGE_TIMEOUT / 1000);
        snprintf(b, sizeof b, "%3d/%3d/%3d>%3dV", c1, c2, c3, (int)cfg.vTarget);
        break;
      case ST_READY:
        strcpy(a, "READY!  Pull TRIG");
        snprintf(b, sizeof b, "%3d/%3d/%3dV", c1, c2, c3);
        break;
      case ST_BLEEDING:
        snprintf(a, sizeof a, "BLEED:%s", bleed_reason);
        snprintf(b, sizeof b, "Max %3dV (<50V)", cm);
        break;
      default:
        strcpy(a, "** FIRING! **");
        b[0] = 0;
        break;
    }
  }
  lcdLine(0, a);
  lcdLine(1, b);
}

// ---------- SETUP ----------
void setup() {
  pinMode(PIN_COIL1, OUTPUT); digitalWrite(PIN_COIL1, LOW);
  pinMode(PIN_COIL2, OUTPUT); digitalWrite(PIN_COIL2, LOW);
  pinMode(PIN_COIL3, OUTPUT); digitalWrite(PIN_COIL3, LOW);
  pinMode(PIN_BLEED, OUTPUT); digitalWrite(PIN_BLEED, LOW);
  pinMode(PIN_BOOST, OUTPUT); digitalWrite(PIN_BOOST, LOW);
  pinMode(LED_CHG,  OUTPUT);  digitalWrite(LED_CHG,  LOW);
  pinMode(LED_RDY,  OUTPUT);  digitalWrite(LED_RDY,  LOW);
  pinMode(LED_FIRE, OUTPUT);  digitalWrite(LED_FIRE, LOW);
  pinMode(LED_ERR,  OUTPUT);  digitalWrite(LED_ERR,  LOW);
  pinMode(PIN_TRIG,    INPUT_PULLUP);
  pinMode(PIN_CHG_BTN, INPUT_PULLUP);

  loadSettings();

  lcd.init();
  lcd.backlight();
  Wire.setClock(400000);          // faster I2C = shorter LCD writes
  lcdLine(0, "GAUSS RIFLE");
  lcdLine(1, "Booting...");
  delay(800);

  // Startup safety bleed (caps may still hold charge). Blocking on purpose.
  digitalWrite(PIN_BLEED, HIGH);
  unsigned long boot_t = millis(), last = 0;
  while (millis() - boot_t < BLEED_MS) {
    digitalWrite(LED_ERR, (millis() / 200) % 2);
    if (millis() - last > 250) {
      last = millis();
      readAllVolts();
      char b[20];
      snprintf(b, sizeof b, "Wait %ds  Cap%3dV",
               (int)((BLEED_MS - (millis() - boot_t)) / 1000) + 1, (int)maxCap());
      lcdLine(0, "SAFETY DISCHARGE");
      lcdLine(1, b);
    }
    delay(10);
  }
  digitalWrite(PIN_BLEED, LOW);
  ledsOff();
  sys_state = ST_IDLE;
  initButtons();
  showMsg("System ready", "Press CHARGE", 1500);
}

// ---------- LOOP ----------
void loop() {
  // Firing is timing-critical: no ADC reads, no LCD/I2C traffic while it runs.
  if (sys_state == ST_FIRING) { state_firing(); return; }

  readAllVolts();
  pollButtons();

  if (millis() - t_last_lcd >= LCD_MS) { t_last_lcd = millis(); lcdUpdate(); }

  if (in_menu) { handleMenu(); return; }

  switch (sys_state) {
    case ST_IDLE:     state_idle();     break;
    case ST_CHARGING: state_charging(); break;
    case ST_READY:    state_ready();    break;
    case ST_BLEEDING: state_bleed();    break;
  }
}

// ---------- MENU HANDLER ----------
void handleMenu() {
  if (ev_menu || ev_up || ev_down) t_menu_act = millis();
  else if (millis() - t_menu_act > MENU_TIMEOUT) { exitMenu(); return; }

  if (ev_menu) menu_item = (menu_item + 1) % M_COUNT;

  int8_t dir = ev_up ? 1 : (ev_down ? -1 : 0);
  if (dir) {
    switch (menu_item) {
      case M_C1: case M_C2: case M_C3:
        cfg.ms[menu_item] = constrain(cfg.ms[menu_item] + dir, MS_MIN, MS_MAX); break;
      case M_D12: cfg.d12 = constrain(cfg.d12 + dir, MS_MIN, MS_MAX); break;
      case M_D23: cfg.d23 = constrain(cfg.d23 + dir, MS_MIN, MS_MAX); break;
      case M_VT:  cfg.vTarget = constrain((int)cfg.vTarget + dir * 5, V_TARGET_MIN, V_TARGET_MAX); break;
      case M_ABL: cfg.autoBleed ^= 1; break;
      case M_DIS:
        if (dir > 0) { exitMenu(); doBleed("MANUAL"); return; }
        break;
      case M_EXIT: exitMenu(); return;
    }
  }
  if (ev_menu || dir) lcdUpdate();   // respond instantly instead of waiting for the 250ms tick
}

// ---------- STATE: IDLE ----------
void state_idle() {
  ledsOff();
  if ((long)(t_err_led - millis()) > 0) digitalWrite(LED_ERR, (millis() / 80) % 2);

  if (ev_menu) { enterMenu(); return; }

  if (ev_chg) {
    if (bat_v < V_BAT_LOW && bat_v > 3.0) {   // >3.0 = sense wire is connected
      char b[20];
      int bv = (int)(bat_v * 10 + 0.5);
      snprintf(b, sizeof b, "LOW BATT %d.%dV", bv / 10, bv % 10);
      showMsg(b, "Charging anyway", 1500);
    }
    digitalWrite(PIN_BOOST, HIGH);
    t_charge_start = millis();
    sys_state = ST_CHARGING;
    return;
  }

  if (ev_trig) {
    showMsg("NOT CHARGED!", "Press CHARGE", 1500);
    t_err_led = millis() + 640;
  }
}

// ---------- STATE: CHARGING ----------
void state_charging() {
  digitalWrite(LED_CHG, (millis() / 150) % 2);
  char b[20];

  if (maxCap() > V_OVERVOLT) {
    snprintf(b, sizeof b, "Max %3dV dumping", (int)maxCap());
    showMsg("! OVERVOLTAGE !", b, 4000);
    doBleed("OVERVOLT");
    return;
  }

  if (millis() - t_charge_start > CHARGE_TIMEOUT) {
    snprintf(b, sizeof b, "Min cap %3dV", (int)minCap());
    showMsg("CHARGE TIMEOUT", b, 4000);
    doBleed("TIMEOUT");
    return;
  }

  if (minCap() >= cfg.vTarget) {      // minCap = ALL banks reached target
    digitalWrite(PIN_BOOST, LOW);
    sys_state = ST_READY;
    return;
  }

  if (ev_chg) { doBleed("ABORT"); return; }
}

// ---------- STATE: READY ----------
void state_ready() {
  digitalWrite(LED_RDY, HIGH);
  digitalWrite(LED_CHG, LOW);

  if (minCap() < V_SAG_REFILL) {      // caps leak - top up
    digitalWrite(PIN_BOOST, HIGH);
    t_charge_start = millis();
    sys_state = ST_CHARGING;
    return;
  }

  if (ev_trig) {
    if (minCap() < V_MIN_FIRE) {
      char b[20];
      snprintf(b, sizeof b, "%3dV need %3dV", (int)minCap(), (int)V_MIN_FIRE);
      showMsg("LOW CHARGE", b, 1500);
      return;
    }
    digitalWrite(PIN_BOOST, LOW);     // stop charging BEFORE firing
    delay(2);
    ledsOff();
    digitalWrite(LED_FIRE, HIGH);
    fstep = 1;
    sys_state = ST_FIRING;
    return;
  }

  if (ev_chg) doBleed("MANUAL");      // charge button while ready = discharge
}

// ---------- STATE: FIRING (non-blocking, microsecond timed) ----------
//  1: coil1 ON -> 2: wait ms[0], OFF -> 3: wait d12, coil2 ON -> 4: wait ms[1], OFF
//  -> 5: wait d23, coil3 ON -> 6: wait ms[2], OFF, done
void endFire() {
  coilsOff();
  fstep = 0;
  ledsOff();
  sys_state = ST_IDLE;
  readAllVolts();                     // fresh readings of what's left in the caps
  char b[20];
  snprintf(b, sizeof b, "%3d/%3d/%3dV", (int)cap1_v, (int)cap2_v, (int)cap3_v);
  showMsg("FIRED! Caps left", b, 3000);
  if (cfg.autoBleed) doBleed("AUTO");
}

void state_firing() {
  unsigned long now = micros();

  switch (fstep) {
    case 1:
      digitalWrite(PIN_COIL1, HIGH);
      fstep = 2; t_step = now;
      break;
    case 2:
      if (now - t_step >= cfg.ms[0] * 1000UL) {
        digitalWrite(PIN_COIL1, LOW);
        fstep = 3; t_step = now;
      }
      break;
    case 3:
      if (now - t_step >= cfg.d12 * 1000UL) {
        digitalWrite(PIN_COIL2, HIGH);
        fstep = 4; t_step = now;
      }
      break;
    case 4:
      if (now - t_step >= cfg.ms[1] * 1000UL) {
        digitalWrite(PIN_COIL2, LOW);
        fstep = 5; t_step = now;
      }
      break;
    case 5:
      if (now - t_step >= cfg.d23 * 1000UL) {
        digitalWrite(PIN_COIL3, HIGH);
        fstep = 6; t_step = now;
      }
      break;
    case 6:
      if (now - t_step >= cfg.ms[2] * 1000UL) {
        digitalWrite(PIN_COIL3, LOW);
        endFire();
      }
      break;
    default:
      coilsOff();
      endFire();
      break;
  }
}

// ---------- STATE: BLEEDING ----------
void state_bleed() {
  digitalWrite(LED_ERR, (millis() / 300) % 2);

  if (millis() - t_bleed_start >= BLEED_MS) {
    if (minCap() > V_SAFE) {          // still too high - keep bleeding
      t_bleed_start = millis();
      return;
    }
    digitalWrite(PIN_BLEED, LOW);
    ledsOff();
    sys_state = ST_IDLE;
    showMsg("DISCHARGE DONE", "System safe", 2000);
  }
}
