/* ============================================================
   CPE 301 - Embedded Systems Design
   Final Project Part 3 : An Automatic Light Switch Helper

   Team: Gyemyeong Lee, Kevin Meneses
   Board: Arduino Mega 2560 (ATmega2560)

   NO Arduino libraries are used. Everything is register level:
     GPIO    - DDRx / PORTx / PINx
     ADC     - ADMUX / ADCSRA
     UART0   - UBRR0 / UCSR0x / UDR0
     Timer2  - CTC, 1 ms system tick (our own millis() replacement)
     Timer1  - Fast PWM (ICR1 top), 50 Hz servo signal on OC1A
     INT4/5  - our own ISRs for the ON button and the sound sensor
     LCD     - our own HD44780 4-bit driver on PORTA
     RTC     - our own TWI (I2C) driver for the DS1307

   No pinMode(), digitalRead(), digitalWrite(), delay(),
   analogRead(), millis() or Serial library call appears anywhere.

   PIN MAP
   A0  PF0  Light sensor module  AO    (ADC channel 0)
   D2  PE4  ON button                  (INT4, own ISR)
   D3  PE5  Sound sensor module  DO    (INT5, own ISR)
   D4  PG5  LED1  OFF      (red)
   D5  PE3  LED2  IDLE     (yellow)
   D6  PH3  LED3  ACTIVE   (green)
   D7  PH4  LED4  ERROR    (blue)
   D8  PH5  PIR HC-SR501   OUT         (polled)
   D11 PB5  Servo SG90     PWM         (OC1A)
   D18 PD3  OFF button                 (polled)
   D19 PD2  RESET button               (polled)
   D20 PD1  RTC DS1307     SDA
   D21 PD0  RTC DS1307     SCL
   D22 PA0  LCD RS      D23 PA1  LCD E
   D24 PA2  LCD D4      D25 PA3  LCD D5
   D26 PA4  LCD D6      D27 PA5  LCD D7

   SYSTEM HEALTH CHECK -> ERROR state
   Every loop the system verifies that each peripheral is wired and
   behaving. Any of these faults drives the machine into ERROR:

     RTC I2C fault    the DS1307 stops acknowledging on the bus
                      (SDA or SCL wire pulled)            <- 0.5 s
     LDR out of range reading <=5 or >=900                <- 1.5 s
                      (signal shorted, or sensor unpowered)
     LDR unstable     8 sample-to-sample jumps over 300 counts
                      (analog line disconnected, input floating)
     LDR frozen       reading does not move at all        <- 30 s
     SOUND stuck      comparator output latched high      <- 5 s
     PIR stuck        motion output never releases        <- 10 min

   The LCD shows which check failed. Only RESET clears the state.

   SETUP SWITCHES
     SERVO_SETUP_MODE 1 -> parks the horn at SERVO_CENTER
     RTC_SET_TIME     1 -> writes RTC_SET_H/M/S into the DS1307 once
     LED_TEST         1 -> flashes all four LEDs at boot
     DEMO_MODE        1 -> shortens the motion timeout for filming
   SET DEMO_MODE BACK TO 0 BEFORE SUBMITTING.
   ============================================================ */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

/* ---------------- setup switches ---------------- */
#define SERVO_SETUP_MODE    0
#define RTC_SET_TIME        0
#define RTC_SET_H           12
#define RTC_SET_M           0
#define RTC_SET_S           0

#define LED_TEST            0
#define DEMO_MODE           0

/* ---------------- tunable constants ---------------- */
#define DARK_THRESHOLD      350      // ADC below this = dark enough
#if DEMO_MODE
  #define MOTION_TIMEOUT_MS 10000UL
#else
  #define MOTION_TIMEOUT_MS 60000UL
#endif
#define CLAP_LOCKOUT_MS     120UL
#define CLAP_MIN_GAP_MS     150UL
#define CLAP_MAX_GAP_MS     800UL
#define SERVO_MUTE_MS       400UL
#define BTN_DEBOUNCE_MS     200UL
#define LCD_REPAINT_MS      300UL    // panel repainted often (self-heal)
#define LCD_DATA_PERIOD_MS  60000UL  // sensor values refreshed once a minute
#define REPORT_PERIOD_MS    60000UL  // sensor readings logged every 1 minute
#define LDR_REPORT_DELTA    20

/* ---------------- health check thresholds ---------------- */
#define ADC_LOW_FAULT       5
#define ADC_HIGH_FAULT      900
#define ADC_RAIL_FAULT_MS   1500UL
#define ADC_JUMP_FAULT      300
#define ADC_JUMP_COUNT      8
#define ADC_FROZEN_FAULT_MS 30000UL
#define SOUND_STUCK_MS      5000UL
#define PIR_STUCK_MS        600000UL
#define RTC_CHECK_MS        500UL
#define RTC_FAIL_COUNT      3

#define SERVO_CENTER        90
#define SERVO_SWING         30
#define SERVO_ON_POS        (SERVO_CENTER - SERVO_SWING)
#define SERVO_OFF_POS       (SERVO_CENTER + SERVO_SWING)
#define SERVO_HOLD_MS       600UL

/* ---------------- state machine type ---------------- */
typedef enum { ST_OFF = 0, ST_IDLE, ST_ACTIVE, ST_ERROR } State;
static State state = ST_OFF;

/* ============================================================
   System tick : Timer2 CTC, 1 kHz
   ============================================================ */
volatile uint32_t g_ms = 0;

ISR(TIMER2_COMPA_vect) { g_ms++; }

static inline uint32_t msNow(void) {
  uint32_t v;
  uint8_t s = SREG;
  cli();
  v = g_ms;
  SREG = s;
  return v;
}

static void tickInit(void) {
  TCCR2A = (1 << WGM21);
  TCCR2B = (1 << CS22);
  OCR2A  = 249;                       // 16 MHz / 64 / 250 = 1000 Hz
  TIMSK2 = (1 << OCIE2A);
}

/* ============================================================
   USART0 : 9600 8N1, transmit only
   ============================================================ */
static void uartInit(uint32_t baud) {
  uint16_t ubrr = (uint16_t)((F_CPU / 16UL / baud) - 1UL);
  UBRR0H = (uint8_t)(ubrr >> 8);
  UBRR0L = (uint8_t)ubrr;
  UCSR0A = 0;
  UCSR0B = (1 << TXEN0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

static void uartPutc(char c) {
  while (!(UCSR0A & (1 << UDRE0)));
  UDR0 = (uint8_t)c;
}

static void uartPuts(const char *s) {
  while (*s) uartPutc(*s++);
}

/* ============================================================
   ADC : channel 0, AVCC reference, prescaler 128
   ============================================================ */
static void adcInit(void) {
  ADMUX  = (1 << REFS0);
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
  ADCSRB = 0;
  DIDR0 |= (1 << ADC0D);
}

static uint16_t adcRead(uint8_t ch) {
  ADMUX = (uint8_t)((ADMUX & 0xE0) | (ch & 0x07));
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC));
  return ADC;
}

/* ============================================================
   GPIO
   ============================================================ */
static void gpioInit(void) {
  DDRG |=  (1 << PG5);
  DDRE |=  (1 << PE3);
  DDRH |=  (1 << PH3) | (1 << PH4);
  DDRH &= ~(1 << PH5);
  DDRE &= ~((1 << PE4) | (1 << PE5));
  DDRD &= ~((1 << PD3) | (1 << PD2));
  // external 10k pull-downs on the breadboard, no internal pull-ups
}

static inline bool pirMotion(void)  { return (PINH & (1 << PH5)) != 0; }
static inline bool soundLevel(void) { return (PINE & (1 << PE5)) != 0; }
static inline bool offRaw(void)     { return (PIND & (1 << PD3)) != 0; }
static inline bool rstRaw(void)     { return (PIND & (1 << PD2)) != 0; }

static void ledsSet(State s) {
  PORTG &= (uint8_t)~(1 << PG5);
  PORTE &= (uint8_t)~(1 << PE3);
  PORTH &= (uint8_t)~((1 << PH3) | (1 << PH4));
  switch (s) {
    case ST_OFF:    PORTG |= (1 << PG5); break;
    case ST_IDLE:   PORTE |= (1 << PE3); break;
    case ST_ACTIVE: PORTH |= (1 << PH3); break;
    case ST_ERROR:  PORTH |= (1 << PH4); break;
  }
}

/* ============================================================
   HD44780 LCD, 4-bit : RS=PA0  E=PA1  D4..D7=PA2..PA5
   ============================================================ */
#define LCD_RS    (1 << PA0)
#define LCD_E     (1 << PA1)
#define LCD_DATA  0x3C

static void lcdNibble(uint8_t nib) {
  PORTA = (uint8_t)((PORTA & (uint8_t)~LCD_DATA) |
                    (uint8_t)((nib & 0x0F) << 2));
  PORTA |= LCD_E;
  _delay_us(1);
  PORTA &= (uint8_t)~LCD_E;
  _delay_us(50);
}

static void lcdSend(uint8_t val, bool rs) {
  if (rs) PORTA |= LCD_RS; else PORTA &= (uint8_t)~LCD_RS;
  lcdNibble((uint8_t)(val >> 4));
  lcdNibble((uint8_t)(val & 0x0F));
}

static void lcdCmd(uint8_t c)  { lcdSend(c, false); }
static void lcdChar(uint8_t d) { lcdSend(d, true);  }

static void lcdInit(void) {
  DDRA  |= 0x3F;
  PORTA &= (uint8_t)~0x3F;
  _delay_ms(50);
  lcdNibble(0x03); _delay_ms(5);
  lcdNibble(0x03); _delay_us(150);
  lcdNibble(0x03); _delay_us(150);
  lcdNibble(0x02); _delay_us(150);
  lcdCmd(0x28);
  lcdCmd(0x08);
  lcdCmd(0x01); _delay_ms(2);
  lcdCmd(0x06);
  lcdCmd(0x0C);
}

static void lcdCursor(uint8_t col, uint8_t row) {
  lcdCmd((uint8_t)(0x80 | (row ? 0x40 : 0x00) | col));
}

static void lcdPuts(const char *s) {
  while (*s) lcdChar((uint8_t)(*s++));
}

/* ============================================================
   Servo : Timer1 Fast PWM, ICR1 top, 50 Hz on OC1A (D11)
   ============================================================ */
static void servoInit(void) {
  DDRB  |= (1 << PB5);
  PORTB &= (uint8_t)~(1 << PB5);
  TCCR1A = (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
  ICR1   = 39999;                             // 20 ms period
  OCR1A  = 3000;                              // 1500 us (center)
}

static void servoWrite(uint8_t angle) {
  if (angle > 180) angle = 180;
  OCR1A   = (uint16_t)(1200UL + ((uint32_t)angle * 20UL));
  TCCR1A |= (1 << COM1A1);
}

static void servoRelease(void) {
  TCCR1A &= (uint8_t)~(1 << COM1A1);
  PORTB  &= (uint8_t)~(1 << PB5);
}

/* ============================================================
   TWI (I2C) master + DS1307 real-time clock
   ============================================================ */
#define DS1307_ADDR  0x68

static bool rtcOk = false;

static void twiInit(void) {
  TWSR = 0x00;
  TWBR = 72;                                  // 100 kHz @ 16 MHz
  TWCR = (1 << TWEN);
}

static bool twiWaitFlag(void) {
  uint16_t guard = 0;
  while (!(TWCR & (1 << TWINT))) {
    if (++guard > 10000) return false;        // bus not responding
  }
  return true;
}

static bool twiStart(uint8_t slaRw) {
  TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
  if (!twiWaitFlag()) return false;
  TWDR = slaRw;
  TWCR = (1 << TWINT) | (1 << TWEN);
  if (!twiWaitFlag()) return false;
  uint8_t st = TWSR & 0xF8;
  return (st == 0x18) || (st == 0x40);
}

static void twiStop(void) {
  TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
}

static bool twiWrite(uint8_t d) {
  TWDR = d;
  TWCR = (1 << TWINT) | (1 << TWEN);
  if (!twiWaitFlag()) return false;
  return (TWSR & 0xF8) == 0x28;
}

static uint8_t twiReadAck(void) {
  TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA);
  twiWaitFlag();
  return TWDR;
}

static uint8_t twiReadNack(void) {
  TWCR = (1 << TWINT) | (1 << TWEN);
  twiWaitFlag();
  return TWDR;
}

static uint8_t bcd2dec(uint8_t b) { return (uint8_t)((b >> 4) * 10 + (b & 0x0F)); }
static uint8_t dec2bcd(uint8_t d) { return (uint8_t)(((d / 10) << 4) | (d % 10)); }

static bool rtcReadTime(uint8_t *h, uint8_t *m, uint8_t *s) {
  if (!twiStart(DS1307_ADDR << 1))        { twiStop(); return false; }
  if (!twiWrite(0x00))                    { twiStop(); return false; }
  if (!twiStart((DS1307_ADDR << 1) | 1))  { twiStop(); return false; }
  uint8_t r0 = twiReadAck();
  uint8_t r1 = twiReadAck();
  uint8_t r2 = twiReadNack();
  twiStop();
  *s = bcd2dec((uint8_t)(r0 & 0x7F));
  *m = bcd2dec((uint8_t)(r1 & 0x7F));
  *h = bcd2dec((uint8_t)(r2 & 0x3F));
  return true;
}

static bool rtcWriteTime(uint8_t h, uint8_t m, uint8_t s) {
  if (!twiStart(DS1307_ADDR << 1)) { twiStop(); return false; }
  twiWrite(0x00);
  twiWrite((uint8_t)(dec2bcd(s) & 0x7F));
  twiWrite(dec2bcd(m));
  twiWrite((uint8_t)(dec2bcd(h) & 0x3F));
  twiStop();
  return true;
}

static bool rtcInit(void) {
  if (!twiStart(DS1307_ADDR << 1))        { twiStop(); return false; }
  if (!twiWrite(0x00))                    { twiStop(); return false; }
  if (!twiStart((DS1307_ADDR << 1) | 1))  { twiStop(); return false; }
  uint8_t r0 = twiReadNack();
  twiStop();
  if (r0 & 0x80) {
    if (!twiStart(DS1307_ADDR << 1)) { twiStop(); return false; }
    twiWrite(0x00);
    twiWrite((uint8_t)(r0 & 0x7F));
    twiStop();
  }
  return true;
}

/* ============================================================
   State names and timestamped logging
   ============================================================ */
static const char* stateName(State s) {
  switch (s) {
    case ST_OFF:    return "System OFF  ";
    case ST_IDLE:   return "IDLE        ";
    case ST_ACTIVE: return "ACTIVE      ";
    default:        return "SYSTEM ERROR";
  }
}

static const char* stateShort(State s) {
  switch (s) {
    case ST_OFF:    return "OFF";
    case ST_IDLE:   return "IDLE";
    case ST_ACTIVE: return "ACTIVE";
    default:        return "ERROR";
  }
}

static void logEvent(const char *msg) {
  char buf[96];
  uint8_t h, m, s;
  if (rtcOk && rtcReadTime(&h, &m, &s)) {
    snprintf(buf, sizeof(buf), "%02u:%02u:%02u - %s\r\n",
             (unsigned)h, (unsigned)m, (unsigned)s, msg);
  } else {
    uint32_t up = msNow() / 1000UL;
    snprintf(buf, sizeof(buf), "+%02u:%02u:%02u - %s\r\n",
             (unsigned)(up / 3600UL), (unsigned)((up / 60UL) % 60UL),
             (unsigned)(up % 60UL), msg);
  }
  uartPuts(buf);
}

/* ============================================================
   External interrupts : our own ISRs
   ============================================================ */
volatile bool     onPressFlag   = false;
volatile uint32_t lastOnMs      = 0;

volatile uint32_t lastClapMs    = 0;
volatile uint8_t  clapCount     = 0;
volatile bool     clapPairFlag  = false;
volatile uint32_t soundMuteTill = 0;

ISR(INT4_vect) {                              // D2  ON (start) button
  uint32_t t = g_ms;
  if (t - lastOnMs < BTN_DEBOUNCE_MS) return;
  lastOnMs    = t;
  onPressFlag = true;
}

ISR(INT5_vect) {                              // D3  sound sensor
  uint32_t t = g_ms;
  if (t < soundMuteTill) return;
  if (t - lastClapMs < CLAP_LOCKOUT_MS) return;

  if (clapCount == 1 &&
      (t - lastClapMs) >= CLAP_MIN_GAP_MS &&
      (t - lastClapMs) <= CLAP_MAX_GAP_MS) {
    clapPairFlag = true;
    clapCount    = 0;
  } else {
    clapCount = 1;
  }
  lastClapMs = t;
}

static void extIntInit(void) {
  EICRB |= (1 << ISC41) | (1 << ISC40);
  EICRB |= (1 << ISC51) | (1 << ISC50);
  EIFR   = (1 << INTF4) | (1 << INTF5);
  EIMSK |= (1 << INT4)  | (1 << INT5);
}

/* ============================================================
   Actuator : fork sweeps the toggle lever, then releases
   ============================================================ */
static uint8_t  servoPhase = 0;
static uint32_t servoT0    = 0;

static void actuatorDisable(void) {
  servoRelease();
  servoPhase = 0;
  logEvent("ACTUATOR OFF - disabled");
}

static void actuatorFlip(bool turnOn) {
  if (state == ST_ERROR) return;
  servoWrite(turnOn ? SERVO_ON_POS : SERVO_OFF_POS);
  servoPhase = 1;
  servoT0    = msNow();
  logEvent(turnOn ? "ACTUATOR ON - pushing lever UP"
                  : "ACTUATOR ON - pushing lever DOWN");
}

static void actuatorTask(void) {
  if (servoPhase == 0) return;
  uint32_t t = msNow();
  if ((t - servoT0) >= SERVO_HOLD_MS) {
    servoRelease();
    servoPhase    = 0;
    soundMuteTill = t + SERVO_MUTE_MS;
    logEvent("ACTUATOR OFF - servo released");
  }
}

/* ============================================================
   System health check -> ERROR state
   Every peripheral is verified on every pass of the main loop.
   ============================================================ */
static uint16_t ldrValue     = 0;
static uint16_t ldrLast      = 0xFFFF;
static uint32_t ldrChangedMs = 0;
static uint32_t ldrRailSince = 0;
static bool     ldrAtRail    = false;
static uint16_t ldrPrev      = 0xFFFF;
static uint8_t  ldrJumps     = 0;
static uint32_t sndHighSince = 0;
static uint32_t pirHighSince = 0;
static uint32_t rtcCheckMs   = 0;
static uint8_t  rtcFails     = 0;

static const char *faultLong  = "";
static const char *faultShort = "                ";

static void setFault(const char *lng, const char *shrt) {
  faultLong  = lng;
  faultShort = shrt;
}

static bool systemFault(uint32_t t) {

  /* --- RTC on the I2C bus: a module wire came loose ---------- */
  if (rtcOk) {
    if ((t - rtcCheckMs) >= RTC_CHECK_MS) {
      rtcCheckMs = t;
      uint8_t hh, mm, ss;
      if (rtcReadTime(&hh, &mm, &ss)) rtcFails = 0;
      else if (rtcFails < 255)        rtcFails++;
    }
    if (rtcFails >= RTC_FAIL_COUNT) {
      setFault("ERROR - RTC not responding on I2C bus", "RTC I2C fault   ");
      return true;
    }
  }

  /* --- light sensor stuck at a rail --------------------------- */
  if (ldrValue <= ADC_LOW_FAULT || ldrValue >= ADC_HIGH_FAULT) {
    if (!ldrAtRail) { ldrAtRail = true; ldrRailSince = t; }
    if (t - ldrRailSince > ADC_RAIL_FAULT_MS) {
      setFault("ERROR - light sensor out of range", "LDR out of range");
      return true;
    }
  } else {
    ldrAtRail = false;
  }

  /* --- light sensor line floating (wild swings) --------------- */
  if (ldrPrev != 0xFFFF) {
    uint16_t d = (ldrValue > ldrPrev) ? (uint16_t)(ldrValue - ldrPrev)
                                      : (uint16_t)(ldrPrev - ldrValue);
    if (d > ADC_JUMP_FAULT) { if (ldrJumps < 255) ldrJumps++; }
    else if (ldrJumps > 0)  { ldrJumps--; }
  }
  ldrPrev = ldrValue;
  if (ldrJumps >= ADC_JUMP_COUNT) {
    setFault("ERROR - light sensor line unstable", "LDR unstable    ");
    return true;
  }

  /* --- light sensor reading never moves ----------------------- */
  if (ldrValue != ldrLast) { ldrLast = ldrValue; ldrChangedMs = t; }
  if (t - ldrChangedMs > ADC_FROZEN_FAULT_MS) {
    setFault("ERROR - light sensor reading frozen", "LDR frozen      ");
    return true;
  }

  /* --- sound sensor comparator latched high ------------------- */
  if (soundLevel()) {
    if (sndHighSince == 0) sndHighSince = t;
    if (t - sndHighSince > SOUND_STUCK_MS) {
      setFault("ERROR - sound sensor stuck active", "SOUND stuck     ");
      return true;
    }
  } else {
    sndHighSince = 0;
  }

  /* --- PIR output never releases ------------------------------ */
  if (pirMotion()) {
    if (pirHighSince == 0) pirHighSince = t;
    if (t - pirHighSince > PIR_STUCK_MS) {
      setFault("ERROR - PIR output stuck high", "PIR stuck       ");
      return true;
    }
  } else {
    pirHighSince = 0;
  }

  return false;
}

/* ============================================================
   Display and reporting
   ============================================================ */
static bool     lcdDirty  = true;
static uint32_t lcdLastMs = 0;
static uint32_t lcdDataMs = 0;
static uint16_t shownLdr  = 0;
static char     shownPir  = 'N';
static char     shownSnd  = '0';
static bool     shownInit = false;

static void lcdTask(uint32_t t) {
  /* sensor values are latched once per minute (assignment requirement) */
  if (!shownInit || (t - lcdDataMs) >= LCD_DATA_PERIOD_MS) {
    lcdDataMs = t;
    shownInit = true;
    shownLdr  = ldrValue;
    shownPir  = pirMotion()  ? 'Y' : 'N';
    shownSnd  = soundLevel() ? '1' : '0';
    lcdDirty  = true;
  }

  /* the panel itself is repainted often so a glitch cannot blank it */
  if (!lcdDirty && (t - lcdLastMs) < LCD_REPAINT_MS) return;
  lcdLastMs = t;
  lcdDirty  = false;

  lcdCursor(0, 0);
  lcdPuts(stateName(state));

  char line[17];
  if (state == ST_ERROR) {
    snprintf(line, sizeof(line), "%s", faultShort);
  } else if (state == ST_OFF) {
    snprintf(line, sizeof(line), "Press ON        ");
  } else {
    snprintf(line, sizeof(line), "L:%4u M:%c S:%c ",
             (unsigned)shownLdr, shownPir, shownSnd);
  }
  lcdCursor(0, 1);
  lcdPuts(line);
}

static void periodicReport(uint32_t t) {
  static uint32_t last = 0;
  if ((t - last) < REPORT_PERIOD_MS) return;
  last = t;
  if (state == ST_OFF) return;

  char msg[72];
  snprintf(msg, sizeof(msg), "READING  state=%-6s LDR=%4u PIR=%c",
           stateShort(state), (unsigned)ldrValue, pirMotion() ? 'Y' : 'N');
  logEvent(msg);
}

static void changeReport(void) {
  static State    lastState = ST_ERROR;
  static uint16_t lastLdr   = 0;
  static bool     lastPir   = false;
  static bool     first     = true;

  bool     pir   = pirMotion();
  uint16_t delta = (ldrValue > lastLdr) ? (uint16_t)(ldrValue - lastLdr)
                                        : (uint16_t)(lastLdr - ldrValue);

  if (!(first || state != lastState || pir != lastPir ||
        delta > LDR_REPORT_DELTA)) return;

  first     = false;
  lastState = state;
  lastLdr   = ldrValue;
  lastPir   = pir;

  char msg[72];
  snprintf(msg, sizeof(msg), "CHANGE   state=%-6s LDR=%4u PIR=%c",
           stateShort(state), (unsigned)ldrValue, pir ? 'Y' : 'N');
  logEvent(msg);
}

/* ============================================================
   State transitions
   ============================================================ */
static uint32_t lastMotionMs = 0;

static void clearRuntime(void) {
  uint8_t s = SREG; cli();
  clapCount    = 0;
  clapPairFlag = false;
  onPressFlag  = false;
  SREG = s;
  lastMotionMs = msNow();
  ldrChangedMs = msNow();
  ldrAtRail    = false;
  ldrJumps     = 0;
  ldrPrev      = 0xFFFF;
  sndHighSince = 0;
  pirHighSince = 0;
  rtcFails     = 0;
}

static void enterState(State s) {
  if (s == state) return;
  if (s == ST_ERROR || s == ST_OFF) actuatorDisable();
  state = s;
  ledsSet(s);
  lcdDirty = true;
  switch (s) {
    case ST_OFF:    logEvent("OFF state entered");    break;
    case ST_IDLE:   logEvent("IDLE state entered");   break;
    case ST_ACTIVE: logEvent("ACTIVE state entered"); break;
    case ST_ERROR:  logEvent(faultLong);              break;
  }
}

/* ============================================================
   setup / loop
   ============================================================ */
void setup(void) {
  cli();
  gpioInit();
  tickInit();
  adcInit();
  uartInit(9600);
  servoInit();
  extIntInit();
  sei();

  lcdInit();
  twiInit();

#if SERVO_SETUP_MODE
  lcdCursor(0, 0); lcdPuts("SERVO SETUP     ");
  lcdCursor(0, 1); lcdPuts("Parked at center");
  uartPuts("\r\nSERVO SETUP MODE - horn parked at center\r\n");
  servoWrite(SERVO_CENTER);
  for (;;) { }
#endif

  rtcOk = rtcInit();

#if RTC_SET_TIME
  if (rtcOk) {
    rtcWriteTime(RTC_SET_H, RTC_SET_M, RTC_SET_S);
    uartPuts("RTC time written\r\n");
  }
#endif

  uartPuts("\r\n=== Automatic Light Switch Helper ===\r\n");
  uartPuts("CPE 301 Final Project - Gyemyeong Lee, Kevin Meneses\r\n");
  uartPuts(rtcOk ? "RTC DS1307 OK\r\n" : "RTC not found - using uptime\r\n");
  uartPuts("Health checks: RTC bus, LDR range/stability, SOUND, PIR\r\n");

#if LED_TEST
  uartPuts("LED TEST: red, yellow, green, blue\r\n");
  lcdCursor(0, 0); lcdPuts("LED TEST        ");
  lcdCursor(0, 1); lcdPuts("R - Y - G - B   ");
  ledsSet(ST_OFF);    _delay_ms(1000);
  ledsSet(ST_IDLE);   _delay_ms(1000);
  ledsSet(ST_ACTIVE); _delay_ms(1000);
  ledsSet(ST_ERROR);  _delay_ms(2000);
#endif
#if DEMO_MODE
  uartPuts("*** DEMO MODE - motion timeout shortened to 10 s ***\r\n");
#endif

  ledsSet(ST_OFF);
  clearRuntime();
  lcdDirty = true;
  logEvent("System start - OFF state entered");
}

void loop(void) {
  uint32_t t = msNow();

  ldrValue   = adcRead(0);
  bool fault = systemFault(t);

  /* polled buttons, edge detected and debounced */
  static bool     offPrev = false, rstPrev = false;
  static uint32_t offMs = 0, rstMs = 0;
  bool offNow = offRaw(), rstNow = rstRaw();

  bool offEdge = false, rstEdge = false;
  if (offNow && !offPrev && (t - offMs) > BTN_DEBOUNCE_MS) { offEdge = true; offMs = t; }
  if (rstNow && !rstPrev && (t - rstMs) > BTN_DEBOUNCE_MS) { rstEdge = true; rstMs = t; }
  offPrev = offNow;
  rstPrev = rstNow;

  if (offEdge) {                               // OFF: from any state
    logEvent("BUTTON: OFF pressed");
    clearRuntime();
    enterState(ST_OFF);
  } else if (rstEdge) {                        // RESET: back to IDLE
    logEvent("BUTTON: RESET pressed");
    clearRuntime();
    enterState(ST_IDLE);
  } else {
    switch (state) {

      case ST_OFF:                             // only the ON interrupt leaves
        if (onPressFlag) {
          logEvent("BUTTON: ON pressed");
          clearRuntime();
          enterState(ST_IDLE);
        }
        break;

      case ST_IDLE:
        onPressFlag = false;
        if (fault) {
          enterState(ST_ERROR);
        } else if (clapPairFlag && ldrValue < DARK_THRESHOLD) {
          clapPairFlag = false;
          actuatorFlip(true);                  // lever UP -> light ON
          lastMotionMs = t;
          enterState(ST_ACTIVE);
        } else {
          clapPairFlag = false;                // claps ignored while bright
          if (pirMotion()) lastMotionMs = t;
        }
        break;

      case ST_ACTIVE:
        onPressFlag = false;
        if (fault) {
          enterState(ST_ERROR);
        } else if (clapPairFlag) {
          clapPairFlag = false;
          actuatorFlip(false);                 // clap off
          enterState(ST_IDLE);
        } else if (pirMotion()) {
          lastMotionMs = t;
        } else if ((t - lastMotionMs) > MOTION_TIMEOUT_MS) {
          actuatorFlip(false);                 // nobody here -> auto off
          enterState(ST_IDLE);
        }
        break;

      case ST_ERROR:                           // only RESET leaves
        onPressFlag  = false;
        clapPairFlag = false;
        break;
    }
  }

  if (clapCount == 1 && (t - lastClapMs) > CLAP_MAX_GAP_MS) clapCount = 0;

  actuatorTask();
  changeReport();
  periodicReport(t);
  lcdTask(t);
}
