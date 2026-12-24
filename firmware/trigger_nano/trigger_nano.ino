// Scanner sync box for an Arduino Nano (ATmega328P, 16 MHz).
//
//  D9  -> FSIN+ of camera A, D10 -> FSIN+ of camera B (one pin each: ~19 mA per camera opto; same Timer1
//         signal on both, jitter-free)   GND -> FSIN- of both cameras
//  D2  <- STROBE of ONE camera (optocoupler output: collector -> D2, emitter -> GND; D2 has a pull-up,
//         so "exposing" reads LOW. If it's reversed, send "p" to flip the polarity.)
//  A0 (D14) -> gate of MOSFET for laser A      A2 (D16) -> gate of MOSFET for laser B
//  A4 (D18) -> gate of MOSFET for the LED rings around both lenses (on during every exposure)
//         (logic-level N-MOSFET low side, e.g. AO3400 / IRLZ44N, 100 ohm gate resistor, 10k gate->GND.
//          Never drive a laser straight from a Nano pin: 20 mA max.)
//
// Laser gating source (x command):
//   x0 strobe:  lasers on only while the camera reports exposing on D2 (best: on exactly for the exposure).
//   x1 trigger: lasers on while the FSIN trigger is high (50% duty -> half of every period). Default, because
//               it needs no STROBE wire; the exposure starts on the trigger edge, so it sits inside the on-time.
// Either way m2 alternates A/B per frame; D2 strobe edges are counted whenever it's wired.
//
// Serial 115200, commands end with newline:
//   g          go (start triggering)          s     stop
//   r50        trigger rate in Hz (4..240)     w0    trigger pulse = 50% duty (default, proven on the U20CAMs)
//                                              w100  trigger pulse width in microseconds instead
//   m0         lasers off   m1 both lasers every frame   m2 alternate A/B (even frame A, odd frame B)
//   m3 / m4    laser A only / laser B only (every frame; for the hardware check)
//   p          flip strobe polarity            ?     status (rate, mode, frames counted)
//   x0 / x1    laser gating: strobe (D2) / trigger timer
//   t          test: lasers + LEDs on continuously (for aiming) until the next command
//   l0 / l1 / l2   LED rings: off / flash with every exposure (default) / on continuously
//   i0 / i1    interleave off / on: even trigger pulses = LED rings only (dots), odd = lasers only (laser line);
//              with m2 the laser frames alternate A/B -> LED, A, LED, B, ... (trigger gating only)
//   i2         LED, laser, laser: 2 of 3 frames are laser frames (LED, A, B, LED, A, B, ...; with m1 both lines in each)

const uint8_t PIN_TRIG = 9, PIN_TRIG_B = 10, PIN_STROBE = 2, PIN_LA = 14, PIN_LB = 16, PIN_LED = 18;   // A0, A2, A4

volatile uint32_t frames = 0;      // exposures seen on the strobe input
volatile uint8_t laserMode = 1;
volatile uint8_t ledMode = 1;     // 0 off, 1 per exposure, 2 always on
volatile uint8_t interleave = 0;  // 0 off, 1 LED/laser, 2 LED/laser/laser (more laser lines while tracking is steady)
volatile bool strobeActiveLow = true;
volatile uint8_t gateSrc = 1;      // 0 = strobe (D2), 1 = trigger timer
volatile uint32_t trigs = 0;       // trigger periods (for the trigger-gated A/B parity)
bool running = false, testOn = false;
uint16_t rateHz = 50, pulseUs = 0;    // 0 = 50% duty; U20CAM trigger mode tops out at ~52 Hz

void applyTimer() {
  // Fast PWM mode 14 (TOP = ICR1), outputs OC1A (D9) + OC1B (D10).
  // Prescaler 8 (0.5 us ticks) fits 16 bits down to 31 Hz; below that use prescaler 64 (4 us ticks).
  TCCR1A = 0; TCCR1B = 0; TCNT1 = 0;
  bool slow = rateHz < 31;
  uint32_t tickHz = slow ? 250000UL : 2000000UL;
  uint32_t top = tickHz / rateHz - 1;      // 120 Hz -> 16665, 30 Hz (slow) -> 8332
  ICR1 = (uint16_t)top;
  uint32_t on = pulseUs ? (uint32_t)pulseUs * tickHz / 1000000UL : (top + 1) / 2;
  if (on < 1) on = 1;
  if (on > top) on = top / 2;
  OCR1A = on; OCR1B = on;
  TCCR1A = _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12);
  if (running) {
    TCCR1A |= _BV(COM1A1) | _BV(COM1B1);   // non-inverting on D9 + D10: high for the pulse at the start of each period
    TCCR1B |= slow ? (_BV(CS11) | _BV(CS10)) : _BV(CS11);
    TIMSK1 = _BV(TOIE1) | _BV(OCIE1A);     // period start (pins go high) + trigger falling edge
  } else {
    TIMSK1 = 0;
    digitalWrite(PIN_TRIG, LOW); digitalWrite(PIN_TRIG_B, LOW);
  }
}

void leds(bool on) { digitalWrite(PIN_LED, ledMode == 2 || (ledMode == 1 && on)); }

void lasers(bool a, bool b) {      // also gates the LED rings: "a or b requested" = frame is exposing
  digitalWrite(PIN_LA, a);
  digitalWrite(PIN_LB, b);
}

void setForFrame(uint32_t n) {
  uint8_t m = laserMode;
  bool even = (n & 1) == 0;
  lasers(m == 1 || m == 3 || (m == 2 && even), m == 1 || m == 4 || (m == 2 && !even));
}

ISR(TIMER1_OVF_vect) {             // TOP reached: the trigger pins go high on the next tick
  if (gateSrc != 1 || testOn) return;
  if (interleave) {
    uint8_t per = interleave + 1; uint32_t cyc = trigs / per; uint8_t ph = trigs - cyc * per;
    if (ph == 0) { lasers(false, false); leds(true); }                // dot frame
    else { setForFrame(cyc * interleave + ph - 1); leds(false); }    // laser frame (A/B alternate under m2)
  } else { setForFrame(trigs); leds(true); }
}

ISR(TIMER1_COMPA_vect) {           // trigger falling edge
  if (gateSrc == 1 && !testOn) { lasers(false, false); leds(false); }
  trigs++;
}

void onStrobe() {
  bool exposing = (digitalRead(PIN_STROBE) == LOW) == strobeActiveLow;
  if (testOn || gateSrc != 0) {    // just count exposures
    if (!exposing) frames++;
    return;
  }
  if (exposing) {
    setForFrame(frames);
    leds(true);
  } else {
    lasers(false, false);
    leds(false);
    frames++;
  }
}

void setup() {
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_TRIG_B, OUTPUT); digitalWrite(PIN_TRIG_B, LOW);
  pinMode(PIN_LA, OUTPUT); pinMode(PIN_LB, OUTPUT); lasers(false, false);
  pinMode(PIN_LED, OUTPUT); leds(false);
  pinMode(PIN_STROBE, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_STROBE), onStrobe, CHANGE);
  Serial.begin(115200);
  applyTimer();
  Serial.println(F("scanner sync ready: g=go s=stop r<hz> w<us> m0/m1/m2 l0/l1/l2 p t ?"));
}

void status() {
  noInterrupts(); uint32_t f = frames, tr = trigs; interrupts();
  Serial.print(running ? F("RUN ") : F("STOP "));
  Serial.print(rateHz); Serial.print(F(" Hz, pulse ")); if (pulseUs) Serial.print(pulseUs); else Serial.print(F("50%"));
  Serial.print(F(" us, lasers "));
  Serial.print(laserMode == 0 ? F("off") : laserMode == 1 ? F("both") : laserMode == 2 ? F("alternate") : laserMode == 3 ? F("A only") : F("B only"));
  Serial.print(F(", leds ")); Serial.print(ledMode == 0 ? F("off") : ledMode == 1 ? F("flash") : F("on"));
  Serial.print(interleave == 1 ? F(", interleaved") : interleave == 2 ? F(", interleaved 1:2") : F(""));
  Serial.print(F(", patterns i2"));      // the scanner program looks for this before sending i2 (older firmware took i2 as "off")
  Serial.print(F(", gate ")); Serial.print(gateSrc ? F("trigger") : F("strobe"));
  Serial.print(F(", strobe active ")); Serial.print(strobeActiveLow ? F("LOW") : F("HIGH"));
  Serial.print(F(", trigs ")); Serial.print(tr);
  Serial.print(F(", frames ")); Serial.println(f);
}

void loop() {
  if (!Serial.available()) return;
  String c = Serial.readStringUntil('\n'); c.trim();
  if (!c.length()) return;
  char k = c[0]; long v = c.substring(1).toInt();
  if (k != 't' && testOn) { testOn = false; lasers(false, false); leds(false); }
  switch (k) {
    case 'g': running = true; noInterrupts(); frames = 0; trigs = 0; interrupts(); applyTimer(); break;
    case 's': running = false; applyTimer(); lasers(false, false); leds(false); break;
    case 'r': if (v >= 4 && v <= 240) { rateHz = v; applyTimer(); } break;   // 4 Hz = slowest the 16-bit timer fits
    case 'w': if (v == 0 || (v >= 10 && v <= 20000)) { pulseUs = v; applyTimer(); } break;
    case 'm': if (v >= 0 && v <= 4) laserMode = v; break;
    case 'l': if (v >= 0 && v <= 2) { ledMode = v; leds(false); } break;
    case 'i': if (v >= 0 && v <= 2) interleave = v; lasers(false, false); leds(false); break;
    case 'p': strobeActiveLow = !strobeActiveLow; break;
    case 'x': if (v == 0 || v == 1) { gateSrc = v; lasers(false, false); leds(false); } break;
    case 't': testOn = true; lasers(true, true); digitalWrite(PIN_LED, ledMode != 0); break;
  }
  status();
}
