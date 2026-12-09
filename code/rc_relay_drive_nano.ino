// rc_relay_drive_nano  (Arduino Nano, ATmega328P)
// The car code. Left stick, relay throttle.
//
// D2 <- RX BUFFER 2 <- receiver CH3 (left stick up and down). The buffer flips the pulses.
// D4 -> 1k -> S8050 -> BRAKE relay.    Coil OFF = BRK+ to BRK- through NC = motor cut.
// D5 -> 1k -> S8050 -> THROTTLE relay. Coil ON  = E+ to SP through NO = motor on, full power.
// D7 -> rain light (optional)
// Both relay boards need a 10k from the S8050's B leg to its E leg.
//
// Power up: brake on, throttle open. Hold the left stick fully down for 1 s to arm.
// Stick at the bottom: brake.
// Stick low to middle: brake released, motor off, the car coasts.
// Stick past the middle: motor on, full power.
// No CH3 pulse for 100 ms, or the Nano's supply below 4.5 V: brake on, disarmed.
//
// Rain light: slow blink = waiting to arm, solid = armed,
// fast flash = braking, strobe = signal lost.

// ---- Your numbers from relay_test_nano ----
const int ARM_US     = 1100;   // stick below this counts as fully down, for arming
const int BRAKE_US   = 1150;   // below this the brake relay drops out
const int THR_ON_US  = 1600;   // above this the throttle relay closes
const int THR_OFF_US = 1550;   // below this it opens again. The gap stops chatter.

const bool RELAY_ACTIVE_LOW = false;          // true only for a relay module that clicks on with IN at ground
const bool RX_INVERTED      = true;           // true with the RX BUFFER, false for a direct CH3 to D2 wire
const unsigned long BRAKE_LEAD_MS     = 50;   // brake released this long before the throttle closes
const unsigned long SIGNAL_TIMEOUT_MS = 100;
const unsigned long ARM_HOLD_MS       = 1000;
const long VCC_ARM_MV = 4600;                 // arm only with a healthy supply
const long VCC_LOW_MV = 4500;                 // disarm if the supply sags this far

const byte PIN_RX          = 2;
const byte PIN_BRAKE_RELAY = 4;
const byte PIN_THROTTLE    = 5;
const byte PIN_LIGHT       = 7;

volatile unsigned long riseUs = 0;
volatile unsigned int  pulseUs = 0;
volatile unsigned long lastPulseMs = 0;

void onPulse() {
  unsigned long now = micros();
  bool rxHigh = (digitalRead(PIN_RX) == HIGH) != RX_INVERTED;
  if (rxHigh) {
    riseUs = now;
  } else {
    unsigned long w = now - riseUs;
    if (w > 800 && w < 2200) {
      pulseUs = w;
      lastPulseMs = millis();
    }
  }
}

enum State { LOST, WAITING, COAST, DRIVING, BRAKING };
State state = LOST;
bool armed = false;
bool braked = true;
bool thrOn  = false;
unsigned long brakeReleasedMs = 0;
unsigned long downSince = 0;
unsigned long lastPrintMs = 0;
long vccMv = 5000;

void relayWrite(byte pin, bool on) {
  digitalWrite(pin, (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

void setThrottle(bool on) {
  if (on == thrOn) return;
  thrOn = on;
  relayWrite(PIN_THROTTLE, on);
}

void setBrake(bool on) {
  if (on) setThrottle(false);        // throttle always opens before the brake drops in
  if (on == braked) return;
  braked = on;
  relayWrite(PIN_BRAKE_RELAY, !on);
  if (!on) brakeReleasedMs = millis();
}

// Measures the Nano's own supply against its internal 1.1 V reference. No wiring needed.
long readVccMv() {
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(2);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  return 1125300L / ADC;
}

void setup() {
  relayWrite(PIN_BRAKE_RELAY, false);
  pinMode(PIN_BRAKE_RELAY, OUTPUT);
  relayWrite(PIN_BRAKE_RELAY, false);
  relayWrite(PIN_THROTTLE, false);
  pinMode(PIN_THROTTLE, OUTPUT);
  relayWrite(PIN_THROTTLE, false);
  pinMode(PIN_LIGHT, OUTPUT);

  pinMode(PIN_RX, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_RX), onPulse, CHANGE);

  Serial.begin(115200);
  Serial.println(F("rc_relay_drive_nano started. Left stick fully down to arm."));
}

void loop() {
  unsigned long nowMs = millis();

  noInterrupts();
  unsigned int p = pulseUs;
  unsigned long last = lastPulseMs;
  interrupts();
  bool signalOk = (last != 0) && (nowMs - last < SIGNAL_TIMEOUT_MS);

  if (!signalOk) {
    if (armed) Serial.println(F("SIGNAL LOST: brake on, disarmed"));
    setBrake(true);
    armed = false;
    downSince = 0;
    state = LOST;
  } else if (armed && vccMv < VCC_LOW_MV) {
    Serial.println(F("SUPPLY LOW: brake on, disarmed. Check the LOGIC rail."));
    setBrake(true);
    armed = false;
    downSince = 0;
    state = WAITING;
  } else if (!armed) {
    setBrake(true);
    state = WAITING;
    if (p < ARM_US && vccMv >= VCC_ARM_MV) {
      if (downSince == 0) downSince = nowMs;
      if (nowMs - downSince >= ARM_HOLD_MS) {
        armed = true;
        Serial.println(F("ARMED"));
      }
    } else {
      downSince = 0;
    }
  } else if (p < BRAKE_US) {
    setBrake(true);
    state = BRAKING;
  } else {
    setBrake(false);
    bool wantThrottle = thrOn ? (p > THR_OFF_US) : (p > THR_ON_US);
    if (wantThrottle && nowMs - brakeReleasedMs >= BRAKE_LEAD_MS) setThrottle(true);
    if (!wantThrottle) setThrottle(false);
    state = thrOn ? DRIVING : COAST;
  }

  bool lightOn;
  switch (state) {
    case LOST:    lightOn = (nowMs / 60) % 2;  break;
    case WAITING: lightOn = (nowMs / 500) % 2; break;
    case BRAKING: lightOn = (nowMs / 120) % 2; break;
    default:      lightOn = true;
  }
  digitalWrite(PIN_LIGHT, lightOn ? HIGH : LOW);

  if (nowMs - lastPrintMs >= 200) {
    lastPrintMs = nowMs;
    vccMv = readVccMv();
    Serial.print(F("CH3 "));
    Serial.print(signalOk ? p : 0);
    Serial.print(F("   "));
    switch (state) {
      case LOST:    Serial.print(F("SIGNAL LOST")); break;
      case WAITING: Serial.print(F("waiting to arm: stick fully down")); break;
      case COAST:   Serial.print(F("coast")); break;
      case DRIVING: Serial.print(F("DRIVING")); break;
      case BRAKING: Serial.print(F("brake")); break;
    }
    Serial.print(F("   Vcc "));
    Serial.println(vccMv / 1000.0, 2);
  }
}
