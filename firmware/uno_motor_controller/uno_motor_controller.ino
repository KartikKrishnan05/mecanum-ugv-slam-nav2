// Motor controller for an Arduino UNO with the QGPMaker motor shield (V5.x).
//
// The Jetson sends a speed for each motor over USB; the UNO holds that speed using
// the wheel encoders, and stops everything if the commands stop.
//
// Serial, 115200 baud. Every line ends in *XX, the XOR of the text before it (hex):
//   Jetson -> UNO   V <m1> <m2> <m3> <m4>*XX       speeds, -1000..1000 (full speed)
//   UNO -> Jetson   E <c1> <c2> <c3> <c4> <st> <ms>*XX  encoder counts, status bits
//                   (0-3: M1-M4 encoder silent, 4: shield not answering, 5: no
//                   commands) and the UNO's clock when the counts were read (ms)

#include <Wire.h>
#include <avr/wdt.h>

const unsigned long COMMAND_TIMEOUT_MS = 300;
const unsigned long CONTROL_MS = 40;
const unsigned long REPORT_MS = 100;
const unsigned long SILENT_MS = 1000;

// Encoder counts per second at full speed. JGB37-520: the motor itself turns at about
// 10000 rpm with either gearbox, with 11 pulses per turn, counted on both edges.
const float FULL_SPEED_COUNTS = 10000.0 / 60 * 11 * 2;

const float MIN_DUTY = 0.25;  // smallest duty that turns a wheel
// Encoder correction. Strong enough that a wheel which starts too fast (no load, in
// the air) or too slow (carpet) is on speed within ~0.1 s, so all four start together.
const float KP = 1.0;         // duty per unit of speed error
const float KI = 8.0;         // ... and per second of it
const float STALL_RAMP = 1.5; // duty added per second while a wheel is nearly stuck
const float UNSURE_TRIM = 0.25;  // most to add while an encoder is not trusted

// --- Motor shield: PCA9685 PWM chip, two channels per motor ---
const uint8_t SHIELD = 0x60;
const uint8_t IN1[4] = {8, 10, 15, 13};
const uint8_t IN2[4] = {9, 11, 14, 12};
bool shieldReady = false;

int target[4];  // -1000..1000
float trimSum[4];
unsigned long silentFor[4];
// Cleared when pushing hard gave no counts at all, set again by the next count: an
// unplugged encoder must not send its wheel to full power on every command.
bool encoderTrusted[4] = {true, true, true, true};
long lastCount[4];
unsigned long lastCommand, lastControl, lastReport;
bool commanded = false;

// --- Encoders: M1 = D8/D9, M2 = D6/D7, M3 = D3/D2, M4 = D5/D4 ---
// Each interrupts on one pin; the other gives the direction.
volatile long counts[4];
volatile uint8_t lastD;

ISR(PCINT0_vect) {
  uint8_t b = PINB;
  counts[0] += ((b ^ (b >> 1)) & 1) ? 1 : -1;
}

ISR(PCINT2_vect) {
  uint8_t d = PIND;
  uint8_t changed = d ^ lastD;
  lastD = d;
  if (changed & _BV(6)) counts[1] += (((d >> 6) ^ (d >> 7)) & 1) ? 1 : -1;
  if (changed & _BV(3)) counts[2] += (((d >> 3) ^ (d >> 2)) & 1) ? 1 : -1;
  if (changed & _BV(5)) counts[3] += (((d >> 5) ^ (d >> 4)) & 1) ? 1 : -1;
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(SHIELD);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool setPwm(uint8_t channel, uint16_t value) {  // 0..4095
  Wire.beginTransmission(SHIELD);
  Wire.write((uint8_t)(0x06 + 4 * channel));
  Wire.write((uint8_t)0);
  Wire.write((uint8_t)0);
  Wire.write((uint8_t)(value & 0xFF));
  Wire.write((uint8_t)(value >> 8));
  return Wire.endTransmission() == 0;
}

bool setMotor(uint8_t i, float duty) {  // -1..1
  uint16_t pwm = (uint16_t)(min(fabs(duty), 1.0) * 4095);
  uint8_t active = duty >= 0 ? IN1[i] : IN2[i];
  uint8_t idle = duty >= 0 ? IN2[i] : IN1[i];
  bool ok = setPwm(idle, 0);  // low first, so both are never driven
  return setPwm(active, pwm) && ok;
}

bool startShield() {
  // The frequency can only be set while the chip sleeps. 60 = 100 Hz:
  // at 1 kHz these motors whine and have little torque at low speed.
  if (!writeRegister(0x00, 0x10) || !writeRegister(0xFE, 60)) return false;
  for (uint8_t i = 0; i < 4; i++)
    if (!setMotor(i, 0)) return false;
  if (!writeRegister(0x00, 0x20)) return false;
  delay(1);
  return true;
}

void resetCorrection(uint8_t i) {
  trimSum[i] = 0;
  silentFor[i] = 0;
}

void setTarget(uint8_t i, int value) {
  value = constrain(value, -1000, 1000);
  if (value == 0 || (value > 0) != (target[i] > 0)) resetCorrection(i);
  target[i] = value;
}

float motorDuty(uint8_t i, long moved, float dt) {
  if (moved != 0) encoderTrusted[i] = true;  // also when turned by hand
  if (target[i] == 0) return 0;
  float wanted = abs(target[i]) / 1000.0;

  // Speed only, not direction: a swapped encoder wire must not make a wheel run away.
  float speed = labs(moved) / dt / FULL_SPEED_COUNTS;
  if (moved != 0) {
    silentFor[i] = 0;
  } else if (silentFor[i] < SILENT_MS) {
    silentFor[i] += (unsigned long)(dt * 1000);
  }

  float base = MIN_DUTY + wanted * (1 - MIN_DUTY);
  // Still no counts: encoder unplugged or wheel blocked. Ease off until it moves or
  // gets a new command, to protect the motor and the shield.
  if (silentFor[i] >= SILENT_MS) {
    encoderTrusted[i] = false;
    trimSum[i] = 0;
    return target[i] > 0 ? base : -base;
  }

  // The encoders may use the whole range, from no power to full power.
  float most = encoderTrusted[i] ? 1 - base : min(UNSURE_TRIM, 1 - base);
  float error = wanted - speed;
  float rate = KI * error;
  // At low speed the error is small, so don't wait for it to overcome the floor
  if (speed < wanted / 4) rate = max(rate, STALL_RAMP);
  trimSum[i] = constrain(trimSum[i] + rate * dt, -base, most);
  float duty = base + constrain(trimSum[i] + KP * error, -base, most);
  return target[i] > 0 ? duty : -duty;
}

void control(float dt) {
  long now[4];
  noInterrupts();
  for (uint8_t i = 0; i < 4; i++) now[i] = counts[i];
  interrupts();

  if (!shieldReady) shieldReady = startShield();
  bool ok = shieldReady;
  for (uint8_t i = 0; i < 4; i++) {
    float duty = motorDuty(i, now[i] - lastCount[i], dt);
    lastCount[i] = now[i];
    if (shieldReady && !setMotor(i, duty)) ok = false;
  }
  shieldReady = ok;
}

uint8_t checksum(const char *text) {
  uint8_t sum = 0;
  while (*text) sum ^= (uint8_t)*text++;
  return sum;
}

void handleLine(char *line) {
  char *star = strchr(line, '*');
  if (!star) return;
  *star = 0;
  if (strtoul(star + 1, NULL, 16) != checksum(line)) return;

  int v[4];
  if (sscanf(line, "V %d %d %d %d", &v[0], &v[1], &v[2], &v[3]) != 4) return;
  for (uint8_t i = 0; i < 4; i++) setTarget(i, v[i]);
  lastCommand = millis();
  commanded = true;
}

void readSerial() {
  static char line[40];
  static uint8_t length = 0;
  static bool overflow = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line[length] = 0;
      if (!overflow) handleLine(line);
      length = 0;
      overflow = false;
    } else if (length < sizeof(line) - 1) {
      line[length++] = c;
    } else {
      overflow = true;
    }
  }
}

void report() {
  long now[4];  // the live counts, not the last control step's: exact intervals
  noInterrupts();
  for (uint8_t i = 0; i < 4; i++) now[i] = counts[i];
  interrupts();
  unsigned long readAt = millis();

  uint8_t status = 0;
  for (uint8_t i = 0; i < 4; i++)
    if (silentFor[i] >= SILENT_MS) status |= 1 << i;
  if (!shieldReady) status |= 1 << 4;
  if (!commanded) status |= 1 << 5;

  char text[80];
  snprintf(text, sizeof(text), "E %ld %ld %ld %ld %u %lu", now[0], now[1], now[2],
           now[3], (unsigned)status, readAt);
  if (Serial.availableForWrite() < (int)strlen(text) + 5) return;  // never block
  char end[6];
  snprintf(end, sizeof(end), "*%02X\n", (unsigned)checksum(text));
  Serial.print(text);
  Serial.print(end);
}

void setup() {
  wdt_disable();
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);  // a glitch on the bus must not freeze the UNO
  shieldReady = startShield();      // motors off before anything else

  Serial.begin(115200);
  for (uint8_t pin = 2; pin <= 9; pin++) pinMode(pin, INPUT_PULLUP);
  lastD = PIND;
  PCMSK0 = _BV(0);                       // D8
  PCMSK2 = _BV(3) | _BV(5) | _BV(6);     // D3, D5, D6
  PCIFR = _BV(PCIF0) | _BV(PCIF2);
  PCICR = _BV(PCIE0) | _BV(PCIE2);
  lastControl = millis();
  wdt_enable(WDTO_500MS);
}

void loop() {
  wdt_reset();
  readSerial();
  unsigned long now = millis();
  if (commanded && now - lastCommand > COMMAND_TIMEOUT_MS) {
    commanded = false;
    for (uint8_t i = 0; i < 4; i++) setTarget(i, 0);
  }
  if (now - lastControl >= CONTROL_MS) {
    float dt = (now - lastControl) / 1000.0;
    lastControl = now;
    control(dt);
  }
  if (now - lastReport >= REPORT_MS) {
    lastReport = now;
    report();
  }
}
