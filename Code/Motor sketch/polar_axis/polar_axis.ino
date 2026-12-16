// Motorised polarisation axis with limit-switch homing

// Pins
const int PUL_PIN = 3;               // step pulses to the driver
const int DIR_PIN = 4;               // direction to the driver
const int SW_PIN  = 2;               // limit switch
const int SW_PRESSED = LOW;          // the switch connects D2 to GND when pressed

// Motion
const long  PULSES_PER_REV = 3200;   // must match the driver switches (0.1125 deg per pulse)
const float MAX_SPEED  = 800.0;      // top speed (pulses/s), 90 deg/s
const float ACCEL      = 3200.0;     // acceleration (pulses/s^2), 360 deg/s^2
const float LIMIT_DEG  = 180.0;      // furthest angle either side of 0, protects the cable
const unsigned int SETTLE_MS = 300;  // wait after a move for the ringing to stop (ms)

// Homing
const float HOME_OFFSET_DEG = 5.0;   // angle of the switch point (deg)
const float SEARCH_SPEED = 270.0;    // speed while looking for the switch (pulses/s), 30 deg/s
const float SLOW_SPEED   = 18.0;     // speed of the final approach (pulses/s), 2 deg/s
const float BACKOFF_DEG  = 5.0;      // distance to back off before the final approach (deg)
const float SEARCH_DEG[] = {30.0, 90.0, 175.0};   // search widths either side of the start (deg)

// Current state
long pos = 0;                        // position (pulses), 0 = 0 deg once homed
bool homed = false;                  // true once the zero has been found

// Convert degrees to the nearest pulse, and pulses back to degrees
long degToPulses(float d) { return lround(d * PULSES_PER_REV / 360.0); }
float pulsesToDeg(long p) { return p * 360.0 / PULSES_PER_REV; }

// Read the switch four times over 1.5 ms, so motor noise is not taken as a press
bool switchPressed() {
  for (int i = 0; i < 4; i++) {                        // four readings
    if (digitalRead(SW_PIN) != SW_PRESSED) return false;    // any open reading: not pressed
    if (i < 3) delayMicroseconds(500);                 // gap between readings
  }
  return true;                                         // all four readings agree
}

// Wait for a time in microseconds
void waitMicros(unsigned long us) {
  if (us > 16000) {                                    // too long for delayMicroseconds
    delay(us / 1000);                                  // wait the whole milliseconds
    us %= 1000;                                        // keep the remainder
  }
  if (us > 0) delayMicroseconds(us);                   // wait the rest
}

// Move n pulses (the sign sets the direction) with a speed ramp, up to vmax pulses/s
// stopOn: 1 = stop when the switch is pressed, -1 = stop when it is released, 0 = never
// Returns true if the switch stopped the move
bool movePulses(long n, float vmax, int stopOn) {
  if (n == 0) return false;                            // nothing to do
  bool forward = n > 0;                                // direction of the move
  long count = forward ? n : -n;                       // number of pulses to send
  digitalWrite(DIR_PIN, forward ? HIGH : LOW);         // set the direction
  delayMicroseconds(50);                               // let the driver register it
  for (long i = 0; i < count; i++) {                   // one loop per pulse
    if (stopOn == 1 && switchPressed()) return true;   // switch found
    if (stopOn == -1 && !switchPressed()) return true; // switch cleared
    long fromEnd = min(i, count - 1 - i);              // pulses to the nearer end
    float v = sqrt(2.0 * ACCEL * (fromEnd + 0.5));     // ramp speed, v^2 = 2as
    if (v > vmax) v = vmax;                            // limit to the top speed
    unsigned long period = (unsigned long)(1000000.0 / v);    // time per pulse (us)
    digitalWrite(PUL_PIN, HIGH);                       // start the pulse
    delayMicroseconds(10);                             // driver needs at least 2.5 us
    digitalWrite(PUL_PIN, LOW);                        // end the pulse
    pos += forward ? 1 : -1;                           // update the position
    waitMicros(period - 10);                           // wait for the next pulse
  }
  return false;                                        // move finished in full
}

// Go to an absolute angle
void moveToDeg(float deg) {
  if (deg > LIMIT_DEG) deg = LIMIT_DEG;                // upper travel limit
  if (deg < -LIMIT_DEG) deg = -LIMIT_DEG;              // lower travel limit
  movePulses(degToPulses(deg) - pos, MAX_SPEED, 0);    // move by the difference
}

// Send the position and switch state
void report() {
  Serial.print(F("POS,"));                             // reply name
  Serial.print(pulsesToDeg(pos), 4);                   // angle (deg)
  Serial.print(',');
  Serial.print(pos);                                   // position (pulses)
  Serial.print(',');
  Serial.print(homed ? 1 : 0);                         // 1 if homed
  Serial.print(',');
  Serial.println(switchPressed() ? 1 : 0);             // 1 if the switch is pressed
}

// Find the switch point, set the zero from it and go to 0 deg
// The final approach is always slow and from the positive side, so the zero repeats
bool home() {
  bool wasHomed = homed;                               // was the position already known?
  homed = false;                                       // not homed until this finishes

  if (wasHomed) {
    // Position known: go straight to just past the switch
    movePulses(degToPulses(HOME_OFFSET_DEG + 2 * BACKOFF_DEG) - pos, MAX_SPEED, 0);
  } else if (!switchPressed()) {
    // Position unknown: search for the switch, wider each time
    long start = pos;                                  // where the search began
    bool found = false;                                // true once the switch is pressed
    for (int k = 0; k < 3 && !found; k++) {            // up to three searches
      long w = degToPulses(SEARCH_DEG[k]);             // width of this search
      found = movePulses((start - w) - pos, SEARCH_SPEED, 1);               // negative side
      if (!found) found = movePulses((start + w) - pos, SEARCH_SPEED, 1);   // positive side
    }
    if (!found) {                                      // no switch after all three
      movePulses(start - pos, SEARCH_SPEED, 0);        // go back to the start
      Serial.println(F("ERR,switch not found within 175 deg either side; check the wiring with T"));
      return false;                                    // homing failed
    }
  }
  // Move off the switch on its positive side
  if (!movePulses(degToPulses(40.0), SEARCH_SPEED, -1)) {
    Serial.println(F("ERR,switch still pressed after 40 deg; check SW_PRESSED and the wiring"));
    return false;                                      // homing failed
  }
  movePulses(degToPulses(BACKOFF_DEG), SEARCH_SPEED, 0);    // back off a little further
  delay(200);                                          // let it settle
  // Approach slowly in the negative direction until the switch closes
  if (!movePulses(-degToPulses(BACKOFF_DEG + 15.0), SLOW_SPEED, 1)) {
    Serial.println(F("ERR,switch point not found on the slow approach; send H again"));
    return false;                                      // homing failed
  }
  long offset = degToPulses(HOME_OFFSET_DEG);          // switch point (pulses)
  long shift = wasHomed ? pos - offset : 0;            // change since the last homing
  pos = offset;                                        // set the position from the switch
  homed = true;                                        // the zero is now known
  delay(200);                                          // let it settle
  movePulses(-pos, MAX_SPEED, 0);                      // go to 0 deg
  delay(SETTLE_MS);                                    // wait for the ringing to stop
  Serial.print(F("HOME,"));                            // reply name
  Serial.print(shift);                                 // shift (pulses)
  Serial.print(',');
  Serial.println(pulsesToDeg(shift), 4);               // shift (deg)
  return true;                                         // homing worked
}

// Print the switch state each time it changes, for 10 s
void switchTest() {
  int last = -1;                                       // last state, -1 = none yet
  unsigned long t0 = millis();                         // start time (ms)
  while (millis() - t0 < 10000UL) {                    // run for 10 s
    int s = switchPressed() ? 1 : 0;                   // 1 pressed, 0 released
    if (s != last) {                                   // only print changes
      Serial.print(F("SW,"));                          // reply name
      Serial.println(s);                               // switch state
      last = s;                                        // remember this state
    }
    delay(5);                                          // check every 5 ms
  }
  Serial.println(F("SW,done"));                        // test finished
}

// Runs once at power-up or reset
void setup() {
  pinMode(PUL_PIN, OUTPUT);                            // pulse output
  pinMode(DIR_PIN, OUTPUT);                            // direction output
  pinMode(SW_PIN, INPUT_PULLUP);                       // switch input, reads HIGH when open
  digitalWrite(PUL_PIN, LOW);                          // start with no pulse
  digitalWrite(DIR_PIN, LOW);                          // start with the direction low
  Serial.begin(115200);                                // open the USB serial link
  delay(1000);                                         // let the driver power up
  Serial.print(F("READY,polar_axis v2,HOME_OFFSET_DEG="));    // tell the laptop it is ready
  Serial.print(HOME_OFFSET_DEG, 2);                    // offset in use (deg)
  Serial.println(F(",commands: H home, G<deg> go, ? status, T switch test"));    // command list
}

// Repeats forever: wait for a command and carry it out
void loop() {
  if (!Serial.available()) return;                     // nothing received yet
  String line = Serial.readStringUntil('\n');          // read one command
  line.trim();                                         // remove spaces and line endings
  if (line.length() == 0) return;                      // ignore blank lines
  char cmd = toupper(line.charAt(0));                  // first letter is the command
  String arg = line.substring(1);                      // the rest is the angle

  if (cmd == 'H') {                                    // home
    home();
  } else if (cmd == 'G') {                             // go to an angle
    if (!homed) {                                      // refuse until homed
      Serial.println(F("ERR,not homed; send H first"));
      return;
    }
    moveToDeg(arg.toFloat());                          // make the move
    delay(SETTLE_MS);                                  // wait for the ringing to stop
    report();                                          // confirm the position
  } else if (cmd == '?') {                             // report the position
    report();
  } else if (cmd == 'T') {                             // test the switch
    switchTest();
  } else {                                             // anything else
    Serial.println(F("ERR,unknown command"));
  }
}
