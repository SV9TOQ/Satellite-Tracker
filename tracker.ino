/* ============================================================
   DISH POSITIONER - LEO SATELLITE PASS SIMULATION
   Manual home, timed open-loop, simultaneous movement
   Arduino UNO/Nano + L298N + 2 DC motors
   ============================================================ */

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

// ---------- Motor pins ----------
const uint8_t ENA = 9;
const uint8_t IN1 = 8;
const uint8_t IN2 = 7;
const uint8_t IN3 = 5;
const uint8_t IN4 = 4;
const uint8_t ENB = 3;

// ---------- Calibration ----------
const float DEG_PER_SEC_AZ = 15.0;
const float DEG_PER_SEC_EL = 10.0;

const bool INVERT_AZ = false;
const bool INVERT_EL = true;

// ---------- Tuning ----------
const uint8_t MOVE_PWM_AZ = 100;
const uint8_t MOVE_PWM_EL = 150;
const float TOL = 0.5;

// ---------- Limits ----------
const float AZ_MIN = 0.0, AZ_MAX = 360.0;
const float EL_MIN = -90.0, EL_MAX = 90.0;

// ---------- State ----------
float azPos = 0.0, elPos = 0.0;
float azTarget = 0.0, elTarget = 0.0;

float azStartPos = 0.0, elStartPos = 0.0;

unsigned long azStartMs = 0, elStartMs = 0;
unsigned long azDurMs = 0, elDurMs = 0;

bool azMoving = false, elMoving = false;

// ---------- Simulation State ----------
bool isSimulating = false;
uint16_t simStep = 0;
unsigned long simWaitStart = 0;

// Number of individual points during the pass
const uint16_t SIM_POINTS = 81;

// Pause between individual movements (milliseconds)
const unsigned long SIM_PAUSE_MS = 150;


// ============================================================
//  Motor helpers
// ============================================================

void azForward(uint8_t pwm) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, pwm);
}

void azBackward(uint8_t pwm) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, pwm);
}

void azStop() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);
}

void elForward(uint8_t pwm) {
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, pwm);
}

void elBackward(uint8_t pwm) {
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, pwm);
}

void elStop() {
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, 0);
}


// ============================================================
//  Non-blocking movement starters
// ============================================================

void startAz(float target) {

  if (target < AZ_MIN) target = AZ_MIN;
  if (target > AZ_MAX) target = AZ_MAX;

  float err = target - azPos;

  if (fabs(err) < TOL) return;

  bool forward = (err > 0);

  if (INVERT_AZ) forward = !forward;

  azStartPos = azPos;
  azTarget = target;
  azStartMs = millis();

  azDurMs = (unsigned long)(
    (fabs(err) / DEG_PER_SEC_AZ) * 1000.0
  );

  azMoving = true;

  if (forward) {
    azForward(MOVE_PWM_AZ);
  } else {
    azBackward(MOVE_PWM_AZ);
  }
}


void startEl(float target) {

  if (target < EL_MIN) target = EL_MIN;
  if (target > EL_MAX) target = EL_MAX;

  float err = target - elPos;

  if (fabs(err) < TOL) return;

  bool forward = (err > 0);

  if (INVERT_EL) forward = !forward;

  elStartPos = elPos;
  elTarget = target;
  elStartMs = millis();

  elDurMs = (unsigned long)(
    (fabs(err) / DEG_PER_SEC_EL) * 1000.0
  );

  elMoving = true;

  if (forward) {
    elForward(MOVE_PWM_EL);
  } else {
    elBackward(MOVE_PWM_EL);
  }
}


// ============================================================
//  Non-blocking motor updates
// ============================================================

void updateAz() {

  if (!azMoving) return;

  if (millis() - azStartMs >= azDurMs) {

    azStop();

    azPos = azTarget;
    azMoving = false;
  }
}


void updateEl() {

  if (!elMoving) return;

  if (millis() - elStartMs >= elDurMs) {

    elStop();

    elPos = elTarget;
    elMoving = false;
  }
}


// ============================================================
//  NEW SIMULATION LOGIC - SATELLITE PASS
// ============================================================

void updateSimulation() {

  if (!isSimulating) return;

  // Wait until both motors finish their previous movement

  if (azMoving || elMoving) {
    simWaitStart = millis();
    return;
  }

  // Simulation and return to home completed

  if (simStep > SIM_POINTS) {

    isSimulating = false;
    simStep = 0;

    Serial.println(F("Sim: Ready."));

    return;
  }

  // Short non-blocking pause between points

  if (millis() - simWaitStart < SIM_PAUSE_MS) {
    return;
  }

  // After the final point, return to home

  if (simStep == SIM_POINTS) {

    Serial.println(
      F("Sim: Pass complete. Returning to 0, 0")
    );

    startAz(0.0);
    startEl(0.0);

    simStep++;

    return;
  }

  // Normalized progress of satellite pass
  //
  // t = 0.0 : AOS (start of pass)
  // t = 0.5 : TCA (maximum elevation)
  // t = 1.0 : LOS (end of pass)

  float t = (float)simStep / (SIM_POINTS - 1);

  // Azimuth changes faster near the middle of the pass

  float u = t - 0.35f * sin(2.0f * PI * t)
                      / (2.0f * PI);

  float az;

  if (t <= 0.5f) {

    // First half: 10 to 90 degrees

    az = 10.0f + 160.0f * u;

  } else {

    // Second half: 90 to 160 degrees

    az = 90.0f + 140.0f * (u - 0.5f);
  }

  // Elevation follows a smooth sinusoidal curve
  //
  // Start:  10 degrees
  // Middle: 75 degrees
  // End:    10 degrees

  float el = 10.0f + 65.0f * sin(PI * t);

  // Display the current simulation point

  Serial.print(F("Sim: Point "));
  Serial.print(simStep + 1);

  Serial.print(F("/"));
  Serial.print(SIM_POINTS);

  Serial.print(F("  AZ="));
  Serial.print(az, 1);

  Serial.print(F("  EL="));
  Serial.println(el, 1);

  // Move both motors simultaneously

  startAz(az);
  startEl(el);

  // Prepare the next tracking point

  simStep++;
  simWaitStart = millis();
}


// ============================================================
//  Immediate stop
// ============================================================

void stopAz() {

  if (azMoving && azDurMs > 0) {

    unsigned long elapsed = millis() - azStartMs;

    if (elapsed > azDurMs) {
      elapsed = azDurMs;
    }

    float frac = (float)elapsed / (float)azDurMs;

    azPos = azStartPos + (azTarget - azStartPos) * frac;
  }

  azStop();

  azMoving = false;
  azTarget = azPos;
}


void stopEl() {

  if (elMoving && elDurMs > 0) {

    unsigned long elapsed = millis() - elStartMs;

    if (elapsed > elDurMs) {
      elapsed = elDurMs;
    }

    float frac = (float)elapsed / (float)elDurMs;

    elPos = elStartPos + (elTarget - elStartPos) * frac;
  }

  elStop();

  elMoving = false;
  elTarget = elPos;
}


void stopAll() {

  // Cancel the simulation

  isSimulating = false;
  simStep = 0;

  stopAz();
  stopEl();
}


// ============================================================
//  Print helpers
// ============================================================

void printPos() {

  Serial.print(F("AZ="));
  Serial.print(azPos, 1);

  Serial.print(F("  EL="));
  Serial.print(elPos, 1);

  Serial.print(F("  | tAZ="));
  Serial.print(azTarget, 1);

  Serial.print(F("  tEL="));
  Serial.print(elTarget, 1);

  Serial.print(F("  | moving: "));

  Serial.print(azMoving ? F("AZ ") : F(""));
  Serial.print(elMoving ? F("EL") : F(""));

  Serial.println();
}


void printHelp() {

  Serial.println(F("Commands:"));

  Serial.println(F("  180 45    -> AZ=180, EL=45"));
  Serial.println(F("  a180      -> AZ only"));
  Serial.println(F("  e45       -> EL only"));
  Serial.println(F("  sim       -> Simulate satellite pass"));
  Serial.println(F("  track     -> Same as sim"));
  Serial.println(F("  home      -> Back to 0,0"));
  Serial.println(F("  stop / s  -> Stop immediately"));
  Serial.println(F("  pos / ?   -> Show position"));
  Serial.println(F("  help      -> This list"));
}


// ============================================================
//  Command parsing
// ============================================================

bool isNumber(const char *s) {

  if (!s || !*s) return false;

  if (*s == '+' || *s == '-') s++;

  bool digit = false;

  while (*s) {

    if (isdigit((unsigned char)*s)) {
      digit = true;
    } else if (*s != '.') {
      return false;
    }

    s++;
  }

  return digit;
}


void goHome() {

  if (isSimulating) stopAll();

  startAz(0.0);
  startEl(0.0);
}


void handleCommand(char *line) {

  // Convert command to lowercase

  for (char *p = line; *p; ++p) {
    *p = (char)tolower((unsigned char)*p);
  }

  char *t1 = strtok(line, " ,\t");

  if (!t1) return;

  char *t2 = strtok(NULL, " ,\t");


  // HOME command

  if (!strcmp(t1, "home") || !strcmp(t1, "reset")) {

    goHome();
    return;
  }


  // STOP command

  if (!strcmp(t1, "stop") || !strcmp(t1, "s")) {

    stopAll();
    return;
  }


  // POSITION command

  if (!strcmp(t1, "pos") || !strcmp(t1, "?")) {

    printPos();
    return;
  }


  // HELP command

  if (!strcmp(t1, "help")) {

    printHelp();
    return;
  }


  // SIMULATION command

  if (!strcmp(t1, "sim") || !strcmp(t1, "track")) {

    // Stop any previous movement

    stopAll();

    // Start new satellite pass

    isSimulating = true;
    simStep = 0;

    // Start the first tracking point immediately

    simWaitStart = millis() - SIM_PAUSE_MS;

    return;
  }


  // AZ command with separate number

  if (!strcmp(t1, "az") || !strcmp(t1, "a")) {

    if (t2) {

      if (isSimulating) stopAll();

      startAz(atof(t2));
    }

    return;
  }


  // EL command with separate number

  if (!strcmp(t1, "el") || !strcmp(t1, "e")) {

    if (t2) {

      if (isSimulating) stopAll();

      startEl(atof(t2));
    }

    return;
  }


  // AZ command, for example a180

  if (t1[0] == 'a' && isNumber(t1 + 1)) {

    if (isSimulating) stopAll();

    startAz(atof(t1 + 1));

    return;
  }


  // EL command, for example e45

  if (t1[0] == 'e' && isNumber(t1 + 1)) {

    if (isSimulating) stopAll();

    startEl(atof(t1 + 1));

    return;
  }


  // Simultaneous AZ and EL command
  // Example: 180 45

  if (isNumber(t1)) {

    if (isSimulating) stopAll();

    if (t2 && isNumber(t2)) {

      startAz(atof(t1));
      startEl(atof(t2));

    } else {

      startAz(atof(t1));
    }
  }
}


// ============================================================
//  Serial communication
// ============================================================

char cmd[40];
uint8_t cmdLen = 0;

void pollSerial() {

  while (Serial.available()) {

    char c = (char)Serial.read();

    if (c == '\r') continue;

    if (c == '\n') {

      cmd[cmdLen] = '\0';

      if (cmdLen) {
        handleCommand(cmd);
      }

      cmdLen = 0;

    } else if (cmdLen < sizeof(cmd) - 1) {

      cmd[cmdLen++] = c;
    }
  }
}


// ============================================================
//  Setup
// ============================================================

void setup() {

  Serial.begin(9600);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  azStop();
  elStop();

  azPos = 0.0;
  elPos = 0.0;

  azTarget = 0.0;
  elTarget = 0.0;
}


// ============================================================
//  Main loop
// ============================================================

void loop() {

  pollSerial();

  updateAz();
  updateEl();

  updateSimulation();

  delay(2);
}
