//   Upravljanje robotskom rukom (Teensy 4.1)
//   Naredbe s računala (USB serijska veza, 115200 bit/s, svaka u svom retku):
//     J q1 q2 q3 q4 q5 q6   gibanje zglobova u zadane kutove [°]
//     G 1 / G 0             zatvaranje / otvaranje prihvatnice
//     P                     ispis trenutnih kutova zglobova
//     S                     zaustavljanje svih motora
//     C                     izvođenje ciklusa prihvata i odlaganja
//   Pri uključivanju robot mora biti u početnom položaju (svi kutovi 0°).

#include <AccelStepper.h>
#include <Servo.h>

const int N = 6;
// Pinovi prema shemi tiskane pločice (redom zglobovi 1 ... 6)
const int STEP_PIN[N]  = {27, 30,  9, 12,  3,  6};
const int DIR_PIN[N]   = {28, 31, 10, 24,  4,  7};
const int ENA_PIN[N]   = {29, 32, 11, 25,  5,  8};
const int ENDSTOP_PIN[N] = {38, 37, 36, 33, 34, -1};   // zglob 6 nema krajnji prekidač
const int SERVO_PIN    = 26;
const int ENDSTOP_AKTIVAN = LOW;                  // razina kad je prekidač pritisnut (provjeriti)

const float KORACI_OKR = 200 * 8;                 // koraci motora po okretaju (mikrokorak 1/8)
const float i_p[N]  = {23.33, 19.0, 22.5, 23.31, 16.5, 19.19};  // prijenosni omjeri
const float q_min[N] = {-165, -90, -40, -165, -90, -180};       // granice zglobova [°]
const float q_max[N] = { 165,  90,  90,  165,  90,  180};
const float V_MAX = 45.0;                         // najveća brzina zglobova [°/s]
const float A_MAX = 120.0;                        // ubrzanje zglobova [°/s^2]
const int OTVORENA = 40, ZATVORENA = 110;         // kut servomotora prihvatnice [°]

// Ciklus prihvata i odlaganja (naredba C). Kutovi zglobova [°] izračunati su
// u MATLAB-u inverznom kinematikom: A = (350, 100), B = (300, -200) mm,
// visina hvata 15 mm, prilaz 100 mm iznad predmeta, prihvatnica prema dolje.
struct Korak { char vrsta; float q[N]; };        // 'J' gibanje, 'Z' zatvori, 'O' otvori
const Korak CIKLUS[] = {
  {'J', { 15.95, 40.50, 18.62, 0, 30.88,  15.95}},   // iznad A
  {'J', { 15.95, 57.19, 16.16, 0, 16.65,  15.95}},   // na A
  {'Z', {}},                                          // hvatanje
  {'J', { 15.95, 40.50, 18.62, 0, 30.88,  15.95}},   // iznad A
  {'J', {-33.69, 40.01, 19.59, 0, 30.40, -33.69}},   // iznad B
  {'J', {-33.69, 56.85, 17.12, 0, 16.03, -33.69}},   // na B
  {'O', {}},                                          // otpuštanje
  {'J', {-33.69, 40.01, 19.59, 0, 30.40, -33.69}},   // iznad B
  {'J', {  0, 0, 0, 0, 0, 0}}                         // početni položaj
};
const int BR_KORAKA = sizeof(CIKLUS) / sizeof(CIKLUS[0]);
int korak = -1;                                   // -1: ciklus se ne izvodi
unsigned long t_hvat = 0;                         // kraj čekanja na prihvatnicu [ms]

AccelStepper motor[N];
Servo prihvatnica;
float k[N];                                       // koraci motora po stupnju zgloba
String linija = "";
bool uGibanju = false;

void pomakni(const float q[]);
void obradi(String s);
void sljedeciKorak();

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < N; i++) {
    motor[i] = AccelStepper(AccelStepper::DRIVER, STEP_PIN[i], DIR_PIN[i]);
    k[i] = KORACI_OKR * i_p[i] / 360.0;
    motor[i].setCurrentPosition(0);               // početni položaj
    pinMode(ENA_PIN[i], OUTPUT);
    digitalWrite(ENA_PIN[i], LOW);                // driver uključen (provjeriti spoj ENA)
    if (ENDSTOP_PIN[i] >= 0) pinMode(ENDSTOP_PIN[i], INPUT);
  }
  prihvatnica.attach(SERVO_PIN);
  prihvatnica.write(OTVORENA);
}

void loop() {
  // čitanje naredbe znak po znak, bez zaustavljanja motora
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { obradi(linija); linija = ""; }
    else linija += c;
  }
  // jedan korak motora kad je na redu (trapezni profil računa AccelStepper)
  bool gotovo = true;
  for (int i = 0; i < N; i++) {
    if (uGibanju && ENDSTOP_PIN[i] >= 0 && digitalRead(ENDSTOP_PIN[i]) == ENDSTOP_AKTIVAN) {
      for (int j = 0; j < N; j++) motor[j].setCurrentPosition(motor[j].currentPosition());
      Serial.printf("GRESKA: krajnji prekidac zgloba %d\n", i + 1);   // trenutno zaustavljanje
      uGibanju = false;
      korak = -1;                                 // prekid ciklusa
      return;
    }
    motor[i].run();
    if (motor[i].distanceToGo() != 0) gotovo = false;
  }
  if (uGibanju && gotovo) { Serial.println("GOTOVO"); uGibanju = false; }

  // ciklus: sljedeći korak kad je prethodno gibanje ili hvatanje završeno
  if (korak >= 0 && !uGibanju && millis() >= t_hvat) sljedeciKorak();
}

void sljedeciKorak() {
  if (korak == BR_KORAKA) { korak = -1; Serial.println("CIKLUS GOTOV"); return; }
  const Korak &c = CIKLUS[korak++];
  if (c.vrsta == 'J') {
    pomakni(c.q);
  } else {
    prihvatnica.write(c.vrsta == 'Z' ? ZATVORENA : OTVORENA);
    t_hvat = millis() + 500;                      // 0,5 s za zatvaranje/otvaranje
  }
}

// Usklađeno gibanje: zajedničko vrijeme tf određuje zglob s najvećim zakretom,
// a ostali zglobovi uz isto ubrzanje dobivaju manju najveću brzinu
void pomakni(const float q[]) {
  float d[N], dmax = 0;
  for (int i = 0; i < N; i++) {
    d[i] = fabs(q[i] - motor[i].currentPosition() / k[i]);
    dmax = max(dmax, d[i]);
  }
  if (dmax < 0.01) { Serial.println("GOTOVO"); return; }
  float tf = (dmax >= V_MAX * V_MAX / A_MAX) ? dmax / V_MAX + V_MAX / A_MAX
                                              : 2 * sqrt(dmax / A_MAX);
  for (int i = 0; i < N; i++) {
    float V = (A_MAX * tf - sqrt(max(A_MAX * A_MAX * tf * tf - 4 * A_MAX * d[i], 0.0f))) / 2;
    motor[i].setMaxSpeed(max(V, 0.1f) * k[i]);
    motor[i].setAcceleration(A_MAX * k[i]);
    motor[i].moveTo(lround(q[i] * k[i]));
  }
  uGibanju = true;
}

void obradi(String s) {
  s.trim();
  if (s.length() == 0) return;
  char naredba = s.charAt(0);

  if (naredba == 'J') {
    float q[N];
    char *p = (char *)s.c_str() + 1;
    for (int i = 0; i < N; i++) {
      q[i] = strtod(p, &p);
      if (q[i] < q_min[i] || q[i] > q_max[i]) {   // provjera granica zglobova
        Serial.printf("GRESKA: zglob %d izvan granica\n", i + 1);
        return;
      }
    }
    pomakni(q);
  }
  else if (naredba == 'G') {
    prihvatnica.write(s.endsWith("1") ? ZATVORENA : OTVORENA);
    Serial.println("OK");
  }
  else if (naredba == 'P') {
    for (int i = 0; i < N; i++) Serial.printf("%.2f ", motor[i].currentPosition() / k[i]);
    Serial.println();
  }
  else if (naredba == 'S') {
    korak = -1;                                   // prekid ciklusa
    for (int i = 0; i < N; i++) motor[i].stop();  // usporavanje do zaustavljanja
    Serial.println("OK");
  }
  else if (naredba == 'C') {
    if (korak < 0) { korak = 0; Serial.println("CIKLUS"); }
  }
}
