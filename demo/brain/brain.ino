// Airdrop brain: the merged algorithm on a NodeMCU (ESP8266).
//
// The laptop (demo/hil.py) flies the 6-DOF parafoil simulator. Every 50 ms it
// sends this board what the sensors would read; the board runs the whole
// guidance algorithm (brain.h), sends back its steering command, and pulls the
// matching brake line with a servo.
//
// Arduino IDE: board "NodeMCU 1.0 (ESP-12E Module)", CPU Frequency 160 MHz.
//
// Wiring (servo wires: orange = signal, red = +5 V, brown = ground)
//   left  servo orange  -> D5      right servo orange -> D6
//   both servo reds     -> VU      (the USB's 5 V; NOT the 3V3 pin)
//   both servo browns   -> G
// If the board restarts whenever the servos move, USB cannot supply them:
// power the reds from a 4 x AA pack instead, and join its minus to G.
//
// Serial protocol, 115200 baud, one line each way per step:
//   P                                  -> READY
//   R dt vh vz R tau tx ty             -> OK         (new drop)
//   S x y alt thm dg vgx vgy vtx vty   -> C turn k mu wx wy sigma phase us

#include <ESP8266WiFi.h>
#include <Servo.h>
#include "brain.h"

// ---- change these to suit your servos and how they are mounted ----------
const int PIN_LEFT = D5;
const int PIN_RIGHT = D6;
const int REST_DEG = 20;          // servo angle with the brake line slack
const int PULL_DEG = 160;         // servo angle with the brake line fully pulled
const bool LEFT_MIRRORED = false; // true if this servo turns the other way to pull
const bool RIGHT_MIRRORED = true;
// --------------------------------------------------------------------------

Servo leftServo, rightServo;
brain::Brain b;
char buf[256];
int len = 0;

void writeServo(Servo& s, bool mirrored, float pull) {
  int deg = REST_DEG + (int)(pull * (PULL_DEG - REST_DEG) + 0.5f);
  s.write(mirrored ? 180 - deg : deg);
}

// turn > 0 is a left turn: pull the left brake. turn < 0 pulls the right.
void setBrakes(float turn) {
  writeServo(leftServo, LEFT_MIRRORED, turn > 0 ? turn : 0);
  writeServo(rightServo, RIGHT_MIRRORED, turn < 0 ? -turn : 0);
  digitalWrite(LED_BUILTIN, turn == 0 ? HIGH : LOW);   // LED on while braking
}

void handle(char* line) {
  double v[12];
  int n = 0;
  char* p = line + 1;
  while (n < 12) {
    char* e;
    double d = strtod(p, &e);
    if (e == p) break;
    v[n++] = d;
    p = e;
  }
  if (line[0] == 'P') {
    Serial.println("READY");
  } else if (line[0] == 'R' && n >= 7) {
    b.reset(v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
    setBrakes(0);
    Serial.println("OK");
  } else if (line[0] == 'S' && n >= 9) {
    uint32_t t0 = micros();
    brain::Out o = b.step(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]);
    uint32_t us = micros() - t0;
    setBrakes(o.turn);
    Serial.print("C ");
    Serial.print((int)o.turn); Serial.print(' ');
    Serial.print(o.k, 4); Serial.print(' ');
    Serial.print(o.mu_gust, 4); Serial.print(' ');
    Serial.print(o.wx, 4); Serial.print(' ');
    Serial.print(o.wy, 4); Serial.print(' ');
    Serial.print(o.wind_sigma, 4); Serial.print(' ');
    Serial.print(o.phase); Serial.print(' ');
    Serial.println(us);
  } else {
    Serial.println("ERR");
  }
}

void setup() {
  WiFi.mode(WIFI_OFF);       // radio off: saves USB current for the servos
  WiFi.forceSleepBegin();
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  leftServo.attach(PIN_LEFT, 500, 2400);
  rightServo.attach(PIN_RIGHT, 500, 2400);
  // Self-test: pull each brake once, so you can see the wiring works.
  setBrakes(1);  delay(700);
  setBrakes(-1); delay(700);
  setBrakes(0);  delay(300);
  Serial.println();
  Serial.println("READY");
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (len) {
        buf[len] = 0;
        handle(buf);
        len = 0;
      }
    } else if (len < (int)sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}
