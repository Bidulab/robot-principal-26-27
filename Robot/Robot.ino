#include <math.h>
#include <Servo.h>
#include <Arduino.h>

#include "Remote.h"
#include <TMC2209.h>
#include "MyStepper.h"
#include <TimerThree.h>

#define LED 13

#define MAIN_DRIVERS_SERIAL Serial1
#define CLAMP_DRIVER_SERIAL Serial2

// Define stepper pins
#define MAIN_DRIVERS_EN_PIN 54    // A0
#define CLAMP_DRIVER_EN_PIN 55    // A1
#define CLAMP_DRIVER_DIAG_PIN 56  // A2


#define MAIN_DRIVER_1_STEP_PIN 9
#define MAIN_DRIVER_1_DIR_PIN 8
#define MAIN_DRIVER_2_STEP_PIN 5
#define MAIN_DRIVER_2_DIR_PIN 4
#define MAIN_DRIVER_3_STEP_PIN 11
#define MAIN_DRIVER_3_DIR_PIN 10
#define MAIN_DRIVER_4_STEP_PIN 3
#define MAIN_DRIVER_4_DIR_PIN 2
#define CLAMP_DRIVER_STEP_PIN 13
#define CLAMP_DRIVER_DIR_PIN 12
// V=60 micro_step=4 ok
// V=70 micro_step=4 ok
// V=75 micro_step=4 non
#define VITESSE_MAX_VIS 70.0

// ----- Tir des balles:
#define ENA_VITESSE_PIN 10  // PWM - vitesse - non utiliser actuellement
#define IN1_BALLES 9       // dans un sense
#define IN2_BALLES 8       // dans l'autre sense

// ----- verrin éléctrique:   METTRE LES BONNES PIN:
#define IN1_VERRIN 22
#define IN2_VERRIN 23

#define CAPTEUR_FIN_COURSE 25

// -----

MyStepper stepper_1;
MyStepper stepper_2;
MyStepper stepper_3;
MyStepper stepper_4;
TMC2209 clamp_driver;

Servo servo1;
Servo servo2;
Servo servo3;
Servo servo4;

Remote* myRemote;
HardwareSerial & clamp_driver_sstream = CLAMP_DRIVER_SERIAL;

float speed, spin;
const float rotation = .8;
double angle;

bool btt1_pressed = false;
bool btt2_pressed = false;
bool btt3_pressed = false;
bool btt4_pressed = false;

bool encoder_sw_pressed = false;

bool servo1_closed = false;
bool servo2_closed = false;
bool servo3_closed = false;
bool servo4_closed = false;

// Vis sans fin
float moteurClamp = 0.0;

void config_2209(TMC2209& stepper_driver);
void updateMotorSpeed(float* current, float target, TMC2209& stepper);

void stepper_it() {
  stepper_1.loop();
  stepper_2.loop();
  stepper_3.loop();
  stepper_4.loop();
}

void setup() {
  delay(1000);

  myRemote = new Remote(9600, 30);
  delay(500);

  pinMode(MAIN_DRIVERS_EN_PIN, OUTPUT);
  pinMode(CLAMP_DRIVER_EN_PIN, OUTPUT);
  pinMode(CLAMP_DRIVER_DIAG_PIN, INPUT);
  digitalWrite(MAIN_DRIVERS_EN_PIN, LOW);  // Enabled
  digitalWrite(CLAMP_DRIVER_EN_PIN, LOW);  // Enabled

  pinMode(LED, OUTPUT);

  servo1.attach(6);  //68
  servo2.attach(7);  //67
  servo3.attach(44);
  servo4.attach(46);

  delay(500);

  stepper_1.begin(MAIN_DRIVER_1_STEP_PIN, MAIN_DRIVER_1_DIR_PIN);
  stepper_2.begin(MAIN_DRIVER_2_STEP_PIN, MAIN_DRIVER_2_DIR_PIN);
  stepper_3.begin(MAIN_DRIVER_3_STEP_PIN, MAIN_DRIVER_3_DIR_PIN);
  stepper_4.begin(MAIN_DRIVER_4_STEP_PIN, MAIN_DRIVER_4_DIR_PIN);
  stepper_1.spin(0.0);
  stepper_2.spin(0.0);
  stepper_3.spin(0.0);
  stepper_4.spin(0.0);

  clamp_driver.setup(clamp_driver_sstream, 115200, TMC2209::SERIAL_ADDRESS_0);
  config_2209(clamp_driver);

  ouvrir_pinces();

  // Give time to the remote to start
  delay(200);

  Timer3.initialize(2000);
  Timer3.attachInterrupt(stepper_it);

  //pinMode(ENA_VITESSE_PIN, OUTPUT);
  pinMode(IN1_BALLES, OUTPUT);
  pinMode(IN2_BALLES, OUTPUT);

  pinMode(CAPTEUR_FIN_COURSE, INPUT_PULLUP);
}

int conteur_tir_ball = 0;    // pour le tir des balles, pour tirer pendent quelque secondes. quand = 0, pas de tir, sinon, tir et décrémenter le conteur

const int temps_timeout = 30000;
int telecomande_timeout = temps_timeout;  // pour savoir quand la télécomande est déconnecter

int vitesse_vis = 0;
bool vers_le_haut = false;   // si la visse sans fin monte

void loop() {


  if (myRemote->updateValues()) {
    telecomande_timeout = temps_timeout;

    float xVal = (float)myRemote->Joystick1_X;
    float yVal = (float)myRemote->Joystick1_Y;
    float aVal = (float)myRemote->Joystick2_X;

    spin = aVal;
    if (abs(aVal) < 30)
      spin = 0;
    else {
      if (aVal > 0)
        spin -= 30;
      else
        spin += 30;
    }
    spin *= rotation;

    float moteur1_target = spin;  //Derriere
    float moteur2_target = spin;  //Droite
    float moteur3_target = spin;  //Gauche
    float moteur4_target = spin;  //Avant
    if (abs(xVal) < 30)
      xVal = 0;
    else {
      if (xVal > 0)
        xVal -= 30;
      else
        xVal += 30;
    }
    if (abs(yVal) < 30)
      yVal = 0;
    else {
      if (yVal > 0)
        yVal -= 30;
      else
        yVal += 30;
    }
    if (abs(xVal) > 30 || abs(yVal) > 30) {
      if (abs(xVal) < abs(yVal)) {

        // Avant Arriere
        moteur2_target -= yVal;
        moteur3_target += yVal;
      } else {
        // Gauche Droite
        moteur1_target -= xVal;
        moteur4_target += xVal;
      }
    }

    // faire le déplacement en diagonale pour récupérer les caisses
    if (myRemote->Joystick1_SW) {
      const float v = 100.0;  // vitesse de la diagonale

      moteur1_target = -v;
      moteur2_target = -v;
      moteur3_target = v;
      moteur4_target = v;
    }
    else if (myRemote->Joystick2_SW) { // déplacement pour prendre le Graal
      const float v = 100.0;  // vitesse de la diagonale

      moteur1_target = v;
      moteur2_target = -v;
      moteur3_target = v;
      moteur4_target = -v;
    }

    stepper_1.spin(moteur1_target * 8.0);
    stepper_2.spin(moteur2_target * 8.0);
    stepper_3.spin(moteur3_target * 8.0);
    stepper_4.spin(moteur4_target * 8.0);

    if (myRemote->Button4) {// && !btt4_pressed) {
      digitalWrite(IN1_VERRIN, HIGH);
      digitalWrite(IN2_VERRIN, LOW);

      servo3_closed = !servo3_closed;
    }
    else if (myRemote->Button3){// && !btt3_pressed) {

      digitalWrite(IN1_VERRIN, LOW);
      digitalWrite(IN2_VERRIN, HIGH);

      servo4_closed = !servo4_closed;
    }
    else {    // arrêt du verrin
      digitalWrite(IN1_VERRIN, LOW);
      digitalWrite(IN2_VERRIN, LOW);

    }

    if (myRemote->Button2 && !btt2_pressed) {
      vitesse_vis = -VITESSE_MAX_VIS;
      vers_le_haut = true;
      //updateMotorSpeed(&moteurClamp, VITESSE_MAX_VIS, clamp_driver);
    }
    if (!digitalRead(CAPTEUR_FIN_COURSE)) {
      vitesse_vis = 0;
      vers_le_haut = false;
    }

    if (myRemote->Button1){// && !btt1_pressed) {
      //updateMotorSpeed(&moteurClamp, -VITESSE_MAX_VIS, clamp_driver);
      vitesse_vis = VITESSE_MAX_VIS;
      vers_le_haut = false;

    } else if (!vers_le_haut) {
      vitesse_vis = 0;
    }

    updateMotorSpeed(&moteurClamp, vitesse_vis, clamp_driver);

    btt1_pressed = myRemote->Button1;
    btt2_pressed = myRemote->Button2;
    btt3_pressed = myRemote->Button3;
    btt4_pressed = myRemote->Button4;

    // tir des balles (appuiller pour allumer le moteur)
    if (myRemote->Encoder_SW && !encoder_sw_pressed) {
      if (conteur_tir_ball > 0) {        // le tir des balles est déjà en cours
        conteur_tir_ball = 0;       // annuler le tir des balles
      }
      else {
        conteur_tir_ball = 35;      // faire le tir des balles
      }
    }

    if (conteur_tir_ball > 0) {
      //analogWrite(ENA_VITESSE_PIN, 128);
      digitalWrite(IN1_BALLES, HIGH);
      digitalWrite(IN2_BALLES, LOW);
      conteur_tir_ball--;
    }
    else {
      //analogWrite(ENA_VITESSE_PIN, 0);
      digitalWrite(IN1_BALLES, LOW);
      digitalWrite(IN2_BALLES, LOW);
    }

    encoder_sw_pressed = myRemote->Encoder_SW;

    digitalWrite(LED, myRemote->Button1 || myRemote->Button2 || myRemote->Button3 || myRemote->Button4 || myRemote->Joystick1_SW || myRemote->Joystick2_SW);
  } else {
    telecomande_timeout--;
  }

  if (telecomande_timeout < 0) { // timeout
    stepper_1.spin(0.0);
    stepper_2.spin(0.0);
    stepper_3.spin(0.0);
    stepper_4.spin(0.0);
    telecomande_timeout = -1;
  }
}
void ouvrir_pinces() {
  servo1.write(40);
  servo2.write(40);
  servo3.write(40);
  servo4.write(40);
  /*servo1_closed = false;
  servo2_closed = false;
  servo3_closed = false;
  servo4_closed = false;*/
}
void fermer_pinces() {
  servo1.write(180);
  servo2.write(180);
  servo3.write(180);
  servo4.write(180);
  /*servo1_closed = true;
  servo2_closed = true;
  servo3_closed = true;
  servo4_closed = true;*/
}


void updateMotorSpeed(float* current, float target, TMC2209& stepper) {
  const float acceleration = 15.0;
  if (target == 0.0){
    *current = 0.0;
  } else if (*current < target) {
    *current += acceleration;
    if (*current > target) *current = target; // Avoid overshoot
  } else if (*current > target) {
    *current -= acceleration;
    if (*current < target) *current = target; // Avoid undershoot
  }
  stepper.moveAtVelocity((int32_t)((*current) * 160));
}

void config_2209(TMC2209& stepper_driver){
  delay(10);

  stepper_driver.setRunCurrent(100);
  delay(10);

  stepper_driver.useExternalSenseResistors();

  stepper_driver.enableCoolStep();
  stepper_driver.setMicrostepsPerStepPowerOfTwo(4);
  delay(20);

  stepper_driver.enable();
}