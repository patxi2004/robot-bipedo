#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

int gradosAPulso(int grados) {
  return map(grados, 0, 180, 150, 600);
}

void moverServo(int canal, int grados) {
  pwm.setPWM(canal, 0, gradosAPulso(grados));
}

void setup() {
  Serial.begin(9600);
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(10);
  Serial.println("=== PRUEBA DE POSICIONES ===");
  Serial.println("Todos los servos a 90 grados");

  // Poner TODOS los servos a 90°
  for(int i = 0; i < 8; i++) {
    moverServo(i, 90);
  }
}

void loop() {
  // Nada - solo setup
}
