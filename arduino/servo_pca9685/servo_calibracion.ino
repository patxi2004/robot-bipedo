#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

#define SERVO_FREQ   50
#define NUM_CHANNELS 16

// =============================================
// TABLA DE CALIBRACION POR CANAL
// Ajusta SERVOMIN y SERVOMAX para cada servo
// =============================================
struct ServoCalib {
  int minPulso;   // Pulso para 0°
  int maxPulso;   // Pulso para 180°
  int centro;     // Pulso para 90° (calculado o manual)
  bool invertido; // true = invierte la direccion
};

ServoCalib calibracion[NUM_CHANNELS] = {
  // canal  minPulso  maxPulso  centro  invertido
  /* 0  */ { 150,     600,      375,    false },
  /* 1  */ { 150,     600,      375,    false },
  /* 2  */ { 150,     600,      375,    false },
  /* 3  */ { 150,     600,      375,    false },
  /* 4  */ { 150,     600,      375,    false },
  /* 5  */ { 150,     600,      375,    false },
  /* 6  */ { 150,     600,      375,    false },
  /* 7  */ { 150,     600,      375,    false },
  /* 8  */ { 150,     600,      375,    false },
  /* 9  */ { 150,     600,      375,    false },
  /* 10 */ { 150,     600,      375,    false },
  /* 11 */ { 150,     600,      375,    false },
  /* 12 */ { 150,     600,      375,    false },
  /* 13 */ { 150,     600,      375,    false },
  /* 14 */ { 150,     600,      375,    false },
  /* 15 */ { 150,     600,      375,    false },
};

// =============================================
// MODO DE OPERACION
// =============================================
// 'A' = calibracion automatica secuencial
// 'M' = control manual por serial
// 'T' = test de todos los canales
char modo = 'M';

// Canal activo en modo manual
uint8_t canalActivo = 0;

// =============================================
// FUNCIONES UTILITARIAS
// =============================================

/**
 * Convierte grados a pulso PWM aplicando calibracion del canal
 */
int gradosAPulso(uint8_t canal, int grados) {
  grados = constrain(grados, 0, 180);
  ServoCalib& c = calibracion[canal];
  if (c.invertido) {
    grados = 180 - grados;
  }
  return map(grados, 0, 180, c.minPulso, c.maxPulso);
}

/**
 * Mueve un servo a los grados indicados
 */
void moverServo(uint8_t canal, int grados) {
  if (canal >= NUM_CHANNELS) return;
  int pulso = gradosAPulso(canal, grados);
  pwm.setPWM(canal, 0, pulso);
  Serial.print("Canal ");
  Serial.print(canal);
  Serial.print(" -> ");
  Serial.print(grados);
  Serial.print(" grados (pulso: ");
  Serial.print(pulso);
  Serial.println(")");
}

/**
 * Mueve un servo directamente con valor de pulso (para calibracion)
 */
void moverServoPulso(uint8_t canal, int pulso) {
  if (canal >= NUM_CHANNELS) return;
  pulso = constrain(pulso, 100, 700);
  pwm.setPWM(canal, 0, pulso);
  Serial.print("Canal ");
  Serial.print(canal);
  Serial.print(" -> pulso directo: ");
  Serial.println(pulso);
}

/**
 * Centra todos los servos a 90°
 */
void centrarTodos() {
  Serial.println("Centrando todos los servos a 90 grados...");
  for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
    moverServo(i, 90);
    delay(20);
  }
}

/**
 * Test secuencial: mueve cada canal 0->90->180->90
 */
void testSecuencial() {
  Serial.println("\n=== TEST SECUENCIAL DE TODOS LOS CANALES ===");
  for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
    Serial.print("\n-- Canal ");
    Serial.print(i);
    Serial.println(" --");

    moverServo(i, 0);
    delay(800);
    moverServo(i, 90);
    delay(800);
    moverServo(i, 180);
    delay(800);
    moverServo(i, 90);
    delay(500);
  }
  Serial.println("\n=== TEST COMPLETADO ===");
}

/**
 * Imprime el menu de ayuda
 */
void imprimirAyuda() {
  Serial.println("\n========================================");
  Serial.println("  COMANDOS DISPONIBLES (Serial Monitor)");
  Serial.println("========================================");
  Serial.println("  cN     -> Seleccionar canal N (ej: c0, c5)");
  Serial.println("  gNNN   -> Mover canal activo a NNN grados (ej: g90)");
  Serial.println("  pNNN   -> Pulso directo NNN (ej: p375) - para calibrar");
  Serial.println("  minNNN -> Fijar pulso minimo canal activo (ej: min150)");
  Serial.println("  maxNNN -> Fijar pulso maximo canal activo (ej: max600)");
  Serial.println("  inv    -> Invertir direccion canal activo");
  Serial.println("  info   -> Ver calibracion de todos los canales");
  Serial.println("  center -> Centrar todos los servos a 90 grados");
  Serial.println("  test   -> Test secuencial todos los canales");
  Serial.println("  help   -> Mostrar este menu");
  Serial.println("========================================");
  Serial.print("Canal activo: ");
  Serial.println(canalActivo);
}

/**
 * Imprime la tabla de calibracion actual
 */
void imprimirCalibración() {
  Serial.println("\n=== CALIBRACION ACTUAL ===");
  Serial.println("Canal | MinPulso | MaxPulso | Centro | Invertido");
  Serial.println("------+----------+----------+--------+----------");
  for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
    Serial.print("  ");
    if (i < 10) Serial.print(" ");
    Serial.print(i);
    Serial.print("  |   ");
    Serial.print(calibracion[i].minPulso);
    Serial.print("    |   ");
    Serial.print(calibracion[i].maxPulso);
    Serial.print("    |  ");
    Serial.print(calibracion[i].centro);
    Serial.print("   |    ");
    Serial.println(calibracion[i].invertido ? "SI" : "NO");
  }
  Serial.println("========================");
}

// =============================================
// PROCESAMIENTO DE COMANDOS SERIAL
// =============================================
void procesarComando(String cmd) {
  cmd.trim();
  cmd.toLowerCase();

  if (cmd.startsWith("c") && cmd.length() >= 2) {
    int canal = cmd.substring(1).toInt();
    if (canal >= 0 && canal < NUM_CHANNELS) {
      canalActivo = (uint8_t)canal;
      Serial.print("Canal activo: ");
      Serial.println(canalActivo);
    } else {
      Serial.println("ERROR: Canal fuera de rango (0-15)");
    }
  }
  else if (cmd.startsWith("g") && cmd.length() >= 2) {
    int grados = cmd.substring(1).toInt();
    moverServo(canalActivo, grados);
  }
  else if (cmd.startsWith("p") && cmd.length() >= 2) {
    int pulso = cmd.substring(1).toInt();
    moverServoPulso(canalActivo, pulso);
  }
  else if (cmd.startsWith("min") && cmd.length() >= 4) {
    int val = cmd.substring(3).toInt();
    val = constrain(val, 100, 700);
    calibracion[canalActivo].minPulso = val;
    calibracion[canalActivo].centro = (calibracion[canalActivo].minPulso + calibracion[canalActivo].maxPulso) / 2;
    Serial.print("Canal ");
    Serial.print(canalActivo);
    Serial.print(" - minPulso actualizado a: ");
    Serial.println(val);
  }
  else if (cmd.startsWith("max") && cmd.length() >= 4) {
    int val = cmd.substring(3).toInt();
    val = constrain(val, 100, 700);
    calibracion[canalActivo].maxPulso = val;
    calibracion[canalActivo].centro = (calibracion[canalActivo].minPulso + calibracion[canalActivo].maxPulso) / 2;
    Serial.print("Canal ");
    Serial.print(canalActivo);
    Serial.print(" - maxPulso actualizado a: ");
    Serial.println(val);
  }
  else if (cmd == "inv") {
    calibracion[canalActivo].invertido = !calibracion[canalActivo].invertido;
    Serial.print("Canal ");
    Serial.print(canalActivo);
    Serial.print(" invertido: ");
    Serial.println(calibracion[canalActivo].invertido ? "SI" : "NO");
  }
  else if (cmd == "info") {
    imprimirCalibración();
  }
  else if (cmd == "center") {
    centrarTodos();
  }
  else if (cmd == "test") {
    testSecuencial();
  }
  else if (cmd == "help") {
    imprimirAyuda();
  }
  else {
    Serial.print("Comando no reconocido: ");
    Serial.println(cmd);
    Serial.println("Escribe 'help' para ver los comandos disponibles.");
  }
}

// =============================================
// SETUP Y LOOP
// =============================================
void setup() {
  Serial.begin(9600);
  while (!Serial) { ; }

  Wire.begin();
  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);
  delay(10);

  Serial.println("\n====================================");
  Serial.println("  CALIBRADOR PCA9685 - Arduino UNO");
  Serial.println("====================================");
  Serial.print("Canales disponibles: ");
  Serial.println(NUM_CHANNELS);
  Serial.print("Frecuencia PWM: ");
  Serial.print(SERVO_FREQ);
  Serial.println(" Hz");

  // Centra todos al iniciar
  centrarTodos();
  imprimirAyuda();
}

void loop() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    procesarComando(cmd);
  }
}
