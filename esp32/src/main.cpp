// ============================================================
//  main.cpp  —  Robot bípedo 8-DOF con ESP32
//
//  Pipeline (cada iteración):
//    1. Leer IMU → filtro complementario → pitch, roll
//    2. Detección de caída (|pitch|>45° ó |roll|>45°)
//    3. Corrección PD: Δθ_ankle = Kp·error + Kd·d(error)/dt
//    4. Generador de marcha → posición cartesiana de pies
//    5. IK → ángulos de servo para cada pierna
//    6. Verificar ZMP dentro del polígono de soporte
//    7. Escribir PWM a los 8 servos
//    8. Telemetría BLE + watchdog de desconexión (10 Hz)
// ============================================================

#include <Arduino.h>
#include <Preferences.h>
#include "config.h"
#include "kinematics.h"
#include "gait.h"
#include "imu_filter.h"
#include "servo_ctrl.h"
#include "ble_comm.h"

// ─── Instancias globales ────────────────────────────────────
ImuFilter       imu;
GaitGenerator   gait;
ServoController servo;
BleComm         ble;
Preferences     prefs;

// ─── Temporización ─────────────────────────────────────────
unsigned long last_control_ms = 0;
unsigned long last_gait_ms    = 0;
unsigned long last_ble_ms     = 0;

// ─── Estado del control PD ─────────────────────────────────
float pd_error_prev = 0.0f;
float ankle_corr    = 0.0f;   // corrección aplicada a ambos tobillos [rad]

// ─── Último GaitState calculado ────────────────────────────
GaitState current_state;

// ─── Flags de seguridad ────────────────────────────────────
bool robot_fallen   = false;  // true cuando |pitch|>45° ó |roll|>45°
bool prev_connected = false;  // para watchdog BLE
bool imu_ok         = false;  // IMU inicializado y calibrado

// ─── Callback para actualizar trim desde la app ────────────
//  Aplica el trim inmediatamente y lo persiste en flash NVS.
void onTrimCallback(int idx, float trim_rad)
{
    servo.setTrim(idx, trim_rad);
    prefs.begin("biped", false);
    char key[6];
    snprintf(key, sizeof(key), "t%d", idx);
    prefs.putFloat(key, trim_rad);
    prefs.end();
}

// ─── Lectura de batería: promedio 8 muestras ADC ───────────
static float readBatteryVoltage()
{
    int32_t sum = 0;
    for (int i = 0; i < 8; i++) {
        sum += analogRead(BATT_ADC_PIN);
        delayMicroseconds(50);
    }
    return (sum / (8.0f * BATT_ADC_MAX)) * BATT_REF_V * BATT_DIV_RATIO;
}

// ============================================================
void setup()
{
    Serial.begin(115200);
    Serial.println("[BIPED] Iniciando...");

    // ── Servos ───────────────────────────────────────────────
    servo.begin();
    Serial.println("[SERVO] OK");

    // ── IMU ──────────────────────────────────────────────────
    if (!imu.begin()) {
        Serial.println("[IMU] ERROR: MPU-6050 no detectado. Marcha desactivada.");
        // imu_ok permanece false: gait loop se salta, safe-state
    } else {
        Serial.println("[IMU] Calibrando giroscopio...");
        imu.calibrate(300);
        Serial.println("[IMU] OK");
        imu_ok = true;
    }

    // ── Marcha ───────────────────────────────────────────────
    gait.reset();

    // ── BLE ──────────────────────────────────────────────────
    ble.begin(&gait, onTrimCallback);
    Serial.println("[BLE] Advertising como '" BLE_DEVICE_NAME "'");

    // ── Cargar trims guardados en flash NVS ──────────────────
    prefs.begin("biped", true);   // read-only
    for (int i = 0; i < 8; i++) {
        char key[6];
        snprintf(key, sizeof(key), "t%d", i);
        servo.setTrim(i, prefs.getFloat(key, 0.0f));
    }
    prefs.end();
    Serial.println("[NVS] Trims cargados desde flash");

    Serial.println("[BIPED] Listo. Esperando conexión BLE...");

    // Postura inicial
    servo.standStill();
    delay(500);

    last_control_ms = millis();
    last_gait_ms    = millis();
    last_ble_ms     = millis();
}

// ============================================================
void loop()
{
    unsigned long now = millis();

    // ══════════════════════════════════════════════════════════
    //  LOOP DE CONTROL (100 Hz)
    //  Lectura IMU + detección de caída + corrección PD
    // ══════════════════════════════════════════════════════════
    if (now - last_control_ms >= CONTROL_LOOP_MS) {
        float dt = (now - last_control_ms) / 1000.0f;
        last_control_ms = now;

        if (imu_ok) {
            imu.update(dt);

            // ─ Detección de caída ─────────────────────────────
            if (!robot_fallen &&
                (fabsf(imu.pitch) > FALL_PITCH_TH ||
                 fabsf(imu.roll)  > FALL_ROLL_TH)) {
                robot_fallen = true;
                gait.command = GaitCommand::STOP;
                servo.standStill();
#if DEBUG_SERIAL
                Serial.printf("[SAFETY] Caída: pitch=%.1f° roll=%.1f°\n",
                    imu.pitch * 180.0f / (float)M_PI,
                    imu.roll  * 180.0f / (float)M_PI);
#endif
            }

            // ─ Recuperación: app envía CMD:RECOVER ────────────
            if (robot_fallen && gait.command == GaitCommand::RECOVER) {
                servo.standStill();
                robot_fallen = false;
                gait.command = GaitCommand::STAND;
#if DEBUG_SERIAL
                Serial.println("[SAFETY] Recuperación ejecutada");
#endif
            }

            // ─ Control PD (sólo cuando el robot está en pie) ──
            if (!robot_fallen) {
                float error   = imu.pitch;
                float d_error = (error - pd_error_prev) / dt;
                ankle_corr    = g_kp * error + g_kd * d_error;
                // Saturar corrección a ±0.2 rad (~11°)
                ankle_corr    = fmaxf(-0.2f, fminf(0.2f, ankle_corr));
                pd_error_prev = error;
            }
        }
    }

    // ══════════════════════════════════════════════════════════
    //  LOOP DE MARCHA (50 Hz)
    //  Generar trayectoria + IK + verificar ZMP + mover servos
    // ══════════════════════════════════════════════════════════
    if (now - last_gait_ms >= GAIT_LOOP_MS) {
        float dt = (now - last_gait_ms) / 1000.0f;
        last_gait_ms = now;

        // Saltar marcha si hay caída activa o el IMU no está listo
        if (!robot_fallen && imu_ok) {
            // Avanzar el generador de marcha
            current_state = gait.update(dt, ankle_corr);

            // ─ Verificar ZMP ────────────────────────────────────
            float support_cx = 0.0f;
            float support_cy = 0.0f;
            bool  check_single_support = false;

            switch (current_state.phase) {
            case GaitPhase::SWING_L:
                support_cx = gait.right_foot_x;
                support_cy = D_HIP / 2.0f;
                check_single_support = true;
                break;
            case GaitPhase::SWING_R:
                support_cx = gait.left_foot_x;
                support_cy = -D_HIP / 2.0f;
                check_single_support = true;
                break;
            default:
                break;
            }

            if (check_single_support) {
                bool zmp_ok = checkZMP(current_state.com,
                                       support_cx, support_cy, 0.5f);
                if (!zmp_ok) {
#if DEBUG_SERIAL
                    Serial.println("[ZMP] FAIL — abortando marcha");
#endif
                    gait.command = GaitCommand::STOP;
                }
            }

            // ─ Aplicar ángulos a los servos ───────────────────
            servo.applyLegs(current_state.left, current_state.right);
        }
    }

    // ══════════════════════════════════════════════════════════
    //  TELEMETRÍA BLE + WATCHDOG (10 Hz)
    // ══════════════════════════════════════════════════════════
    if (now - last_ble_ms >= BLE_REPORT_MS) {
        last_ble_ms = now;

        // ─ Watchdog BLE: detener marcha si la app se desconecta ─
        bool cur_connected = ble.connected;
        if (prev_connected && !cur_connected) {
            gait.command = GaitCommand::STOP;
#if DEBUG_SERIAL
            Serial.println("[BLE] Desconexión — marcha detenida");
#endif
        }
        prev_connected = cur_connected;

        // ─ Telemetría IMU ──────────────────────────────────────
        ble.sendTelemetry(
            imu.pitch,
            imu.roll,
            imu.ay,
            current_state.com.x,
            current_state.com.y,
            current_state.phase
        );

        // ─ Ángulos de servo ────────────────────────────────────
        float angles[8];
        for (int i = 0; i < 8; i++) angles[i] = servo.currentAngle(i);
        ble.sendServoTelemetry(angles);

        // ─ Batería: promedio de 8 lecturas ADC ─────────────────
        float batt_v = readBatteryVoltage();
        ble.sendBattery(batt_v);

        // Bajo voltaje: detener robot para proteger la LiPo
        if (batt_v > 1.0f && batt_v < BATT_LOW_V) {
            gait.command = GaitCommand::STOP;
#if DEBUG_SERIAL
            static bool batt_warned = false;
            if (!batt_warned) {
                Serial.printf("[SAFETY] Batería baja: %.2fV — deteniendo\n", batt_v);
                batt_warned = true;
            }
#endif
        }

#if DEBUG_SERIAL
        if (Serial.availableForWrite() > 50) {
            Serial.printf("[IMU] p=%.1f° r=%.1f° | batt=%.2fV | fallen=%d | BLE=%s\n",
                imu.pitch * 180.0f / (float)M_PI,
                imu.roll  * 180.0f / (float)M_PI,
                batt_v, (int)robot_fallen,
                ble.connected ? "on" : "off");
        }
#endif
    }
}
