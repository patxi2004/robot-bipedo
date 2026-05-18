# Biomecanica - Robot bipedo

Este repositorio agrupa los componentes principales de un robot bipedo: una aplicacion movil para control, firmware para ESP32 y sketches de Arduino orientados a pruebas y calibracion de servomotores. El foco del proyecto es la puesta a punto biomecanica del sistema, desde la comunicacion inalambrica hasta el ajuste fino de actuadores.

## Componentes del repositorio

### `app/`

Aplicacion Flutter llamada `biped_controller` para controlar un robot bipedo de 8 grados de libertad via BLE.

Tecnologias y dependencias principales:

- Flutter y Dart 3.
- `flutter_blue_plus` para la comunicacion BLE con el ESP32.
- `provider` para el manejo de estado.

La estructura visible de la app incluye `main.dart`, `models`, `screens`, `services` y `widgets`, lo que indica una separacion entre interfaz, logica de comunicacion y estado de la aplicacion.

### `esp32/`

Firmware basado en PlatformIO y framework Arduino para un ESP32.

Configuracion destacada:

- Placa `esp32dev`.
- Comunicacion serial a `115200`.
- Carga rapida a `921600`.
- BLE habilitado mediante flags de compilacion.
- Organizacion modular en archivos como `ble_comm.h`, `config.h`, `gait.h`, `imu_filter.h`, `kinematics.h` y `servo_ctrl.h`.

Por la estructura del codigo, este bloque esta pensado para centralizar la comunicacion BLE, el control de servos, la cinematica y la logica de marcha o equilibrio del robot.

### `arduino/`

Conjunto de sketches para pruebas directas con PCA9685 y servomotores.

Incluye:

- `servo_pca9685/servo_calibracion.ino`: calibrador principal para hasta 16 canales del PCA9685, con ajuste de pulsos minimos y maximos, inversion por canal y control por monitor serial.
- `servo_pca9685/servo_pca9685.ino`: prueba rapida para llevar los servos a una posicion base de 90 grados.
- `servo_pca9685/prueba_servos/prueba_servos.ino`: prueba simple de centrado para los primeros 8 servos.

Estos sketches usan `Wire.h` y `Adafruit_PWMServoDriver`, configurando PWM a 50 Hz, que es la frecuencia comun de servos.

## Flujo general del proyecto

1. La app Flutter actua como interfaz de control.
2. El ESP32 recibe y procesa comandos via BLE.
3. El subsistema de actuadores se ajusta y valida con pruebas locales de Arduino y PCA9685.
4. La calibracion de servos sirve como base para integrar movimientos mas complejos, como marcha o balanceo.

## Uso actual

El estado visible del repositorio sugiere que el proyecto esta en una fase de integracion de hardware y software, donde lo mas desarrollado y verificable dentro del workspace actual es la calibracion de servos. Aun asi, la presencia de la app Flutter y del firmware ESP32 muestra una arquitectura completa orientada a control remoto y evolucion hacia locomocion coordinada.

## Objetivo del repositorio

Biomecanica busca servir como base de desarrollo para un robot bipedo, integrando:

- interfaz de usuario,
- comunicacion BLE,
- control de actuadores,
- calibracion mecanica,
- y futura logica de movimiento.

En resumen, no es solo un conjunto de pruebas aisladas: es la base de un sistema robotico dividido en capas, donde cada carpeta resuelve una parte concreta del control del bipedo.