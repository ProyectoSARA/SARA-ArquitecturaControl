/**
 ******************************************************************************
 * @file           : app_config.h
 * @brief          : Gobernanza de compilación modular y frecuencias operativas.
 * @target         : STM32H755ZI-Q (Cortex-M7)
 ******************************************************************************
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* =========================================================================
 * BANDERAS DE ACTIVACIÓN SENSORIAL Y DE CONTROL (1: Activo, 0: Inactivo)
 * ========================================================================= */
#define ENABLE_IMU_SENSORS        1   /* MPU-6050 en I2C1 e I2C2 */
#define ENABLE_FSR_MATRIX         1   /* Plantilla FSR multiplexada en I2C4 */
#define TEST_MODE_CAN_MOTOR       0   /* Prueba dinámica de actuador CubeMars */
#define ENABLE_HARDWARE_SCANNER   0   /* Sondeo de direcciones I2C al arranque */

/* =========================================================================
 * ASIGNACIÓN TEMPORAL METROLÓGICA (DETERMINISMO HARD REAL-TIME)
 * ========================================================================= */
#define IMU_SAMPLE_FREQ_HZ        100 /* Lazo cinemático principal: 10 ms */
#define FSR_SAMPLE_FREQ_HZ        50  /* Submuestreo de matriz podal: 20 ms */
#define TELEMETRY_FREQ_HZ         100 /* Transmisión serie DMA: 10 ms */

#endif /* APP_CONFIG_H */