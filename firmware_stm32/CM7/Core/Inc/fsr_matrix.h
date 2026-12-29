/**
 ******************************************************************************
 * @file           : fsr_matrix.h
 * @brief          : Interfaz de adquisición baropodométrica multiplexada.
 * @target         : STM32H755ZI-Q (Cortex-M7)
 ******************************************************************************
 */
#ifndef FSR_MATRIX_H
#define FSR_MATRIX_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa los buses y registros de configuración del ADS1115.
 */
void FSR_Init(void);

/**
 * @brief Máquina de estados no bloqueante para el barrido a 50 Hz.
 *        Debe ser invocada periódicamente dentro del lazo principal.
 */
void FSR_Process_StateMachine(void);

/**
 * @brief Retorna un puntero constante al vector de 12 canales de fuerza FSR.
 */
const uint16_t* FSR_Get_Values(void);

/**
 * @brief Evalúa la condición de contacto del talón (Heel Strike) para ZUPT.
 */
bool FSR_Is_Stance_Detected(void);

/* Extensiones Cinemático-Cinéticas */
float           FSR_Get_Total_Force_N(void);
float           FSR_Get_CoP_Y(void);

#ifdef __cplusplus
}
#endif

#endif /* FSR_MATRIX_H */