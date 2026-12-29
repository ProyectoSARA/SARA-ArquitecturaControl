/**
 ******************************************************************************
 * @file           : fsr_matrix.c
 * @brief          : Driver no bloqueante del ADS1115 (I2C4), MUX 74HC4067 (GPIOD)
 *                   y cálculo de variables cinéticas plantares (CoP, GRF, Stance).
 ******************************************************************************
 */
#include "fsr_matrix.h"
#include "fsr_thresholds.h" /* Generado por process_fsr_baseline.py */
#include "main.h"

extern I2C_HandleTypeDef hi2c4;

#define ADS1115_ADDR_SHIFTED   (0x48 << 1)
#define ADS1115_REG_CONVERSION 0x00
#define ADS1115_REG_CONFIG     0x01

/* Constantes de calibración cuasi-estática */
#define FSR_FORCE_SCALE_K      0.002703f  /* Constante [N/LSB] derivada del paso 3 Inicial fue 0.0385f */ 
#define FSR_MIN_FORCE_STANCE_N 35.0f    /* Umbral mínimo de fuerza total para apoyo [N] */

/* Mapeo de hardware del multiplexor 74HC4067 */
static const uint8_t mux_channels[12] = {0, 1, 2, 3, 4, 5, 10, 11, 12, 13, 14, 15};

/* =========================================================================
 * VECTOR DE CONSTANTES GEOMÉTRICAS SAGITALES (ISB FOOT COORDINATE SYSTEM)
 * Distancias absolutas en metros desde el polo posterior del calcáneo (Y = 0)
 * Mapeo: Índice k corresponde al canal físico de adquisición k (FSR k+1)
 * ========================================================================= */
static const float SENSEL_Y_POS_M[12] = {
    0.18977f,  /* C00 (FSR 01): Metatarso medial        */
    0.24247f,  /* C01 (FSR 02): Hallux                   */
    0.18773f,  /* C02 (FSR 03): Metatarso central       */
    0.14043f,  /* C03 (FSR 04): Mediopié anterior       */
    0.13868f,  /* C04 (FSR 05): Mediopié anterior       */
    0.24558f,  /* C05 (FSR 06): Falanges distales       */
    0.10469f,  /* C06 (FSR 07): Istmo / Mediopié medial */
    0.19459f,  /* C07 (FSR 08): Metatarso lateral       */
    0.06875f,  /* C08 (FSR 09): Retropié anterior       */
    0.04690f,  /* C09 (FSR 10): Talón anterior medial   */
    0.04783f,  /* C10 (FSR 11): Talón anterior lateral  */
    0.02750f   /* C11 (FSR 12): Polo posterior del talón*/
};

static uint16_t fsr_readings[12] = {0};
static uint8_t  active_channel_idx = 0;
static uint8_t  state = 0;
static uint32_t tick_start_conv = 0;

static void MUX_Select(uint8_t ch)
{
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_7, (ch & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_6, (ch & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_5, (ch & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, (ch & 0x08) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    for (volatile int i = 0; i < 200; i++) { __NOP(); }
}

void FSR_Init(void)
{
    active_channel_idx = 0;
    state = 0;
    MUX_Select(mux_channels[0]);
}

void FSR_Process_StateMachine(void)
{
    uint32_t now = HAL_GetTick();

    switch (state)
    {
    case 0: /* Conmutar canal MUX y disparar conversión Single-Shot */
        MUX_Select(mux_channels[active_channel_idx]);
        uint8_t config_cmd[3] = { ADS1115_REG_CONFIG, 0xC3, 0xE3 }; /* 860 SPS, ±4.096V */
        if (HAL_I2C_Master_Transmit(&hi2c4, ADS1115_ADDR_SHIFTED, config_cmd, 3, 5) == HAL_OK) {
            tick_start_conv = now;
            state = 1;
        } else {
            __HAL_I2C_CLEAR_FLAG(&hi2c4, I2C_FLAG_AF | I2C_FLAG_BERR);
            active_channel_idx = (active_channel_idx + 1) % 12;
        }
        break;

    case 1: /* Esperar periodo de conversión (~1.16 ms) */
        if ((now - tick_start_conv) >= 2) {
            uint8_t reg_ptr = ADS1115_REG_CONVERSION;
            uint8_t data[2] = {0, 0};

            if (HAL_I2C_Master_Transmit(&hi2c4, ADS1115_ADDR_SHIFTED, &reg_ptr, 1, 5) == HAL_OK &&
                HAL_I2C_Master_Receive(&hi2c4, ADS1115_ADDR_SHIFTED, data, 2, 5) == HAL_OK) {
                int16_t raw = (int16_t)((data[0] << 8) | data[1]);
                fsr_readings[active_channel_idx] = (raw > 0) ? (uint16_t)raw : 0;
            } else {
                __HAL_I2C_CLEAR_FLAG(&hi2c4, I2C_FLAG_AF | I2C_FLAG_BERR);
            }
            active_channel_idx = (active_channel_idx + 1) % 12;
            state = 0;
        }
        break;
    }
}

const uint16_t* FSR_Get_Values(void)
{
    return fsr_readings;
}

/**
 * @brief  Calcula la fuerza normal vertical total estimada en Newtons (GRF_z).
 */
float FSR_Get_Total_Force_N(void)
{
    uint32_t net_adc_sum = 0;
    for (uint8_t i = 0; i < 12; i++) {
        if (fsr_readings[i] > FSR_BASELINE_OFFSET[i]) {
            net_adc_sum += (fsr_readings[i] - FSR_BASELINE_OFFSET[i]);
        }
    }
    return (float)net_adc_sum * FSR_FORCE_SCALE_K;
}

/**
 * @brief  Calcula el Centro de Presión longitudinal (CoP_y) en metros desde el talón.
 * @retval CoP_y en metros si hay apoyo; 0.0f si se encuentra en fase de vuelo.
 */
float FSR_Get_CoP_Y(void)
{
    float weighted_sum = 0.0f;
    float force_sum = 0.0f;

    for (uint8_t i = 0; i < 12; i++) {
        if (fsr_readings[i] > FSR_STANCE_THRESHOLDS[i]) {
            float net_force = (float)(fsr_readings[i] - FSR_BASELINE_OFFSET[i]) * FSR_FORCE_SCALE_K;
            weighted_sum += SENSEL_Y_POS_M[i] * net_force;
            force_sum += net_force;
        }
    }

    if (force_sum < 5.0f) {
        return 0.0f; /* Sin contacto suficiente para definir baricentro */
    }

    return (weighted_sum / force_sum);
}

/**
 * @brief  Detección estocástica y multi-sensel de fase de apoyo (Stance Phase).
 */
bool FSR_Is_Stance_Detected(void)
{
    /* Criterio 1: Carga vertical global supera el umbral dinámico */
    if (FSR_Get_Total_Force_N() >= FSR_MIN_FORCE_STANCE_N) {
        return true;
    }

    /* Criterio 2: Al menos un sensel estructural excede su umbral de activación (3-sigma) */
    for (uint8_t i = 0; i < 12; i++) {
        if (fsr_readings[i] >= FSR_STANCE_THRESHOLDS[i]) {
            return true;
        }
    }

    return false;
}