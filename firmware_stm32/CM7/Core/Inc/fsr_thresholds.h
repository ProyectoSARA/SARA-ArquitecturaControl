/* Cabecera Autogenerada por process_fsr_baseline.py */
/* Constantes Estocásticas para Detección de Contacto Plantar */
#ifndef FSR_THRESHOLDS_H
#define FSR_THRESHOLDS_H

#include <stdint.h>

#define FSR_NUM_CHANNELS 12

static const uint16_t FSR_BASELINE_OFFSET[FSR_NUM_CHANNELS] = {
    1, 1, 1, 1, 0, 1, 0, 1, 0, 1, 0, 0
};

static const uint16_t FSR_STANCE_THRESHOLDS[FSR_NUM_CHANNELS] = {
    56, 56, 54, 55, 54, 55, 51, 56, 53, 54, 53, 53
};

#endif /* FSR_THRESHOLDS_H */
