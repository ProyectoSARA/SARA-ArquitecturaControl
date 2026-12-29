#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include "kinematic_ekf.h"

#ifdef __cplusplus
extern "C" {
#endif

void Telemetry_Init(void);
void Telemetry_Send_Frame_DMA(const KinematicData_t *kin, const uint16_t *fsr_array, uint8_t stance_flag);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_H */