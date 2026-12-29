#include "telemetry.h"
#include "main.h"
#include <string.h>

extern UART_HandleTypeDef huart3;

#pragma pack(push, 1)
typedef struct {
    uint16_t sync_word;       /* 0xAA55 */
    uint8_t  payload_flags;   /* 0x03: IMU + FSR activos */
    uint8_t  payload_length;  /* Longitud de carga útil */
    uint32_t dwt_cycles;      /* Sello temporal en ciclos DWT */
    float    kinematics[21];  /* 18 inerciales + 2 ángulos + 1 WCET */
    uint16_t fsr[12];         /* 12 canales de fuerza plantar */
    uint8_t  stance_flag;     /* Estado de contacto podal */
} TelemetryFrame_t;
#pragma pack(pop)

/* Búfer en AXI-SRAM D1 (0x24000000) marcado como Non-Cacheable en la MPU */
static TelemetryFrame_t *const tx_frame = (TelemetryFrame_t *const)0x24000000;

void Telemetry_Init(void)
{
    tx_frame->sync_word = 0xAA55;
    tx_frame->payload_flags = 0x03;
    /* tx_frame->payload_length = sizeof(TelemetryFrame_t) - 4;*/
    tx_frame->payload_length = sizeof(TelemetryFrame_t) - 8; /* 109 bytes */
}

void Telemetry_Send_Frame_DMA(const KinematicData_t *kin, const uint16_t *fsr_array, uint8_t stance_flag)
{
    if (huart3.gState == HAL_UART_STATE_READY) {
        tx_frame->dwt_cycles = DWT->CYCCNT;

        /* Mapeo de cinemática */
        tx_frame->kinematics[0]  = kin->gx_p; tx_frame->kinematics[1]  = kin->gy_p; tx_frame->kinematics[2]  = kin->gz_p;
        tx_frame->kinematics[3]  = kin->ax_p; tx_frame->kinematics[4]  = kin->ay_p; tx_frame->kinematics[5]  = kin->az_p;
        tx_frame->kinematics[6]  = kin->hip_angle_calib;

        tx_frame->kinematics[7]  = kin->gx_m; tx_frame->kinematics[8]  = kin->gy_m; tx_frame->kinematics[9]  = kin->gz_m;
        tx_frame->kinematics[10] = kin->ax_m; tx_frame->kinematics[11] = kin->ay_m; tx_frame->kinematics[12] = kin->az_m;
        tx_frame->kinematics[13] = kin->knee_angle_calib;

        tx_frame->kinematics[14] = kin->gx_t; tx_frame->kinematics[15] = kin->gy_t; tx_frame->kinematics[16] = kin->gz_t;
        tx_frame->kinematics[17] = kin->ax_t; tx_frame->kinematics[18] = kin->ay_t; tx_frame->kinematics[19] = kin->az_t;
        tx_frame->kinematics[20] = kin->wcet_ms;

        /* Mapeo de presiones plantares */
        memcpy(tx_frame->fsr, fsr_array, sizeof(uint16_t) * 12);
        tx_frame->stance_flag = stance_flag;

        HAL_UART_Transmit_DMA(&huart3, (uint8_t *)tx_frame, sizeof(TelemetryFrame_t));
    }
}