/**
 ******************************************************************************
 * @file           : kinematic_ekf.h
 * @brief          : Estimador cinemático articular en C puro para 3x MPU-6050.
 ******************************************************************************
 */
#ifndef KINEMATIC_EKF_H
#define KINEMATIC_EKF_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Velocidades angulares calibradas (°/s) */
    float gx_p, gy_p, gz_p;
    float gx_m, gy_m, gz_m;
    float gx_t, gy_t, gz_t;
    /* Aceleraciones lineales gravitatorias (g) */
    float ax_p, ay_p, az_p;
    float ax_m, ay_m, az_m;
    float ax_t, ay_t, az_t;
    /* Ángulos articulares relativos sagitales (grados) */
    float hip_angle_raw;
    float knee_angle_raw;
    float hip_angle_calib;
    float knee_angle_calib;
   /* Variables Cinéticas Adicionales */
    float    ankle_torque_sagittal;
    float    cop_y_norm;
    /* Diagnóstico de silicio */
    float wcet_ms;
    uint8_t  stance_flag;
    bool  is_calibrated;
} KinematicData_t;

void Kinematic_EKF_Init(void);
void Kinematic_EKF_Step(void);
void Kinematic_EKF_Update_Step(void);
const KinematicData_t* Kinematic_EKF_GetData(void);

#ifdef __cplusplus
}
#endif

#endif /* KINEMATIC_EKF_H */