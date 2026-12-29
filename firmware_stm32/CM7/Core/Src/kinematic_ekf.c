/**
 ******************************************************************************
 * @file           : kinematic_ekf.c
 * @brief          : Adquisición I2C triaxial y estimación de cadera/rodilla.
 ******************************************************************************
 */
#include "kinematic_ekf.h"
#include "main.h"
#include <math.h>
#include "fsr_matrix.h"

#define Y_ANKLE_JOINT_M  0.055f /* Eje articular bimaleolar (~21% de L_foot) */

extern I2C_HandleTypeDef hi2c1; /* Muslo (0x68) y Tibia (0x69) */
extern I2C_HandleTypeDef hi2c2; /* Pelvis (0x68) */

#define MPU_ADDR_LOW        (0x68 << 1)
#define MPU_ADDR_HIGH       (0x69 << 1)
#define REG_PWR_MGMT_1      0x6B
#define REG_ACCEL_XOUT_H    0x3B

static KinematicData_t kin_data;
static uint32_t calib_samples_count = 0;
static float hip_bias = 0.0f;
static float knee_bias = 0.0f;

/* Inicialización individual MPU-6050 */
static uint8_t MPU6050_Device_Init(I2C_HandleTypeDef *hi2c, uint16_t addr)
{
    uint8_t data = 0x00; /* Despertar sensor */
    if (HAL_I2C_Mem_Write(hi2c, addr, REG_PWR_MGMT_1, 1, &data, 1, 20) != HAL_OK) return 1;
    data = 0x10; /* Accel ±8g */
    HAL_I2C_Mem_Write(hi2c, addr, 0x1C, 1, &data, 1, 20);
    data = 0x10; /* Gyro ±1000 dps */
    HAL_I2C_Mem_Write(hi2c, addr, 0x1B, 1, &data, 1, 20);
    return 0;
}

/* Lectura en ráfaga de 14 bytes */
static bool MPU6050_Read_Burst(I2C_HandleTypeDef *hi2c, uint16_t addr, 
                               float *ax, float *ay, float *az, 
                               float *gx, float *gy, float *gz)
{
    uint8_t buf[14];
    if (HAL_I2C_Mem_Read(hi2c, addr, REG_ACCEL_XOUT_H, 1, buf, 14, 2) != HAL_OK) {
        *ax = *ay = *az = 0.0f;
        *gx = *gy = *gz = -99.0f; /* Centinela de error */
        return false;
    }
    int16_t raw_ax = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t raw_ay = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t raw_az = (int16_t)((buf[4] << 8) | buf[5]);
    int16_t raw_gx = (int16_t)((buf[8] << 8) | buf[9]);
    int16_t raw_gy = (int16_t)((buf[10] << 8) | buf[11]);
    int16_t raw_gz = (int16_t)((buf[12] << 8) | buf[13]);

    *ax = (float)raw_ax / 4096.0f;  /* Escala ±8g */
    *ay = (float)raw_ay / 4096.0f;
    *az = (float)raw_az / 4096.0f;
    *gx = (float)raw_gx / 32.8f;   /* Escala ±1000 dps */
    *gy = (float)raw_gy / 32.8f;
    *gz = (float)raw_gz / 32.8f;
    return true;
}

void Kinematic_EKF_Init(void)
{
    calib_samples_count = 0;
    kin_data.is_calibrated = false;
    hip_bias = 0.0f;
    knee_bias = 0.0f;

    /* Inicialización de las 3 IMUs */
    MPU6050_Device_Init(&hi2c2, MPU_ADDR_LOW);  /* Pelvis */
    MPU6050_Device_Init(&hi2c1, MPU_ADDR_LOW);  /* Muslo */
    MPU6050_Device_Init(&hi2c1, MPU_ADDR_HIGH); /* Tibia */
}

void Kinematic_EKF_Step(void)
{
    uint32_t t_start = DWT->CYCCNT;

    /* 1. Ingesta de sensores inerciales */
    MPU6050_Read_Burst(&hi2c2, MPU_ADDR_LOW,  &kin_data.ax_p, &kin_data.ay_p, &kin_data.az_p, 
                       &kin_data.gx_p, &kin_data.gy_p, &kin_data.gz_p);
    MPU6050_Read_Burst(&hi2c1, MPU_ADDR_LOW,  &kin_data.ax_m, &kin_data.ay_m, &kin_data.az_m, 
                       &kin_data.gx_m, &kin_data.gy_m, &kin_data.gz_m);
    MPU6050_Read_Burst(&hi2c1, MPU_ADDR_HIGH, &kin_data.ax_t, &kin_data.ay_t, &kin_data.az_t, 
                       &kin_data.gx_t, &kin_data.gy_t, &kin_data.gz_t);

    /* 2. Estimación de inclinación angular sagital cruda (Acelerometría gravitatoria) */
    float pitch_pelvis = atan2f(-kin_data.ax_p, sqrtf(kin_data.ay_p * kin_data.ay_p + kin_data.az_p * kin_data.az_p)) * 57.29578f;
    float pitch_muslo  = atan2f(-kin_data.ax_m, sqrtf(kin_data.ay_m * kin_data.ay_m + kin_data.az_m * kin_data.az_m)) * 57.29578f;
    float pitch_tibia  = atan2f(-kin_data.ax_t, sqrtf(kin_data.ay_t * kin_data.ay_t + kin_data.az_t * kin_data.az_t)) * 57.29578f;

    kin_data.hip_angle_raw  = pitch_muslo - pitch_pelvis;
    kin_data.knee_angle_raw = pitch_tibia - pitch_muslo;

    /* 3. Protocolo de Boresighting estático (200 muestras @ 100 Hz = 2 segundos) */
    if (!kin_data.is_calibrated) {
        hip_bias += kin_data.hip_angle_raw;
        knee_bias += kin_data.knee_angle_raw;
        calib_samples_count++;
        if (calib_samples_count >= 200) {
            hip_bias /= 200.0f;
            knee_bias /= 200.0f;
            kin_data.is_calibrated = true;
        }
        kin_data.hip_angle_calib = 0.0f;
        kin_data.knee_angle_calib = 0.0f;
    } else {
        kin_data.hip_angle_calib = kin_data.hip_angle_raw - hip_bias;
        kin_data.knee_angle_calib = kin_data.knee_angle_raw - knee_bias;
    }

    uint32_t t_end = DWT->CYCCNT;
    kin_data.wcet_ms = ((float)(t_end - t_start) / 480000000.0f) * 1000.0f; /* 480 MHz en H7 */
}

void Kinematic_EKF_Update_Step(void)
{
    /* 1. Detección de Contacto Podálico mediante matriz FSR */
    bool is_in_stance = FSR_Is_Stance_Detected();

    /* 2. Estimación de Cinética Articular (Plano Sagital) */
    float cop_y = FSR_Get_CoP_Y();
    float f_grf = FSR_Get_Total_Force_N();

    float tau_ankle_ext = 0.0f;
    if (is_in_stance && (cop_y > 0.0f)) {
        /* Momento externo producido por GRF: M = (CoP_y - y_ankle) * F_z */
        float lever_arm = cop_y - Y_ANKLE_JOINT_M;
        tau_ankle_ext = lever_arm * f_grf; 
    }

    /* 3. Inyección en la estructura cinemático-cinética activa */
    /* La estructura kin_data preserva los datos para la transmisión DMA */
    kin_data.ankle_torque_sagittal = tau_ankle_ext;
    kin_data.cop_y_norm = cop_y / 0.2615f; /* Normalizado con L_foot (261.5 mm) */
    kin_data.stance_flag = is_in_stance ? 1 : 0;
}

const KinematicData_t* Kinematic_EKF_GetData(void)
{
    return &kin_data;
}