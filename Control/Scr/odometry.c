#include "odometry.h"
#include "bsp_encoder.h"
#include "bsp_imu.h"
#include <math.h>

static Odom_Pose_t pose;
static float prev_left_mm  = 0.0f;
static float prev_right_mm = 0.0f;

/* Mantém o ângulo global sempre dentro do intervalo [-PI, +PI] */
static float Normalize_Angle(float angle_rad) {
    while (angle_rad > ODOM_PI) {
        angle_rad -= ODOM_TWO_PI;
    }
    while (angle_rad < -ODOM_PI) {
        angle_rad += ODOM_TWO_PI;
    }
    return angle_rad;
}

void Odom_Init(void) {
    Odom_Reset();
}

void Odom_Reset(void) {
    /* Sincroniza com a leitura atual dos encoders para evitar salto no primeiro delta */
    prev_left_mm  = BSP_Encoder_GetDistanceMM(MOTOR_LEFT);
    prev_right_mm = BSP_Encoder_GetDistanceMM(MOTOR_RIGHT);

    pose.x_mm              = 0.0f;
    pose.y_mm              = 0.0f;
    pose.theta_rad         = 0.0f;
    pose.total_distance_mm = 0.0f;
    pose.total_angle_rad   = 0.0f;
}

void Odom_Update(void) {
    /* 1. Lê o deslocamento exato de cada roda desde o último ciclo de 1 ms */
    float curr_left_mm  = BSP_Encoder_GetDistanceMM(MOTOR_LEFT);
    float curr_right_mm = BSP_Encoder_GetDistanceMM(MOTOR_RIGHT);

    float delta_left  = curr_left_mm  - prev_left_mm;
    float delta_right = curr_right_mm - prev_right_mm;

    prev_left_mm  = curr_left_mm;
    prev_right_mm = curr_right_mm;

    /* 2. Detecta se o robô está parado pelos encoders para ativar o ZUPT do giroscópio */
    bool wheels_stopped = (fabsf(delta_left) < 0.001f) && (fabsf(delta_right) < 0.001f);

    float delta_s      = 0.5f * (delta_right + delta_left);
    float omega_z_degs = BSP_IMU_GetLastGyroZ_DegS(wheels_stopped);
    BSP_IMU_TriggerRead_IT(); /* Dispara em ~3 us e sai sem prender a CPU */

    float delta_theta  = (omega_z_degs * 0.001f) * (ODOM_PI / 180.0f);

    /* 3. Integração de Runge-Kutta de 2ª ordem (ponto médio do arco) */
    float mid_theta = pose.theta_rad + (0.5f * delta_theta);

    pose.x_mm              += delta_s * cosf(mid_theta);
    pose.y_mm              += delta_s * sinf(mid_theta);
    pose.theta_rad          = Normalize_Angle(pose.theta_rad + delta_theta);

    /* Acumuladores contínuos usados pelos controladores de trajetória */
    pose.total_distance_mm += delta_s;
    pose.total_angle_rad   += delta_theta;
}

Odom_Pose_t Odom_GetPose(void) {
    return pose;
}

float Odom_GetTotalDistanceMM(void) {
    return pose.total_distance_mm;
}

float Odom_GetTotalAngleDeg(void) {
    return RAD_TO_DEG(pose.total_angle_rad);
}

float Odom_GetHeadingDeg(void) {
    return RAD_TO_DEG(pose.theta_rad);
}

void Odom_SetHeadingRad(float new_theta_rad) {
    float normalized = Normalize_Angle(new_theta_rad);
    float diff       = Normalize_Angle(normalized - pose.theta_rad);

    pose.theta_rad        = normalized;
    pose.total_angle_rad += diff;
}

void Odom_SetPositionMM(float new_x_mm, float new_y_mm) {
    pose.x_mm = new_x_mm;
    pose.y_mm = new_y_mm;
}
