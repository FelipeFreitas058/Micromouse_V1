#ifndef ODOMETRY_H_
#define ODOMETRY_H_

#include <stdint.h>

/* Distância entre o centro de contato dos dois pneus (Track Width) em mm.
   IMPORTANTE: Medir com paquímetro na PCB/chassi e calibrar girando 360 graus no chão. */
#define ROBOT_TRACK_WIDTH_MM   88.18f

#define ODOM_PI                3.14159265f
#define ODOM_TWO_PI            6.28318530f
#define DEG_TO_RAD(deg)        ((deg) * (ODOM_PI / 180.0f))
#define RAD_TO_DEG(rad)        ((rad) * (180.0f / ODOM_PI))

typedef struct {
    float x_mm;              /* Posição global X no labirinto (mm) */
    float y_mm;              /* Posição global Y no labirinto (mm) */
    float theta_rad;         /* Orientação global normalizada em [-PI, +PI] (rad) */
    float total_distance_mm; /* Distância linear acumulada desde o reset (mm) */
    float total_angle_rad;   /* Ângulo contínuo acumulado sem quebra de +-PI (rad) */
} Odom_Pose_t;

void        Odom_Init(void);
void        Odom_Reset(void);
void        Odom_Update(void); /* Chamar a 1 kHz logo após BSP_Encoder_Update() */

Odom_Pose_t Odom_GetPose(void);
float       Odom_GetTotalDistanceMM(void);
float       Odom_GetTotalAngleDeg(void);
float       Odom_GetHeadingDeg(void);

/* Funções para correção externa usando paredes (compensa falta de giroscópio) */
void        Odom_SetHeadingRad(float new_theta_rad);
void        Odom_SetPositionMM(float new_x_mm, float new_y_mm);

#endif /* ODOMETRY_H_ */
