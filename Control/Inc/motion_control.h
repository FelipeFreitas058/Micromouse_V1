#ifndef MOTION_CONTROL_H_
#define MOTION_CONTROL_H_

#include <stdint.h>
#include <stdbool.h>

/* Dimensões padrão do labirinto Micromouse (mm) */
#define MAZE_CELL_SIZE_MM           180.0f

/* Parâmetros de assistência dos sensores IR (ajustar na pista após calibração) */
#define IR_IDEAL_SIDE_WALL_MM        18.0f  /* 82.5 mm (meia célula) - 50.0 mm (metade da largura de 100 mm) */
#define IR_FRONT_STOP_DIST_MM        5.0f  /* 82.5 mm (meia célula) - 67.5 mm (metade do comprimento de 135 mm) */
#define IR_WALL_MAX_CORRECTION_DEG  12.0f   /* Limite máximo de esterçamento pelos sensores IR */

/* Acelerações padrão */
#define DEFAULT_LINEAR_ACCEL_MMS2   1200.0f
#define DEFAULT_LINEAR_DECEL_MMS2   1400.0f
#define DEFAULT_ANGULAR_ACCEL_DEGS2 1800.0f
#define DEFAULT_ANGULAR_DECEL_DEGS2 2000.0f

typedef enum {
    MOTION_IDLE = 0,     /* Motores livres (desligados) */
    MOTION_HOLD,         /* Mantém posição e ângulo atuais travados via PID */
    MOTION_STRAIGHT,     /* Deslocamento reto com perfil trapezoidal + centralização IR */
    MOTION_TURN,         /* Giro no próprio eixo com perfil trapezoidal */
    MOTION_ALIGN_FRONT   /* Alinhamento fino perpendicular à parede frontal via IR */
} Motion_Mode_t;

void          Motion_Init(void);
void          Motion_Update1kHz(float dt_sec); /* Chamar dentro da interrupção de 1 kHz */

/* Comandos de alto nível para a Camada 3 (App/) */
void          Motion_StopAndCoast(void);
void          Motion_HoldPosition(void);
void          Motion_MoveStraight(float distance_mm, float v_cruise_mms, float v_end_mms);
void          Motion_MoveCells(int8_t num_cells, float v_cruise_mms, bool stop_at_end);
void          Motion_TurnInPlace(float angle_deg, float omega_cruise_degs);
void          Motion_AlignFrontWall(void);

/* Consultas de estado */
bool          Motion_IsTargetReached(void);
Motion_Mode_t Motion_GetMode(void);

/* Ajuste de ganhos em tempo real (útil para sintonia via Bluetooth) */
void          Motion_SetLinearTunings(float kp, float ki, float kd, float kff);
void          Motion_SetAngularTunings(float kp, float ki, float kd, float kff);
void          Motion_SetWallTunings(float kp, float ki, float kd);

#endif /* MOTION_CONTROL_H_ */
