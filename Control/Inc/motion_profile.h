#ifndef MOTION_PROFILE_H_
#define MOTION_PROFILE_H_

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    /* Parâmetros do movimento */
    float start_pos;        /* Posição inicial na odometria (mm ou graus) */
    float target_delta;     /* Deslocamento total desejado com sinal (mm ou graus) */
    float target_pos;       /* Posição final absoluta (start_pos + target_delta) */
    float direction;        /* +1.0f (frente/esquerda) ou -1.0f (ré/direita) */

    /* Limites cinemáticos (sempre positivos) */
    float v_cruise;         /* Velocidade máxima de cruzeiro (mm/s ou graus/s) */
    float v_end;            /* Velocidade desejada ao atingir o alvo (0 para parar) */
    float accel;            /* Aceleração (mm/s² ou graus/s²) */
    float decel;            /* Desaceleração (mm/s² ou graus/s²) */
    float min_vel;          /* Velocidade mínima para vencer atrito estático */

    /* Estados instantâneos gerados a cada ciclo de 1 ms */
    float setpoint_pos;     /* Posição ideal neste instante */
    float setpoint_vel;     /* Velocidade ideal com sinal neste instante */
    bool  is_finished;      /* true quando o alvo é alcançado */
} Motion_Profile_t;

void Profile_Reset(Motion_Profile_t *prof, float current_pos);

void Profile_Start(Motion_Profile_t *prof,
                   float current_pos,
                   float delta_move,
                   float v_start,
                   float v_cruise,
                   float v_end,
                   float accel,
                   float decel);

void Profile_Update(Motion_Profile_t *prof, float current_pos, float dt_sec);

#endif /* MOTION_PROFILE_H_ */
