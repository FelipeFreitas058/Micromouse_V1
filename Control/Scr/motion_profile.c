#include "motion_profile.h"
#include <math.h>

void Profile_Reset(Motion_Profile_t *prof, float current_pos) {
    if (prof == NULL) return;

    prof->start_pos    = current_pos;
    prof->target_delta = 0.0f;
    prof->target_pos   = current_pos;
    prof->direction    = 1.0f;
    prof->v_cruise     = 0.0f;
    prof->v_end        = 0.0f;
    prof->accel        = 0.0f;
    prof->decel        = 0.0f;
    prof->min_vel      = 35.0f;
    prof->setpoint_pos = current_pos;
    prof->setpoint_vel = 0.0f;
    prof->is_finished  = true;
}

void Profile_Start(Motion_Profile_t *prof,
                   float current_pos,
                   float delta_move,
                   float v_start,
                   float v_cruise,
                   float v_end,
                   float accel,
                   float decel) {
    if (prof == NULL) return;

    prof->start_pos    = current_pos;
    prof->target_delta = delta_move;
    prof->target_pos   = current_pos + delta_move;
    prof->direction    = (delta_move >= 0.0f) ? 1.0f : -1.0f;

    prof->v_cruise     = fabsf(v_cruise);
    prof->v_end        = fabsf(v_end);
    prof->accel        = (accel > 1.0f) ? fabsf(accel) : 500.0f;
    prof->decel        = (decel > 1.0f) ? fabsf(decel) : 500.0f;

    prof->setpoint_pos = current_pos;
    prof->setpoint_vel = fabsf(v_start) * prof->direction;
    prof->is_finished  = (fabsf(delta_move) < 0.05f);
}

void Profile_Update(Motion_Profile_t *prof, float current_pos, float dt_sec) {
    if (prof == NULL || prof->is_finished || dt_sec <= 0.0f) {
        return;
    }

    /* Distância que ainda falta percorrer no sentido do movimento */
    float remaining = (prof->target_pos - current_pos) * prof->direction;

    /* Verifica se já chegou ou ultrapassou o ponto final */
    if (remaining <= 0.1f) {
        prof->setpoint_pos = prof->target_pos;
        prof->setpoint_vel = prof->v_end * prof->direction;
        prof->is_finished  = true;
        return;
    }

    /* 1. Rampa de aceleração (limita o aumento de velocidade) */
    float curr_speed = fabsf(prof->setpoint_vel);
    curr_speed += prof->accel * dt_sec;
    if (curr_speed > prof->v_cruise) {
        curr_speed = prof->v_cruise;
    }

    /* 2. Curva cinemática de frenagem: v_max = sqrt(v_fim² + 2 * decel * d_restante) */
    float max_braking_speed = sqrtf((prof->v_end * prof->v_end) + (2.0f * prof->decel * remaining));
    if (curr_speed > max_braking_speed) {
        curr_speed = max_braking_speed;
    }

    /* 3. Garante velocidade mínima de rastejo para o motor não travar antes do alvo */
    if (prof->v_end == 0.0f && curr_speed < prof->min_vel) {
        curr_speed = prof->min_vel;
    }

    /* 4. Atualiza velocidade com sinal e integra a posição de referência */
    prof->setpoint_vel  = curr_speed * prof->direction;
    prof->setpoint_pos += prof->setpoint_vel * dt_sec;

    /* Impede que o setpoint ultrapasse o alvo final */
    if (((prof->target_pos - prof->setpoint_pos) * prof->direction) < 0.0f) {
        prof->setpoint_pos = prof->target_pos;
    }
}
