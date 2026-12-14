#include "pid.h"
#include <stddef.h>

static float Clamp(float value, float min_val, float max_val) {
    if (value > max_val) return max_val;
    if (value < min_val) return min_val;
    return value;
}

void PID_Init(PID_Controller_t *pid, float kp, float ki, float kd, float out_min, float out_max) {
    if (pid == NULL) return;

    pid->kp             = kp;
    pid->ki             = ki;
    pid->kd             = kd;
    pid->out_min        = out_min;
    pid->out_max        = out_max;
    pid->d_filter_alpha = 0.25f; /* Suaviza ruído de quantização do encoder a 1 kHz */

    PID_Reset(pid);
}

void PID_SetDerivativeFilter(PID_Controller_t *pid, float alpha) {
    if (pid == NULL) return;
    pid->d_filter_alpha = Clamp(alpha, 0.01f, 1.0f);
}

void PID_SetTunings(PID_Controller_t *pid, float kp, float ki, float kd) {
    if (pid == NULL) return;
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

void PID_Reset(PID_Controller_t *pid) {
    if (pid == NULL) return;

    pid->integral         = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->d_filtered       = 0.0f;
    pid->initialized      = false;
}

float PID_Compute(PID_Controller_t *pid, float setpoint, float measurement, float dt_sec) {
    if (pid == NULL || dt_sec <= 0.0f) {
        return 0.0f;
    }

    float error = setpoint - measurement;

    /* 1. Termo Proporcional */
    float p_term = pid->kp * error;

    /* 2. Termo Derivativo sobre a medição (evita tranco ao mudar o setpoint) */
    float d_term = 0.0f;
    if (pid->initialized) {
        float raw_derivative = -(measurement - pid->prev_measurement) / dt_sec;
        pid->d_filtered = (pid->d_filter_alpha * raw_derivative) +
                          ((1.0f - pid->d_filter_alpha) * pid->d_filtered);
        d_term = pid->kd * pid->d_filtered;
    } else {
        /* Na primeira amostra após Reset, zera a derivada para evitar pico falso */
        pid->d_filtered  = 0.0f;
        pid->initialized = true;
    }
    pid->prev_measurement = measurement;

    /* 3. Termo Integral com Anti-Windup Dinâmico */
    pid->integral += pid->ki * error * dt_sec;
    pid->integral  = Clamp(pid->integral, pid->out_min, pid->out_max);

    float output = p_term + pid->integral + d_term;

    /* Se a saída total saturou, recorta o excesso da integral imediatamente */
    if (output > pid->out_max) {
        if (pid->ki > 0.0f) {
            pid->integral -= (output - pid->out_max);
            pid->integral  = Clamp(pid->integral, pid->out_min, pid->out_max);
        }
        output = pid->out_max;
    } else if (output < pid->out_min) {
        if (pid->ki > 0.0f) {
            pid->integral += (pid->out_min - output);
            pid->integral  = Clamp(pid->integral, pid->out_min, pid->out_max);
        }
        output = pid->out_min;
    }

    return output;
}
