#ifndef PID_H_
#define PID_H_

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    /* Ganhos do controlador */
    float kp;
    float ki;
    float kd;

    /* Limites de saturação da saída */
    float out_min;
    float out_max;

    /* Filtro passa-baixa do termo derivativo (0.0 a 1.0; 1.0 = sem filtro) */
    float d_filter_alpha;

    /* Estados internos (não alterar manualmente fora das funções PID_*) */
    float integral;
    float prev_measurement;
    float d_filtered;
    bool  initialized;
} PID_Controller_t;

void  PID_Init(PID_Controller_t *pid, float kp, float ki, float kd, float out_min, float out_max);
void  PID_SetDerivativeFilter(PID_Controller_t *pid, float alpha);
void  PID_SetTunings(PID_Controller_t *pid, float kp, float ki, float kd);
void  PID_Reset(PID_Controller_t *pid);
float PID_Compute(PID_Controller_t *pid, float setpoint, float measurement, float dt_sec);

#endif /* PID_H_ */
