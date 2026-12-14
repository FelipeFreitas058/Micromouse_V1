#ifndef BSP_IR_SENSOR_H_
#define BSP_IR_SENSOR_H_

#include <stdint.h>
#include <stdbool.h>

/* Ordem exata configurada nos Ranks do ADC (Injected e Regular/DMA) */
typedef enum {
    IR_FRONT_LEFT  = 0, /* Rank 1: Esquerda, apontando para frente */
    IR_LEFT_45     = 1, /* Rank 2: Esquerda, apontando a 45 graus */
    IR_FRONT_RIGHT = 2, /* Rank 3: Direita, apontando para frente  */
    IR_RIGHT_45    = 3, /* Rank 4: Direita, apontando a 45 graus  */
    IR_CHANNEL_COUNT = 4
} IR_Channel_t;

/* Limiares de detecção de parede em milímetros (ajustar após calibração) */
#define IR_WALL_THRESHOLD_SIDE_MM   38.0f
#define IR_WALL_THRESHOLD_FRONT_MM  60.0f
void BSP_IR_Init(void);
void BSP_IR_UpdateFromISR(void); /* Chamar no callback de 50 us do TIM1 */

uint16_t BSP_IR_GetAmbientRaw(IR_Channel_t ch);
uint16_t BSP_IR_GetPulseRaw(IR_Channel_t ch);
float    BSP_IR_GetFilteredDiff(IR_Channel_t ch);
float    BSP_IR_GetDistanceMM(IR_Channel_t ch);
bool     BSP_IR_HasWall(IR_Channel_t ch);

#endif /* BSP_IR_SENSOR_H_ */
