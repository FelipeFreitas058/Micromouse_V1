#ifndef BSP_LED_H_
#define BSP_LED_H_

#include <stdint.h>

/* Estrutura RGB padrão (0 a 255 por canal) */
typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} RGB_Color_t;

/* Modos de animação visual */
typedef enum {
    LED_MODE_OFF = 0,      /* Apagado */
    LED_MODE_SOLID,        /* Cor fixa */
    LED_MODE_BLINK,        /* Pisca simétrico (50% ligado, 50% desligado) */
    LED_MODE_DOUBLE_BLINK, /* Duas piscadas rápidas + pausa (ideal para alertas/erros) */
    LED_MODE_BREATHE       /* Pulso suave subindo e descendo brilho (ideal para IDLE) */
} LED_Mode_t;

/* Paleta de cores prontas para facilitar o uso nas camadas superiores */
#define COLOR_OFF      ((RGB_Color_t){   0,   0,   0 })
#define COLOR_RED      ((RGB_Color_t){ 255,   0,   0 })
#define COLOR_GREEN    ((RGB_Color_t){   0, 255,   0 })
#define COLOR_BLUE     ((RGB_Color_t){   0,   0, 255 })
#define COLOR_YELLOW   ((RGB_Color_t){ 255, 180,   0 })
#define COLOR_CYAN     ((RGB_Color_t){   0, 255, 255 })
#define COLOR_MAGENTA  ((RGB_Color_t){ 255,   0, 255 })
#define COLOR_WHITE    ((RGB_Color_t){ 255, 255, 255 })

void BSP_LED_Init(void);
void BSP_LED_SetSolid(RGB_Color_t color);
void BSP_LED_SetPattern(RGB_Color_t color, LED_Mode_t mode, uint16_t period_ms);
void BSP_LED_Tick(uint32_t now_ms); /* Chamar continuamente no while(1) */

#endif /* BSP_LED_H_ */
