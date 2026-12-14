#ifndef BSP_INC_BSP_INPUT_H_
#define BSP_INC_BSP_INPUT_H_

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* ============================================================================
 * CONFIGURAÇÃO DE POLARIDADE E DEBOUNCE
 * ============================================================================
 * No seu MX_GPIO_Init(), SW1..SW4 usam PULLUP e o botão KEY da Black Pill
 * também fecha para GND quando pressionado (lógica ativa em nível baixo).
 * Se alguma chave operar em nível alto, altere para GPIO_PIN_SET.
 */
#define BSP_BTN_ACTIVE_STATE    GPIO_PIN_RESET
#define BSP_DIP_ACTIVE_STATE    GPIO_PIN_RESET
#define BSP_BTN_DEBOUNCE_MS     30U

/* Identificadores das 4 chaves do DIP Switch */
typedef enum {
    DIP_SW1 = 0,  /* Bit 0 (peso 1) */
    DIP_SW2 = 1,  /* Bit 1 (peso 2) */
    DIP_SW3 = 2,  /* Bit 2 (peso 4) */
    DIP_SW4 = 3   /* Bit 3 (peso 8) */
} DIP_Switch_t;

/* Inicialização */
void BSP_Input_Init(void);

/* --- Push Button (KEY) --- */
bool     BSP_Button_IsPressed(void);
bool     BSP_Button_WasPressed(void);
void     BSP_Button_WaitForPress(uint32_t post_delay_ms);
uint32_t BSP_Button_GetHoldTimeMs(void);

/* --- DIP Switch (4 chaves) --- */
bool     BSP_DIP_IsOn(DIP_Switch_t sw);
uint8_t  BSP_DIP_ReadValue(void);

#endif /* BSP_INC_BSP_INPUT_H_ */
