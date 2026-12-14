#include "bsp_input.h"

/* Estado interno para debounce não bloqueante do botão */
static uint8_t  btn_stable_state  = 0;
static uint8_t  btn_last_raw      = 0;
static uint32_t btn_last_edge_ms  = 0;
static uint32_t btn_press_start_ms = 0;

static inline uint8_t Read_Button_Raw(void) {
    return (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == BSP_BTN_ACTIVE_STATE) ? 1U : 0U;
}

void BSP_Input_Init(void) {
    btn_stable_state   = Read_Button_Raw();
    btn_last_raw       = btn_stable_state;
    btn_last_edge_ms   = HAL_GetTick();
    btn_press_start_ms = 0;
}

/**
 * @brief Retorna true enquanto o botão estiver pressionado (leitura instantânea).
 */
bool BSP_Button_IsPressed(void) {
    return (Read_Button_Raw() == 1U);
}

/**
 * @brief Detecta um clique único com debounce (retorna true apenas 1 vez por aperto).
 *        Ideal para usar dentro do loop while(1) sem travar o código.
 */
bool BSP_Button_WasPressed(void) {
    uint8_t  raw = Read_Button_Raw();
    uint32_t now = HAL_GetTick();

    if (raw != btn_last_raw) {
        btn_last_edge_ms = now;
        btn_last_raw = raw;
    }

    if ((now - btn_last_edge_ms) >= BSP_BTN_DEBOUNCE_MS) {
        if (raw != btn_stable_state) {
            btn_stable_state = raw;
            if (btn_stable_state == 1U) {
                btn_press_start_ms = now;
                return true;
            } else {
                btn_press_start_ms = 0;
            }
        }
    }

    return false;
}

/**
 * @brief Bloqueia a execução até o botão ser pressionado e solto,
 *        e aguarda 'post_delay_ms' antes de retornar (tempo para tirar a mão).
 */
void BSP_Button_WaitForPress(uint32_t post_delay_ms) {
    /* 1. Se já estava apertado antes de entrar na função, espera soltar */
    while (Read_Button_Raw() == 1U) {
        HAL_Delay(10);
    }

    /* 2. Aguarda o aperto estável (com debounce) */
    while (1) {
        if (Read_Button_Raw() == 1U) {
            HAL_Delay(BSP_BTN_DEBOUNCE_MS);
            if (Read_Button_Raw() == 1U) {
                break;
            }
        }
        HAL_Delay(5);
    }

    /* 3. Aguarda soltar o botão para o robô não arrancar com seu dedo em cima */
    while (1) {
        if (Read_Button_Raw() == 0U) {
            HAL_Delay(BSP_BTN_DEBOUNCE_MS);
            if (Read_Button_Raw() == 0U) {
                break;
            }
        }
        HAL_Delay(5);
    }

    /* Sincroniza estado interno */
    btn_stable_state   = 0;
    btn_last_raw       = 0;
    btn_press_start_ms = 0;

    /* 4. Tempo extra solicitado antes de iniciar a ação */
    if (post_delay_ms > 0U) {
        HAL_Delay(post_delay_ms);
    }
}

/**
 * @brief Retorna há quantos milissegundos o botão está sendo segurado (0 se solto).
 *        Útil para diferenciar toque curto de toque longo (ex: > 1500 ms).
 */
uint32_t BSP_Button_GetHoldTimeMs(void) {
    BSP_Button_WasPressed(); /* Atualiza máquina de debounce */
    if (btn_stable_state == 1U && btn_press_start_ms > 0U) {
        return (HAL_GetTick() - btn_press_start_ms);
    }
    return 0U;
}

/**
 * @brief Verifica se uma chave específica do DIP Switch está ligada (ON).
 */
bool BSP_DIP_IsOn(DIP_Switch_t sw) {
    GPIO_TypeDef *port = NULL;
    uint16_t pin = 0;

    switch (sw) {
        case DIP_SW1: port = SW1_GPIO_Port; pin = SW1_Pin; break;
        case DIP_SW2: port = SW2_GPIO_Port; pin = SW2_Pin; break;
        case DIP_SW3: port = SW3_GPIO_Port; pin = SW3_Pin; break;
        case DIP_SW4: port = SW4_GPIO_Port; pin = SW4_Pin; break;
        default: return false;
    }

    return (HAL_GPIO_ReadPin(port, pin) == BSP_DIP_ACTIVE_STATE);
}

/**
 * @brief Lê as 4 chaves como um número binário de 0 a 15 (SW1 = bit 0, SW4 = bit 3).
 */
uint8_t BSP_DIP_ReadValue(void) {
    uint8_t value = 0;

    if (BSP_DIP_IsOn(DIP_SW1)) value |= (1U << 0);
    if (BSP_DIP_IsOn(DIP_SW2)) value |= (1U << 1);
    if (BSP_DIP_IsOn(DIP_SW3)) value |= (1U << 2);
    if (BSP_DIP_IsOn(DIP_SW4)) value |= (1U << 3);

    return value;
}
