#include "bsp_led.h"
#include "main.h"

extern TIM_HandleTypeDef htim4;

/* Estado interno da animação atual */
static RGB_Color_t target_color = { 0, 0, 0 };
static LED_Mode_t current_mode = LED_MODE_OFF;
static uint16_t anim_period = 1000;

/* Aplica brilho bruto nos 3 canais do TIM4 (CH1=B, CH2=G, CH3=R) */
static void Write_Hardware_PWM(uint8_t r, uint8_t g, uint8_t b) {
	/* Como ARR = 200 - 1 (199), max_steps = 200 garante 100% de duty cycle em 255 */
	uint32_t max_steps = __HAL_TIM_GET_AUTORELOAD(&htim4) + 1;

	uint16_t ccr_b = (uint16_t) (((uint32_t) b * max_steps) / 255U);
	uint16_t ccr_g = (uint16_t) (((uint32_t) g * max_steps) / 255U);
	uint16_t ccr_r = (uint16_t) (((uint32_t) r * max_steps) / 255U);

	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, max_steps - ccr_b); /* Azul */
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, max_steps - ccr_g); /* Verde */
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, max_steps - ccr_r); /* Vermelho */
}

void BSP_LED_Init(void) {
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);

	BSP_LED_SetPattern(COLOR_OFF, LED_MODE_OFF, 1000);
}

void BSP_LED_SetSolid(RGB_Color_t color) {
	target_color = color;
	current_mode = LED_MODE_SOLID;
	Write_Hardware_PWM(color.r, color.g, color.b);
}

void BSP_LED_SetPattern(RGB_Color_t color, LED_Mode_t mode, uint16_t period_ms) {
	target_color = color;
	current_mode = mode;
	anim_period = (period_ms > 0) ? period_ms : 1000;

	if (mode == LED_MODE_OFF) {
		Write_Hardware_PWM(0, 0, 0);
	} else if (mode == LED_MODE_SOLID) {
		Write_Hardware_PWM(color.r, color.g, color.b);
	}
}

void BSP_LED_Tick(uint32_t now_ms) {
	if (current_mode == LED_MODE_OFF || current_mode == LED_MODE_SOLID) {
		return;
	}

	uint32_t elapsed = now_ms % anim_period;
	float factor = 0.0f;

	switch (current_mode) {
	case LED_MODE_BLINK:
		/* Primeira metade do período aceso, segunda metade apagado */
		factor = (elapsed < (anim_period / 2U)) ? 1.0f : 0.0f;
		break;

	case LED_MODE_DOUBLE_BLINK: {
		/* Dois pulsos curtos nos primeiros 40% do ciclo, apagado nos 60% restantes */
		uint32_t step = (elapsed * 10U) / anim_period; /* Divide o ciclo em 10 fatias */
		factor = (step == 0 || step == 2) ? 1.0f : 0.0f;
		break;
	}

	case LED_MODE_BREATHE: {
		/* Rampa triangular suave: sobe de 0 a 1 na 1ª metade, desce de 1 a 0 na 2ª */
		float half = (float) anim_period * 0.5f;
		if ((float) elapsed < half) {
			factor = (float) elapsed / half;
		} else {
			factor = 1.0f - (((float) elapsed - half) / half);
		}
		break;
	}

	default:
		factor = 0.0f;
		break;
	}

	uint8_t r = (uint8_t) ((float) target_color.r * factor);
	uint8_t g = (uint8_t) ((float) target_color.g * factor);
	uint8_t b = (uint8_t) ((float) target_color.b * factor);

	Write_Hardware_PWM(r, g, b);
}
