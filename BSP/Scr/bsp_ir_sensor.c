#include "bsp_ir_sensor.h"
#include "main.h"
#include <math.h>

extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim1;

/* Buffer preenchido automaticamente pelo DMA na conversão Regular (aos 30 us) */
static volatile uint16_t dma_pulse_buf[IR_CHANNEL_COUNT] = { 0 };

/* Armazenamento interno de cada canal */
static uint16_t ambient_raw[IR_CHANNEL_COUNT] = { 0 };
static uint16_t pulse_raw[IR_CHANNEL_COUNT] = { 0 };
static float filtered_diff[IR_CHANNEL_COUNT] = { 0.0f };
static float distance_mm[IR_CHANNEL_COUNT] = { 200.0f, 200.0f, 200.0f, 200.0f };

/* Filtro passa-baixa para eliminar ruído elétrico do ADC (0.0 a 1.0) */
#define IR_FILTER_ALPHA  0.15f

/* Parâmetros da curva de calibração: dist_mm = scale * powf(adc_diff, exponent) */

static const float crosstalk_offset[IR_CHANNEL_COUNT] = { 304.03f, 50.35f, 392.36f, 172.21f };
static const float cal_scale[IR_CHANNEL_COUNT]        = { 937.77f, 544.60f, 949.70f, 581.47f };
static const float cal_exponent[IR_CHANNEL_COUNT]     = { -0.2569f, -0.0500f, -0.0787f, -0.0500f };
static const float cal_d0_mm[IR_CHANNEL_COUNT]        = { 114.52f, 365.55f, 497.97f, 393.78f };

static float Convert_DiffToMM(IR_Channel_t ch, float diff) {
    float clean_diff = diff - crosstalk_offset[ch];

    /* Abaixo de 20 bits acima do ruído de fundo, considera sem parede próxima */
    if (clean_diff < 20.0f) {
        return 250.0f;
    }

    float dist = (cal_scale[ch] * powf(clean_diff, cal_exponent[ch])) - cal_d0_mm[ch];

    if (dist > 250.0f) dist = 250.0f;
    if (dist < 0.0f)   dist = 0.0f;
    return dist;
}

void BSP_IR_Init(void) {
	/* 1. Inicia conversão Regular com DMA apontando para nosso buffer interno */
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*) dma_pulse_buf, IR_CHANNEL_COUNT);

	/* 2. Inicia conversão Injected (disparada pelo evento do TIM1 aos 950 us) */
	HAL_ADCEx_InjectedStart(&hadc1);

	/* Nota: certifique-se de que os canais PWM/OC do TIM1 (pulso dos emissores,
	 triggers do ADC e a interrupção OC aos 50 us) sejam iniciados no main.c
	 ou aqui via HAL_TIM_PWM_Start / HAL_TIM_OC_Start_IT */
}

void BSP_IR_UpdateFromISR(void) {
	/* Lê diretamente os 4 registradores de resultado Injected (leitura ambiente aos 950 us) */
	ambient_raw[IR_FRONT_LEFT] = (uint16_t) (ADC1->JDR1);
	ambient_raw[IR_LEFT_45] = (uint16_t) (ADC1->JDR2);
	ambient_raw[IR_FRONT_RIGHT] = (uint16_t) (ADC1->JDR3);
	ambient_raw[IR_RIGHT_45] = (uint16_t) (ADC1->JDR4);

	for (uint8_t i = 0; i < IR_CHANNEL_COUNT; i++) {
		pulse_raw[i] = dma_pulse_buf[i];

		/* Circuito Active-Low: luz ambiente é alta (~4095) e o pulso IR derruba a tensão */
		int32_t diff = (int32_t) ambient_raw[i] - (int32_t) pulse_raw[i];
		if (diff < 0) {
			diff = 0;
		}

		filtered_diff[i] = (IR_FILTER_ALPHA * (float) diff)
				+ ((1.0f - IR_FILTER_ALPHA) * filtered_diff[i]);

		distance_mm[i] = Convert_DiffToMM((IR_Channel_t) i, filtered_diff[i]);
	}
}
uint16_t BSP_IR_GetAmbientRaw(IR_Channel_t ch) {
	return ambient_raw[ch];
}

uint16_t BSP_IR_GetPulseRaw(IR_Channel_t ch) {
	return pulse_raw[ch];
}

float BSP_IR_GetFilteredDiff(IR_Channel_t ch) {
	return filtered_diff[ch];
}

float BSP_IR_GetDistanceMM(IR_Channel_t ch) {
	return distance_mm[ch];
}

bool BSP_IR_HasWall(IR_Channel_t ch) {
	if (ch == IR_FRONT_LEFT || ch == IR_FRONT_RIGHT) {
		return distance_mm[ch] < IR_WALL_THRESHOLD_FRONT_MM;
	} else {
		return distance_mm[ch] < IR_WALL_THRESHOLD_SIDE_MM;
	}
}
