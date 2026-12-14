#include "bsp_bluetooth.h"
#include "main.h"
#include <stdio.h>
#include <stdarg.h>

extern UART_HandleTypeDef huart2;

/* Filas circulares de transmissão e recepção */
static uint8_t tx_buf[BT_TX_BUFFER_SIZE];
static volatile uint16_t tx_head = 0;
static volatile uint16_t tx_tail = 0;
static volatile bool tx_busy = false;
static uint8_t tx_isr_byte = 0;

static uint8_t rx_buf[BT_RX_BUFFER_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
static uint8_t rx_isr_byte = 0;

void BSP_BT_Init(void) {
	tx_head = 0;
	tx_tail = 0;
	tx_busy = false;

	rx_head = 0;
	rx_tail = 0;

	/* Prioridade alta (1) para evitar atraso durante rajadas a 115200 bps */
	HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
	HAL_NVIC_EnableIRQ(USART2_IRQn);

	/* Limpa flags pendentes e mantém a recepção RXNE sempre habilitada */
	__HAL_UART_CLEAR_OREFLAG(&huart2);
	__HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
}

uint16_t BSP_BT_SendBytes(const uint8_t *data, uint16_t len) {
	if (data == NULL || len == 0)
		return 0;

	uint16_t queued = 0;

	for (uint16_t i = 0; i < len; i++) {
		uint16_t next_head = (tx_head + 1U) % BT_TX_BUFFER_SIZE;
		if (next_head == tx_tail) {
			break;
		}
		tx_buf[tx_head] = data[i];
		tx_head = next_head;
		queued++;
	}

	__disable_irq();
	if (!tx_busy && (tx_tail != tx_head)) {
		tx_busy = true;
		__HAL_UART_ENABLE_IT(&huart2, UART_IT_TXE);
	}
	__enable_irq();

	return queued;
}

void BSP_BT_IRQHandler(void) {
	uint32_t sr  = huart2.Instance->SR;
	uint32_t cr1 = huart2.Instance->CR1;

	/* 1. Recepção contínua (RXNE) e limpeza automática de Overrun (ORE) */
	if ((sr & (USART_SR_RXNE | USART_SR_ORE)) != 0U) {
		uint8_t byte = (uint8_t)(huart2.Instance->DR & 0xFFU);
		if ((sr & USART_SR_RXNE) != 0U) {
			uint16_t next_head = (rx_head + 1U) % BT_RX_BUFFER_SIZE;
			if (next_head != rx_tail) {
				rx_buf[rx_head] = byte;
				rx_head = next_head;
			}
		}
	}

	/* 2. Transmissão contínua (TXE) */
	if (((sr & USART_SR_TXE) != 0U) && ((cr1 & USART_CR1_TXEIE) != 0U)) {
		if (tx_tail != tx_head) {
			huart2.Instance->DR = tx_buf[tx_tail];
			tx_tail = (tx_tail + 1U) % BT_TX_BUFFER_SIZE;
		} else {
			__HAL_UART_DISABLE_IT(&huart2, UART_IT_TXE);
			tx_busy = false;
		}
	}
}

uint16_t BSP_BT_Printf(const char *format, ...) {
	char temp_str[160];
	va_list args;

	va_start(args, format);
	int len = vsnprintf(temp_str, sizeof(temp_str), format, args);
	va_end(args);

	if (len <= 0)
		return 0;
	if (len >= (int) sizeof(temp_str)) {
		len = (int) sizeof(temp_str) - 1;
	}

	return BSP_BT_SendBytes((const uint8_t*) temp_str, (uint16_t) len);
}

uint16_t BSP_BT_Available(void) {
	if (rx_head >= rx_tail) {
		return rx_head - rx_tail;
	}
	return (BT_RX_BUFFER_SIZE - rx_tail) + rx_head;
}

bool BSP_BT_ReadByte(uint8_t *out_byte) {
	if (rx_head == rx_tail || out_byte == NULL) {
		return false; /* Nada novo recebido */
	}

	*out_byte = rx_buf[rx_tail];
	rx_tail = (rx_tail + 1U) % BT_RX_BUFFER_SIZE;
	return true;
}

void BSP_BT_FlushRx(void) {
	rx_tail = rx_head;
}

/* Chamado automaticamente ao terminar de enviar 1 byte pela USART2 */
void BSP_BT_OnTxCompleteISR(void) {
	if (tx_tail != tx_head) {
		tx_isr_byte = tx_buf[tx_tail];
		tx_tail = (tx_tail + 1U) % BT_TX_BUFFER_SIZE;
		HAL_UART_Transmit_IT(&huart2, &tx_isr_byte, 1);
	} else {
		tx_busy = false;
	}
}

/* Chamado automaticamente ao receber 1 byte pela USART2 */
void BSP_BT_OnRxCompleteISR(void) {
	uint16_t next_head = (rx_head + 1U) % BT_RX_BUFFER_SIZE;
	if (next_head != rx_tail) {
		rx_buf[rx_head] = rx_isr_byte;
		rx_head = next_head;
	}
	/* Rearma a recepção para o próximo byte */
	HAL_UART_Receive_IT(&huart2, &rx_isr_byte, 1);
}
