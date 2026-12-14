#ifndef BSP_BLUETOOTH_H_
#define BSP_BLUETOOTH_H_

#include <stdint.h>
#include <stdbool.h>

#define BT_TX_BUFFER_SIZE  512
#define BT_RX_BUFFER_SIZE  128

void     BSP_BT_Init(void);

void BSP_BT_IRQHandler(void);

/* Funções de envio não-bloqueantes (ideais para enviar pacotes do labirinto) */
uint16_t BSP_BT_SendBytes(const uint8_t *data, uint16_t len);
uint16_t BSP_BT_Printf(const char *format, ...);

/* Funções de leitura para comandos futuros vindos do PC/Celular */
uint16_t BSP_BT_Available(void);
bool     BSP_BT_ReadByte(uint8_t *out_byte);
void     BSP_BT_FlushRx(void);

/* Funções chamadas pelos callbacks de interrupção da HAL no main.c */
void     BSP_BT_OnTxCompleteISR(void);
void     BSP_BT_OnRxCompleteISR(void);

bool BSP_BT_ReadLine(char *out_line, uint16_t max_len);

#endif /* BSP_BLUETOOTH_H_ */
