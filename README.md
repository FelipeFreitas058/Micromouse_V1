# Micromouse — Robô Autônomo Solucionador de Labirintos

Firmware embarcado desenvolvido em C (STM32 HAL) para um robô autônomo da categoria **Micromouse**, projetado para explorar, mapear e resolver labirintos modulares ($180\text{ mm} \times 180\text{ mm}$ por célula) utilizando controle em malha fechada, perfis dinâmicos de velocidade e fusão sensorial.

## Principais Funcionalidades

* **Arquitetura Modular em 3 Camadas:**
  * **BSP (*Board Support Package*):** Abstração dos periféricos do microcontrolador (timers em quadratura, ADC/DMA, I2C, UART, GPIOs).
  * **Controle e Cinemática:** Odometria diferencial, geração de trajetórias e malhas PID executadas de forma determinística via interrupção de timer.
  * **Aplicação (`maze_solver`):** Máquina de estados finitos não-bloqueante para exploração e mapeamento.
* **Odometria e Fusão Sensorial:** Cálculo de deslocamento linear via encoders em quadratura combinado à integração da velocidade angular de um giroscópio (IMU) com calibração automática de *bias*, reduzindo erros de deriva em rotações.
* **Perfis Trapezoidais de Velocidade:** Rampa de aceleração e desaceleração contínua calculada em tempo real por meio da **equação de Torricelli**, evitando derrapagens na arrancada e ultrapassagens (*overshoot*) nas paradas.
* **Malhas de Controle PID:**
  * Controle de posição e velocidade linear.
  * Controle de orientação (*heading*) para trajetórias retilíneas e giros precisos ($\pm 90^\circ$ e $180^\circ$).
  * Centralização dinâmica em corredores com base nos sensores laterais.
  * Alinhamento frontal paralelo para correção periódica de erro acumulado.
* **Sensoriamento Infravermelho (*Look-Ahead*):** Leitura antecipada de paredes com sensores inclinados a $45^\circ$, filtragem por média e maioria de amostras, e validação dupla frontal para rejeição de quinas.
* **Mapeamento e Telemetria:** Reconstrução matricial do labirinto ($8 \times 8$) com espelhamento de paredes, rastreamento de centralização ortogonal nos eixos $X$ e $Y$, seleção de velocidade via chaves DIP e envio de logs e mapa ASCII via Bluetooth.

## Hardware

* **Microcontrolador:** STM32F411 (ARM Cortex-M4 com FPU)
* **Atuação:** Micromotores DC com caixa de redução, encoders em quadratura e driver ponte H
* **Sensores:** Unidade de Medida Inercial (IMU 6 eixos) e 4 sensores infravermelhos (2 frontais + 2 diagonais a $45^\circ$)
* **Interface e Comunicação:** Módulo Bluetooth (UART), chaves DIP de 4 posições e LEDs indicadores de estado

## Estrutura do Projeto

```text
├── Core/
│   ├── Inc/
│   │   ├── bsp_bluetooth.h    # Comunicação serial e telemetria via Bluetooth
│   │   ├── bsp_encoder.h      # Leitura de pulsos e velocidade das rodas
│   │   ├── bsp_input.h        # Leitura de botões e chaves DIP
│   │   ├── bsp_ir_sensor.h    # Aquisição e linearização dos sensores IR
│   │   ├── bsp_led.h          # Sinalização visual de estados
│   │   ├── odometry.h         # Estimativa de pose (x, y, theta)
│   │   ├── motion_control.h   # Perfis trapezoidais (Torricelli) e malhas PID
│   │   └── maze_solver.h      # Mapeamento 8x8 e máquina de estados de navegação
│   └── Src/
│       └── ...                # Implementações correspondentes