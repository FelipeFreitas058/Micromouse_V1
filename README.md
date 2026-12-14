# Micromouse — Robô Autônomo Solucionador de Labirintos

Firmware embarcado desenvolvido em C (STM32 HAL) para um robô autônomo da categoria **Micromouse**, projetado para explorar, mapear e resolver labirintos modulares ($180\text{ mm} \times 180\text{ mm}$ por célula) utilizando controle em malha fechada, perfis dinâmicos de velocidade e fusão sensorial.

## Principais Funcionalidades

* **Arquitetura Modular em 3 Camadas:**
  * **BSP (*Board Support Package*):** Abstração dos periféricos do microcontrolador (timers em quadratura, PWM dos motores, ADC/DMA, UART e GPIOs).
  * **Control (Controle e Cinemática):** Driver da IMU, odometria diferencial, geração de perfis de velocidade e controladores PID executados de forma determinística via interrupção de timer.
  * **APP (Aplicação):** Máquina de estados finitos não-bloqueante para exploração, centralização e mapeamento do labirinto.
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
* **Atuação:** Micromotores DC com caixa de redução, encoders em quadratura e driver ponte H (DRV8833)
* **Sensores:** Unidade de Medida Inercial (MPU6050) e 4 sensores infravermelhos (2 frontais + 2 diagonais a $45^\circ$)
* **Interface e Comunicação:** Módulo Bluetooth (UART), chaves DIP de 4 posições e LEDs indicadores de estado

## Estrutura do Projeto

```text
├── Core/                          # Arquivos base gerados pelo STM32CubeMX
│   ├── Inc/                       # Headers de configuração e interrupções (main.h, stm32f4xx_it.h, etc.)
│   └── Src/                       # Inicialização de periféricos e laço principal (main.c, etc.)
├── BSP/                           # Drivers de hardware e abstração de periféricos
│   ├── Inc/
│   │   ├── bsp_bluetooth.h        # Comunicação serial e telemetria via Bluetooth
│   │   ├── bsp_encoder.h          # Leitura de pulsos e velocidade das rodas
│   │   ├── bsp_input.h            # Leitura de botões e chaves DIP
│   │   ├── bsp_ir_sensor.h        # Aquisição e linearização dos sensores IR
│   │   ├── bsp_led.h              # Sinalização visual de estados
│   │   └── bsp_motor.h            # Acionamento PWM e direção dos motores
│   └── Src/                       # Implementações (.c) correspondentes
├── Control/                       # Cinemática, odometria e malhas de controle em tempo real
│   ├── Inc/
│   │   ├── bsp_imu.h              # Comunicação I2C e leitura calibrada do giroscópio/acelerômetro
│   │   ├── motion_control.h       # Supervisão das malhas de movimento, alinhamento e giros
│   │   ├── motion_profile.h       # Gerador de perfis trapezoidais (equação de Torricelli)
│   │   ├── odometry.h             # Estimativa de pose (x, y, theta) e fusão sensorial
│   │   └── pid.h                  # Implementação genérica de controladores PID
│   └── Src/                       # Implementações (.c) correspondentes
└── APP/                           # Lógica de alto nível e navegação autônoma
    ├── Inc/
    │   └── maze_solver.h          # Mapeamento 8x8, centralização X/Y e máquina de estados
    └── Src/                       # Implementação (maze_solver.c)
```[cite: 1, 2, 3]