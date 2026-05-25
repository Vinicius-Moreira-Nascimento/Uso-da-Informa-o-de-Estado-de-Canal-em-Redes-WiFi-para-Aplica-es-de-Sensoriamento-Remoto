# Uso da Informação de Estado de Canal em Redes WiFi para Aplicações de Sensoriamento Remoto

Sistema embarcado desenvolvido para captura, processamento e análise de CSI (Channel State Information) utilizando o microcontrolador ESP32 com framework ESP-IDF.

O projeto permite:

- Captura de informações CSI da camada física Wi-Fi.
- Processamento local de amplitude e fase.
- Comunicação entre dispositivos via ESP-NOW.
- Monitoramento de movimentação/interferência no ambiente.
- Visualização em tempo real via UART/Serial Plotter.
- Operação em modo transmissor ou receptor.

# Visão Geral do Projeto

O sistema foi desenvolvido para exploração prática de:

- Sensoriamento sem fio utilizando CSI.
- Detecção de movimento baseada em variações de canal Wi-Fi.
- Estudos de propagação de RF.
- Sistemas de monitoramento indoor.
- Análise estatística de sinais Wi-Fi.
- Processamento digital de sinais embarcado.

O projeto utiliza:

- ESP-NOW para geração de tráfego Wi-Fi.
- CSI do ESP32 para leitura da resposta do canal.
- FreeRTOS para gerenciamento multitarefa.
- UART para exportação e análise dos dados.

# Arquitetura do Sistema

## Modo Transmissor

Responsável por:

- Gerar tráfego ESP-NOW contínuo.
- Transmitir pacotes periódicos.
- Estimular o canal Wi-Fi para aquisição do CSI.

Task principal:

```c
xTRASNMISSAO_CSI()
```

## Modo Receptor

Responsável por:

- Capturar CSI dos pacotes recebidos.
- Processar amplitude e fase.
- Exportar dados via UART.

Task principal:

```c
xRECEPCAO_CSI()
```

Callback principal:

```c
wifi_csi_rx_cb()
```

# Recursos Implementados

## Captura de CSI

Captura:

- LLTF
- HT-LTF
- Informações de canal
- I/Q complexos

Configuração utilizada:

```c
wifi_csi_config_t csi_config = {
    .lltf_en = true,
    .htltf_en = true,
    .stbc_htltf2_en = false,
    .ltf_merge_en = true,
    .channel_filter_en = true,
    .manu_scale = false,
    .shift = false,
};
```

# Processamentos Disponíveis

## 1. Amplitude Instantânea

```c
#define CSI_IMPRIME_AMPLITUDE 1
```

## 2. Média Móvel da Amplitude

```c
#define CSI_IMPRIME_AMPLITUDE_MEDIA_MOVEL 1
```

## 3. Fase Instantânea

```c
#define CSI_IMPRIME_FASE 1
```

## 4. Média Móvel da Fase

```c
#define CSI_IMPRIME_FASE_MEDIA_MOVEL 1
```

# Configuração dos Modos de Visualização

```c
#define CSI_PROCESS_LOCAL 1

#define CSI_IMPRIME_AMPLITUDE 1
#define CSI_IMPRIME_AMPLITUDE_MEDIA_MOVEL 0
#define CSI_IMPRIME_FASE 0
#define CSI_IMPRIME_FASE_MEDIA_MOVEL 0

#define CSI_IMPRIME_PACOTE_DETALHADO_SUBPORTADORAS 0
#define CSI_IMPRIME_ESTATISTICA_LOCAL 0

#define CSI_MEDIA_MOVEL_TAMANHO 50
```

# Configurações do Sistema

## GPIOs

```c
#define LED_1_ESP32 (GPIO_NUM_2)
#define TXD_UART1 (GPIO_NUM_1)
#define RXD_UART1 (GPIO_NUM_3)
```

## Configuração UART

```c
#define BUF_SIZE 500
#define UART_LOG UART_NUM_0
```

Baudrate:

```c
115200
```

# Configuração Wi-Fi

```c
#define CONFIG_CANAL_DE_COMUNICACAO 11
#define CONFIG_ESP_NOW_RATE WIFI_PHY_RATE_MCS0_LGI
#define CONFIG_WIFI_LARGURA_DE_BANDA WIFI_BW_HT40
```

# Frequência de Transmissão

```c
#define CONFIG_FREQUENCIA_DE_ENVIO 20
```

20 pacotes por segundo.

# Funcionamento Matemático

Amplitude:

A = sqrt(I² + Q²)

Fase:

θ = atan(Q / I)

# Estrutura do Projeto

```text
project/
│
├── main/
│   └── main.c
│
├── CMakeLists.txt
├── sdkconfig
└── README.md
```

# Dependências

```c
#include "esp_wifi.h"
#include "esp_now.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
```

# Requisitos

## Hardware

- 2x ESP32
- Cabo USB
- Fonte 5V
- PC com Linux/Windows

## Software

- ESP-IDF
- Python 3
- CMake
- Ninja

# Compilação

## Clonar projeto

```bash
git clone https://github.com/seuusuario/esp32-csi-analyzer.git
```

## Configurar Target

```bash
idf.py set-target esp32
```

## Compilar

```bash
idf.py build
```

## Flash

```bash
idf.py flash
```

## Monitor Serial

```bash
idf.py monitor
```

# Seleção do Modo

## Receptor

```c
#define MODO_DE_RECEPCAO 1
```

## Transmissor

```c
#define MODO_DE_TRASMISSAO 1
```

⚠️ Apenas um modo deve estar ativo.

# Fluxo de Funcionamento

```text
ESP32 TX
   ↓
ESP-NOW
   ↓
Canal Wi-Fi
   ↓
ESP32 RX
   ↓
Captura CSI
   ↓
Processamento
   ↓
UART / Plotter
```

# Possíveis Aplicações

- Detecção de presença
- Sensoriamento indoor
- Monitoramento RF
- Estudos de propagação
- Inteligência Artificial
- Machine Learning com CSI

# Melhorias Futuras

- FFT das subportadoras
- Dashboard Web
- MQTT
- Exportação CSV
- IA embarcada
- Detecção de respiração

# Compatibilidade

- ESP32
- ESP32-WROOM
- ESP32 DevKit

# Licença

MIT License
