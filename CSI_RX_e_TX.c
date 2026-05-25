/////////////////////////////////////////////////////////////////////////////
//                                                                         //
//                       UNIVERSIDADE FEDERAL DO ABC - PPGEL               //
//             Programa de Pós Graduação da Engenharia Elétrica            //
//                                                                         //
/////////////////////////////////////////////////////////////////////////////
//                 Uso da Informação de Estado do Canal (CSI) para         //
//                 Sensoriamento Wi-Fi em Dispositivos Embarcados          //
//                                                                         //
//  Software Para auxilio de obtenção de Dasets de sensoriamento com wi-fi //
//                                                                         //
/////////////////////////////////////////////////////////////////////////////
//                                                                         //
//    Modulo: DEVKIT_ESP32-WROOM-32E                                       //
//    Obs: O ESP32-WROOM-32E é a versão mais moderna do ESP32-WROOM-32D,   //
// utilizando o silício V3 (mais novo). A principal diferença é que o 32E  //
// substitui o 32D, corrigindo bugs da versão anterior                     //
//                                                                         //
// Descrição:                                                              //
//                                                                         //
//   Este software sera a base para Requisição de dados CSI                //
//                                                                         //
//   Aluno: Mestrando Vinicius Moreira Nascimento                          //
//   Orientador: Dr. Ivan Roberto Santana Casella                          //
//                                                                         //
// Compilador/Assembler: Version: 1.103.2 (user setup)                     //
//                       Commit: 6f17636121051a53c88d3e605c491d22af2ba755  //
//                       Date: 2025-08-20T16:45:34.255Z                    //
//                       Electron: 37.2.3                                  //
//                       ElectronBuildId: 12035395                         //
//                       Chromium: 138.0.7204.100                          //
//                       Node.js: 22.17.0                                  //
//                       V8: 13.8.500258-electron.0                        //
//                       OS: Windows_NT x64 10.0.26100                     //
//                       Espressif_IDF-ESP32 (5.4.2)                       //
//                                                                         //
//                                                                         //
//                                                                         //
//                                                                         //
// Hardware:            ESP32-WROOM-32D DEvKITC                            //
//                                                                         //
// Data: <07/04/2026>                                                      //
// Historico:                    Iniciais              Motivo da Mudança   //
//                            do Projetista                                //
//                                                                         //
// 14/04/2026                      VMN              stable  (ESP-IDF 5.4)  //
/////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////
//     1.      ARQUIVOS DE DEFINIÇÕES (INCLUDES)                           //
//     1.1       Arquivos includes padrões do  Compilador                  //
/////////////////////////////////////////////////////////////////////////////

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <math.h>

/////////////////////////////////////////////////////////////////////////////
//      1.2   Arquivos includes do ESP-IDF - RTOS                          //
/////////////////////////////////////////////////////////////////////////////

#include "nvs_flash.h"
#include "esp_mac.h"
#include "rom/ets_sys.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"

/////////////////////////////////////////////////////////////////////////////
//      1.3   Arquivos includes de usuário                                 //
/////////////////////////////////////////////////////////////////////////////

// inserir aqui

/////////////////////////////////////////////////////////////////////////////
//      2.      DECLARAÇÕES                                                //
//      2.1       Constantes Internas                                      //
/////////////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
// Defines da configuração Uart                                            //
/////////////////////////////////////////////////////////////////////////////

#define LED_1_ESP32 (GPIO_NUM_2)
#define TXD_UART1 (GPIO_NUM_1)
#define RXD_UART1 (GPIO_NUM_3)
#define UART_LOG UART_NUM_0
#define RTS_UART (UART_PIN_NO_CHANGE)
#define CTS_UART (UART_PIN_NO_CHANGE)
#define BUF_SIZE 500
#define LIGAR 1
#define DESLIGAR 0

/////////////////////////////////////////////////////////////////////////////
// Define do tipo de dispositivo ////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////

#define MODO_DE_RECEPCAO 1
// #define MODO_DE_TRASMISSAO 1

// ==========================================
// CONFIGURAÇÃO DOS MODOS DE VISUALIZAÇÃO
// ==========================================
#define CSI_PROCESS_LOCAL 1 // Obrigatório para qualquer processamento

// Escolha APENAS UM dos modos abaixo por vez:
#define CSI_IMPRIME_AMPLITUDE 1             // Modo 1: Amplitude instantânea
#define CSI_IMPRIME_AMPLITUDE_MEDIA_MOVEL 0 // Modo 2: Amplitude média móvel
#define CSI_IMPRIME_FASE 0                  // Modo 3: Fase instantânea
#define CSI_IMPRIME_FASE_MEDIA_MOVEL 0      // Modo 4: Fase média móvel

// Configurações auxiliares
#define CSI_IMPRIME_PACOTE_DETALHADO_SUBPORTADORAS 0 // Detalhes I/Q (debug)
#define CSI_IMPRIME_ESTATISTICA_LOCAL 0              // Estatísticas (debug)
#define CSI_MEDIA_MOVEL_TAMANHO 50                   // Tamanho da janela para média móvel

/////////////////////////////////////////////////////////////////////////////
// Variaveis Para Controle de Comunicação comum entre TX ou RX //////////////
/////////////////////////////////////////////////////////////////////////////

#define CONFIG_CANAL_DE_COMUNICACAO 11
#define CONFIG_ESP_NOW_RATE WIFI_PHY_RATE_MCS0_LGI
#define CONFIG_WIFI_LARGURA_DE_BANDA WIFI_BW_HT40

////////////////////////////////////////////////////////////////////////////////
// Variaveis Para Controle de Frequencia de transmissão se estiver em mode tx //
////////////////////////////////////////////////////////////////////////////////

#define CONFIG_FREQUENCIA_DE_ENVIO 20

/////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////
//      3.   GLOBAIS  TYPEDEF STRUCTs                                      //
/////////////////////////////////////////////////////////////////////////////

// inserir aqui

/////////////////////////////////////////////////////////////////////////////
//      3.1   Variáveis Locais  (Valores Default da Aplicação)             //
/////////////////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////////////////////
// Endereçamento MAC para comunicação com CSI                                 //
// Obs: Se for apenas 1 receptor e um 1 transmissor não precisa alterar       //
////////////////////////////////////////////////////////////////////////////////

static const uint8_t CONFIG_CSI_SEND_MAC[] = {0x1a, 0x00, 0x00, 0x00, 0x00, 0x00};

/////////////////////////////////////////////////////////////////////////////
//                      3.2.   INTERRUPÇÕES                                //
/////////////////////////////////////////////////////////////////////////////

// inserir Aqui

/////////////////////////////////////////////////////////////////////////////
//                    4.   PROTOTIPOS TAREFAS E FUNCOES                    //
/////////////////////////////////////////////////////////////////////////////

static void wifi_esp_now_init(esp_now_peer_info_t peer);

/////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////

//=========================================================================//
// Nome da função: static void uart_log(const char *format, ...)           //
//                                                                         //
// Proposito: Função para escrever para log via UART                       //
//                                                                         //
//   Entrada: uint8_t reg_addr -> Numero do endereço do registrador        //
//            uint16_t data    -> Dado ser Enviado                         //
//     Saída: esp_err_T -> Retorna se acontecer o código de erro da função //
//=========================================================================//
static void uart_log(const char *format, ...) ///////////////////////////////
{
    char buffer[516];
    va_list args;
    va_start(args, format);
    int len = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    if (len > 0)
    {
        uart_write_bytes(UART_LOG, buffer, len);
        uart_write_bytes(UART_LOG, "\r\n", 2);
    } ///////////////////////////////////////////////////////////////////////
} ///////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////
// Fim da função de Uart_log ////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////

//=========================================================================//
// Nome da função: static void wifi_csi_rx_cb(void *ctx,                   //
//                 wifi_csi_info_t *info)                                  //
//                                                                         //
// Propósito: Callback executado na recepção de dados de CSI (Channel      //
//            State Information) via Wi-Fi.                                //
//            A função valida os dados recebidos, filtra por endereço MAC, //
//            extrai parâmetros da camada física (RSSI, MCS, canal, etc.)  //
//            e imprime os dados formatados via UART para análise.         //
//                                                                         //
// Entrada:                                                                //
//   ctx  -> Ponteiro genérico de contexto (não utilizado nesta função)    //
//   info -> Estrutura contendo os dados de CSI recebidos, incluindo:      //
//           - buffer de dados CSI                                         //
//           - endereço MAC do transmissor                                 //
//           - parâmetros de recepção (RSSI, taxa, canal, etc.)            //
//                                                                         //
// Saída:                                                                  //
//   Nenhuma (void)                                                        //
//   A função realiza saída indireta via UART (logs e dados CSI formatados)//
//                                                                         //
// Observações:                                                            //
//   - Ignora pacotes cujo buffer seja inválido                            //
//   - Filtra apenas pacotes do MAC definido em CONFIG_CSI_SEND_MAC        //
//   - Utiliza contador interno para controle de exibição de cabeçalho     //
//   - Versão otimizada: calcula amplitudes/fases uma única vez            //
//=========================================================================//
static void wifi_csi_rx_cb(void *ctx, wifi_csi_info_t *info)
{
    // Validação inicial
    if (!info || !info->buf)
        return;

    // Filtro por MAC address
    if (memcmp(info->mac, CONFIG_CSI_SEND_MAC, 6))
        return;

    // Variáveis estáticas para média móvel
    // Variáveis estáticas para estatísticas de longo prazo
    static int Contado_pacote = 0;          // marca o quantos pacotes recebidos via wifi.
    static float Amplitude_acum[128] = {0}; // Variavel para registrar o calculo de amplitude média.
    static float Fase_acum[128] = {0};
    static float ultima_amp_media = 0; // Variavel para registrar a ultima média de amplitude calculada.

    // Extrai informações do pacote
    uint32_t rx_id = *(uint32_t *)(info->payload + 15); // marca a recepção de pacotes via wifi.
    const wifi_pkt_rx_ctrl_t *rx_ctrl = &info->rx_ctrl; // vetor que representa a o controle do canal de recpeção.

#if CSI_PROCESS_LOCAL
    // Determina início dos dados e número de subportadoras
    // int start = info->first_word_invalid ? 2 : 0;
    int start = info->first_word_invalid ? 4 : 0;
    int numero_de_subportadoras = (info->len - start) / 2;

    // Limita ao máximo de 128 subportadoras
    if (numero_de_subportadoras > 128)
        numero_de_subportadoras = 128;

    // Arrays temporários para armazenar cálculos
    float amplitudes[128] = {0};
    float fases[128] = {0};
    int8_t valores_I[128] = {0};
    int8_t valores_Q[128] = {0};

    // Variáveis para estatísticas
    float amp_sum = 0;       // Variavel para calcular média da amplitude.
    float amp_max = 0;       // Variavel de registro a maior amplitude encontrada.
    float amp_min = 9999.0f; // Variavel de registro a menor amplitude encontrada declarada como 999.0fqualquer valor real do sinal seja menor para que qualquer valor encontrado seja menor.
    float fase_sum = 0;      // Variavel para calcular Soma das fases do sinal para a conta de média da fase.

    // === PRIMEIRA PASSAGEM: Extrai I/Q e calcula amplitudes/fases ===
    for (int i = 0; i < numero_de_subportadoras; i++)
    {
        int idx = start + i * 2;
        int8_t I = info->buf[idx];
        int8_t Q = info->buf[idx + 1];

        // Armazena valores I/Q originais
        valores_I[i] = I;
        valores_Q[i] = Q;

        // Calcula amplitude e fase (UMA ÚNICA VEZ)
        float amp = sqrtf((float)(I * I + Q * Q));
        float fase = atan2f((float)Q, (float)I);

        // Armazena nos arrays
        amplitudes[i] = amp;
        fases[i] = fase;

        // Acumula estatísticas
        amp_sum += amp;
        fase_sum += fase;
        if (amp > amp_max)
            amp_max = amp;
        if (amp < amp_min)
            amp_min = amp;

        // Acumula para média móvel (amplitude E fase)
        if (i < 128)
        {
            Amplitude_acum[i] += amp;
            Fase_acum[i] += fase;
        }
    }

    // Incrementa contador de pacotes
    Contado_pacote++;

    // === IMPRESSÃO DETALHADA (DEBUG) ===
#if CSI_IMPRIME_PACOTE_DETALHADO_SUBPORTADORAS
    ets_printf("\n=== Pacote CSI #%lu ===\n", (unsigned long)rx_id);
    ets_printf("MAC: " MACSTR " | RSSI: %d | MCS: %d | Canal: %d | Ant: %d\n",
               MAC2STR(info->mac), rx_ctrl->rssi, rx_ctrl->mcs,
               rx_ctrl->channel, rx_ctrl->ant);

    for (int i = 0; i < numero_de_subportadoras; i++)
    {
        int amp_db_int = (int)(20.0f * log10f(amplitudes[i] + 0.001f));
        int fase_deg_int = (int)(fases[i] * 57.29578f);

        ets_printf("  [%3d] I=%4d Q=%4d | Amp=%d.%02d | dB=%d | Fase=%d deg\n",
                   i, valores_I[i], valores_Q[i],
                   (int)amplitudes[i], (int)((amplitudes[i] - (int)amplitudes[i]) * 100),
                   amp_db_int, fase_deg_int);
    }
#endif

    // ==========================================
    // MODO 1: AMPLITUDE INSTANTÂNEA
    // ==========================================
#if CSI_IMPRIME_AMPLITUDE
    for (int i = 0; i < numero_de_subportadoras && i < 128; i++)
    {
        float amp = amplitudes[i];
        ets_printf("%d.%02d", (int)amp, (int)((amp - (int)amp) * 100));

        // Imprime separando por | -> subportadora | amplitude
        // ets_printf("%d| %d.%02d", i, (int)amp, (int)((amp - (int)amp) * 100));

        if (i < numero_de_subportadoras - 1)
        {
            ets_printf("| ");
        }
    }
    ets_printf("\n");
#endif

    // ==========================================
    // MODO 2: AMPLITUDE MÉDIA MÓVEL
    // ==========================================
#if CSI_IMPRIME_AMPLITUDE_MEDIA_MOVEL
    // Só imprime quando atingir o tamanho da janela
    if (Contado_pacote >= CSI_MEDIA_MOVEL_TAMANHO)
    {
        for (int i = 0; i < numero_de_subportadoras && i < 128; i++)
        {
            float media_amp = Amplitude_acum[i] / Contado_pacote;
            ets_printf("%d.%02d", (int)media_amp, (int)((media_amp - (int)media_amp) * 100));
            // Imprime separando por | -> subportadora | media_amp
            // ets_printf("%d| %d.%02d", i, (int)media_amp, (int)((media_amp - (int)media_amp) * 100));

            if (i < numero_de_subportadoras - 1)
            {
                ets_printf("| ");
            }
        }
        ets_printf("\n");

        // Reseta acumuladores
        memset(Amplitude_acum, 0, sizeof(Amplitude_acum));
        Contado_pacote = 0;
    }
#endif

    // ==========================================
    // MODO 3: FASE INSTANTÂNEA (em graus)
    // ==========================================
#if CSI_IMPRIME_FASE
    for (int i = 0; i < numero_de_subportadoras && i < 128; i++)
    {
        // Converte radianos para graus
        float fase_deg = fases[i] * 57.29578f;
        ets_printf("%d.%02d", (int)fase_deg, (int)((fase_deg - (int)fase_deg) * 100));

        if (i < numero_de_subportadoras - 1)
        {
            ets_printf("| ");
        }
    }
    ets_printf("\n");
#endif

    // ==========================================
    // MODO 4: FASE MÉDIA MÓVEL (em graus)
    // ==========================================
#if CSI_IMPRIME_FASE_MEDIA_MOVEL
    // Só imprime quando atingir o tamanho da janela
    if (Contado_pacote >= CSI_MEDIA_MOVEL_TAMANHO)
    {
        for (int i = 0; i < numero_de_subportadoras && i < 128; i++)
        {
            float media_fase = Fase_acum[i] / (float)Contado_pacote;
            float media_fase_deg = media_fase * 57.29578f;

            // Se estiver usando ESP-IDF (ets_printf), use esta lógica corrigida:
            int inteira = (int)media_fase_deg;
            float residual = media_fase_deg - inteira;
            if (residual < 0)
                residual = -residual; // Remove o sinal do decimal
            int decimal = (int)(residual * 100);

            // IMPRIME COM ESPAÇO (O Plotter exige espaço ou vírgula, nunca '|')
            ets_printf("%d.%02d", inteira, decimal);

            if (i < numero_de_subportadoras - 1)
            {
                ets_printf(" "); // Espaço simples para o Plotter separar as variáveis
            }
        }
        ets_printf("\n"); // Quebra de linha final

        // Reseta acumuladores
        memset(Fase_acum, 0, sizeof(Fase_acum));
        Contado_pacote = 0;
    }
#endif

    // ==========================================
    // ESTATÍSTICAS (DEBUG)
    // ==========================================
#if CSI_IMPRIME_ESTATISTICA_LOCAL
    ///////////////////////////////////////////////////////////////////////////////////////////////////
    ///////////////////////////////////////////////////////////////////////////////////////////////////
    ///////////////////////////////////////////////////////////////////////////////////////////////////
    ///////////////////////////////////////////////////////////////////////////////////////////////////
    // Interpretação no projeto (CSI)                                                               ///
    // Esse tipo de lógica é usado para:                                                            ///
    //     -detectar movimento.                                                                     ///
    //     -identificar mudanças no ambiente.                                                       ///
    //     -detectar interferência.                                                                 ///
    ///////////////////////////////////////////////////////////////////////////////////////////////////
    // porque o CSI muda quando algo se move //////////////////////////////////////////////////////////
    ///////////////////////////////////////////////////////////////////////////////////////////////////
    // obs: Limitações importantes:                                                                 ///
    // -> pode gerar falso positivo (ruído).                                                        ///
    // -> depende muito do threshold (0.3).                                                         ///
    // -> não considera tendência ou suavização.                                                    ///
    ///////////////////////////////////////////////////////////////////////////////////////////////////
    // Detecção de anomalias///////////////////////////////////////////////////////////////////////////////
    if (numero_de_subportadoras > 0)
    {
        int amp_media_int = (int)(amp_sum / numero_de_subportadoras);
        int amp_max_int = (int)amp_max;
        int amp_min_int = (int)amp_min;
        int fase_media_int = (int)((fase_sum / numero_de_subportadoras) * 57.29578f);
        int snr_int = (int)(20.0f * log10f(amp_max / (amp_min + 0.001f)));

        ets_printf("\n--- Estatisticas ---\n");
        ets_printf("Amplitude: Media=%d Max=%d Min=%d\n", amp_media_int, amp_max_int, amp_min_int);
        ets_printf("Fase media: %d deg | SNR: %d dB\n", fase_media_int, snr_int);

        ///////////////////////////////////////////////////////////////////////////////////////////////////
        // variação = (valor_tual − valor_anterior) / valor anterior //////////////////////////////////////
        ///////////////////////////////////////////////////////////////////////////////////////////////////
        // Calculo da variação relativa ///////////////////////////////////////////////////////////////////
        ///////////////////////////////////////////////////////////////////////////////////////////////////
        if (ultima_amp_media > 0)
        {
            float media_atual = amp_sum / numero_de_subportadoras;
            float variacao = (media_atual - ultima_amp_media) / ultima_amp_media;
            if (variacao < 0)
                variacao = -variacao;

            if (variacao > 0.3f)
                ets_printf("*** Alerta: Variacao Maior que 30%% %d%% ***\n", (int)(variacao * 100));
        }
        ultima_amp_media = amp_sum / numero_de_subportadoras;
    }
#endif

#else
    // Modo raw data (original)
    ets_printf("CSI_DATA,%d," MACSTR ",%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
               rx_id, MAC2STR(info->mac), rx_ctrl->rssi, rx_ctrl->rate, rx_ctrl->sig_mode,
               rx_ctrl->mcs, rx_ctrl->cwb, rx_ctrl->smoothing, rx_ctrl->not_sounding,
               rx_ctrl->aggregation, rx_ctrl->stbc, rx_ctrl->fec_coding, rx_ctrl->sgi,
               rx_ctrl->noise_floor, rx_ctrl->ampdu_cnt, rx_ctrl->channel, rx_ctrl->secondary_channel,
               rx_ctrl->timestamp, rx_ctrl->ant, rx_ctrl->sig_len, rx_ctrl->rx_state);

    ets_printf(",%d,%d,\"[%d", info->len, info->first_word_invalid, info->buf[0]);
    for (int i = 1; i < info->len; i++)
    {
        ets_printf(",%d", info->buf[i]);
    }
    ets_printf("]\"\n");
#endif
}
/////////////////////////////////////////////////////////////////////////////
// Fim da função de static void wifi_csi_rx_cb(void *ctx, ///////////////////
// wifi_csi_info_t *info) ///////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////


//=========================================================================//
// Nome da função: static void wifi_csi_init(void)                         //
//                                                                         //
// Propósito: Inicializar e configurar o módulo de captura de CSI          //
//            (Channel State Information) do Wi-Fi no ESP32.               //
//            A função ativa o modo promíscuo, configura os parâmetros     //
//            de aquisição de CSI, registra o callback de recepção e       //
//            habilita a coleta dos dados de canal.                        //
//                                                                         //
// Entrada:                                                                //
//   Nenhuma                                                               //
//                                                                         //
// Saída:                                                                  //
//   Nenhuma (void)                                                        //
//   A função realiza configurações internas no driver Wi-Fi               //
//                                                                         //
// Observações:                                                            //
//   - O modo promíscuo é necessário para capturar pacotes CSI             //
//   - O callback wifi_csi_rx_cb será chamado a cada pacote recebido       //
//   - Os parâmetros configurados incluem diferentes tipos de LTF          //
//     (Long Training Fields) e filtros de canal                           //
//   - A função depende do Wi-Fi já estar inicializado previamente         //
//=========================================================================//
static void wifi_csi_init(void)
{
    esp_wifi_set_promiscuous(true);

    wifi_csi_config_t csi_config = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = false,
        .ltf_merge_en = true,
        .channel_filter_en = true,
        .manu_scale = false,
        .shift = false,
    };

    esp_wifi_set_csi_config(&csi_config);
    esp_wifi_set_csi_rx_cb(wifi_csi_rx_cb, NULL);
    esp_wifi_set_csi(true);
}
/////////////////////////////////////////////////////////////////////////////
// Fim da função de static void wifi_csi_init(void) /////////////////////////
/////////////////////////////////////////////////////////////////////////////

//=========================================================================//
// Nome da função: static void wifi_esp_now_init(esp_now_peer_info_t peer) //
//                                                                         //
// Propósito: Inicializar o protocolo ESP-NOW e configurar um dispositivo  //
//            remoto (peer) para comunicação.                              //
//            A função realiza a inicialização do ESP-NOW, define a chave  //
//            primária de segurança (PMK) e registra um peer na lista de   //
//            dispositivos permitidos para troca de dados.                 //
//                                                                         //
// Entrada:                                                                //
//   peer -> Estrutura contendo as informações do dispositivo remoto,      //
//           incluindo:                                                    //
//           - endereço MAC                                                //
//           - canal de comunicação                                        //
//           - modo de criptografia                                        //
//                                                                         //
// Saída:                                                                  //
//   Nenhuma (void)                                                        //
//   A função realiza configurações internas no módulo ESP-NOW             //
//                                                                         //
// Observações:                                                            //
//   - O Wi-Fi deve estar inicializado antes de chamar esta função         //
//   - A PMK (Primary Master Key) é utilizada para segurança da comunicação//
//   - O peer deve estar corretamente configurado antes de ser adicionado  //
//   - Não há verificação de erro nas chamadas (recomendado adicionar)     //
//=========================================================================//
static void wifi_esp_now_init(esp_now_peer_info_t peer)
{
    esp_now_init();
    esp_now_set_pmk((uint8_t *)"pmk1234567890123");
    esp_now_add_peer(&peer);
}
/////////////////////////////////////////////////////////////////////////////
// Fim da função de static void wifi_csi_init(void) /////////////////////////
/////////////////////////////////////////////////////////////////////////////


//=========================================================================//
// Nome da função: void xTRASNMISSAO_CSI(void *arg)                        //
//                                                                         //
// Propósito: Task responsável por transmitir pacotes periódicos via       //
//            ESP-NOW com o objetivo de gerar tráfego Wi-Fi para captura   //
//            de CSI (Channel State Information) no dispositivo receptor.  //
//                                                                         //
// Entrada:                                                                //
//   arg -> Ponteiro genérico de parâmetros (não utilizado)                //
//                                                                         //
// Saída:                                                                  //
//   Nenhuma (void)                                                        //
//   A função executa continuamente e realiza saída via transmissão ESP-NOW//
//   e logs UART                                                           //
//                                                                         //
//=========================================================================//
void xTRASNMISSAO_CSI(void *arg)
{
    esp_now_peer_info_t peer = {
        .channel = CONFIG_CANAL_DE_COMUNICACAO,
        .ifidx = WIFI_IF_STA,
        .encrypt = false,
        .peer_addr = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
    };

    wifi_esp_now_init(peer);

    uart_log("================ CSI SEND ================");
    uart_log("Mode: TRANSMITTER");
    uart_log("wifi_channel: %d, send_frequency: %d, mac: " MACSTR,
             CONFIG_CANAL_DE_COMUNICACAO, CONFIG_FREQUENCIA_DE_ENVIO, MAC2STR(CONFIG_CSI_SEND_MAC));

    for (uint32_t count = 0;; ++count)
    {
        esp_err_t ret = esp_now_send(peer.peer_addr, (const uint8_t *)&count, sizeof(count));
        if (ret != ESP_OK)
        {
            uart_log("free_heap: %ld <%s> ESP-NOW send error", esp_get_free_heap_size(), esp_err_to_name(ret));
        }
        usleep(1000 * 1000 / CONFIG_FREQUENCIA_DE_ENVIO);
    }
}

//=========================================================================//
// Nome da função: void xRECEPCAO_CSI(void *arg)                           //
//                                                                         //
// Propósito: Task responsável por inicializar o modo receptor de CSI      //
//            (Channel State Information) e manter o sistema em execução.  //
//            A função ativa a captura de CSI via Wi-Fi e fornece um       //
//            indicativo visual (LED) de funcionamento contínuo.           //
//            O processamento dos dados CSI ocorre no callback registrado. //
//                                                                         //
// Entrada:                                                                //
//   arg -> Ponteiro genérico de parâmetros (não utilizado)                //
//                                                                         //
// Saída:                                                                  //
//   Nenhuma (void)                                                        //
//                                                                         //
// Observações:                                                            //
//   - A captura de CSI é realizada de forma assíncrona via callback       //
//     wifi_csi_rx_cb                                                      //
//   - O LED é utilizado como indicador de atividade do sistema            //
//   - O Wi-Fi deve estar previamente inicializado                         //
//   - A função não processa diretamente os dados de CSI                   //
//=========================================================================//
void xRECEPCAO_CSI(void *arg)
{
    wifi_csi_init();
    static bool led1 = false;

    uart_log("================ CSI RECEPTOR ================");
    uart_log("Mode: RECEPTOR");
    uart_log("Aguardando dados no canal %d para apresentar os parametrôs do CSI...", CONFIG_CANAL_DE_COMUNICACAO);

    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(150));
        led1 = !led1;
        gpio_set_level(LED_1_ESP32, led1);
    }
}

/////////////////////////////////////////////////////////////////////////////
// Inicio da função principal                                              //
/////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////
void app_main(void) /////////////////////////////////////////////////////////
{
    /////////////////////////////////////////////////////////////////////////////
    //                    Declaração de variáveis locais                       //
    /////////////////////////////////////////////////////////////////////////////

    // Inserir Aqui

    /////////////////////////////////////////////////////////////////////////////
    //                            Inicialização NVS                            //
    /////////////////////////////////////////////////////////////////////////////

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        nvs_flash_erase();
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /////////////////////////////////////////////////////////////////////////////
    //                   Configuracao Inicial dos PERIFERICOS                  //
    /////////////////////////////////////////////////////////////////////////////

    //=================================== UART ===============================//

    uart_config_t uart1_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE};
    uart_param_config(UART_LOG, &uart1_config);
    uart_set_pin(UART_LOG, TXD_UART1, RXD_UART1, RTS_UART, CTS_UART);
    uart_driver_install(UART_LOG, BUF_SIZE * 2, 0, 0, NULL, 0);

    //================================ LED ==================================//

    gpio_config_t io_conf;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = ((1ULL << LED_1_ESP32));
    io_conf.pull_down_en = 0;
    io_conf.pull_up_en = 0;
    gpio_config(&io_conf);

    //======================== Inicialização do WIFI =======================//

    esp_event_loop_create_default();
    esp_netif_init();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_wifi_set_bandwidth(ESP_IF_WIFI_STA, CONFIG_WIFI_LARGURA_DE_BANDA);
    esp_wifi_start();
    esp_wifi_config_espnow_rate(ESP_IF_WIFI_STA, CONFIG_ESP_NOW_RATE);
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_channel(CONFIG_CANAL_DE_COMUNICACAO, WIFI_SECOND_CHAN_BELOW);
    esp_wifi_set_mac(WIFI_IF_STA, CONFIG_CSI_SEND_MAC);

    /////////////////////////////////////////////////////////////////////////////
    //                       Criação da QUEUE's do RTOS                        //
    /////////////////////////////////////////////////////////////////////////////

    //  inserir aqui

    /////////////////////////////////////////////////////////////////////////////
    //                      Criação da Semáforos do RTOS                       //
    /////////////////////////////////////////////////////////////////////////////

    // inserir aqui

    /////////////////////////////////////////////////////////////////////////////
    //  Configurações iniciais do microcontrolador e criação das TASKs dp RTOS //
    /////////////////////////////////////////////////////////////////////////////

    ///////////////////////////////////////////////////////////////////////////////////////
    // Inicialização das task baseado no modo do dispositivo definido no topo do arquivo //
    ///////////////////////////////////////////////////////////////////////////////////////

#if defined(MODO_DE_RECEPCAO) && defined(MODO_DE_TRASMISSAO)
#error "Defina somente uma função para o dispositivo se é um receptor ou um transmissor no topo do arquivo";
#elif defined(MODO_DE_RECEPCAO)
    xTaskCreate(xRECEPCAO_CSI, "xRECEPCAO_CSI", 8192, NULL, 5, NULL);
#elif defined(MODO_DE_TRASMISSAO)
    xTaskCreate(xTRASNMISSAO_CSI, "csi_transmitter", 8192, NULL, 5, NULL);
#else
#error "Não está definido no topo do arquivo se é um transmissor ou um receptor MODO_DE_RECEPCAO ou MODO_DE_TRASMISSAO!"
#endif

    /////////////////////////////////////////////////////////////////////////////
    //    Suspensão de Tarefas que não serão utilizadas no inicio da aplicação //
    /////////////////////////////////////////////////////////////////////////////

    // inserir aqui

    /////////////////////////////////////////////////////////////////////////////
    //                    Habilita as interrupções do MCU                      //
    /////////////////////////////////////////////////////////////////////////////

    // inserir aqui

    /////////////////////////////////////////////////////////////////////////////
    //                 Inicialização das variáveis da MAIN                     //
    /////////////////////////////////////////////////////////////////////////////

    // inserir aqui

    /////////////////////////////////////////////////////////////////////////////
    //                            Loop principal                               //
    /////////////////////////////////////////////////////////////////////////////
} ///////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////
// Fim da função Principal ////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////
//                             FIM DO ARQUIVO                              //
/////////////////////////////////////////////////////////////////////////////
