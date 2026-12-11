#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_a2dp_api.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"

static const char *TAG = "WM8960_MIC_BT";

// ============================================================================
// PINAGEM (ESP32-WROVER-IE + WAVESHARE WM8960 AUDIO BOARD)
// ============================================================================
#define WM8960_I2C_ADDR         0x1A
#define PIN_I2C_SDA             GPIO_NUM_21  // WM8960 SDA   (Col 1, Fil 3)
#define PIN_I2C_SCL             GPIO_NUM_22  // WM8960 SCL   (Col 1, Fil 4)

#define PIN_I2S_BCLK            GPIO_NUM_27  // WM8960 CLK   (Col 1/2, Fil 5)
#define PIN_I2S_WS              GPIO_NUM_26  // WM8960 WS    (Col 1/2, Fil 6)
#define PIN_I2S_DOUT            GPIO_NUM_25  // WM8960 TXSDA (Col 2, Fil 7 - ESP32 -> DAC/Fones)
#define PIN_I2S_DIN             GPIO_NUM_35  // WM8960 RXSDA (Col 1, Fil 7 - Mic/ADC -> ESP32)

// 0x10 = cristal onboard de 24 MHz (divide por 2) | 0x00 = cristal de 12 MHz
#define WM8960_PLL_PRESCALE_BIT 0x10

// 1 = Microfone externo do conector P3 (LINPUT1 + MICBIAS)
// 0 = Microfone MEMS onboard da placa Waveshare (RINPUT1) - util p/ teste comparativo
#define USE_P3_EXTERNAL_MIC     1

// Ganho digital do retorno de voz no fone (1.0f = normal, 0.5f = metade)
#define MIC_MONITOR_GAIN        1.0f

#define BT_DEVICE_NAME          "ESP32-WM8960-TEST"
#define AUDIO_RINGBUF_SIZE      (64 * 1024)
#define AUDIO_PREBUFFER_BYTES   (8 * 1024)
#define I2S_FRAME_SAMPLES       256          // 256 frames estereo = 1024 bytes (~5.8 ms @ 44.1 kHz)

static i2c_master_dev_handle_t wm8960_dev = NULL;
static i2s_chan_handle_t i2s_tx_handle = NULL;
static i2s_chan_handle_t i2s_rx_handle = NULL;
static RingbufHandle_t audio_rb = NULL;

static volatile uint32_t target_sample_rate = 44100;
static uint32_t current_sample_rate = 44100;

// ============================================================================
// 1. DRIVER I2C DO WM8960 (REGISTRADORES DE 9 BITS)
// ============================================================================
static esp_err_t wm8960_write_reg(uint8_t reg, uint16_t val) {
    uint8_t data[2] = {
        (uint8_t)((reg << 1) | ((val >> 8) & 0x01)),
        (uint8_t)(val & 0xFF)
    };
    esp_err_t err = i2c_master_transmit(wm8960_dev, data, sizeof(data), pdMS_TO_TICKS(100));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha I2C no reg 0x%02X (val 0x%03X): %s", reg, val, esp_err_to_name(err));
    }
    return err;
}

static esp_err_t wm8960_config_pll(uint32_t sample_rate) {
    // 1. Soft Mute no DAC e desliga PLL antes de alterar divisores
    ESP_ERROR_CHECK(wm8960_write_reg(0x05, 0x008)); // DACMU=1, ADCHPD=0 (HPF ativo)
    ESP_ERROR_CHECK(wm8960_write_reg(0x04, 0x000)); // CLKSEL=0 (MCLK temporario)
    ESP_ERROR_CHECK(wm8960_write_reg(0x1A, 0x1E0)); // DAC L/R + LOUT1/ROUT1 ON, PLL_EN=0

    // 2. Programa razao fracionaria do PLL (Tabela 45 do datasheet WM8960)
    if (sample_rate == 48000) {
        // 24 MHz -> f1=12 MHz -> f2=98.304 MHz -> SYSCLK=12.288 MHz (48 kHz)
        ESP_ERROR_CHECK(wm8960_write_reg(0x34, 0x020 | WM8960_PLL_PRESCALE_BIT | 0x08));
        ESP_ERROR_CHECK(wm8960_write_reg(0x35, 0x031));
        ESP_ERROR_CHECK(wm8960_write_reg(0x36, 0x026));
        ESP_ERROR_CHECK(wm8960_write_reg(0x37, 0x0E8));
    } else {
        // 24 MHz -> f1=12 MHz -> f2=90.3168 MHz -> SYSCLK=11.2896 MHz (44.1 kHz)
        ESP_ERROR_CHECK(wm8960_write_reg(0x34, 0x020 | WM8960_PLL_PRESCALE_BIT | 0x07));
        ESP_ERROR_CHECK(wm8960_write_reg(0x35, 0x086));
        ESP_ERROR_CHECK(wm8960_write_reg(0x36, 0x0C2));
        ESP_ERROR_CHECK(wm8960_write_reg(0x37, 0x026));
    }

    // 3. Liga PLL e aguarda travamento
    ESP_ERROR_CHECK(wm8960_write_reg(0x1A, 0x1E1)); // PLL_EN=1
    vTaskDelay(pdMS_TO_TICKS(25));

    // 4. R4: ADCDIV=/1, DACDIV=/1, SYSCLKDIV=/2, CLKSEL=PLL
    ESP_ERROR_CHECK(wm8960_write_reg(0x04, 0x005));

    // 5. Remove Soft Mute do DAC e mantem filtro passa-alta do ADC ativo (ADCHPD=0)
    ESP_ERROR_CHECK(wm8960_write_reg(0x05, 0x000));

    ESP_LOGI(TAG, "PLL do WM8960 travado para %lu Hz (ADC + DAC).", (unsigned long)sample_rate);
    return ESP_OK;
}

static esp_err_t wm8960_init(void) {
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = WM8960_I2C_ADDR,
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &wm8960_dev));

    if (wm8960_write_reg(0x0F, 0x000) != ESP_OK) {
        ESP_LOGE(TAG, "WM8960 nao respondeu no I2C (0x1A). Verifique 3.3V, GND, SDA(21), SCL(22).");
        return ESP_FAIL;
    }
    vTaskDelay(pdMS_TO_TICKS(50));

#if USE_P3_EXTERNAL_MIC
    // R25 (0x19): VMID(50k) + VREF + AINL + ADCL + MICBIAS (P3 externo no canal L)
    ESP_ERROR_CHECK(wm8960_write_reg(0x19, 0x0EA));
    vTaskDelay(pdMS_TO_TICKS(100));

    // R47 (0x2F): LMIC=1 + LOMIX=1 + ROMIX=1 (mantem RMIC/onboard desligado)
    ESP_ERROR_CHECK(wm8960_write_reg(0x2F, 0x02C));

    // R48 (0x30): TSENSEN=1, MBSEL=0 (MICBIAS = 0.9 * AVDD ~ 2.97V p/ eletreto P3)
    ESP_ERROR_CHECK(wm8960_write_reg(0x30, 0x002));

    // R32 (0x20): LMN1=1 (LINPUT1 -> PGA), LMICBOOST=01 (+13 dB), LMIC2B=1 (PGA -> Boost)
    ESP_ERROR_CHECK(wm8960_write_reg(0x20, 0x118));
    // R33 (0x21): desconecta RINPUT1 (microfone onboard)
    ESP_ERROR_CHECK(wm8960_write_reg(0x21, 0x000));

    // R0 (0x00): Left PGA unmute, +15 dB (0x2B), IPVU=1 | R1: Right PGA mute
    ESP_ERROR_CHECK(wm8960_write_reg(0x00, 0x12B));
    ESP_ERROR_CHECK(wm8960_write_reg(0x01, 0x180));

    // R23 (0x17): TSDEN=1, VSEL=11 (3.3V), DATSEL=01 (duplica ADC L em L e R no I2S)
    ESP_ERROR_CHECK(wm8960_write_reg(0x17, 0x1C4));
#else
    // Configuracao alternativa: microfone MEMS onboard (RINPUT1)
    ESP_ERROR_CHECK(wm8960_write_reg(0x19, 0x0D4)); // VMID + VREF + AINR + ADCR
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(wm8960_write_reg(0x2F, 0x01C)); // RMIC + LOMIX + ROMIX
    ESP_ERROR_CHECK(wm8960_write_reg(0x20, 0x000));
    ESP_ERROR_CHECK(wm8960_write_reg(0x21, 0x118)); // RMN1 + +13dB + RMIC2B
    ESP_ERROR_CHECK(wm8960_write_reg(0x00, 0x180));
    ESP_ERROR_CHECK(wm8960_write_reg(0x01, 0x12B));
    ESP_ERROR_CHECK(wm8960_write_reg(0x17, 0x1C8)); // DATSEL=10 (duplica ADC R em L e R)
#endif

    // Volume digital do ADC em 0 dB (0xC3) com atualizacao simultanea
    ESP_ERROR_CHECK(wm8960_write_reg(0x15, 0x0C3));
    ESP_ERROR_CHECK(wm8960_write_reg(0x16, 0x1C3));

    // Garante bypass analogico desligado (todo o audio do mic passa pelo ESP32 via I2S)
    ESP_ERROR_CHECK(wm8960_write_reg(0x2B, 0x000));
    ESP_ERROR_CHECK(wm8960_write_reg(0x2C, 0x000));
    ESP_ERROR_CHECK(wm8960_write_reg(0x2D, 0x000));
    ESP_ERROR_CHECK(wm8960_write_reg(0x2E, 0x000));

    // R7 (0x07): I2S padrao, 16-bit, modo SLAVE (MS=0)
    ESP_ERROR_CHECK(wm8960_write_reg(0x07, 0x002));

    // R9 (0x09): ALRCGPIO=1 (ADC usa o mesmo pino WS/DACLRC), LOOPBACK=0
    ESP_ERROR_CHECK(wm8960_write_reg(0x09, 0x040));

    // Filtro DAC normal plano (DACSLOPE=0)
    ESP_ERROR_CHECK(wm8960_write_reg(0x06, 0x000));

    // Roteia DAC L -> Mixer L e DAC R -> Mixer R
    ESP_ERROR_CHECK(wm8960_write_reg(0x22, 0x100));
    ESP_ERROR_CHECK(wm8960_write_reg(0x25, 0x100));

    // Volume digital do DAC em 0 dB
    ESP_ERROR_CHECK(wm8960_write_reg(0x0A, 0x0FF));
    ESP_ERROR_CHECK(wm8960_write_reg(0x0B, 0x1FF));

    // Configura PLL para 44.1 kHz e habilita DAC + LOUT1/ROUT1
    ESP_ERROR_CHECK(wm8960_config_pll(44100));

    // Saida de fones P3 (LOUT1/ROUT1) em -4 dB (0x75). Suba ate 0x79 (0 dB) se desejar mais volume
    ESP_ERROR_CHECK(wm8960_write_reg(0x02, 0x075));
    ESP_ERROR_CHECK(wm8960_write_reg(0x03, 0x175));

    ESP_LOGI(TAG, "WM8960 inicializado em Full-Duplex (Mic %s + Fones P3).",
             USE_P3_EXTERNAL_MIC ? "P3 Externo LINPUT1" : "MEMS Onboard RINPUT1");
    return ESP_OK;
}

// ============================================================================
// 2. BARRAMENTO I2S0 FULL-DUPLEX (ESP32 MASTER COM APLL)
// ============================================================================
static void i2s_init(uint32_t sample_rate) {
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 8;
    chan_cfg.dma_frame_num = I2S_FRAME_SAMPLES;
    chan_cfg.auto_clear = true;

    // Cria TX e RX no mesmo periférico I2S0 (Full-Duplex)
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &i2s_tx_handle, &i2s_rx_handle));

    i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate);
    clk_cfg.clk_src = I2S_CLK_SRC_APLL;

    i2s_std_config_t std_cfg = {
        .clk_cfg = clk_cfg,
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO
        ),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = PIN_I2S_BCLK,
            .ws   = PIN_I2S_WS,
            .dout = PIN_I2S_DOUT,
            .din  = PIN_I2S_DIN,
            .invert_flags = { false, false, false },
        },
    };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(i2s_tx_handle, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(i2s_rx_handle, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(i2s_tx_handle));
    ESP_ERROR_CHECK(i2s_channel_enable(i2s_rx_handle));

    current_sample_rate = sample_rate;
    ESP_LOGI(TAG, "I2S0 Full-Duplex ativo em %lu Hz (DOUT=25, DIN=35).", (unsigned long)sample_rate);
}

static void i2s_apply_sample_rate(uint32_t sample_rate) {
    i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate);
    clk_cfg.clk_src = I2S_CLK_SRC_APLL;

    ESP_ERROR_CHECK(i2s_channel_disable(i2s_tx_handle));
    ESP_ERROR_CHECK(i2s_channel_disable(i2s_rx_handle));
    ESP_ERROR_CHECK(wm8960_config_pll(sample_rate));
    ESP_ERROR_CHECK(i2s_channel_reconfig_std_clock(i2s_tx_handle, &clk_cfg));
    ESP_ERROR_CHECK(i2s_channel_reconfig_std_clock(i2s_rx_handle, &clk_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(i2s_tx_handle));
    ESP_ERROR_CHECK(i2s_channel_enable(i2s_rx_handle));

    current_sample_rate = sample_rate;
    ESP_LOGI(TAG, "I2S Full-Duplex + PLL ajustados para %lu Hz.", (unsigned long)sample_rate);
}

static void play_test_beep(void) {
    ESP_LOGI(TAG, "Tocando bipe de teste 440 Hz no P3...");
    int16_t buf[I2S_FRAME_SAMPLES * 2];
    const float sr = 44100.0f;
    const float freq = 440.0f;
    size_t written = 0;

    for (int block = 0; block < 60; block++) {
        for (int i = 0; i < I2S_FRAME_SAMPLES; i++) {
            int n = block * I2S_FRAME_SAMPLES + i;
            int16_t sample = (int16_t)(3000.0f * sinf(2.0f * (float)M_PI * freq * n / sr));
            buf[2 * i]     = sample;
            buf[2 * i + 1] = sample;
        }
        i2s_channel_write(i2s_tx_handle, buf, sizeof(buf), &written, portMAX_DELAY);
    }
    ESP_LOGI(TAG, "Bipe finalizado. Fale no microfone P3 para ouvir o retorno no fone.");
}

// Leitura nao-bloqueante do RingBuffer lidando com wrap-around
static size_t ringbuf_pull_nonblock(RingbufHandle_t rb, uint8_t *dst, size_t max_bytes) {
    size_t total = 0;
    while (total < max_bytes) {
        size_t chunk_len = 0;
        uint8_t *chunk = (uint8_t *)xRingbufferReceiveUpTo(rb, &chunk_len, 0, max_bytes - total);
        if (chunk == NULL || chunk_len == 0) {
            break;
        }
        memcpy(dst + total, chunk, chunk_len);
        vRingbufferReturnItem(rb, (void *)chunk);
        total += chunk_len;
    }
    return total;
}

// Task Full-Duplex no Core 1: le Mic P3 via I2S RX, mixa com BT A2DP e envia ao fone (I2S TX)
static void i2s_audio_task(void *arg) {
    static int16_t mic_buf[I2S_FRAME_SAMPLES * 2];
    static int16_t bt_buf[I2S_FRAME_SAMPLES * 2];
    static int16_t mix_buf[I2S_FRAME_SAMPLES * 2];

    bool bt_prebuffering = true;
    int bt_empty_frames = 0;
    uint32_t frame_cnt = 0;
    int16_t mic_peak_window = 0;

    while (1) {
        uint32_t desired_sr = target_sample_rate;
        if (desired_sr != current_sample_rate) {
            i2s_apply_sample_rate(desired_sr);
            bt_prebuffering = true;
        }

        // 1. Captura bloco do microfone P3 via I2S RX (dita o ritmo em tempo real)
        size_t bytes_read = 0;
        esp_err_t err = i2s_channel_read(i2s_rx_handle, mic_buf, sizeof(mic_buf),
                                         &bytes_read, pdMS_TO_TICKS(100));
        if (err != ESP_OK || bytes_read == 0) {
            continue;
        }

        // 2. Puxa o mesmo numero de bytes do Bluetooth A2DP (se houver musica tocando)
        memset(bt_buf, 0, bytes_read);
        if (bt_prebuffering) {
            size_t buffered = AUDIO_RINGBUF_SIZE - xRingbufferGetCurFreeSize(audio_rb);
            if (buffered >= AUDIO_PREBUFFER_BYTES) {
                bt_prebuffering = false;
                bt_empty_frames = 0;
            }
        }
        if (!bt_prebuffering) {
            size_t bt_got = ringbuf_pull_nonblock(audio_rb, (uint8_t *)bt_buf, bytes_read);
            if (bt_got == 0) {
                if (++bt_empty_frames > 15) {
                    bt_prebuffering = true;
                }
            } else {
                bt_empty_frames = 0;
            }
        }

        // 3. Mixagem digital com saturacao (clamping) 16-bit + medicao de pico do mic
        size_t num_samples = bytes_read / sizeof(int16_t);
        for (size_t i = 0; i < num_samples; i++) {
            int16_t m = mic_buf[i];
            int16_t abs_m = (m == INT16_MIN) ? INT16_MAX : (m < 0 ? -m : m);
            if (abs_m > mic_peak_window) {
                mic_peak_window = abs_m;
            }

            int32_t mixed = (int32_t)(m * MIC_MONITOR_GAIN) + (int32_t)bt_buf[i];
            if (mixed > INT16_MAX) mixed = INT16_MAX;
            if (mixed < INT16_MIN) mixed = INT16_MIN;
            mix_buf[i] = (int16_t)mixed;
        }

        // 4. Envia o audio mixado (Mic + BT) para os fones P3 via I2S TX
        size_t bytes_written = 0;
        i2s_channel_write(i2s_tx_handle, mix_buf, bytes_read, &bytes_written, portMAX_DELAY);

        // Log periodico (~1x por segundo) para validar a captura do microfone no monitor serial
        if ((++frame_cnt % 172) == 0) {
            ESP_LOGI(TAG, "MIC P3 peak=%d / 32767 (BT %s)",
                     mic_peak_window, bt_prebuffering ? "idle" : "tocando");
            mic_peak_window = 0;
        }
    }
}

// ============================================================================
// 3. BLUETOOTH CLASSIC A2DP SINK (CORE 0)
// ============================================================================
static void bt_a2d_data_cb(const uint8_t *data, uint32_t len) {
    static uint32_t drop_cnt = 0;
    if (audio_rb && len > 0) {
        if (xRingbufferSend(audio_rb, (void *)data, len, 0) != pdTRUE) {
            if ((++drop_cnt % 20) == 1) {
                ESP_LOGW(TAG, "RingBuffer cheio! Pacotes descartados: %lu", (unsigned long)drop_cnt);
            }
        }
    }
}

static void bt_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param) {
    switch (event) {
        case ESP_A2D_CONNECTION_STATE_EVT:
            ESP_LOGI(TAG, "A2DP conexao: %d", param->conn_stat.state);
            break;

        case ESP_A2D_AUDIO_STATE_EVT:
            ESP_LOGI(TAG, "A2DP audio: %s",
                     param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED ? "TOCANDO" : "PAUSADO");
            break;

        case ESP_A2D_AUDIO_CFG_EVT:
            if (param->audio_cfg.mcc.type == ESP_A2D_MCT_SBC) {
                const uint8_t *sbc_cie = (const uint8_t *)&param->audio_cfg.mcc.cie;
                uint8_t oct0 = sbc_cie[0];
                uint32_t sr = 44100;
                if (oct0 & 0x10) sr = 48000;
                else if (oct0 & 0x20) sr = 44100;
                else if (oct0 & 0x40) sr = 32000;
                else if (oct0 & 0x80) sr = 16000;
                target_sample_rate = sr;
                ESP_LOGI(TAG, "A2DP negociou %lu Hz.", (unsigned long)sr);
            }
            break;

        default:
            break;
    }
}

static void bt_a2dp_init(void) {
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));

    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_bt_gap_set_device_name(BT_DEVICE_NAME));
    ESP_ERROR_CHECK(esp_a2d_register_callback(bt_a2d_cb));
    ESP_ERROR_CHECK(esp_a2d_sink_register_data_callback(bt_a2d_data_cb));
    ESP_ERROR_CHECK(esp_a2d_sink_init());

    ESP_ERROR_CHECK(esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE));
    ESP_LOGI(TAG, "Bluetooth pronto! Pareie o celular com '%s'.", BT_DEVICE_NAME);
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    audio_rb = xRingbufferCreate(AUDIO_RINGBUF_SIZE, RINGBUF_TYPE_BYTEBUF);
    configASSERT(audio_rb != NULL);

    vTaskDelay(pdMS_TO_TICKS(150));

    if (wm8960_init() != ESP_OK) {
        return;
    }

    i2s_init(44100);
    vTaskDelay(pdMS_TO_TICKS(20));

    play_test_beep();

    xTaskCreatePinnedToCore(i2s_audio_task, "i2s_audio_task", 4096, NULL, 12, NULL, 1);
    bt_a2dp_init();
}