#include <stdio.h>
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

static const char *TAG = "WM8960_BT_TEST";

// ============================================================================
// PINAGEM (ESP32-WROVER-IE + WAVESHARE WM8960 AUDIO BOARD)
// ============================================================================
#define WM8960_I2C_ADDR         0x1A
#define PIN_I2C_SDA             GPIO_NUM_21  // WM8960 SDA   (Col 1, Fil 3)
#define PIN_I2C_SCL             GPIO_NUM_22  // WM8960 SCL   (Col 1, Fil 4)

#define PIN_I2S_BCLK            GPIO_NUM_27  // WM8960 CLK   (Col 1/2, Fil 5)
#define PIN_I2S_WS              GPIO_NUM_26  // WM8960 WS    (Col 1/2, Fil 6)
#define PIN_I2S_DOUT            GPIO_NUM_25  // WM8960 TXSDA (Col 2, Fil 7 - ESP32 -> DACDAT)

// 0x10 = cristal onboard de 24 MHz (divide por 2) | 0x00 = cristal de 12 MHz
#define WM8960_PLL_PRESCALE_BIT 0x10

#define BT_DEVICE_NAME          "ESP32-WM8960-TEST"
#define AUDIO_RINGBUF_SIZE      (64 * 1024)
#define AUDIO_PREBUFFER_BYTES   (8 * 1024)   // ~45 ms a 44.1 kHz 16-bit estereo

static i2c_master_dev_handle_t wm8960_dev = NULL;
static i2s_chan_handle_t i2s_tx_handle = NULL;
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
    ESP_ERROR_CHECK(wm8960_write_reg(0x05, 0x008)); // DACMU=1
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

    // 4. Seleciona PLL com SYSCLKDIV=/2 (R4: ADCDIV=/1, DACDIV=/1, SYSCLKDIV=/2, CLKSEL=PLL)
    ESP_ERROR_CHECK(wm8960_write_reg(0x04, 0x005));

    // 5. Remove Soft Mute do DAC (0 dB, sem de-emphasis)
    ESP_ERROR_CHECK(wm8960_write_reg(0x05, 0x000));

    ESP_LOGI(TAG, "PLL do WM8960 travado para %lu Hz.", (unsigned long)sample_rate);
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

    // VMID (2x50k) + VREF
    ESP_ERROR_CHECK(wm8960_write_reg(0x19, 0x0C0));
    vTaskDelay(pdMS_TO_TICKS(100));

    // Output Mixers L/R (LOMIX / ROMIX)
    ESP_ERROR_CHECK(wm8960_write_reg(0x2F, 0x00C));

    // Interface I2S padrao, 16-bit, modo SLAVE (MS=0 -> 0x002)
    ESP_ERROR_CHECK(wm8960_write_reg(0x07, 0x002));

    // Filtro DAC normal plano (DACSLOPE=0) com soft-unmute rapido
    ESP_ERROR_CHECK(wm8960_write_reg(0x06, 0x000));

    // Roteia exclusivamente DAC L -> Mixer L e DAC R -> Mixer R
    ESP_ERROR_CHECK(wm8960_write_reg(0x22, 0x100));
    ESP_ERROR_CHECK(wm8960_write_reg(0x25, 0x100));

    // Volume digital do DAC em 0 dB (atualizacao simultanea L+R)
    ESP_ERROR_CHECK(wm8960_write_reg(0x0A, 0x0FF));
    ESP_ERROR_CHECK(wm8960_write_reg(0x0B, 0x1FF));

    // Configura PLL para 44.1 kHz e habilita DAC + LOUT1/ROUT1
    ESP_ERROR_CHECK(wm8960_config_pll(44100));

    // Saida P3 (LOUT1/ROUT1) em 0 dB (0x79 = 1.0 Vrms, SNR maximo para entrada AUX)
    // Atualizacao simultanea: L no latch (0x079), R dispara update de ambos (0x179)
    ESP_ERROR_CHECK(wm8960_write_reg(0x02, 0x079));
    ESP_ERROR_CHECK(wm8960_write_reg(0x03, 0x179));

    ESP_LOGI(TAG, "WM8960 inicializado (I2S Slave + PLL 24MHz + Line-Out 0 dB).");
    return ESP_OK;
}

// ============================================================================
// 2. BARRAMENTO I2S0 (ESP32 MASTER COM APLL) + BIPE DE TESTE
// ============================================================================
static void i2s_init(uint32_t sample_rate) {
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 12;
    chan_cfg.dma_frame_num = 256;
    chan_cfg.auto_clear = true;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &i2s_tx_handle, NULL));

    i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate);
    clk_cfg.clk_src = I2S_CLK_SRC_APLL;

    i2s_std_config_t std_cfg = {
        .clk_cfg = clk_cfg,
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO
        ),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED, // Oscilador onboard fornece MCLK ao WM8960
            .bclk = PIN_I2S_BCLK,
            .ws   = PIN_I2S_WS,
            .dout = PIN_I2S_DOUT,
            .din  = I2S_GPIO_UNUSED,
            .invert_flags = { false, false, false },
        },
    };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(i2s_tx_handle, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(i2s_tx_handle));
    current_sample_rate = sample_rate;
}

static void i2s_apply_sample_rate(uint32_t sample_rate) {
    i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate);
    clk_cfg.clk_src = I2S_CLK_SRC_APLL;

    ESP_ERROR_CHECK(i2s_channel_disable(i2s_tx_handle));
    ESP_ERROR_CHECK(wm8960_config_pll(sample_rate));
    ESP_ERROR_CHECK(i2s_channel_reconfig_std_clock(i2s_tx_handle, &clk_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(i2s_tx_handle));

    current_sample_rate = sample_rate;
    ESP_LOGI(TAG, "I2S Master (APLL) + WM8960 PLL ajustados para %lu Hz.", (unsigned long)sample_rate);
}

static void play_test_beep(void) {
    ESP_LOGI(TAG, "Tocando bipe de teste 440 Hz no P3...");
    int16_t buf[256 * 2];
    const float sr = 44100.0f;
    const float freq = 440.0f;
    size_t written = 0;

    for (int block = 0; block < 80; block++) {
        for (int i = 0; i < 256; i++) {
            int n = block * 256 + i;
            int16_t sample = (int16_t)(4000.0f * sinf(2.0f * (float)M_PI * freq * n / sr));
            buf[2 * i]     = sample;
            buf[2 * i + 1] = sample;
        }
        i2s_channel_write(i2s_tx_handle, buf, sizeof(buf), &written, portMAX_DELAY);
    }
    ESP_LOGI(TAG, "Bipe finalizado.");
}

static void i2s_audio_task(void *arg) {
    size_t item_size = 0;
    size_t bytes_written = 0;
    bool prebuffering = true;

    while (1) {
        uint32_t desired_sr = target_sample_rate;
        if (desired_sr != current_sample_rate) {
            i2s_apply_sample_rate(desired_sr);
            prebuffering = true;
        }

        if (prebuffering) {
            size_t buffered = AUDIO_RINGBUF_SIZE - xRingbufferGetCurFreeSize(audio_rb);
            if (buffered < AUDIO_PREBUFFER_BYTES) {
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            prebuffering = false;
        }

        uint8_t *pcm_data = (uint8_t *)xRingbufferReceiveUpTo(
            audio_rb, &item_size, pdMS_TO_TICKS(50), 2048
        );
        if (pcm_data != NULL) {
            i2s_channel_write(i2s_tx_handle, pcm_data, item_size, &bytes_written, portMAX_DELAY);
            vRingbufferReturnItem(audio_rb, (void *)pcm_data);
        } else {
            prebuffering = true;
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