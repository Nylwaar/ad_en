#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <sys/param.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "freertos/semphr.h"
#include "esp_adc/adc_continuous.h"
#include "argtable3/argtable3.h"
#include "hal/adc_types.h"
#include "esp_console.h"
#include "nvs.h"
#include "ad.h"
#include "util.h"
#include "nvs_flash.h"

#define LOG_LEVEL_LOCAL ESP_LOG_INFO
#define ADC_UNIT ADC_UNIT_1


#define CHANNEL_CNT CONFIG_ADC_CHANNEL_NUM

#define PUMP_GPIO GPIO_NUM_22

#define ADC_CONV_MODE ADC_CONV_SINGLE_UNIT_1
#define ADC_ATTEN ADC_ATTEN_DB_12
#define ADC_BIT_WIDTH SOC_ADC_DIGI_MAX_BITWIDTH
#define ADC_MAX (1 << ADC_BIT_WIDTH)
#define ADC_OUTPUT_TYPE ADC_DIGI_OUTPUT_FORMAT_TYPE2
#define READ_BUFFER_SIZE (1024)
#define SAMPLE_FREQ_HZ (20000)
#define HYST_VALUE (30)
#define AVG_QUEUE_SIZE (10)
#define NVS_FILE_NAME "ad_params"
#define NVS_KEY_d0 "d0_%d"
#define NVS_KEY_d1 "d1_%d"
#define NVS_KEY_t0 "t0_%d"
#define NVS_KEY_t1 "t1_%d"

#define minuteur (60) // 1 minute

#define N_MIN_MS        (1*minuteur*1000)
#define K_MIN_MS        (2*minuteur*1000)

#define DELTA_TEMP      5 // écart max pour la pomp


typedef struct {
    uint32_t min;
    uint32_t max;
    uint32_t hysteresis;
} r_hyst_t;

typedef struct {
    uint8_t ptr;
    uint32_t values[AVG_QUEUE_SIZE];
} r_avg_t;

typedef struct {
    uint32_t d0;
    uint32_t d1;
    float t0;
    float t1;
    float tg_alpha;
    bool valid;
} interpolation_t;

static adc_channel_t channel[6] = {
    ADC_CHANNEL_6,
    ADC_CHANNEL_7,
    ADC_CHANNEL_1, 
    ADC_CHANNEL_2, 
    ADC_CHANNEL_3, 
    ADC_CHANNEL_4  
};
static const char *TAG = "AD";
static TaskHandle_t tsk_handle;
static adc_continuous_handle_t handle = NULL;

static struct {
    uint32_t conversion;
    uint32_t timeout;
    uint32_t read_errors;
    uint32_t channel_error;
} errors;

static uint8_t result[READ_BUFFER_SIZE];

static r_hyst_t r_hyst[CHANNEL_CNT];
static r_avg_t r_avg[CHANNEL_CNT];
static uint32_t normalized[CHANNEL_CNT];
static uint32_t raw[CHANNEL_CNT];
static interpolation_t interpolation[CHANNEL_CNT];

static SemaphoreHandle_t sem_norm;
static r_avg_t avg_tf;
static r_avg_t avg_tb;

static void register_cmd();

static inline bool chk_chn(uint8_t chn) {
    if (chn < CHANNEL_CNT) {
        return true;
    }
    ESP_LOGW(TAG, "wrong channel number :%d", chn);
    return false;
}

static int get_chn(uint32_t chan) {
    for (int i = 0; i < CHANNEL_CNT; i++) {
        if ((channel[i] & 0x7) == chan) {
            return i;
        }
    }
    return -1; // Not found
}

static bool IRAM_ATTR s_conv_done_cb(adc_continuous_handle_t handle, const adc_continuous_evt_data_t *edata, void *user_data) {
    BaseType_t mustYield = pdFALSE;
    vTaskNotifyGiveFromISR(tsk_handle, &mustYield);
    return (mustYield == pdTRUE);
}

static void continuous_adc_init(adc_channel_t *channel, uint8_t channel_num, adc_continuous_handle_t *out_handle) {
    adc_continuous_handle_t handle = NULL;
    adc_continuous_handle_cfg_t adc_config = {
        .max_store_buf_size = READ_BUFFER_SIZE * 4,
        .conv_frame_size = READ_BUFFER_SIZE,
    };

    ESP_ERROR_CHECK(adc_continuous_new_handle(&adc_config, &handle));

    adc_continuous_config_t dig_cfg = {
        .sample_freq_hz = SAMPLE_FREQ_HZ,
        .conv_mode = ADC_CONV_MODE,
        .format = ADC_OUTPUT_TYPE,
    };

    adc_digi_pattern_config_t adc_pattern[SOC_ADC_PATT_LEN_MAX] = {0};
    dig_cfg.pattern_num = channel_num;

    for (int i = 0; i < channel_num; i++) {
        adc_pattern[i].atten = ADC_ATTEN;
        adc_pattern[i].channel = channel[i] & 0x7;
        adc_pattern[i].unit = ADC_UNIT;
        adc_pattern[i].bit_width = ADC_BIT_WIDTH;
        ESP_LOGI(TAG, "adc_pattern[%d].atten: %" PRIx8, i, adc_pattern[i].atten);
        ESP_LOGI(TAG, "adc_pattern[%d].channel: %" PRIx8, i, adc_pattern[i].channel);
        ESP_LOGI(TAG, "adc_pattern[%d].unit: %" PRIx8, i, adc_pattern[i].unit);
    }

    dig_cfg.adc_pattern = adc_pattern;
    ESP_ERROR_CHECK(adc_continuous_config(handle, &dig_cfg));

    sem_norm = xSemaphoreCreateBinary();
    xSemaphoreGive(sem_norm);

    *out_handle = handle;
}

static uint32_t running_hyst(uint32_t input, uint8_t chn) {
    // ESP_LOGD(TAG, "Enter running_hyst, input:%" PRId32, input);

    if (input >= r_hyst[chn].min && input <= r_hyst[chn].max) {
        return r_hyst[chn].min + (r_hyst[chn].max - r_hyst[chn].min) / 2;
    }

    if (input > r_hyst[chn].max) {
        r_hyst[chn].max = MIN(input + r_hyst[chn].hysteresis, ADC_MAX);
        r_hyst[chn].min = r_hyst[chn].max - r_hyst[chn].hysteresis;
        return input;
    }

    if (input < r_hyst[chn].min) {
        r_hyst[chn].max = MAX(input + r_hyst[chn].hysteresis, 0);
        r_hyst[chn].min = r_hyst[chn].max - r_hyst[chn].hysteresis;
        return input;
    }

    return input;
}

static uint32_t running_avg(uint32_t v, uint8_t chn) {
    // ESP_LOGD(TAG, "Enter running_avg, input:%" PRId32, v);
    r_avg[chn].values[r_avg[chn].ptr] = v;
    r_avg[chn].ptr = (r_avg[chn].ptr + 1) % AVG_QUEUE_SIZE;

    uint64_t sum = 0;
    for (int i = 0; i < AVG_QUEUE_SIZE; ++i) sum += r_avg[chn].values[i];

    return sum / AVG_QUEUE_SIZE;
}

static void tsk_ad(void *p) {
    ESP_LOGD(TAG, "Enter A/D task");
    ESP_ERROR_CHECK(adc_continuous_start(handle));

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        esp_err_t ret;
        uint32_t ret_num;

        ret = adc_continuous_read(handle, result, READ_BUFFER_SIZE, &ret_num, 0);

        if (ret == ESP_OK) {
            ++errors.conversion;
            for (int i = 0; i < ret_num; i += sizeof(adc_digi_output_data_t)) {
                adc_digi_output_data_t *p = (adc_digi_output_data_t *)&result[i];
                uint32_t chan_num = p->type2.channel;
                
                int idx = get_chn(chan_num);
                if (idx >= 0) {
                    raw[idx] = p->type2.data;
                    if (xSemaphoreTake(sem_norm, 0) == pdTRUE) {
                        normalized[idx] = running_avg(running_hyst(raw[idx], idx), idx);
                        xSemaphoreGive(sem_norm);
                    }
                } else {
                    if (chan_num >= SOC_ADC_CHANNEL_NUM(ADC_UNIT)) {
                        ++errors.channel_error;
                    }
                }
            }
        } else {
            if (ret == ESP_ERR_TIMEOUT) {
                 ++errors.timeout;
                 continue;
            }
            ++errors.read_errors;
        }
    }
}

BaseType_t ad_get_normalized(uint8_t chn, uint32_t *v, TickType_t wait) {
    if (!v) return pdFAIL;
    if (!chk_chn(chn)) return pdFAIL;
    if (xSemaphoreTake(sem_norm, wait) != pdTRUE) return pdFALSE;

    *v = normalized[chn];
    xSemaphoreGive(sem_norm);
    return pdTRUE;
}

static void set_default_interpolation(uint8_t chn) {
    if (!chk_chn(chn)) return;

    interpolation[chn].d0 = 0;
    interpolation[chn].d1 = ADC_MAX;
    interpolation[chn].t0 = CONFIG_T0_MIN;
    interpolation[chn].t1 = CONFIG_T1_MAX;
    interpolation[chn].tg_alpha = (interpolation[chn].t1 - interpolation[chn].t0) /
                                  (interpolation[chn].d1 - interpolation[chn].d0);
    interpolation[chn].valid = true;
}

static inline nvs_handle_t open_nvs(nvs_open_mode_t mode) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_FILE_NAME, mode, &handle);
    if (err == ESP_OK) return handle;
    ESP_LOGE(TAG, "Cannot open NVS: %s", NVS_FILE_NAME);
    return 0;
}

static bool nvs_read(uint8_t chn) {
    if (!chk_chn(chn)) return false;

    nvs_handle_t handle = open_nvs(NVS_READONLY);

    bool rv = false;

     if (handle == 0) return false;

    char buffer[16];
    uint32_t temp;
    
    snprintf(buffer, sizeof(buffer), NVS_KEY_d0, chn);
    if (nvs_get_u32(handle, buffer, &interpolation[chn].d0) != ESP_OK) goto exit;

    snprintf(buffer, sizeof(buffer), NVS_KEY_d1, chn);
    if (nvs_get_u32(handle, buffer, &interpolation[chn].d1) != ESP_OK) goto exit;

    snprintf(buffer, sizeof(buffer), NVS_KEY_t0, chn);
    if (nvs_get_u32(handle, buffer, &temp) != ESP_OK) goto exit;
    memcpy(&interpolation[chn].t0, &temp, sizeof(float));
    interpolation[chn].t0 = temp / 100.0f;

    snprintf(buffer, sizeof(buffer), NVS_KEY_t1, chn);
    if (nvs_get_u32(handle, buffer, &temp) != ESP_OK) goto exit;
    memcpy(&interpolation[chn].t1, &temp, sizeof(float));
    interpolation[chn].t1 = temp / 100.0f;

    rv = true;

exit:
    nvs_close(handle);
    return rv;
}

BaseType_t ad_init() {

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    esp_log_level_set(TAG, LOG_LEVEL_LOCAL);
    register_cmd();
    
    for(int i=0; i < CHANNEL_CNT; i++) {
        r_hyst[i].min = 0;
        r_hyst[i].max = HYST_VALUE;
        r_hyst[i].hysteresis = HYST_VALUE;
        r_avg[i].ptr = 0;
        for(int k=0; k<AVG_QUEUE_SIZE; k++) r_avg[i].values[k] = 0;

        if(!nvs_read(i)) {
            set_default_interpolation(i);
        }
    }

    continuous_adc_init(channel, CHANNEL_CNT, &handle);
    configASSERT(handle);

    adc_continuous_evt_cbs_t cbs = {
        .on_conv_done = s_conv_done_cb,
    };

    ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(handle, &cbs, NULL));

    return xTaskCreate(tsk_ad, "ad", 4096, NULL, uxTaskPriorityGet(NULL), &tsk_handle);
}

BaseType_t ad_deinit() {
    return pdTRUE;
}

#define CMD "ad"

static struct {
    struct arg_lit *help;
    struct arg_int *chn;
    struct arg_dbl *t0;
    struct arg_dbl *t1;
    struct arg_lit *def;
    struct arg_end *end;
} args;

static void print_help() {
    arg_print_syntax(stdout, (void *)&args, "\n");
    arg_print_glossary(stdout, (void *)&args, "%-25s \n");
}

static inline void pr_errors() {
    printf("--- Errors ---\n\tconversions:%" PRIu32 ", timeouts:%" PRIu32 ", read errors:%" PRIu32 ", chan errors:%" PRIu32 "\n",
           errors.conversion, errors.timeout, errors.read_errors, errors.channel_error);
}

static inline void pr_hysteresis(uint8_t i) {
    printf("[%d]--- Running hysteresis ---\n\tmin:%" PRIu32 ", max:%" PRIu32 ", hysteresis:%" PRIu32 "\n",
           i,r_hyst[i].min, r_hyst[i].max, r_hyst[i].hysteresis);
}

static inline void pr_average(uint8_t i) {
    printf("[%d]--- running average ---\n\tstack ptr:%" PRIu8 ", values:", i, r_avg[i].ptr);
    // printf("%d: %" PRIu32, i, r_avg[i].values); // Format logic was incorrect in original, simplifying to just ptr for fix
    printf("\n");
}

static inline void pr_current(uint8_t i) {
    printf("[%d]--- current ---\n\traw:%" PRIu32 ", normalized:%" PRIu32 "\n",i, raw[i], normalized[i]);
}

static inline void pr_interpolation(uint8_t i) {
    printf("[%d]--- interpolation --- \n\td0:%" PRId32 ", t0:%f, d1:%" PRId32 ", t1:%f; tg alpha:%f, valid:%s\n",
           i,
           interpolation[i].d0, interpolation[i].t0, interpolation[i].d1, interpolation[i].t1,
           interpolation[i].tg_alpha, interpolation[i].valid ? "true" : "false");
}

static void print_status(int specific_chn) {
    pr_errors();
    if (specific_chn >= 0 && specific_chn < CHANNEL_CNT) {
        // Print specific
        printf("--- Channel %d Status ---\n", specific_chn);
        pr_hysteresis(specific_chn);
        pr_average(specific_chn);
        pr_current(specific_chn);
        pr_interpolation(specific_chn);
    } else {
        // Print All
        for(int i=0; i<CHANNEL_CNT; i++) {
            printf("--- Channel %d ---\n", i);
            pr_current(i);
        }
    }
}

static int ad_cmd(int argc, char **argv) {
    
    int errs = arg_parse(argc, argv, (void *)&args);
    if (errs || args.help->count > 0) {
        print_help();
        return 0;
    }

    int target_chn = 0; 
    bool specific = false;
    if (args.chn->count > 0) {
        target_chn = args.chn->ival[0];
        if (!chk_chn(target_chn)) {
            printf("Invalid channel index. Max is %d\n", CHANNEL_CNT-1);
            return 1;
        }
        specific = true;
    }

    if (args.def->count > 0) {
        if (!specific) {
            printf("Please specify a channel with -c to reset defaults.\n");
            return 1;
        }
        set_default_interpolation(target_chn);
        printf("channel %" PRIu8 " set with default values \n", target_chn);
    }
    if (args.t0->count > 0) {
        if (!specific) {
            printf("Please specify a channel with -c to calibrate.\n");
            return 1;
        }

   
        float v = args.t0->dval[0];
        if (v < CONFIG_T0_MIN || v > CONFIG_T0_MAX) {
            printf("t0 must be between %d and %d\n", CONFIG_T0_MIN, CONFIG_T0_MAX);
            return 0;
        }
        interpolation[target_chn].t0 = v;
        interpolation[target_chn].d0 = normalized[target_chn];
        interpolation[target_chn].valid = false;
        printf("t0 changed to %f \n", v);
        print_status(target_chn);
        return 0;
    }

    if (args.t1->count > 0) {
        if (!specific) {
            printf("Please specify a channel with -c to calibrate.\n");
            return 1;
        }
        float v = args.t1->dval[0];
        interpolation[target_chn].t1 = v;
        interpolation[target_chn].d1 = normalized[target_chn];
        interpolation[target_chn].valid = false;
        printf("t1 changed to %f \n", v);
        print_status(target_chn);
        return 0;
    }

    print_status(specific ? target_chn : -1);
    return 0;
}

static void register_cmd() {
    args.help = arg_litn("hH", "help", 0, 1, "A/D commands");
    args.chn  = arg_intn("c", "channel", "<n>", 0, 1, "Channel index (0 to Max)");
    args.t0 = arg_dbln("0", "t0","<dbl>", 0, 1,  "Analog value of t0");
    args.t1 = arg_dbln("1", "t1","<dbl>", 0, 1, "Analog value of t1");
    args.def = arg_litn("dD", "default", 0, 1, "set default interpolation");
    args.end = arg_end(0);

    esp_console_cmd_t cmd = {
        .command = CMD,
        .argtable = &args,
        .func = ad_cmd,
        .help = "A/D commands",
    };

    esp_console_cmd_register(&cmd);
}