#include "esp_idf_version.h"
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include <math.h>
#else
#include "driver/adc.h"
#endif
#include "epd_board.h"
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
#include "esp_adc_cal.h"
#endif
#include "esp_log.h"
#include "epd_board_common.h"

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
static const adc_channel_t channel = ADC_CHANNEL_7;
static adc_cali_handle_t adc_chars;
static adc_oneshot_unit_handle_t temperature_adc;
#else
static const adc1_channel_t channel = ADC1_CHANNEL_7;
static esp_adc_cal_characteristics_t adc_chars;
#endif

SemaphoreHandle_t _epdiy_i2c_semaphore = NULL;

#define NUMBER_OF_SAMPLES 100

void epd_board_temperature_init_v2() {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    if (!temperature_adc) {
        adc_oneshot_unit_init_cfg_t unit = { .unit_id = ADC_UNIT_1 };
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit, &temperature_adc));
    }
    adc_oneshot_chan_cfg_t channel_config
        = { .atten = ADC_ATTEN_DB_6, .bitwidth = ADC_BITWIDTH_12 };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(temperature_adc, channel, &channel_config));
    if (!adc_chars) {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        adc_cali_curve_fitting_config_t calibration = {
            .unit_id = ADC_UNIT_1,
            .chan = channel,
            .atten = ADC_ATTEN_DB_6,
            .bitwidth = ADC_BITWIDTH_12,
        };
        ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&calibration, &adc_chars));
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
        adc_cali_line_fitting_config_t calibration = {
            .unit_id = ADC_UNIT_1,
            .atten = ADC_ATTEN_DB_6,
            .bitwidth = ADC_BITWIDTH_12,
#if CONFIG_IDF_TARGET_ESP32
            .default_vref = 1100,
#endif
        };
        ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&calibration, &adc_chars));
#endif
    }
#else
    esp_adc_cal_value_t val_type
        = esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_6, ADC_WIDTH_BIT_12, 1100, &adc_chars);
    if (val_type == ESP_ADC_CAL_VAL_EFUSE_TP) {
        ESP_LOGI("epd_temperature", "Characterized using Two Point Value\n");
    } else if (val_type == ESP_ADC_CAL_VAL_EFUSE_VREF) {
        ESP_LOGI("esp_temperature", "Characterized using eFuse Vref\n");
    } else {
        ESP_LOGI("esp_temperature", "Characterized using Default Vref\n");
    }
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(channel, ADC_ATTEN_DB_6);
#endif
}

float epd_board_ambient_temperature_v2() {
    uint32_t value = 0;
    for (int i = 0; i < NUMBER_OF_SAMPLES; i++) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
        int raw;
        if (adc_oneshot_read(temperature_adc, channel, &raw) != ESP_OK)
            return NAN;
        value += raw;
#else
        value += adc1_get_raw(channel);
#endif
    }
    value /= NUMBER_OF_SAMPLES;
    // voltage in mV
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    int voltage;
    if (adc_cali_raw_to_voltage(adc_chars, value, &voltage) != ESP_OK)
        return NAN;
#else
    float voltage = esp_adc_cal_raw_to_voltage(value, &adc_chars);
#endif
    return (voltage - 500.0) / 10.0;
}

void epd_set_i2c_semaphore(SemaphoreHandle_t i2c_semaphore ) {
  _epdiy_i2c_semaphore = i2c_semaphore;
}

SemaphoreHandle_t epd_get_i2c_semaphore() {
  return _epdiy_i2c_semaphore;
}

int epd_get_board_vesion() {
    return 2;
}
