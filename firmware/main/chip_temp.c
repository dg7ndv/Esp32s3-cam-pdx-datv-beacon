/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Chip temperature (see chip_temp.h). */
#include "chip_temp.h"

#include <math.h>
#include "driver/temperature_sensor.h"

static temperature_sensor_handle_t tsens;
static bool hot;                       /* 20..100 C range instead of -10..80 C */

static void install(bool hi)
{
    if (tsens) { temperature_sensor_disable(tsens); temperature_sensor_uninstall(tsens); tsens = NULL; }
    const temperature_sensor_config_t c = hi ? (temperature_sensor_config_t)TEMPERATURE_SENSOR_CONFIG_DEFAULT(20, 100)
                                             : (temperature_sensor_config_t)TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&c, &tsens) != ESP_OK || temperature_sensor_enable(tsens) != ESP_OK) tsens = NULL;
    hot = hi;
}

void pdx_temp_init(void)
{
    if (tsens) return;
    install(false);
}

/* 15/11 (DevKitC-1 at 79.8 C, at the limit of the -10..80 range): above 75 C it switches to the 20..100 C range, below 25 C it
 * goes back to the low one (tower in winter) */
float pdx_temp_read(void)
{
    float t;
    if (!tsens || temperature_sensor_get_celsius(tsens, &t) != ESP_OK) return NAN;
    if ((!hot && t > 75.0f) || (hot && t < 25.0f)) {
        install(!hot);
        if (!tsens || temperature_sensor_get_celsius(tsens, &t) != ESP_OK) return NAN;
    }
    return t;
}
