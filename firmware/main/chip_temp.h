/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Chip temperature from the internal sensor of the ESP32-S3 (indicative: it is the temperature of the silicon, not of the air).
 * To be read outside the TX: the sensor sits in the analog part shared with the radio. */
#pragma once

void pdx_temp_init(void);
float pdx_temp_read(void);      /* degrees Celsius; NAN if the sensor is not available */
