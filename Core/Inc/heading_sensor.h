#ifndef HEADING_SENSOR_H
#define HEADING_SENSOR_H
#include <stdbool.h>
#include <stdint.h>

/* Sensor coordinates, not yet the project's forward/right/up coordinates.
 * Signed raw counts. At +/-2g: 0.061 mg/count. Magnetometer: 0.58 mG/count.
 * Times are MCU read times in milliseconds modulo 2^32, NOT UTC.
 * Accelerometer and magnetometer conversions are asynchronous.
 */
typedef struct {
    int16_t acc[3];
    int16_t mag[3];
    uint32_t acc_read_ms;
    uint32_t mag_read_ms;
} HeadingRawSample;

typedef struct {
    uint8_t acc_id;
    uint8_t mag_id;
    uint32_t bsp_version;
} HeadingSensorInfo;

typedef enum {
    HEADING_SENSOR_ERROR = -1,
    HEADING_SENSOR_WAIT = 0,
    HEADING_SENSOR_NEW = 1
} HeadingSensorResult;

bool HeadingSensor_Init(HeadingSensorInfo *info);
HeadingSensorResult HeadingSensor_Poll(HeadingRawSample *out);
#endif
