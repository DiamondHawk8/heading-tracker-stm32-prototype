#ifndef HEADING_MATH_H
#define HEADING_MATH_H
#include <stdbool.h>
#include <stdint.h>

/* Portable C11; no HAL, sensor driver, serial, BLE, or MQTT dependency.
 * Body coordinates MUST be right-handed: X forward, Y left, Z up (FLU).
 * Acceleration is specific force in g: at rest, its direction points UP.
 * Corrected magnetic magnitude is normalized to approximately 1.
 */
typedef enum { HEADING_LEVEL = 0, HEADING_TILT = 1 } HeadingMode;
typedef enum {
    HEADING_OK = 0, HEADING_UNCALIBRATED, HEADING_BAD_INPUT,
    HEADING_MOTION, HEADING_FIELD, HEADING_TILT_REQUIRED,
    HEADING_VERTICAL, HEADING_WEAK_HORIZONTAL
} HeadingStatus;
typedef struct {
    float level_deg, tilt_deg, selected_deg, smoothed_deg;
    float board_tilt_deg, acceleration_g, field_norm;
    HeadingStatus status;
} HeadingResult;
typedef struct {
    bool initialized;
    uint32_t last_ms;
    float cosine, sine;
} HeadingFilter;

void Heading_Transform(const float matrix[3][3], const float in[3], float out[3]);
void Heading_Calibrate(const float raw[3], const float bias[3],
                       const float matrix[3][3], float out[3]);
void Heading_Calculate(const float acc_body_g[3], const float mag_body[3],
                       bool calibration_loaded, HeadingMode mode, HeadingResult *out);
void Heading_FilterReset(HeadingFilter *filter);
float Heading_FilterPush(HeadingFilter *filter, float degrees, uint32_t now_ms,
                         float time_constant_s);
const char *Heading_StatusName(HeadingStatus status);
#endif
