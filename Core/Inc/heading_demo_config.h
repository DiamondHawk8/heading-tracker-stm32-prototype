#ifndef HEADING_DEMO_CONFIG_H
#define HEADING_DEMO_CONFIG_H
/* Start level. Change to 1 only for the subsequent tilt test, then rebuild/flash. */
#ifndef HEADING_DEMO_USE_TILT
#define HEADING_DEMO_USE_TILT 0
#endif
#define HEADING_DEMO_FILTER_TAU_S 0.35f
/* Default: press and RELEASE joystick center. Set to 1 for reset-to-zero.
 * Both modes require fresh stable samples; neither changes magnetic bearing. */
#ifndef HEADING_ZERO_ON_BOOT
#define HEADING_ZERO_ON_BOOT 0
#endif
#define HEADING_ZERO_DEBOUNCE_MS 30U
#define HEADING_ZERO_SETTLE_MS 200U
#define HEADING_ZERO_WINDOW_MS 1200U
#define HEADING_ZERO_MIN_SAMPLES 8U
#define HEADING_ZERO_MAX_SPREAD_DEG 3.0f
#define HEADING_ZERO_MAX_GAP_MS 500U
#define HEADING_ZERO_MAX_SAMPLE_AGE_MS 150U
#define HEADING_ZERO_TIMEOUT_MS 6000U
#endif
