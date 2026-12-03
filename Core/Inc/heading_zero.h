#ifndef HEADING_ZERO_H
#define HEADING_ZERO_H
#include <stdbool.h>
#include <stdint.h>

/* RAM-only presentation reference. Does not modify sensor calibration. */
typedef enum { ZERO_UNREFERENCED, ZERO_PENDING, ZERO_READY, ZERO_RETRY } HeadingZeroState;
typedef struct {
    HeadingZeroState state;
    bool has_reference, button_raw, button_stable, button_armed, clicked;
    bool have_sample;
    uint32_t revision, button_since, requested_at, first_sample, last_sample;
    unsigned count;
    float reference_deg, anchor_deg, low_delta, high_delta, cosine, sine;
} HeadingZero;

void HeadingZero_Init(HeadingZero *z, uint32_t now, bool pressed, bool auto_zero);
void HeadingZero_Request(HeadingZero *z, uint32_t now);
void HeadingZero_Poll(HeadingZero *z, uint32_t now, bool pressed);
bool HeadingZero_Feed(HeadingZero *z, float magnetic_deg, uint32_t sample_ms,
                      uint32_t now, bool usable);
float HeadingZero_Angle(const HeadingZero *z, float magnetic_deg, bool usable);
const char *HeadingZero_StateName(HeadingZeroState state);
#endif
