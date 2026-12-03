#include "heading_zero.h"
#include "heading_demo_config.h"
#include <math.h>
#include <limits.h>

#define DEG_TO_RAD 0.017453292519943295f
#define RAD_TO_DEG 57.29577951308232f

static float wrap(float a)
{
    a = fmodf(a, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a >= 360.0f ? 0.0f : a;
}
static void clear_window(HeadingZero *z)
{
    z->count=0U; z->cosine=z->sine=0.0f;
    z->low_delta=z->high_delta=0.0f;
}
void HeadingZero_Request(HeadingZero *z, uint32_t now)
{
    z->state=ZERO_PENDING; z->requested_at=now;
    z->have_sample=false; clear_window(z);
}
void HeadingZero_Init(HeadingZero *z, uint32_t now, bool pressed, bool auto_zero)
{
    *z=(HeadingZero){.state=ZERO_UNREFERENCED, .reference_deg=NAN,
        .button_raw=pressed, .button_stable=pressed,
        .button_armed=!pressed, .button_since=now};
    if (auto_zero) HeadingZero_Request(z,now);
}
void HeadingZero_Poll(HeadingZero *z, uint32_t now, bool pressed)
{
    if (pressed != z->button_raw) { z->button_raw=pressed; z->button_since=now; }
    if (now-z->button_since >= HEADING_ZERO_DEBOUNCE_MS && pressed != z->button_stable) {
        z->button_stable=pressed;
        if (pressed) z->clicked=z->button_armed;
        else {
            if (z->clicked) HeadingZero_Request(z,now);
            z->clicked=false; z->button_armed=true;
        }
    }
    if (z->state == ZERO_PENDING && now-z->requested_at >= HEADING_ZERO_TIMEOUT_MS) {
        clear_window(z); z->state=ZERO_RETRY;
    }
}
bool HeadingZero_Feed(HeadingZero *z, float deg, uint32_t sample_ms,
                      uint32_t now, bool usable)
{
    if (z->state != ZERO_PENDING) return false;
    if (now-z->requested_at >= HEADING_ZERO_TIMEOUT_MS) {
        clear_window(z); z->state=ZERO_RETRY; return false;
    }
    if (!usable || !isfinite(deg) || deg < 0.0f || deg >= 360.0f ||
        z->button_raw || now-z->requested_at < HEADING_ZERO_SETTLE_MS ||
        now-sample_ms > HEADING_ZERO_MAX_SAMPLE_AGE_MS ||
        sample_ms-z->requested_at >= UINT32_MAX/2U) {
        clear_window(z); return false;
    }
    if (z->have_sample) {
        uint32_t step=sample_ms-z->last_sample;
        if (step == 0U) return false; /* Duplicates never advance the window. */
        if (step >= UINT32_MAX/2U) { clear_window(z); return false; }
        if (step > HEADING_ZERO_MAX_GAP_MS) clear_window(z);
    }
    z->last_sample=sample_ms; z->have_sample=true;
    if (z->count) {
        float delta=wrap(deg-z->anchor_deg+180.0f)-180.0f;
        float lo=fminf(z->low_delta,delta), hi=fmaxf(z->high_delta,delta);
        if (hi-lo > HEADING_ZERO_MAX_SPREAD_DEG) clear_window(z);
        else { z->low_delta=lo; z->high_delta=hi; }
    }
    if (!z->count) { z->anchor_deg=deg; z->first_sample=sample_ms; }
    z->cosine+=cosf(deg*DEG_TO_RAD); z->sine+=sinf(deg*DEG_TO_RAD); ++z->count;
    if (z->count < HEADING_ZERO_MIN_SAMPLES ||
        sample_ms-z->first_sample < HEADING_ZERO_WINDOW_MS) return false;
    if (z->revision == UINT32_MAX || hypotf(z->cosine,z->sine) < 0.9f*z->count) {
        clear_window(z); z->state=ZERO_RETRY; return false;
    }
    z->reference_deg=wrap(atan2f(z->sine,z->cosine)*RAD_TO_DEG);
    z->has_reference=true; ++z->revision; z->state=ZERO_READY;
    clear_window(z); return true;
}
float HeadingZero_Angle(const HeadingZero *z, float deg, bool usable)
{
    return z->has_reference && usable && isfinite(deg) ? wrap(deg-z->reference_deg) : NAN;
}
const char *HeadingZero_StateName(HeadingZeroState state)
{
    switch (state) {
    case ZERO_PENDING: return "pending";
    case ZERO_READY: return "ready";
    case ZERO_RETRY: return "retry";
    default: return "unreferenced";
    }
}
