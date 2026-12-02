#include "heading_math.h"
#include <math.h>

#define RAD_TO_DEG 57.29577951308232f
#define DEG_TO_RAD 0.017453292519943295f

static float dot(const float a[3], const float b[3])
{ return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
static float norm(const float a[3]) { return sqrtf(dot(a,a)); }
static float wrap(float degrees)
{
    degrees = fmodf(degrees, 360.0f);
    if (degrees < 0.0f) degrees += 360.0f;
    return degrees >= 360.0f ? 0.0f : degrees;
}
static float clamp(float x, float lo, float hi)
{ return x < lo ? lo : (x > hi ? hi : x); }

void Heading_Transform(const float matrix[3][3], const float in[3], float out[3])
{
    float v[3];
    for (unsigned i=0; i<3; ++i) v[i] = dot(matrix[i], in);
    for (unsigned i=0; i<3; ++i) out[i] = v[i];
}

void Heading_Calibrate(const float raw[3], const float bias[3],
                       const float matrix[3][3], float out[3])
{
    float centered[3];
    for (unsigned i=0; i<3; ++i) centered[i] = raw[i] - bias[i];
    Heading_Transform(matrix, centered, out);
}

void Heading_Calculate(const float acc[3], const float mag[3],
                       bool loaded, HeadingMode mode, HeadingResult *r)
{
    *r = (HeadingResult){.level_deg=NAN, .tilt_deg=NAN, .selected_deg=NAN,
        .smoothed_deg=NAN, .board_tilt_deg=NAN, .acceleration_g=NAN,
        .field_norm=NAN, .status=HEADING_BAD_INPUT};
    if (!loaded) { r->status=HEADING_UNCALIBRATED; return; }
    if (mode != HEADING_LEVEL && mode != HEADING_TILT) return;
    for (unsigned i=0; i<3; ++i)
        if (!isfinite(acc[i]) || !isfinite(mag[i])) return;
    r->acceleration_g=norm(acc); r->field_norm=norm(mag);
    if (!isfinite(r->acceleration_g) || !isfinite(r->field_norm)) return;
    /* Heuristic gates, not guarantees that the environment/motion is safe. */
    if (r->acceleration_g < 0.85f || r->acceleration_g > 1.15f)
        { r->status=HEADING_MOTION; return; }
    if (r->field_norm < 0.85f || r->field_norm > 1.15f)
        { r->status=HEADING_FIELD; return; }

    float up[3];
    for (unsigned i=0; i<3; ++i) up[i]=acc[i]/r->acceleration_g;
    r->board_tilt_deg=acosf(clamp(up[2], -1.0f, 1.0f))*RAD_TO_DEG;
    float xy=hypotf(mag[0],mag[1]);
    if (xy/r->field_norm >= 0.10f)
        r->level_deg=wrap(atan2f(mag[1],mag[0])*RAD_TO_DEG);

    /* Project magnetic north onto the plane normal to UP. */
    float north[3], east[3];
    float vertical=dot(mag,up);
    for (unsigned i=0; i<3; ++i) north[i]=mag[i]-vertical*up[i];
    float horizontal=norm(north);
    float forward_horizontal=sqrtf(fmaxf(0.0f,1.0f-up[0]*up[0]));
    bool tilt_possible=horizontal/r->field_norm >= 0.10f && forward_horizontal >= 0.25f;
    if (tilt_possible) {
        for (unsigned i=0; i<3; ++i) north[i]/=horizontal;
        /* N cross U = E in a right-handed body frame. Forward is (1,0,0). */
        east[0]=north[1]*up[2]-north[2]*up[1];
        east[1]=north[2]*up[0]-north[0]*up[2];
        east[2]=north[0]*up[1]-north[1]*up[0];
        r->tilt_deg=wrap(atan2f(east[0],north[0])*RAD_TO_DEG);
    }
    if (mode == HEADING_LEVEL) {
        if (r->board_tilt_deg > 10.0f) { r->status=HEADING_TILT_REQUIRED; return; }
        if (!isfinite(r->level_deg)) { r->status=HEADING_WEAK_HORIZONTAL; return; }
        r->selected_deg=r->level_deg;
    } else {
        if (forward_horizontal < 0.25f) { r->status=HEADING_VERTICAL; return; }
        if (!tilt_possible) { r->status=HEADING_WEAK_HORIZONTAL; return; }
        r->selected_deg=r->tilt_deg;
    }
    r->status=HEADING_OK;
}

void Heading_FilterReset(HeadingFilter *f) { *f=(HeadingFilter){0}; }

float Heading_FilterPush(HeadingFilter *f, float deg, uint32_t now, float tau)
{
    if (!isfinite(deg) || !isfinite(tau) || tau < 0.0f) {
        Heading_FilterReset(f); return NAN;
    }
    float c=cosf(deg*DEG_TO_RAD), s=sinf(deg*DEG_TO_RAD);
    uint32_t elapsed=now-f->last_ms;
    if (!f->initialized || elapsed > 1000U || tau == 0.0f) {
        f->cosine=c; f->sine=s; f->initialized=true;
    } else {
        float alpha=1.0f-expf(-(float)elapsed/(1000.0f*tau));
        f->cosine += alpha*(c-f->cosine);
        f->sine += alpha*(s-f->sine);
        /* Opposite headings can cancel. Restart instead of returning atan2(0,0). */
        if (hypotf(f->cosine,f->sine) < 1.0e-5f) { f->cosine=c; f->sine=s; }
    }
    f->last_ms=now;
    return wrap(atan2f(f->sine,f->cosine)*RAD_TO_DEG);
}

const char *Heading_StatusName(HeadingStatus status)
{
    switch (status) {
    case HEADING_OK: return "ok";
    case HEADING_UNCALIBRATED: return "uncalibrated";
    case HEADING_MOTION: return "motion";
    case HEADING_FIELD: return "field_out_of_range";
    case HEADING_TILT_REQUIRED: return "tilt_required";
    case HEADING_VERTICAL: return "forward_vertical";
    case HEADING_WEAK_HORIZONTAL: return "weak_horizontal_field";
    default: return "bad_input";
    }
}
