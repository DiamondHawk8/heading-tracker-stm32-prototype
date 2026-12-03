#include "heading_app.h"
#include "heading_sensor.h"
#include "heading_math.h"
#include "heading_board_calibration.h"
#include "heading_demo_config.h"
#include "heading_zero.h"
#include <math.h>
#include <stdio.h>
#include <stdarg.h>

static UART_HandleTypeDef *serial;
static bool initialized;
static uint32_t sequence,last_output,last_pair,last_fault;
static HeadingFilter filter;
static HeadingZero zero;
static const float raw_to_body[3][3]={{0,1,0},{1,0,0},{0,0,1}};

/* Body X=forward toward CN1, Y=left away from joystick edge, Z=LCD-side up.
 * The mapping is applied to acceleration AND calibrated magnetic components.
 */

static void emit(const char *fmt,...)
{
    char text[256]; va_list args; va_start(args,fmt);
    int n=vsnprintf(text,sizeof text,fmt,args); va_end(args);
    if (n>0 && (unsigned)n<sizeof text)
        (void)HAL_UART_Transmit(serial,(uint8_t *)text,(uint16_t)n,100U);
}
static void angle_text(float deg,char out[16],bool is_heading)
{
    if (!isfinite(deg)) { (void)snprintf(out,16,"null"); return; }
    unsigned cdeg=(unsigned)lroundf(deg*100.0f);
    if (is_heading) cdeg%=36000U;
    (void)snprintf(out,16,"%u.%02u",cdeg/100U,cdeg%100U);
}
void HeadingApp_Init(UART_HandleTypeDef *uart)
{
    serial=uart; sequence=0U; Heading_FilterReset(&filter);
    /* Repository BSP: SEL_JOY_PIN=PA0, active high, GPIO_PULLDOWN.
     * Configure only center; leave PA1/2/3/5 and existing peripherals alone. */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef button={0};
    button.Pin=GPIO_PIN_0; button.Mode=GPIO_MODE_INPUT;
    button.Pull=GPIO_PULLDOWN; button.Speed=GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA,&button);
    HeadingZero_Init(&zero,HAL_GetTick(),HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_SET,
                     HEADING_ZERO_ON_BOOT != 0);
    emit("BOOT,heading_relative_v1\r\n");
    HeadingSensorInfo info;
    initialized=HeadingSensor_Init(&info);
    emit("INFO,acc_id=0x%02X,mag_id=0x%02X,bsp=0x%08lX,init=%s\r\n",
        (unsigned)info.acc_id,(unsigned)info.mag_id,(unsigned long)info.bsp_version,
        initialized ? "OK":"FAIL");
    emit("INFO,calibration=fitted_unvalidated,cal_id=%s,reference=magnetic,forward=CN1,mode=%s\r\n",
        HEADING_CALIBRATION_ID,HEADING_DEMO_USE_TILT ? "tilt":"level");
    emit("COLUMNS,type,seq,acc_read_ms,mag_read_ms,heading_deg,level_deg,tilt_comp_deg,board_tilt_deg,status,calibration,mode\r\n");
    emit("INFO,zero_input=joystick_center_PA0,zero_on_boot=%u,relative_protocol=1\r\n",
         (unsigned)(HEADING_ZERO_ON_BOOT != 0));
    last_output=last_pair=last_fault=HAL_GetTick();
}
void HeadingApp_Poll(void)
{
    HeadingZeroState previous_zero_state=zero.state;
    HeadingZero_Poll(&zero,HAL_GetTick(),HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_SET);
    if (zero.state != previous_zero_state)
        emit("INFO,zero=%s\r\n",HeadingZero_StateName(zero.state));
    HeadingRawSample raw;
    HeadingSensorResult available=initialized ? HeadingSensor_Poll(&raw):HEADING_SENSOR_ERROR;
    uint32_t now=HAL_GetTick();
    if (available == HEADING_SENSOR_ERROR) {
        initialized=false; Heading_FilterReset(&filter);
        (void)HeadingZero_Feed(&zero,NAN,now,now,false);
        if (now-last_fault >= 1000U) {
            emit("ERROR,sensor_error,reset_after_checking_setup\r\n"); last_fault=now;
        }
        return;
    }
    if (available != HEADING_SENSOR_NEW) {
        if (now-last_pair > HEADING_ZERO_MAX_GAP_MS)
            (void)HeadingZero_Feed(&zero,NAN,now,now,false);
        if (now-last_pair >= 1000U) {
            Heading_FilterReset(&filter);
            if (now-last_fault >= 1000U) {
                emit("ERROR,no_new_sensor_pair\r\n"); last_fault=now;
            }
        }
        return;
    }
    last_pair=now;
    float acc[3],mag[3],calibrated[3],body_a[3],body_m[3];
    for (unsigned i=0;i<3;++i) { acc[i]=(float)raw.acc[i]*0.000061f; mag[i]=(float)raw.mag[i]; }
    Heading_Calibrate(mag,heading_mag_bias,heading_mag_matrix,calibrated);
    Heading_Transform(raw_to_body,acc,body_a);
    Heading_Transform(raw_to_body,calibrated,body_m);
    HeadingResult r;
    Heading_Calculate(body_a,body_m,true,HEADING_DEMO_USE_TILT ? HEADING_TILT:HEADING_LEVEL,&r);
    /* Stability uses the unsmoothed selected angle: filtering can hide motion. */
    if (HeadingZero_Feed(&zero,r.selected_deg,raw.mag_read_ms,now,r.status==HEADING_OK))
        emit("INFO,zero=ready,revision=%lu\r\n",(unsigned long)zero.revision);
    if (r.status == HEADING_OK)
        r.smoothed_deg=Heading_FilterPush(&filter,r.selected_deg,raw.mag_read_ms,HEADING_DEMO_FILTER_TAU_S);
    else Heading_FilterReset(&filter);
    if (now-last_output < 200U) return;
    last_output=now;
    char heading[16],level[16],tilt[16],board_tilt[16];
    char reference[16],relative[16];
    angle_text(r.smoothed_deg,heading,true); angle_text(r.level_deg,level,true);
    angle_text(r.tilt_deg,tilt,true); angle_text(r.board_tilt_deg,board_tilt,false);
    angle_text(zero.reference_deg,reference,true);
    angle_text(HeadingZero_Angle(&zero,r.smoothed_deg,r.status==HEADING_OK),relative,true);
    /* Add a separately versioned companion BEFORE its matching original HEAD.
     * Existing 11-field HEAD clients ignore this record and remain magnetic. */
    emit("REL,1,%lu,%lu,%lu,%lu,%s,%s,%s\r\n",
        (unsigned long)sequence,(unsigned long)raw.acc_read_ms,(unsigned long)raw.mag_read_ms,
        (unsigned long)zero.revision,HeadingZero_StateName(zero.state),reference,relative);
    emit("HEAD,%lu,%lu,%lu,%s,%s,%s,%s,%s,fitted_unvalidated,%s\r\n",
        (unsigned long)sequence++, (unsigned long)raw.acc_read_ms,(unsigned long)raw.mag_read_ms,
        heading,level,tilt,board_tilt,Heading_StatusName(r.status),
        HEADING_DEMO_USE_TILT ? "tilt":"level");
}
