#include "raw_sensor_app.h"
#include "heading_sensor.h"
#include <stdarg.h>
#include <stdio.h>

static UART_HandleTypeDef *serial;
static uint32_t sequence, last_print, last_pair, last_error;
static bool init_ok;

static void emit(const char *fmt, ...)
{
    char line[192];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(line, sizeof line, fmt, args);
    va_end(args);
    if (n > 0 && (unsigned)n < sizeof line)
        (void)HAL_UART_Transmit(serial, (uint8_t *)line, (uint16_t)n, 100U);
}

void RawSensorApp_Init(UART_HandleTypeDef *uart)
{
    serial = uart;
    sequence = 0U;
    emit("BOOT,raw_sensor_test_v1\r\n");
    HeadingSensorInfo info;
    init_ok = HeadingSensor_Init(&info);
    emit("INFO,acc_id=0x%02X,mag_id=0x%02X,bsp=0x%08lX,init=%s\r\n",
        (unsigned)info.acc_id, (unsigned)info.mag_id,
        (unsigned long)info.bsp_version, init_ok ? "OK" : "FAIL");
    emit("INFO,units=raw_counts,calibration=uncalibrated,heading=unavailable\r\n");
    emit("COLUMNS,type,seq,acc_read_ms,mag_read_ms,ax,ay,az,mx,my,mz\r\n");
    last_print = last_pair = last_error = HAL_GetTick();
}

void RawSensorApp_Poll(void)
{
    HeadingRawSample sample;
    HeadingSensorResult result = init_ok ? HeadingSensor_Poll(&sample) : HEADING_SENSOR_ERROR;
    uint32_t now = HAL_GetTick();
    if (result == HEADING_SENSOR_NEW) {
        last_pair = now;
        if ((uint32_t)(now - last_print) >= 200U) {
            last_print = now;
            emit("RAW,%lu,%lu,%lu,%d,%d,%d,%d,%d,%d\r\n",
                (unsigned long)sequence++, (unsigned long)sample.acc_read_ms,
                (unsigned long)sample.mag_read_ms,
                (int)sample.acc[0], (int)sample.acc[1], (int)sample.acc[2],
                (int)sample.mag[0], (int)sample.mag[1], (int)sample.mag[2]);
        }
    }
    if ((uint32_t)(now - last_error) >= 1000U) {
        if (result == HEADING_SENSOR_ERROR)
            emit("ERROR,sensor_id_or_config,reset_board_after_checking_setup\r\n");
        else if ((uint32_t)(now - last_pair) >= 1000U)
            emit("ERROR,no_new_sensor_pair\r\n");
        last_error = now;
    }
}
