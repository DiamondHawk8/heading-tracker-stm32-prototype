/* Hardware adapter: STM32L476G Discovery MB1184 revision C.
 * Uses ST's board bus implementation and LSM303C configuration driver.
 * No heading, calibration, MQTT, or board-to-body axis mapping lives here.
 */
#include "heading_sensor.h"
#include "st_bsp/STM32L476G-Discovery/stm32l476g_discovery.h"
#include "st_bsp/Components/lsm303c/lsm303c.h"
#include <string.h>

#ifndef HAL_SPI_MODULE_ENABLED
#error "Enable SPI2 in CubeMX and regenerate before building this add-on."
#endif

static bool ready, have_acc, have_mag;
static HeadingRawSample latest;

/* Leave ALL slaves deselected before the shared SPI bus is used. */
static void deselect_slaves(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_SET); /* accelerometer */
    g.Pin = GPIO_PIN_0; HAL_GPIO_Init(GPIOE, &g);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET); /* magnetometer */
    HAL_GPIO_Init(GPIOC, &g);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_7, GPIO_PIN_SET); /* unused gyro */
    g.Pin = GPIO_PIN_7; HAL_GPIO_Init(GPIOD, &g);
}

/* Direct WHO_AM_I reads have no configuration side effects. ST's higher-level
 * ReadID helpers also write interface-control registers: use them only at init.
 */
static bool configuration_ok(void)
{
    return ACCELERO_IO_Read(LSM303C_WHO_AM_I_ADDR) == LMS303C_ACC_ID
        && MAGNETO_IO_Read(LSM303C_WHO_AM_I_ADDR) == LMS303C_MAG_ID
        && ACCELERO_IO_Read(LSM303C_CTRL_REG1_A) == 0x2FU
        && ACCELERO_IO_Read(LSM303C_CTRL_REG2_A) == 0x00U
        && ACCELERO_IO_Read(LSM303C_CTRL_REG3_A) == 0x00U
        && ACCELERO_IO_Read(LSM303C_CTRL_REG4_A) == 0x01U
        && ACCELERO_IO_Read(LSM303C_CTRL_REG5_A) == 0x00U
        && MAGNETO_IO_Read(LSM303C_CTRL_REG1_M) == 0x78U
        && MAGNETO_IO_Read(LSM303C_CTRL_REG2_M) == 0x60U
        && MAGNETO_IO_Read(LSM303C_CTRL_REG3_M) == 0x04U
        && MAGNETO_IO_Read(LSM303C_CTRL_REG4_M) == 0x0CU
        && MAGNETO_IO_Read(LSM303C_CTRL_REG5_M) == 0x40U;
}

bool HeadingSensor_Init(HeadingSensorInfo *info)
{
    ready = false;
    have_acc = have_mag = false;
    memset(&latest, 0, sizeof latest);
    memset(info, 0, sizeof *info);
    deselect_slaves();
    HAL_Delay(20U);
    info->bsp_version = BSP_GetVersion();
    info->acc_id = LSM303C_AccReadID();
    info->mag_id = LSM303C_MagReadID();
    if (info->acc_id != LMS303C_ACC_ID || info->mag_id != LMS303C_MAG_ID)
        return false;

    /* Acc: 50 Hz, XYZ enabled, +/-2g, block-data-update enabled.
     * Disable high-pass filtering: tilt compensation needs static gravity.
     */
    const uint16_t acc_cfg = (uint16_t)(LSM303C_ACC_ODR_50_HZ
        | LSM303C_ACC_AXES_ENABLE | LSM303C_ACC_BDU_MSBLSB
        | ((uint16_t)LSM303C_ACC_SPI_MODE << 8));
    LSM303C_AccInit(acc_cfg);
    LSM303C_AccFilterConfig(0U);
    ACCELERO_IO_Write(LSM303C_CTRL_REG3_A, 0U); /* FIFO/interrupts off */
    ACCELERO_IO_Write(LSM303C_CTRL_REG5_A, 0U); /* self-test/decimation off */
    ACCELERO_IO_Write(LSM303C_FIFO_CTRL, 0U);   /* FIFO bypass */

    MAGNETO_InitTypeDef mag_cfg = {0};
    mag_cfg.Register1 = LSM303C_MAG_OM_XY_ULTRAHIGH | LSM303C_MAG_ODR_40_HZ;
    mag_cfg.Register2 = LSM303C_MAG_FS_16_GA;
    mag_cfg.Register3 = LSM303C_MAG_SPI_MODE | LSM303C_MAG_CONTINUOUS_MODE;
    mag_cfg.Register4 = LSM303C_MAG_OM_Z_ULTRAHIGH | LSM303C_MAG_BLE_LSB;
    mag_cfg.Register5 = LSM303C_MAG_BDU_MSBLSB;
    LSM303C_MagInit(mag_cfg);
    ready = configuration_ok();
    return ready;
}

/* Explicit little-endian signed decode. BDU keeps each low/high pair stable.
 * Read raw registers instead of the legacy BSP acceleration scaling helper.
 */
static void read_xyz(uint8_t (*read_reg)(uint8_t), int16_t out[3])
{
    for (unsigned axis = 0; axis < 3; ++axis) {
        uint8_t lo = read_reg((uint8_t)(0x28U + 2U * axis));
        uint8_t hi = read_reg((uint8_t)(0x29U + 2U * axis));
        uint16_t u = (uint16_t)lo | ((uint16_t)hi << 8);
        out[axis] = (int16_t)((u & 0x8000U) ? (int32_t)u - 65536 : (int32_t)u);
    }
}

HeadingSensorResult HeadingSensor_Poll(HeadingRawSample *out)
{
    if (!ready) return HEADING_SENSOR_ERROR;
    if (!configuration_ok()) {
        ready = false;
        return HEADING_SENSOR_ERROR;
    }
    /* Poll frequently, independently drain each sensor, and pair only new data.
     * UART output is decimated separately; do not delay sensor polling 200 ms.
     */
    if (ACCELERO_IO_Read(LSM303C_STATUS_REG_A) & 0x08U) {
        read_xyz(ACCELERO_IO_Read, latest.acc);
        latest.acc_read_ms = HAL_GetTick();
        have_acc = true;
    }
    if (MAGNETO_IO_Read(LSM303C_STATUS_REG_M) & 0x08U) {
        read_xyz(MAGNETO_IO_Read, latest.mag);
        latest.mag_read_ms = HAL_GetTick();
        have_mag = true;
    }
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - latest.acc_read_ms) > 100U) have_acc = false;
    if ((uint32_t)(now - latest.mag_read_ms) > 100U) have_mag = false;
    if (!have_acc || !have_mag) return HEADING_SENSOR_WAIT;
    *out = latest;
    have_acc = have_mag = false;
    return HEADING_SENSOR_NEW;
}
