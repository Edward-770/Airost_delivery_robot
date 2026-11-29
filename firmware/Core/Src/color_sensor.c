/**
 * @file    color_sensor.c
 * @brief   Library 3: TCS34725 RGB Colour Sensor Implementation (Bare-Metal I2C1 @ 0x29)
 *
 * Important Initialization Order:
 *   Always call `ToF_Init_All()` BEFORE `ColorSensor_Init()` so the 3x VL53LXX-V2 modules move
 *   from 0x29 to 0x30/0x31/0x32, leaving 0x29 exclusively for the TCS34725 colour sensor!
 */

#include "color_sensor.h"
#include "i2c_bus.h"

#define TCS34725_ADDR7           0x29U /* Fixed factory 7-bit I2C address */
#define TCS34725_COMMAND_BIT     0x80U /* Bit 7 must be 1 for all TCS34725 register commands */
#define TCS34725_COMMAND_AUTO_INC 0xA0U /* Command bit + Auto-Increment (bits 6:5 = 01b) for multi-byte bursts */
#define TCS34725_REG_ENABLE      0x00U /* Power ON (PON) & RGBC ADC Enable (AEN) */
#define TCS34725_REG_ATIME       0x01U /* Integration Time: 0xF6 = 10 cycles = 24 ms */
#define TCS34725_REG_CONTROL     0x0FU /* Analog Gain: 0x00=1x, 0x01=4x, 0x02=16x, 0x03=60x */
#define TCS34725_REG_ID          0x12U /* Chip ID register: 0x44 = TCS34725, 0x4D = TCS34727 */
#define TCS34725_REG_CDATAL      0x14U /* Start of 8-byte little-endian burst: C, R, G, B */

volatile uint8_t color_chip_id         = 0U;
volatile uint8_t color_enable_readback = 0U;

/**
 * @brief  Configure TCS34725 integration time (24 ms), 4x gain, and enable continuous RGBC ADC.
 */
int ColorSensor_Init(void)
{
    uint8_t id = 0U;
    color_enable_readback = 0U;
    if (I2C1_Read_Reg8(TCS34725_ADDR7, TCS34725_COMMAND_BIT | TCS34725_REG_ID, &id) != 0) {
        color_chip_id = 0U;
        return -1;
    }
    color_chip_id = id;

    if (I2C1_Write_Reg8(TCS34725_ADDR7, TCS34725_COMMAND_BIT | TCS34725_REG_ATIME, 0xF6U) != 0 ||
        I2C1_Write_Reg8(TCS34725_ADDR7, TCS34725_COMMAND_BIT | TCS34725_REG_CONTROL, 0x01U) != 0) {
        color_chip_id = 0U;
        return -1;
    }

    /* Per TCS34725 datasheet: assert PON (0x01), wait >= 2.4 ms, then enable RGBC ADC (0x03) */
    if (I2C1_Write_Reg8(TCS34725_ADDR7, TCS34725_COMMAND_BIT | TCS34725_REG_ENABLE, 0x01U) != 0) {
        color_chip_id = 0U;
        return -1;
    }
    Robot_Delay_Ms(5U);
    if (I2C1_Write_Reg8(TCS34725_ADDR7, TCS34725_COMMAND_BIT | TCS34725_REG_ENABLE, 0x03U) != 0) {
        color_chip_id = 0U;
        return -1;
    }
    Robot_Delay_Ms(30U);

    uint8_t en = 0U;
    if (I2C1_Read_Reg8(TCS34725_ADDR7, TCS34725_COMMAND_BIT | TCS34725_REG_ENABLE, &en) == 0) {
        color_enable_readback = en;
    }
    return 0;
}

/**
 * @brief  Read 16-bit Clear, Red, Green, and Blue channels (single-reg loop works on all clones)
 *         and classify station colour.
 */
int ColorSensor_Read_RGBC(TCS34725_Data_t *c)
{
    static uint8_t zero_err_streak = 0U;

    /* Auto-wake if sensor was offline or disconnected at startup */
    if (color_chip_id == 0U) {
        if (ColorSensor_Init() != 0) {
            return -1;
        }
    }

    uint8_t buf[8] = {0};
    for (uint8_t i = 0U; i < 8U; i++) {
        if (I2C1_Read_Reg8(TCS34725_ADDR7, TCS34725_COMMAND_BIT | (uint8_t)(TCS34725_REG_CDATAL + i), &buf[i]) != 0) {
            if (++zero_err_streak >= 5U) {
                zero_err_streak = 0U;
                color_chip_id = 0U; /* Trigger clean re-init after 5 consecutive I2C errors (250 ms) */
            }
            return -1;
        }
    }

    /* TCS34725 outputs 16-bit channels in little-endian order (Low byte first, High byte second) */
    c->clear    = ((uint16_t)buf[1] << 8U) | buf[0];
    c->red      = ((uint16_t)buf[3] << 8U) | buf[2];
    c->green    = ((uint16_t)buf[5] << 8U) | buf[4];
    c->blue     = ((uint16_t)buf[7] << 8U) | buf[6];

    /* If sensor was hot-swapped or browned out, re-enable after 5 consecutive all-zero bursts */
    if (c->clear == 0U && c->red == 0U && c->green == 0U && c->blue == 0U) {
        if (++zero_err_streak >= 5U) {
            zero_err_streak = 0U;
            color_chip_id = 0U;
            ColorSensor_Init();
        }
    } else {
        zero_err_streak = 0U;
    }

    c->detected = ColorSensor_Classify_Tile(c);
    return 0;
}

/**
 * @brief  Ratio-based RGB classifier immune to ambient brightness & cool-white LED blue tint.
 *         Requires dominant channel to strongly exceed both others (Red >1.5x, Blue >1.5x R / >1.4x G,
 *         Green >1.3x) so white paper, floor, and cardboard safely return COLOR_NONE.
 */
StationColor_t ColorSensor_Classify_Tile(TCS34725_Data_t *c)
{
    /* Reject very dark surfaces or shadows */
    if (c->clear < 200U) {
        return COLOR_NONE;
    }

    if ((uint32_t)c->red * 2U > (uint32_t)c->green * 3U &&
        (uint32_t)c->red * 2U > (uint32_t)c->blue  * 3U) {
        return COLOR_RED;   /* Ball 1 */
    }
    if ((uint32_t)c->blue * 2U  > (uint32_t)c->red   * 3U &&
        (uint32_t)c->blue * 10U > (uint32_t)c->green * 14U) {
        return COLOR_BLUE;  /* Ball 2 */
    }
    if ((uint32_t)c->green * 10U > (uint32_t)c->red  * 13U &&
        (uint32_t)c->green * 10U > (uint32_t)c->blue * 13U) {
        return COLOR_GREEN; /* Ball 3 */
    }
    return COLOR_NONE;
}
