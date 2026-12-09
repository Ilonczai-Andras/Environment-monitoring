/**
 * Private configuration file for the SSD1306 library.
 * Based on ssd1306_conf_template.h, set up for the NUCLEO-L452RE.
 */

#ifndef __SSD1306_CONF_H__
#define __SSD1306_CONF_H__

// Choose a microcontroller family
#define STM32L4

// Choose a bus
#define SSD1306_USE_I2C

// I2C Configuration
#define SSD1306_I2C_PORT        hi2c1
#define SSD1306_I2C_ADDR        (0x3C << 1)

// Mirror the screen if needed
// #define SSD1306_MIRROR_VERT
// #define SSD1306_MIRROR_HORIZ

// Set inverse color if needed
// #define SSD1306_INVERSE_COLOR

// Include only needed fonts
#define SSD1306_INCLUDE_FONT_7x10
#define SSD1306_INCLUDE_FONT_11x18

// Screen size: default is 128 x 64.
// Uncomment and change only if your display is different (e.g. 128 x 32).
// #define SSD1306_WIDTH           128
// #define SSD1306_HEIGHT          32

#endif /* __SSD1306_CONF_H__ */
