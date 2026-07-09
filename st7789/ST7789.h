#ifndef __ST7789_H__
#define __ST7789_H__

#include <rtthread.h>
#include <rtdevice.h>
#include <stdint.h>
#include <string.h>

// ================= 用户配置区 =================
// 屏幕分辨率 240*320
#define ST7789_WIDTH        240
#define ST7789_HEIGHT       320

// SPI设备名称（根据你的RT-Thread配置修改）
#define ST7789_SPI_BUS      "spi2"      // SPI总线名称
#define ST7789_SPI_DEVICE   "spi20"     // SPI设备名称（片选0）

// 引脚定义（根据你的硬件连接修改）
#define ST7789_CS_PIN       GET_PIN(B, 12)  // PB12
#define ST7789_DC_PIN       GET_PIN(B, 2)   // PB2
#define ST7789_RST_PIN      GET_PIN(B, 0)   // PB0
// =================================================

// 颜色定义 (RGB565)
#define WHITE       0xFFFF
#define BLACK       0x0000
#define BLUE        0x001F
#define RED         0xF800
#define GREEN       0x07E0
#define CYAN        0x07FF
#define MAGENTA     0xF81F
#define YELLOW      0xFFE0
#define GRAY        0x8430

// 函数声明
void st7789_init(void);
void st7789_clear(uint16_t color);
void st7789_draw_pixel(uint16_t x, uint16_t y, uint16_t color);
void st7789_fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
void st7789_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);
void st7789_draw_image(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t *data);

// 注册到设备框架的函数
rt_err_t st7789_register(const char *name);

// 在 ST7789.h 中添加以下函数声明

/* 字符串显示函数 */
void ST7789_ShowString(uint16_t x, uint16_t y, const char *str, uint16_t color, uint16_t bgcolor, uint8_t size);
void ST7789_ShowChar(uint16_t x, uint16_t y, char c, uint16_t color, uint16_t bgcolor, uint8_t size);

// 为了兼容原来的函数名，可以添加宏定义
#define LCD_ShowString16x26(x, y, str, color, bgcolor, size) ST7789_ShowString(x, y, str, color, bgcolor, size)

#endif
