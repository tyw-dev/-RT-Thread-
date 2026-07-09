#ifndef RGBLED_H
#define RGBLED_H

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

// 使用RT-Thread的GPIO引脚定义方式
#define RGB_LED_PIN_R    GET_PIN(C, 6)  // PC6
#define RGB_LED_PIN_G    GET_PIN(C, 7)  // PC7
#define RGB_LED_PIN_B    GET_PIN(C, 9)  // PC9

// 函数声明
void rgb_led_init(void);
void rgb_led_set_color(uint8_t red, uint8_t green, uint8_t blue);
void rgb_led_turn_off(void);
void rgb_led_set_white(void);

#endif // RGBLED_H
