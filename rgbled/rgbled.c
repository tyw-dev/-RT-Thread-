#include "rgbled.h"
#include <rtdevice.h>

/**
 * @brief 初始化RGB LED模块的GPIO引脚（RT-Thread版本）
 */
void rgb_led_init(void) {
    // 设置RGB引脚为输出模式
    rt_pin_mode(RGB_LED_PIN_R, PIN_MODE_OUTPUT);
    rt_pin_mode(RGB_LED_PIN_G, PIN_MODE_OUTPUT);
    rt_pin_mode(RGB_LED_PIN_B, PIN_MODE_OUTPUT);

    // 默认关闭所有LED
    rgb_led_turn_off();

    rt_kprintf("[RGB LED] Initialized successfully\n");
}

/**
 * @brief 设置RGB LED的颜色
 * @param red: 红色值 (0-255，0=熄灭，非0=点亮)
 * @param green: 绿色值 (0-255)
 * @param blue: 蓝色值 (0-255)
 */
void rgb_led_set_color(uint8_t red, uint8_t green, uint8_t blue) {
    // 假设共阳极RGB LED，低电平点亮
    rt_pin_write(RGB_LED_PIN_R, (red > 0) ? PIN_LOW : PIN_HIGH);
    rt_pin_write(RGB_LED_PIN_G, (green > 0) ? PIN_LOW : PIN_HIGH);
    rt_pin_write(RGB_LED_PIN_B, (blue > 0) ? PIN_LOW : PIN_HIGH);
}

/**
 * @brief 设置白色灯光（红绿蓝全亮）
 */
void rgb_led_set_white(void) {
    rgb_led_set_color(255, 255, 255);
}

/**
 * @brief 关闭RGB LED
 */
void rgb_led_turn_off(void) {
    rt_pin_write(RGB_LED_PIN_R, PIN_HIGH);
    rt_pin_write(RGB_LED_PIN_G, PIN_HIGH);
    rt_pin_write(RGB_LED_PIN_B, PIN_HIGH);
}
