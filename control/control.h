#ifndef _CONTROL_H_
#define _CONTROL_H_

#include <rtthread.h>
#include <rtdef.h>

// ====== 保持向后兼容 ======
// 原有控制模式枚举（保持原有名称）
typedef enum {
    CONTROL_MODE_AUTO = 0,    // 自动模式：设备由传感器逻辑控制
    CONTROL_MODE_MANUAL       // 手动模式：设备由APP命令直接控制
} control_mode_t;

// ====== 新增：设备独立的控制模式 ======
typedef enum {
    DEVICE_MODE_AUTO = 0,    // 自动模式：设备由传感器逻辑控制
    DEVICE_MODE_MANUAL       // 手动模式：设备由APP命令直接控制
} device_mode_t;

// 风扇控制模式（用于APP控制）
typedef enum {
    FAN_MODE_OFF = 0,     // 手动关闭
    FAN_MODE_ON = 1,      // 手动开启
    FAN_MODE_AUTO = 2     // 自动模式
} fan_control_mode_t;

// 全局控制模式变量（向后兼容）
extern volatile control_mode_t control_mode;
extern rt_mutex_t control_mutex;

// 设备独立的控制模式（新增）
extern volatile device_mode_t rgb_led_mode;
extern volatile device_mode_t fan_mode;
extern volatile device_mode_t pump_mode;
extern volatile device_mode_t sg90_mode;

// 手动控制状态结构体
typedef struct {
    rt_bool_t led_state;      // RGB LED状态
    rt_bool_t fan_state;      // 风扇状态（手动模式时使用）
    rt_bool_t pump_state;     // 水泵状态
    int sg90_angle;           // 舵机角度
} manual_control_t;

// 全局手动控制状态变量
extern manual_control_t manual_control;

// -------------------------- 设备控制模式设置（新增） --------------------------

void set_rgb_led_mode(device_mode_t mode);
void set_fan_mode(device_mode_t mode);
void set_pump_mode(device_mode_t mode);
void set_sg90_mode(device_mode_t mode);

device_mode_t get_rgb_led_mode(void);
device_mode_t get_fan_mode(void);
device_mode_t get_pump_mode(void);
device_mode_t get_sg90_mode(void);

// -------------------------- 手动控制接口声明 --------------------------

void manual_set_led(rt_bool_t state);
void manual_set_fan(rt_bool_t state);
void manual_set_pump(rt_bool_t state);
void manual_set_sg90_angle(int angle);

// -------------------------- 风扇APP控制接口 --------------------------

/**
 * @brief 处理来自APP的风扇控制命令
 * @param fan_cmd 风扇控制命令 (0:关闭, 1:开启, 2:自动)
 * @note 此函数只设置风扇的模式和状态，不影响其他设备
 */
void app_set_fan_control(int fan_cmd);

/**
 * @brief 获取当前风扇APP控制模式
 * @return 当前风扇控制模式 (FAN_MODE_OFF/FAN_MODE_ON/FAN_MODE_AUTO)
 */
fan_control_mode_t get_fan_app_control_mode(void);

/**
 * @brief 获取当前风扇实际状态（供OneNET上报使用）
 * @return RT_TRUE:风扇开启, RT_FALSE:风扇关闭
 */
rt_bool_t get_fan_actual_state(void);

#endif /* _CONTROL_H_ */
