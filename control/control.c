#include "control.h"
#include <rtdbg.h>
#include "fan.h"

// ====== 保持向后兼容的变量 ======
volatile control_mode_t control_mode = CONTROL_MODE_AUTO;
rt_mutex_t control_mutex = RT_NULL;
manual_control_t manual_control = {0};

// ====== 设备独立的控制模式（新增） ======
volatile device_mode_t rgb_led_mode = DEVICE_MODE_AUTO;
volatile device_mode_t fan_mode = DEVICE_MODE_AUTO;
volatile device_mode_t pump_mode = DEVICE_MODE_AUTO;
volatile device_mode_t sg90_mode = DEVICE_MODE_AUTO;

// 风扇APP控制模式
static fan_control_mode_t fan_app_control_mode = FAN_MODE_AUTO;

// 控制模块初始化
void control_init(void)
{
    if (control_mutex == RT_NULL)
    {
        control_mutex = rt_mutex_create("control_mutex", RT_IPC_FLAG_FIFO);
        if (control_mutex == RT_NULL)
        {
            LOG_E("Failed to create control mutex!");
        }
        else
        {
            LOG_I("Control module initialized");
            LOG_I("Global mode: %s", control_mode == CONTROL_MODE_AUTO ? "AUTO" : "MANUAL");
            LOG_I("Device modes: RGB LED=%s, Fan=%s, Pump=%s, SG90=%s",
                  rgb_led_mode == DEVICE_MODE_AUTO ? "AUTO" : "MANUAL",
                  fan_mode == DEVICE_MODE_AUTO ? "AUTO" : "MANUAL",
                  pump_mode == DEVICE_MODE_AUTO ? "AUTO" : "MANUAL",
                  sg90_mode == DEVICE_MODE_AUTO ? "AUTO" : "MANUAL");
        }
    }
}

// 设备控制模式设置函数（新增）
void set_rgb_led_mode(device_mode_t mode)
{
    if (control_mutex == RT_NULL) return;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    rgb_led_mode = mode;
    // 可选：更新全局模式（用于向后兼容）
//    if (mode == DEVICE_MODE_AUTO) control_mode = CONTROL_MODE_AUTO;
//    else control_mode = CONTROL_MODE_MANUAL;
    rt_mutex_release(control_mutex);
    LOG_I("RGB LED mode set to: %s", mode == DEVICE_MODE_AUTO ? "AUTO" : "MANUAL");
}

void set_fan_mode(device_mode_t mode)
{
    if (control_mutex == RT_NULL) return;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    fan_mode = mode;
    rt_mutex_release(control_mutex);
    LOG_I("Fan mode set to: %s", mode == DEVICE_MODE_AUTO ? "AUTO" : "MANUAL");
}

void set_pump_mode(device_mode_t mode)
{
    if (control_mutex == RT_NULL) return;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    pump_mode = mode;
    rt_mutex_release(control_mutex);
    LOG_I("Pump mode set to: %s", mode == DEVICE_MODE_AUTO ? "AUTO" : "MANUAL");
}

void set_sg90_mode(device_mode_t mode)
{
    if (control_mutex == RT_NULL) return;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    sg90_mode = mode;
    rt_mutex_release(control_mutex);
    LOG_I("SG90 mode set to: %s", mode == DEVICE_MODE_AUTO ? "AUTO" : "MANUAL");
}

// 设备控制模式获取函数（新增）
device_mode_t get_rgb_led_mode(void)
{
    device_mode_t mode;
    if (control_mutex == RT_NULL) return rgb_led_mode;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    mode = rgb_led_mode;
    rt_mutex_release(control_mutex);
    return mode;
}

device_mode_t get_fan_mode(void)
{
    device_mode_t mode;
    if (control_mutex == RT_NULL) return fan_mode;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    mode = fan_mode;
    rt_mutex_release(control_mutex);
    return mode;
}

device_mode_t get_pump_mode(void)
{
    device_mode_t mode;
    if (control_mutex == RT_NULL) return pump_mode;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    mode = pump_mode;
    rt_mutex_release(control_mutex);
    return mode;
}

device_mode_t get_sg90_mode(void)
{
    device_mode_t mode;
    if (control_mutex == RT_NULL) return sg90_mode;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    mode = sg90_mode;
    rt_mutex_release(control_mutex);
    return mode;
}

// 切换全局控制模式（保持向后兼容）
void control_switch_mode(control_mode_t mode)
{
    if (control_mutex == RT_NULL) return;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    if (control_mode != mode)
    {
        control_mode = mode;
        // 可选：同步更新所有设备的模式
        if (mode == CONTROL_MODE_AUTO) {
            rgb_led_mode = DEVICE_MODE_AUTO;
            fan_mode = DEVICE_MODE_AUTO;
            pump_mode = DEVICE_MODE_AUTO;
            sg90_mode = DEVICE_MODE_AUTO;
        }
        LOG_I("Global control mode switched to %s",
              mode == CONTROL_MODE_AUTO ? "AUTO" : "MANUAL");
    }
    rt_mutex_release(control_mutex);
}

// 手动控制接口实现（保持不变）
void manual_set_led(rt_bool_t state)
{
    if (control_mutex == RT_NULL) return;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    manual_control.led_state = state;
    rt_mutex_release(control_mutex);
}

void manual_set_fan(rt_bool_t state)
{
    if (control_mutex == RT_NULL) return;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    manual_control.fan_state = state;
    rt_mutex_release(control_mutex);
}

void manual_set_pump(rt_bool_t state)
{
    if (control_mutex == RT_NULL) return;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    manual_control.pump_state = state;
    rt_mutex_release(control_mutex);
}

void manual_set_sg90_angle(int angle)
{
    if (control_mutex == RT_NULL) return;
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    manual_control.sg90_angle = angle;
    rt_mutex_release(control_mutex);
}

// -------------------------- 修改后的风扇APP控制接口 --------------------------

void app_set_fan_control(int fan_cmd)
{
    if (control_mutex == RT_NULL) return;

    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);

    switch (fan_cmd)
    {
        case FAN_MODE_OFF:  // 手动关闭
            fan_mode = DEVICE_MODE_MANUAL;      // 只设置风扇模式
            manual_control.fan_state = RT_FALSE;
            fan_app_control_mode = FAN_MODE_OFF;
            LOG_I("[FAN APP] Manual OFF command received (Fan mode: MANUAL)");
            break;

        case FAN_MODE_ON:   // 手动开启
            fan_mode = DEVICE_MODE_MANUAL;      // 只设置风扇模式
            manual_control.fan_state = RT_TRUE;
            fan_app_control_mode = FAN_MODE_ON;
            LOG_I("[FAN APP] Manual ON command received (Fan mode: MANUAL)");
            break;

        case FAN_MODE_AUTO: // 自动模式
            fan_mode = DEVICE_MODE_AUTO;        // 只设置风扇模式
            fan_app_control_mode = FAN_MODE_AUTO;
            LOG_I("[FAN APP] Auto mode command received (Fan mode: AUTO)");
            break;

        default:
            LOG_W("[FAN APP] Unknown fan command: %d", fan_cmd);
            break;
    }

    rt_mutex_release(control_mutex);
}

fan_control_mode_t get_fan_app_control_mode(void)
{
    fan_control_mode_t mode;
    if (control_mutex == RT_NULL) return fan_app_control_mode;
    rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
    mode = fan_app_control_mode;
    rt_mutex_release(control_mutex);
    return mode;
}

rt_bool_t get_fan_actual_state(void)
{
    return fan_get_state();
}

INIT_APP_EXPORT(control_init);
