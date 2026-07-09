#ifndef __ESP32_COMM_H__
#define __ESP32_COMM_H__

#include <rtthread.h>

/* 配置项：根据你的硬件修改 */
#define ESP32_UART_NAME       "uart3"   // 连接ESP32的串口设备名
#define ESP32_UART_BAUDRATE   115200    // 波特率

/* 最大接收长度 */
#define ESP32_RECV_BUF_SIZE   64

/*
 * @brief 初始化函数
 * 创建线程并打开串口
 */
void esp32_comm_init(void);

/*
 * @brief 获取识别结果的回调函数类型定义
 * 用户可以在主程序中注册这个回调来处理结果
 */
typedef void (*esp32_result_cb_t)(const char* result);

/*
 * @brief 注册回调函数
 */
void esp32_register_callback(esp32_result_cb_t cb);

#endif
