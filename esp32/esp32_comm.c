#include "esp32_comm.h"
#include <rtdevice.h>
#include <board.h>
#include <string.h>

/* 静态变量，仅在本文件可见 */
static rt_device_t esp32_uart = RT_NULL;
static rt_thread_t esp32_thread = RT_NULL;
static esp32_result_cb_t user_callback = RT_NULL;

/* 接收缓冲区 */
static char recv_buffer[ESP32_RECV_BUF_SIZE];

/**
 * @brief 注册回调函数，用于将结果传递给主业务逻辑
 */
void esp32_register_callback(esp32_result_cb_t cb)
{
    user_callback = cb;
}

/**
 * @brief 串口接收处理线程
 */
static void esp32_thread_entry(void *parameter)
{
    rt_size_t read_len = 0;
    char temp_char;

    while (1)
    {
        // 1. 从串口读取一个字节（阻塞读取，等待时间设为 10ms）
        // 这样可以避免一直占用CPU，同时能及时响应数据
        read_len = rt_device_read(esp32_uart, 0, &temp_char, 1);

        if (read_len > 0)
        {
            // 2. 简单的换行符处理
            // ESP32 发送的是 "xxx\n"，我们遇到 '\n' 或 '\r' 就认为一句话说完了
            if (temp_char == '\n' || temp_char == '\r')
            {
                // 确保字符串有结束符
                recv_buffer[0] = '\0';

                // 3. 简单过滤空行
                // (实际项目中如果需要更严谨，可以在这里做字符串去空格处理)

                // 4. 调用回调函数处理结果
                if (user_callback != NULL)
                {
                    // 注意：这里传入的是接收到的字符串
                    // 如果 recv_buffer 里有残留数据，需要在上面的逻辑里完善拼接
                    // 为了演示简单，这里假设数据很短，直接打印收到的单字节拼接逻辑较复杂，
                    // 下面提供一个更稳健的 "行缓冲" 写法。
                }
            }
            else
            {
                // 5. 拼接字符串 (简易版行缓冲)
                // 注意：这是一个非常简易的实现，生产环境建议用 ringbuffer
                static uint16_t buf_index = 0;
                if (buf_index < (ESP32_RECV_BUF_SIZE - 1))
                {
                    recv_buffer[buf_index++] = temp_char;
                    recv_buffer[buf_index] = '\0'; // 保持字符串结束
                }
                else
                {
                    // 缓冲区溢出，重置
                    buf_index = 0;
                    recv_buffer[0] = '\0';
                }
            }
        }
    }
}

// 修正后的更稳健的线程逻辑
static void esp32_thread_entry_robust(void *parameter)
{
    char temp_char;
    rt_size_t read_len;
    rt_uint16_t buf_index = 0;

    while (1)
    {
        rt_thread_mdelay(5);
        read_len = rt_device_read(esp32_uart, 0, &temp_char, 1);

        if (read_len > 0)
        {
            if (temp_char == '\n' || temp_char == '\r')
            {
                if (buf_index > 0) // 只有当缓冲区有数据时才处理
                {
                    recv_buffer[buf_index] = '\0'; // 加上结束符

                    // 打印调试信息
                    rt_kprintf("[ESP32] Received: %s\n", recv_buffer);

                    // 调用用户回调
                    if (user_callback != NULL)
                    {
                        user_callback(recv_buffer);
                    }

                    // 清空缓冲区索引，准备接收下一行
                    buf_index = 0;
                }
            }
            else
            {
                // 正常字符存入缓冲区
                if (buf_index < (ESP32_RECV_BUF_SIZE - 1))
                {
                    recv_buffer[buf_index++] = temp_char;
                }
                else
                {
                    // 防止溢出：如果一行太长，强制截断并处理
                    recv_buffer[buf_index] = '\0';
                    rt_kprintf("[ESP32] Warning: Line too long, truncating.\n");
                    if (user_callback != NULL) user_callback(recv_buffer);
                    buf_index = 0;
                }
            }
        }
        else
        {
            // 没有数据时，让出CPU时间片，防止看门狗复位
            rt_thread_mdelay(1);
        }
    }
}

/**
 * @brief 初始化函数
 */
void esp32_comm_init(void)
{
    /* 1. 查找串口设备 */
    esp32_uart = rt_device_find(ESP32_UART_NAME);
    if (!esp32_uart)
    {
        rt_kprintf("[ESP32] Error: UART device %s not found!\n", ESP32_UART_NAME);
        return;
    }

    /* 2. 配置串口参数 */
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
    config.baud_rate = ESP32_UART_BAUDRATE;
    config.bufsz     = 128; // 硬件缓冲区大小
    // 默认 8N1，无需额外配置

    if (rt_device_open(esp32_uart, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX) != RT_EOK)
    {
        rt_kprintf("[ESP32] Error: Failed to open UART device!\n");
        return;
    }

    rt_device_control(esp32_uart, RT_DEVICE_CTRL_CONFIG, &config);

    /* 3. 创建并启动线程 */
    esp32_thread = rt_thread_create("esp32_rx",
                                    esp32_thread_entry_robust,
                                    RT_NULL,
                                    1024,   // 栈大小
                                    15,     // 优先级 (比 main 低一点，比 idle 高)
                                    10);    // 时间片

    if (esp32_thread != RT_NULL)
    {
        rt_thread_startup(esp32_thread);
        rt_kprintf("[ESP32] Init Success! Waiting for data...\n");
    }
    else
    {
        rt_kprintf("[ESP32] Error: Failed to create thread!\n");
    }
}

/* 使用 MSHP 命令导出到 msh 控制台，方便调试 */
MSH_CMD_EXPORT(esp32_comm_init, Initialize ESP32 Communication);
