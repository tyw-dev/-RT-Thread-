/**
 * @file    jq6500.c
 * @brief   JQ6500语音模块简化驱动源文件
 */

#include "jq6500.h"

static jq6500_device_t *jq6500_dev = RT_NULL;

/**
 * @brief 发送命令到JQ6500
 * @param cmd_buf 命令缓冲区
 * @param cmd_len 命令长度
 * @return RT_EOK 成功，其他失败
 */
static rt_err_t jq6500_send_cmd(uint8_t *cmd_buf, uint8_t cmd_len)
{
    rt_size_t len;

    if (jq6500_dev == RT_NULL || jq6500_dev->uart_dev == RT_NULL)
    {
        rt_kprintf("[JQ6500] Device not initialized!\n");
        return -RT_ERROR;
    }

    /* 互斥锁保护 */
    if (jq6500_dev->mutex)
    {
        rt_mutex_take(jq6500_dev->mutex, RT_WAITING_FOREVER);
    }

    /* 发送命令 */
    len = rt_device_write(jq6500_dev->uart_dev, 0, cmd_buf, cmd_len);

    if (jq6500_dev->mutex)
    {
        rt_mutex_release(jq6500_dev->mutex);
    }

    if (len != cmd_len)
    {
        rt_kprintf("[JQ6500] Send command failed! (len=%d/%d)\n", len, cmd_len);
        return -RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief 初始化JQ6500模块
 * @param uart_name 串口设备名称(如"uart5")
 * @return RT_EOK 成功，其他失败
 */
rt_err_t jq6500_init(const char *uart_name)
{
    rt_device_t uart_dev;
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;

    /* 查找串口设备 */
    uart_dev = rt_device_find(uart_name);
    if (uart_dev == RT_NULL)
    {
        rt_kprintf("[JQ6500] UART device '%s' not found!\n", uart_name);
        return -RT_ERROR;
    }

    /* 配置串口参数：9600波特率，8数据位，1停止位，无校验 */
    config.baud_rate = BAUD_RATE_9600;
    config.data_bits = DATA_BITS_8;
    config.stop_bits = STOP_BITS_1;
    config.parity = PARITY_NONE;
    config.bufsz = 64;

    /* 打开串口设备 */
    if (rt_device_open(uart_dev, RT_DEVICE_FLAG_RDWR) != RT_EOK)
    {
        rt_kprintf("[JQ6500] Failed to open UART device!\n");
        return -RT_ERROR;
    }

    /* 配置串口参数 */
    rt_device_control(uart_dev, RT_DEVICE_CTRL_CONFIG, &config);

    /* 分配设备结构体内存 */
    jq6500_dev = (jq6500_device_t *)rt_malloc(sizeof(jq6500_device_t));
    if (jq6500_dev == RT_NULL)
    {
        rt_kprintf("[JQ6500] Failed to allocate memory!\n");
        rt_device_close(uart_dev);
        return -RT_ENOMEM;
    }

    /* 初始化设备结构体 */
    jq6500_dev->uart_dev = uart_dev;
    jq6500_dev->volume = JQ6500_DEFAULT_VOLUME;

    /* 创建互斥锁 */
    jq6500_dev->mutex = rt_mutex_create("jq6500_mtx", RT_IPC_FLAG_FIFO);
    if (jq6500_dev->mutex == RT_NULL)
    {
        rt_kprintf("[JQ6500] Failed to create mutex!\n");
        rt_free(jq6500_dev);
        rt_device_close(uart_dev);
        return -RT_ERROR;
    }

    /* 设置默认音量 */
    jq6500_set_volume(JQ6500_DEFAULT_VOLUME);

    rt_kprintf("[JQ6500] Initialized successfully (UART: %s)\n", uart_name);

    return RT_EOK;
}

/**
 * @brief 播放指定索引的音频文件
 * @param song_index 歌曲索引(从1开始)
 * @return RT_EOK 成功，其他失败
 */
rt_err_t jq6500_play(uint16_t song_index)
{
    uint8_t command[6];

    if (jq6500_dev == RT_NULL)
    {
        rt_kprintf("[JQ6500] Device not initialized!\n");
        return -RT_ERROR;
    }

    /* 限制索引范围 */
    if (song_index < 1 || song_index > JQ6500_SONG_INDEX_MAX)
    {
        rt_kprintf("[JQ6500] Invalid song index: %d (1-%d)\n",
                   song_index, JQ6500_SONG_INDEX_MAX);
        return -RT_ERROR;
    }

    /* 构建命令：7E 04 03 HI LO EF */
    command[0] = 0x7E;                    /* 起始字节 */
    command[1] = 0x04;                    /* 数据长度 */
    command[2] = JQ6500_CMD_PLAY_INDEX;   /* 命令：指定索引播放 */
    command[3] = (uint8_t)(song_index >> 8);  /* 索引高位 */
    command[4] = (uint8_t)song_index;         /* 索引低位 */
    command[5] = 0xEF;                    /* 结束字节 */

    rt_kprintf("[JQ6500] Playing song index: %d\n", song_index);

    return jq6500_send_cmd(command, sizeof(command));
}

/**
 * @brief 设置音量
 * @param volume 音量值(0-30)
 * @return RT_EOK 成功，其他失败
 */
rt_err_t jq6500_set_volume(uint8_t volume)
{
    uint8_t command[5];

    if (jq6500_dev == RT_NULL)
    {
        rt_kprintf("[JQ6500] Device not initialized!\n");
        return -RT_ERROR;
    }

    /* 限制音量范围 */
    if (volume > 30)
    {
        volume = 30;
    }

    /* 构建命令：7E 03 06 VOL EF */
    command[0] = 0x7E;                    /* 起始字节 */
    command[1] = 0x03;                    /* 数据长度 */
    command[2] = JQ6500_CMD_SET_VOLUME;   /* 命令：设置音量 */
    command[3] = volume;                  /* 音量值(0-30) */
    command[4] = 0xEF;                    /* 结束字节 */

    jq6500_dev->volume = volume;
    rt_kprintf("[JQ6500] Set volume to: %d\n", volume);

    return jq6500_send_cmd(command, sizeof(command));
}

/**
 * @brief 停止播放
 * @return RT_EOK 成功，其他失败
 */
rt_err_t jq6500_stop(void)
{
    uint8_t command[4] = {0x7E, 0x02, 0x16, 0xEF};

    if (jq6500_dev == RT_NULL)
    {
        return -RT_ERROR;
    }

    rt_kprintf("[JQ6500] Stop playing\n");

    return jq6500_send_cmd(command, sizeof(command));
}

/**
 * @brief 芯片复位
 * @return RT_EOK 成功，其他失败
 */
rt_err_t jq6500_reset(void)
{
    uint8_t command[4];

    if (jq6500_dev == RT_NULL)
    {
        rt_kprintf("[JQ6500] Device not initialized!\n");
        return -RT_ERROR;
    }

    /* 构建复位命令：7E 02 0C EF */
    command[0] = 0x7E;                    /* 起始字节 */
    command[1] = 0x02;                    /* 数据长度 */
    command[2] = JQ6500_CMD_RESET;        /* 命令：芯片复位 */
    command[3] = 0xEF;                    /* 结束字节 */

    rt_kprintf("[JQ6500] Resetting chip...\n");

    rt_err_t ret = jq6500_send_cmd(command, sizeof(command));

    if (ret == RT_EOK)
    {
        rt_kprintf("[JQ6500] Chip reset command sent successfully\n");
        /* 复位后等待芯片重新初始化 */
        rt_thread_mdelay(500);
        /* 重新设置音量 */
        jq6500_set_volume(jq6500_dev->volume);
    }

    return ret;
}
