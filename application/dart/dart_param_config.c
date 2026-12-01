/**
 ****************************(C) COPYRIGHT 2024 Polarbear****************************
 * @file       dart_param_config.c/h
 * @brief      飞镖参数在线配置模块实现
 * @note       参考led_diagnostics的实现思路
 *
 * @history
 *  Version    Date            Author          Modification
 *  V1.0.0     2026-04-xx      Assistant       1. done
 *
 @verbatim
 ==============================================================================

 ==============================================================================
 @endverbatim
 ****************************(C) COPYRIGHT 2024 Polarbear****************************
*/

#include "dart_param_config.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "usbd_cdc_if.h"
#include "usb_device.h"

/* ======================== Private Constants ======================== */
#define PARAM_CMD_PREFIX "DART_PARAM"
#define PARAM_ACK_PREFIX "DART_PARAM_ACK"
#define PARAM_STATUS_PREFIX "DART_PARAM_STATUS"

#define RX_LINE_MAX_LEN 64
#define TX_REPORT_MAX_LEN 64

/* ======================== Global Variables ======================== */

// 全局参数配置结构体（使用volatile确保实时读取）
volatile DartParamConfig_t DART_PARAM_CONFIG;

/* ======================== Private Variables ======================== */

// USB发送缓冲区
static uint8_t tx_report_buffer[TX_REPORT_MAX_LEN];

// USB接收缓冲区（用于解析命令行）
static char rx_line_buffer[RX_LINE_MAX_LEN];
static size_t rx_line_length = 0;
static bool rx_discard_line = false;

// 上次发送状态的时间戳
static uint32_t last_report_time = 0;
static uint8_t report_param_index = 0;  // 轮询发送的参数索引

/* ======================== Private Functions ======================== */

/**
 * @brief  解析并应用参数配置命令
 * @param  line: 命令行字符串
 * @param  length: 字符串长度
 * @note   命令格式：DART_PARAM <id> <value>
 */
static void ParseAndApplyCommand(const char *line, size_t length)
{
    // 检查命令前缀
    if (length < 15 || memcmp(line, PARAM_CMD_PREFIX, 10) != 0) {
        return;
    }

    // 跳过 "DART_PARAM "
    const char *p = line + 11;

    // 解析参数ID
    int param_id = atoi(p);
    if (param_id <= 0) {
        return;
    }

    // 跳过ID，找到空格
    while (*p != ' ' && *p != '\0') p++;
    if (*p == '\0') return;
    p++;  // 跳过空格

    // 解析参数值
    float value = (float)atof(p);

    // 应用参数
    if (DartParamConfigSet((DartParamId_e)param_id, value) == 0) {
        // 发送ACK确认
        int len = snprintf((char *)tx_report_buffer, TX_REPORT_MAX_LEN,
                          "%s %d %.6f\n", PARAM_ACK_PREFIX, param_id, value);
        if (len > 0 && len < TX_REPORT_MAX_LEN) {
            CDC_Transmit_FS(tx_report_buffer, (uint16_t)len);
        }
    }
}

/**
 * @brief  USB接收回调函数（需在usbd_cdc_if.c中调用）
 * @param  buf: 接收数据缓冲区
 * @param  len: 数据长度
 */
static void UsbReceiveCallback(uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        uint8_t ch = buf[i];

        if (ch == '\n' || ch == '\r') {
            // 收到换行符，处理当前行
            if (!rx_discard_line && rx_line_length > 0) {
                rx_line_buffer[rx_line_length] = '\0';
                ParseAndApplyCommand(rx_line_buffer, rx_line_length);
            }
            rx_line_length = 0;
            rx_discard_line = false;
        } else if (rx_line_length < RX_LINE_MAX_LEN - 1) {
            // 添加字符到缓冲区
            rx_line_buffer[rx_line_length++] = (char)ch;
        } else {
            // 缓冲区满，丢弃当前行
            rx_discard_line = true;
        }
    }
}

/* ======================== Public Functions ======================== */

/**
 * @brief  初始化飞镖参数配置（使用默认值）
 */
void DartParamConfigInit(void)
{
    // Trans PID参数
    DART_PARAM_CONFIG.dart_speed_pid_kp = DART_SPEED_PID_KP;
    DART_PARAM_CONFIG.dart_speed_pid_ki = DART_SPEED_PID_KI;
    DART_PARAM_CONFIG.dart_speed_pid_kd = DART_SPEED_PID_KD;
    DART_PARAM_CONFIG.dart_angel_pid_kp = DART_ANGEL_PID_KP;
    DART_PARAM_CONFIG.dart_angel_pid_ki = DART_ANGEL_PID_KI;
    DART_PARAM_CONFIG.dart_angel_pid_kd = DART_ANGEL_PID_KD;

    // Feed PID参数
    DART_PARAM_CONFIG.feed_speed_pid_kp = FEED_SPEED_PID_KP;
    DART_PARAM_CONFIG.feed_speed_pid_ki = FEED_SPEED_PID_KI;
    DART_PARAM_CONFIG.feed_speed_pid_kd = FEED_SPEED_PID_KD;
    DART_PARAM_CONFIG.feed_angel_pid_kp = FEED_ANGEL_PID_KP;
    DART_PARAM_CONFIG.feed_angel_pid_ki = FEED_ANGEL_PID_KI;
    DART_PARAM_CONFIG.feed_angel_pid_kd = FEED_ANGEL_PID_KD;

    // Chassis PID参数
    DART_PARAM_CONFIG.chassis_speed_pid_kp = CHASSIS_SPEED_PID_KP;
    DART_PARAM_CONFIG.chassis_speed_pid_ki = CHASSIS_SPEED_PID_KI;
    DART_PARAM_CONFIG.chassis_speed_pid_kd = CHASSIS_SPEED_PID_KD;
    DART_PARAM_CONFIG.chassis_angel_pid_kp = CHASSIS_ANGEL_PID_KP;
    DART_PARAM_CONFIG.chassis_angel_pid_ki = CHASSIS_ANGEL_PID_KI;
    DART_PARAM_CONFIG.chassis_angel_pid_kd = CHASSIS_ANGEL_PID_KD;

    // 运动参数
    DART_PARAM_CONFIG.dart_speed = DART_SPEED;
    DART_PARAM_CONFIG.arrive_threshold = ARRIVE_THRESHOLD;
    DART_PARAM_CONFIG.trans_delta_max = TRANS_DELTA_MAX;
    DART_PARAM_CONFIG.feed_delta_max = TRANS_DELTA_MAX;  // 使用TRANS_DELTA_MAX作为默认值

#if DART_TRANS_ANGLE_TEST
    // 视觉瞄准参数
    DART_PARAM_CONFIG.camera_fx_px = DART_TRANS_TEST_CAMERA_FX_PX;
    DART_PARAM_CONFIG.angle_gain = DART_TRANS_TEST_ANGLE_GAIN;
    DART_PARAM_CONFIG.arrive_angle = DART_TRANS_TEST_ARRIVE_ANGLE;
    DART_PARAM_CONFIG.max_speed = DART_TRANS_TEST_MAX_SPEED;
    DART_PARAM_CONFIG.manual_max_speed = DART_TRANS_TEST_MANUAL_MAX_SPEED;
#endif

    // 延时参数
    DART_PARAM_CONFIG.feed_delay_ms = 3000;
    DART_PARAM_CONFIG.trans_delay_ms = 3000;

    // Feed角度控制（默认值来自dart_main.c）
    DART_PARAM_CONFIG.feed_angle_step1 = 11.0f / 2.0f;  // 11*PI/2
    DART_PARAM_CONFIG.feed_angle_step2 = 7.0f / 2.0f;   // 7*PI/2
    DART_PARAM_CONFIG.feed_angle_step3 = -9.0f;         // -9*PI

    // Trans角度控制
    DART_PARAM_CONFIG.trans_angle_step1 = 2.0f;   // 2*PI
    DART_PARAM_CONFIG.trans_angle_step2 = -2.0f;  // -2*PI

    // Chassis角度控制
    DART_PARAM_CONFIG.chassis_angle_target = 0.0f;  // 0*PI

    // Shoot速度控制（默认值来自robot_param_dart.h）
    DART_PARAM_CONFIG.shoot_speed_front = SHOOT_READY_SPEED_FRONT;
    DART_PARAM_CONFIG.shoot_speed_mid = SHOOT_READY_SPEED_MID;
    DART_PARAM_CONFIG.shoot_speed_rear = SHOOT_READY_SPEED_REAR;

    rx_line_length = 0;
    rx_discard_line = false;
    last_report_time = 0;
    report_param_index = 0;
}

/**
 * @brief  处理USB接收到的参数配置命令
 * @param  rx_data: 接收到的数据缓冲区
 * @param  length: 数据长度
 */
void DartParamConfigReceive(uint8_t *rx_data, uint32_t length)
{
    UsbReceiveCallback(rx_data, length);
}

/**
 * @brief  定期发送参数配置状态
 * @note   每250ms发送一次当前参数值（轮询发送）
 */
void DartParamConfigReport(void)
{
    uint32_t now = HAL_GetTick();
    if (now - last_report_time < 250) {
        return;  // 未到发送时间
    }
    last_report_time = now;

    // 轮询发送不同参数（避免一次发送太多数据）
    int param_id = 0;
    float value = 0.0f;

    switch (report_param_index) {
        case 0: param_id = PARAM_DART_SPEED_PID_KP; value = DART_PARAM_CONFIG.dart_speed_pid_kp; break;
        case 1: param_id = PARAM_DART_ANGEL_PID_KP; value = DART_PARAM_CONFIG.dart_angel_pid_kp; break;
        case 2: param_id = PARAM_FEED_SPEED_PID_KP; value = DART_PARAM_CONFIG.feed_speed_pid_kp; break;
        case 3: param_id = PARAM_CHASSIS_SPEED_PID_KP; value = DART_PARAM_CONFIG.chassis_speed_pid_kp; break;
        case 4: param_id = PARAM_ARRIVE_THRESHOLD; value = DART_PARAM_CONFIG.arrive_threshold; break;
        case 5: param_id = PARAM_TRANS_DELTA_MAX; value = DART_PARAM_CONFIG.trans_delta_max; break;
        default: report_param_index = 0; return;
    }

    int len = snprintf((char *)tx_report_buffer, TX_REPORT_MAX_LEN,
                      "%s %d %.6f\n", PARAM_STATUS_PREFIX, param_id, value);
    if (len > 0 && len < TX_REPORT_MAX_LEN) {
        CDC_Transmit_FS(tx_report_buffer, (uint16_t)len);
    }

    report_param_index++;
    if (report_param_index > 5) {
        report_param_index = 0;
    }
}

/**
 * @brief  获取指定参数的当前值
 * @param  param_id: 参数ID
 * @return 参数值（浮点数）
 */
fp32 DartParamConfigGet(DartParamId_e param_id)
{
    switch (param_id) {
        case PARAM_DART_SPEED_PID_KP: return DART_PARAM_CONFIG.dart_speed_pid_kp;
        case PARAM_DART_SPEED_PID_KI: return DART_PARAM_CONFIG.dart_speed_pid_ki;
        case PARAM_DART_SPEED_PID_KD: return DART_PARAM_CONFIG.dart_speed_pid_kd;
        case PARAM_DART_ANGEL_PID_KP: return DART_PARAM_CONFIG.dart_angel_pid_kp;
        case PARAM_DART_ANGEL_PID_KI: return DART_PARAM_CONFIG.dart_angel_pid_ki;
        case PARAM_DART_ANGEL_PID_KD: return DART_PARAM_CONFIG.dart_angel_pid_kd;

        case PARAM_FEED_SPEED_PID_KP: return DART_PARAM_CONFIG.feed_speed_pid_kp;
        case PARAM_FEED_SPEED_PID_KI: return DART_PARAM_CONFIG.feed_speed_pid_ki;
        case PARAM_FEED_SPEED_PID_KD: return DART_PARAM_CONFIG.feed_speed_pid_kd;
        case PARAM_FEED_ANGEL_PID_KP: return DART_PARAM_CONFIG.feed_angel_pid_kp;
        case PARAM_FEED_ANGEL_PID_KI: return DART_PARAM_CONFIG.feed_angel_pid_ki;
        case PARAM_FEED_ANGEL_PID_KD: return DART_PARAM_CONFIG.feed_angel_pid_kd;

        case PARAM_CHASSIS_SPEED_PID_KP: return DART_PARAM_CONFIG.chassis_speed_pid_kp;
        case PARAM_CHASSIS_SPEED_PID_KI: return DART_PARAM_CONFIG.chassis_speed_pid_ki;
        case PARAM_CHASSIS_SPEED_PID_KD: return DART_PARAM_CONFIG.chassis_speed_pid_kd;
        case PARAM_CHASSIS_ANGEL_PID_KP: return DART_PARAM_CONFIG.chassis_angel_pid_kp;
        case PARAM_CHASSIS_ANGEL_PID_KI: return DART_PARAM_CONFIG.chassis_angel_pid_ki;
        case PARAM_CHASSIS_ANGEL_PID_KD: return DART_PARAM_CONFIG.chassis_angel_pid_kd;

        case PARAM_DART_SPEED: return DART_PARAM_CONFIG.dart_speed;
        case PARAM_ARRIVE_THRESHOLD: return DART_PARAM_CONFIG.arrive_threshold;
        case PARAM_TRANS_DELTA_MAX: return DART_PARAM_CONFIG.trans_delta_max;
        case PARAM_FEED_DELTA_MAX: return DART_PARAM_CONFIG.feed_delta_max;

        case PARAM_CAMERA_FX_PX: return DART_PARAM_CONFIG.camera_fx_px;
        case PARAM_ANGLE_GAIN: return DART_PARAM_CONFIG.angle_gain;
        case PARAM_ARRIVE_ANGLE: return DART_PARAM_CONFIG.arrive_angle;
        case PARAM_MAX_SPEED: return DART_PARAM_CONFIG.max_speed;
        case PARAM_MANUAL_MAX_SPEED: return DART_PARAM_CONFIG.manual_max_speed;

        case PARAM_FEED_DELAY_MS: return (fp32)DART_PARAM_CONFIG.feed_delay_ms;
        case PARAM_TRANS_DELAY_MS: return (fp32)DART_PARAM_CONFIG.trans_delay_ms;

        case PARAM_FEED_ANGLE_STEP1: return DART_PARAM_CONFIG.feed_angle_step1;
        case PARAM_FEED_ANGLE_STEP2: return DART_PARAM_CONFIG.feed_angle_step2;
        case PARAM_FEED_ANGLE_STEP3: return DART_PARAM_CONFIG.feed_angle_step3;

        case PARAM_TRANS_ANGLE_STEP1: return DART_PARAM_CONFIG.trans_angle_step1;
        case PARAM_TRANS_ANGLE_STEP2: return DART_PARAM_CONFIG.trans_angle_step2;

        case PARAM_CHASSIS_ANGLE_TARGET: return DART_PARAM_CONFIG.chassis_angle_target;

        case PARAM_SHOOT_SPEED_FRONT: return DART_PARAM_CONFIG.shoot_speed_front;
        case PARAM_SHOOT_SPEED_MID: return DART_PARAM_CONFIG.shoot_speed_mid;
        case PARAM_SHOOT_SPEED_REAR: return DART_PARAM_CONFIG.shoot_speed_rear;

        default: return 0.0f;
    }
}

/**
 * @brief  设置指定参数的值
 * @param  param_id: 参数ID
 * @param  value: 参数值
 * @return 0=成功, -1=参数ID无效
 */
int8_t DartParamConfigSet(DartParamId_e param_id, fp32 value)
{
    switch (param_id) {
        case PARAM_DART_SPEED_PID_KP: DART_PARAM_CONFIG.dart_speed_pid_kp = value; break;
        case PARAM_DART_SPEED_PID_KI: DART_PARAM_CONFIG.dart_speed_pid_ki = value; break;
        case PARAM_DART_SPEED_PID_KD: DART_PARAM_CONFIG.dart_speed_pid_kd = value; break;
        case PARAM_DART_ANGEL_PID_KP: DART_PARAM_CONFIG.dart_angel_pid_kp = value; break;
        case PARAM_DART_ANGEL_PID_KI: DART_PARAM_CONFIG.dart_angel_pid_ki = value; break;
        case PARAM_DART_ANGEL_PID_KD: DART_PARAM_CONFIG.dart_angel_pid_kd = value; break;

        case PARAM_FEED_SPEED_PID_KP: DART_PARAM_CONFIG.feed_speed_pid_kp = value; break;
        case PARAM_FEED_SPEED_PID_KI: DART_PARAM_CONFIG.feed_speed_pid_ki = value; break;
        case PARAM_FEED_SPEED_PID_KD: DART_PARAM_CONFIG.feed_speed_pid_kd = value; break;
        case PARAM_FEED_ANGEL_PID_KP: DART_PARAM_CONFIG.feed_angel_pid_kp = value; break;
        case PARAM_FEED_ANGEL_PID_KI: DART_PARAM_CONFIG.feed_angel_pid_ki = value; break;
        case PARAM_FEED_ANGEL_PID_KD: DART_PARAM_CONFIG.feed_angel_pid_kd = value; break;

        case PARAM_CHASSIS_SPEED_PID_KP: DART_PARAM_CONFIG.chassis_speed_pid_kp = value; break;
        case PARAM_CHASSIS_SPEED_PID_KI: DART_PARAM_CONFIG.chassis_speed_pid_ki = value; break;
        case PARAM_CHASSIS_SPEED_PID_KD: DART_PARAM_CONFIG.chassis_speed_pid_kd = value; break;
        case PARAM_CHASSIS_ANGEL_PID_KP: DART_PARAM_CONFIG.chassis_angel_pid_kp = value; break;
        case PARAM_CHASSIS_ANGEL_PID_KI: DART_PARAM_CONFIG.chassis_angel_pid_ki = value; break;
        case PARAM_CHASSIS_ANGEL_PID_KD: DART_PARAM_CONFIG.chassis_angel_pid_kd = value; break;

        case PARAM_DART_SPEED: DART_PARAM_CONFIG.dart_speed = value; break;
        case PARAM_ARRIVE_THRESHOLD: DART_PARAM_CONFIG.arrive_threshold = value; break;
        case PARAM_TRANS_DELTA_MAX: DART_PARAM_CONFIG.trans_delta_max = value; break;
        case PARAM_FEED_DELTA_MAX: DART_PARAM_CONFIG.feed_delta_max = value; break;

        case PARAM_CAMERA_FX_PX: DART_PARAM_CONFIG.camera_fx_px = value; break;
        case PARAM_ANGLE_GAIN: DART_PARAM_CONFIG.angle_gain = value; break;
        case PARAM_ARRIVE_ANGLE: DART_PARAM_CONFIG.arrive_angle = value; break;
        case PARAM_MAX_SPEED: DART_PARAM_CONFIG.max_speed = value; break;
        case PARAM_MANUAL_MAX_SPEED: DART_PARAM_CONFIG.manual_max_speed = value; break;

        case PARAM_FEED_DELAY_MS: DART_PARAM_CONFIG.feed_delay_ms = (uint32_t)value; break;
        case PARAM_TRANS_DELAY_MS: DART_PARAM_CONFIG.trans_delay_ms = (uint32_t)value; break;

        case PARAM_FEED_ANGLE_STEP1: DART_PARAM_CONFIG.feed_angle_step1 = value; break;
        case PARAM_FEED_ANGLE_STEP2: DART_PARAM_CONFIG.feed_angle_step2 = value; break;
        case PARAM_FEED_ANGLE_STEP3: DART_PARAM_CONFIG.feed_angle_step3 = value; break;

        case PARAM_TRANS_ANGLE_STEP1: DART_PARAM_CONFIG.trans_angle_step1 = value; break;
        case PARAM_TRANS_ANGLE_STEP2: DART_PARAM_CONFIG.trans_angle_step2 = value; break;

        case PARAM_CHASSIS_ANGLE_TARGET: DART_PARAM_CONFIG.chassis_angle_target = value; break;

        case PARAM_SHOOT_SPEED_FRONT: DART_PARAM_CONFIG.shoot_speed_front = value; break;
        case PARAM_SHOOT_SPEED_MID: DART_PARAM_CONFIG.shoot_speed_mid = value; break;
        case PARAM_SHOOT_SPEED_REAR: DART_PARAM_CONFIG.shoot_speed_rear = value; break;

        default: return -1;  // 无效参数ID
    }
    return 0;
}

/**
 * @brief  恢复所有参数为默认值
 */
void DartParamConfigReset(void)
{
    DartParamConfigInit();
}

/**
 * @brief  保存当前参数到Flash（可选功能，需要实现Flash读写）
 */
void DartParamConfigSave(void)
{
    // TODO: 实现Flash保存功能
    // 1. 计算CRC校验
    // 2. 写入Flash指定区域
    // 3. 验证写入成功
}

/**
 * @brief  从Flash恢复参数（可选功能）
 */
void DartParamConfigLoad(void)
{
    // TODO: 实现Flash读取功能
    // 1. 从Flash读取数据
    // 2. 验证CRC校验
    // 3. 恢复参数值
}

/*------------------------------ End of File ------------------------------*/
