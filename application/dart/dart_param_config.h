/**
 ****************************(C) COPYRIGHT 2024 Polarbear****************************
 * @file       dart_param_config.c/h
 * @brief      飞镖参数在线配置模块
 * @note       通过USB CDC实现参数实时调整，无需重新烧录
 *             支持PID参数、运动参数、视觉瞄准参数的在线修改
 *
 * @history
 *  Version    Date            Author          Modification
 *  V1.0.0     2026-04-xx      Assistant       1. 基于led_diagnostics思路创建
 *
 @verbatim
 ==============================================================================
 使用方法：
   1. 上位机发送命令格式：DART_PARAM <param_id> <value>\n
      例如：DART_PARAM 1 150.0\n  (设置 DART_SPEED_PID_KP = 150.0)

   2. 下位机回显格式：DART_PARAM_ACK <param_id> <value>\n
      例如：DART_PARAM_ACK 1 150.000000\n

   3. 参数ID定义见下方枚举
 ==============================================================================
 @endverbatim
 ****************************(C) COPYRIGHT 2024 Polarbear****************************
*/

#ifndef DART_PARAM_CONFIG_H
#define DART_PARAM_CONFIG_H

#include "struct_typedef.h"
#include "robot_param.h"

/* ==================== 参数ID定义 ==================== */
typedef enum {
    // Trans速度环PID (1-3)
    PARAM_DART_SPEED_PID_KP = 1,
    PARAM_DART_SPEED_PID_KI = 2,
    PARAM_DART_SPEED_PID_KD = 3,

    // Trans角度环PID (4-6)
    PARAM_DART_ANGEL_PID_KP = 4,
    PARAM_DART_ANGEL_PID_KI = 5,
    PARAM_DART_ANGEL_PID_KD = 6,

    // Feed速度环PID (11-13)
    PARAM_FEED_SPEED_PID_KP = 11,
    PARAM_FEED_SPEED_PID_KI = 12,
    PARAM_FEED_SPEED_PID_KD = 13,

    // Feed角度环PID (14-16)
    PARAM_FEED_ANGEL_PID_KP = 14,
    PARAM_FEED_ANGEL_PID_KI = 15,
    PARAM_FEED_ANGEL_PID_KD = 16,

    // Chassis速度环PID (21-23)
    PARAM_CHASSIS_SPEED_PID_KP = 21,
    PARAM_CHASSIS_SPEED_PID_KI = 22,
    PARAM_CHASSIS_SPEED_PID_KD = 23,

    // Chassis角度环PID (24-26)
    PARAM_CHASSIS_ANGEL_PID_KP = 24,
    PARAM_CHASSIS_ANGEL_PID_KI = 25,
    PARAM_CHASSIS_ANGEL_PID_KD = 26,

    // 运动参数 (31-35)
    PARAM_DART_SPEED = 31,
    PARAM_ARRIVE_THRESHOLD = 32,
    PARAM_TRANS_DELTA_MAX = 33,
    PARAM_FEED_DELTA_MAX = 34,

    // 视觉瞄准参数 (41-45)
    PARAM_CAMERA_FX_PX = 41,
    PARAM_ANGLE_GAIN = 42,
    PARAM_ARRIVE_ANGLE = 43,
    PARAM_MAX_SPEED = 44,
    PARAM_MANUAL_MAX_SPEED = 45,

    // 延时参数 (51-52)
    PARAM_FEED_DELAY_MS = 51,
    PARAM_TRANS_DELAY_MS = 52,

    // Feed角度控制 (61-63)
    PARAM_FEED_ANGLE_STEP1 = 61,  // Feed第一段角度 (单位: PI倍数)
    PARAM_FEED_ANGLE_STEP2 = 62,  // Feed第二段角度 (单位: PI倍数)
    PARAM_FEED_ANGLE_STEP3 = 63,  // Feed第三段角度 (单位: PI倍数)

    // Trans角度控制 (71-73)
    PARAM_TRANS_ANGLE_STEP1 = 71,  // Trans第一段角度 (单位: PI倍数)
    PARAM_TRANS_ANGLE_STEP2 = 72,  // Trans第二段角度 (单位: PI倍数)

    // Chassis角度控制 (81)
    PARAM_CHASSIS_ANGLE_TARGET = 81,  // Chassis目标角度 (单位: PI倍数)

    // Shoot速度控制 (91-93)
    PARAM_SHOOT_SPEED_FRONT = 91,  // 前摩擦轮速度 (rad/s)
    PARAM_SHOOT_SPEED_MID = 92,    // 中摩擦轮速度 (rad/s)
    PARAM_SHOOT_SPEED_REAR = 93,   // 后摩擦轮速度 (rad/s)

} DartParamId_e;

/* ==================== 参数配置结构体 ==================== */
typedef struct {
    // Trans PID
    fp32 dart_speed_pid_kp;
    fp32 dart_speed_pid_ki;
    fp32 dart_speed_pid_kd;
    fp32 dart_angel_pid_kp;
    fp32 dart_angel_pid_ki;
    fp32 dart_angel_pid_kd;

    // Feed PID
    fp32 feed_speed_pid_kp;
    fp32 feed_speed_pid_ki;
    fp32 feed_speed_pid_kd;
    fp32 feed_angel_pid_kp;
    fp32 feed_angel_pid_ki;
    fp32 feed_angel_pid_kd;

    // Chassis PID
    fp32 chassis_speed_pid_kp;
    fp32 chassis_speed_pid_ki;
    fp32 chassis_speed_pid_kd;
    fp32 chassis_angel_pid_kp;
    fp32 chassis_angel_pid_ki;
    fp32 chassis_angel_pid_kd;

    // 运动参数
    fp32 dart_speed;
    fp32 arrive_threshold;
    fp32 trans_delta_max;
    fp32 feed_delta_max;

    // 视觉瞄准参数
    fp32 camera_fx_px;
    fp32 angle_gain;
    fp32 arrive_angle;
    fp32 max_speed;
    fp32 manual_max_speed;

    // 延时参数
    uint32_t feed_delay_ms;
    uint32_t trans_delay_ms;

    // Feed角度控制（单位：PI倍数）
    fp32 feed_angle_step1;  // 第一段角度，默认11*PI/2
    fp32 feed_angle_step2;  // 第二段角度，默认7*PI/2
    fp32 feed_angle_step3;  // 第三段角度，默认-9*PI

    // Trans角度控制（单位：PI倍数）
    fp32 trans_angle_step1;  // 第一段角度，默认2*PI
    fp32 trans_angle_step2;  // 第二段角度，默认-2*PI

    // Chassis角度控制（单位：PI倍数）
    fp32 chassis_angle_target;  // 目标角度，默认0

    // Shoot速度控制（单位：rad/s）
    fp32 shoot_speed_front;  // 前摩擦轮速度
    fp32 shoot_speed_mid;    // 中摩擦轮速度
    fp32 shoot_speed_rear;   // 后摩擦轮速度

} DartParamConfig_t;

/* ==================== 全局变量（供dart_main.c使用） ==================== */
extern volatile DartParamConfig_t DART_PARAM_CONFIG;

/* ==================== 对外接口 ==================== */

/**
 * @brief  初始化飞镖参数配置（使用默认值）
 */
extern void DartParamConfigInit(void);

/**
 * @brief  处理USB接收到的参数配置命令
 * @param  rx_data: 接收到的数据缓冲区
 * @param  length: 数据长度
 * @note   命令格式：DART_PARAM <id> <value>\n
 */
extern void DartParamConfigReceive(uint8_t *rx_data, uint32_t length);

/**
 * @brief  定期发送参数配置状态
 * @note   每250ms发送一次当前参数值，格式：DART_PARAM_STATUS <id> <value>\n
 */
extern void DartParamConfigReport(void);

/**
 * @brief  获取指定参数的当前值
 * @param  param_id: 参数ID
 * @return 参数值（浮点数）
 */
extern fp32 DartParamConfigGet(DartParamId_e param_id);

/**
 * @brief  设置指定参数的值
 * @param  param_id: 参数ID
 * @param  value: 参数值
 * @return 0=成功, -1=参数ID无效
 */
extern int8_t DartParamConfigSet(DartParamId_e param_id, fp32 value);

/**
 * @brief  保存当前参数到Flash（可选功能）
 * @note   需要实现Flash读写功能
 */
extern void DartParamConfigSave(void);

/**
 * @brief  从Flash恢复参数（可选功能）
 */
extern void DartParamConfigLoad(void);

/**
 * @brief  恢复所有参数为默认值
 */
extern void DartParamConfigReset(void);

#endif  /* DART_PARAM_CONFIG_H */
/*------------------------------ End of File ------------------------------*/
