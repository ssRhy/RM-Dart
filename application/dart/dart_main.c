/**
 ****************************(C) COPYRIGHT 2024 Polarbear****************************
 * @file       dart_main.c/h
 * @brief      飞镖主控板机构控制器（chassis + feed + trans 合并管理）
 * @note       时序约束（参照 shoot_fric_trigger 的 state/mode 双层结构）：
 *               第1层：chassis—— 底盘到位是后续动作的前提
 *               第2层：feed—— chassis 到位后执行供弹
 *               第3层：trans—— feed 到位后执行横移
 *             CAN 帧分配：
 *               chassis → CAN1 + 0x1FF（ID1，M6020，独立帧）
 *               feed    → CAN1 + 0x200（ID2，M2006，与 trans 合帧）
 *               trans   → CAN1 + 0x200（ID3，M3508，与 feed 合帧）
 * @history
 *  Version    Date            Author          Modification
 *  V1.0.0     2025-2-27       HY            1. 由 dart_trans + dart_feed 重构合并
 *
 @verbatim
 ==============================================================================

 ==============================================================================
 @endverbatim
 ****************************(C) COPYRIGHT 2024 Polarbear****************************
*/

#include "dart_main.h"
#include "dart_shoot.h"
#include "dart_param_config.h"
#include "robot_param.h"
#include "remote_control.h"
#include "usb_task.h"
#include "usb_typdef.h"
#include "bsp_buzzer.h"
#include <string.h>

#if (CHASSIS_TYPE == DART_CHASSIS) && (DART_BOARD_TYPE == DART_BOARD_MAIN)


static DartMain_s DART = {
    .chassis_move_flag = 0,
    .chassis_done_flag = 0,
    .chassis_last_time = 0,
    .chassis_mode      = CHASSIS_ANGEL,
    .feed_move_flag    = 0,
    .feed_done_flag    = 0,
    .feed_last_time    = 0,
    .feed_mode         = FEED_STOP,
    .trans_move_flag   = 0,
    .trans_done_flag   = 0,
    .trans_last_time   = 0,
    .trans_mode        = TRANS_STOP,
    .trans_step        = 0,
    .trans_delay_start = 0,
};

#if !DART_TRANS_ANGLE_TEST
static fp32 chassis_delta;
static fp32 feed_delta;
static fp32 trans_delta;
#endif

volatile DartTransAngleTestDebug_t DART_TRANS_ANGLE_TEST_DEBUG;
static uint32_t DART_TRANS_TEST_LAST_SEQUENCE;
static bool DART_TRANS_TEST_HAVE_SEQUENCE;
static fp32 DART_TRANS_TEST_TARGET_ANGLE;
static uint8_t DART_TRANS_TEST_CONTROL_MODE;
static uint8_t DART_TRANS_TEST_SYSTEM_STATE;
static bool DART_TRANS_TEST_AIM_READY;
static uint8_t DART_TRANS_TEST_LAST_LEFT_SWITCH;

#define FEED_DELTA_MAX  2.0f
#define DART_TRANS_TEST_MODE_STOP   ((uint8_t)0u)
#define DART_TRANS_TEST_MODE_VISION ((uint8_t)1u)
#define DART_TRANS_TEST_MODE_MANUAL ((uint8_t)2u)
#define DART_TRANS_TEST_STATE_IDLE  ((uint8_t)0u)
#define DART_TRANS_TEST_STATE_CYCLE ((uint8_t)1u)

static void DartTransTestConsumeSequence(void)
{
    uint32_t sequence = GetDartTransAngleTestSequence();

    if (!DART_TRANS_TEST_HAVE_SEQUENCE || sequence != DART_TRANS_TEST_LAST_SEQUENCE) {
        DART_TRANS_TEST_LAST_SEQUENCE = sequence;
        DART_TRANS_TEST_HAVE_SEQUENCE = true;
        DART_TRANS_ANGLE_TEST_DEBUG.last_sequence = sequence;
    }
}

static fp32 DartTransTestLimitTarget(fp32 target_angle)
{
    fp32 min_angle = DART_TRANS_ANGLE_TEST_DEBUG.startup_angle -
                     DART_TRANS_TEST_TRAVEL_LIMIT_ANGLE;
    fp32 max_angle = DART_TRANS_ANGLE_TEST_DEBUG.startup_angle +
                     DART_TRANS_TEST_TRAVEL_LIMIT_ANGLE;

    if (target_angle < min_angle)
        return min_angle;
    if (target_angle > max_angle)
        return max_angle;
    return target_angle;
}

static fp32 DartTransTestLimitManualInput(fp32 joystick_input)
{
    fp32 min_angle = DART_TRANS_ANGLE_TEST_DEBUG.startup_angle -
                     DART_TRANS_TEST_TRAVEL_LIMIT_ANGLE;
    fp32 max_angle = DART_TRANS_ANGLE_TEST_DEBUG.startup_angle +
                     DART_TRANS_TEST_TRAVEL_LIMIT_ANGLE;

    if ((DART.chassis_fdb.angle_fdb >= max_angle && joystick_input > 0.0f) ||
        (DART.chassis_fdb.angle_fdb <= min_angle && joystick_input < 0.0f))
        return 0.0f;
    return joystick_input;
}

static void DartTransTestClearPids(void)
{
    PID_clear(&DART.chassis_angle_pid);
    PID_clear(&DART.chassis_speed_pid);
    PID_clear(&DART.feed_angle_pid);
    PID_clear(&DART.feed_speed_pid);
    PID_clear(&DART.trans_angle_pid);
    PID_clear(&DART.trans_speed_pid);
}

static void DartTransTestResetCycleFlags(void)
{
    DART.chassis_move_flag = 0;
    DART.chassis_done_flag = 0;
    DART.feed_move_flag = 0;
    DART.feed_done_flag = 0;
    DART.feed_step = 0;
    DART.trans_move_flag = 0;
    DART.trans_done_flag = 0;
    DART.trans_step = 0;
    DART.feed_delay_start = 0;
    DART.trans_delay_start = 0;
}

static void DartTransTestStopCycle(void)
{
    DART_TRANS_TEST_SYSTEM_STATE = DART_TRANS_TEST_STATE_IDLE;
    DART_TRANS_TEST_AIM_READY = false;
    DART.chassis_mode = CHASSIS_STOP;
    DART.feed_mode = FEED_STOP;
    DART.trans_mode = TRANS_STOP;
    DartTransTestResetCycleFlags();
    DartShootSetEnabled(false);
    DART_TRANS_ANGLE_TEST_DEBUG.enabled = 0;
    DART_TRANS_ANGLE_TEST_DEBUG.system_state = DART_TRANS_TEST_STATE_IDLE;
    DART_TRANS_ANGLE_TEST_DEBUG.cycle_active = 0;
    DART_TRANS_ANGLE_TEST_DEBUG.aim_ready = 0;
    DART_TRANS_ANGLE_TEST_DEBUG.joystick_input = 0.0f;
    DartTransTestClearPids();
}

static void DartTransTestStartCycle(void)
{
    DART_TRANS_TEST_SYSTEM_STATE = DART_TRANS_TEST_STATE_CYCLE;
    DART_TRANS_TEST_AIM_READY = false;
    DART.chassis_mode = CHASSIS_STOP;
    DART.feed_mode = FEED_STOP;
    DART.trans_mode = TRANS_STOP;
    DartTransTestResetCycleFlags();
    DartShootSetEnabled(true);
    DART_TRANS_ANGLE_TEST_DEBUG.enabled = 0;
    DART_TRANS_ANGLE_TEST_DEBUG.system_state = DART_TRANS_TEST_STATE_CYCLE;
    DART_TRANS_ANGLE_TEST_DEBUG.cycle_active = 1;
    DART_TRANS_ANGLE_TEST_DEBUG.aim_ready = 0;
    DART_TRANS_ANGLE_TEST_DEBUG.joystick_input = 0.0f;
    DartTransTestClearPids();
}

static void DartTransTestUpdateCycle(void)
{
    DART.chassis_mode = CHASSIS_STOP;
    DART.feed_mode = FEED_STOP;
    DART.trans_mode = TRANS_STOP;
    DART.chassis_move_flag = 0;
    DART.chassis_done_flag = 1;
    DartTransTestConsumeSequence();

    if (DART.trans_done_flag) {
        DartTransTestStopCycle();
        return;
    }

    if (DART.feed_done_flag) {
        DART.feed_mode = FEED_STOP;
    } else if (DART.feed_step == 2 || DART.feed_step == 4) {
        DART.feed_mode = FEED_STOP;
    } else if (DART.feed_move_flag == 1) {
        DART.feed_mode = FEED_ANGEL;
    } else {
        DART.feed_ref.angle_ref = DART.feed_fdb.angle_fdb + 11 * PI / 2;
        DART.feed_step = 1;
        DART.feed_move_flag = 1;
        DART.feed_mode = FEED_ANGEL;
    }

    if (DART.feed_move_flag != 0) {
        DART.trans_mode = TRANS_STOP;
        return;
    }

    if (DART.trans_done_flag) {
        DartTransTestStopCycle();
    } else if (DART.trans_step == 2 || DART.trans_step == 4) {
        DART.trans_mode = TRANS_STOP;
    } else if (DART.trans_move_flag == 1) {
        DART.trans_mode = TRANS_ANGEL;
    } else {
        DART.trans_ref.angle_ref = DART.trans_fdb.angle_fdb + 2 * PI;
        DART.trans_step = 1;
        DART.trans_move_flag = 1;
        DART.trans_mode = TRANS_ANGEL;
    }
}

/*-------------------- Init --------------------*/

/**
 * @brief          初始化 chassis、feed、trans 电机及 PID
 * @param[in]      none
 * @retval         none
 */
void DartMainInit(void)
{
    // 初始化参数配置模块
    DartParamConfigInit();

    /* ----- Chassis（ID1，M6020） ----- */
    MotorInit(&DART.chassis_motor, 1, 1, DJI_M6020, CHASSIS_DIRECTION, 1.0f, 0);
    const fp32 pid_chassis_angle[3] = {
        DART_PARAM_CONFIG.chassis_angel_pid_kp,
        DART_PARAM_CONFIG.chassis_angel_pid_ki,
        DART_PARAM_CONFIG.chassis_angel_pid_kd
    };
    const fp32 pid_chassis_speed[3] = {
        DART_PARAM_CONFIG.chassis_speed_pid_kp,
        DART_PARAM_CONFIG.chassis_speed_pid_ki,
        DART_PARAM_CONFIG.chassis_speed_pid_kd
    };
    PID_init(&DART.chassis_angle_pid, PID_POSITION, pid_chassis_angle, CHASSIS_ANGEL_PID_MAX_OUT, CHASSIS_ANGEL_PID_MAX_IOUT);
    PID_init(&DART.chassis_speed_pid, PID_POSITION, pid_chassis_speed, CHASSIS_PID_MAX_OUT, CHASSIS_PID_MAX_IOUT);
    DART.chassis_last_time = osKernelSysTick() - CHANGE_TIME - 1;


    /* ----- Feed（ID2，M2006） ----- */
    MotorInit(&DART.feed_motor, 2, 1, DJI_M2006, FEED_DIRECTION, 1.0f, 0);
    const fp32 pid_feed_angle[3] = {
        DART_PARAM_CONFIG.feed_angel_pid_kp,
        DART_PARAM_CONFIG.feed_angel_pid_ki,
        DART_PARAM_CONFIG.feed_angel_pid_kd
    };
    const fp32 pid_feed_speed[3] = {
        DART_PARAM_CONFIG.feed_speed_pid_kp,
        DART_PARAM_CONFIG.feed_speed_pid_ki,
        DART_PARAM_CONFIG.feed_speed_pid_kd
    };
    PID_init(&DART.feed_angle_pid, PID_POSITION, pid_feed_angle, FEED_ANGEL_PID_MAX_OUT, FEED_ANGEL_PID_MAX_IOUT);
    PID_init(&DART.feed_speed_pid, PID_POSITION, pid_feed_speed, FEED_PID_MAX_OUT, FEED_PID_MAX_IOUT);
    DART.feed_last_time = osKernelSysTick() - CHANGE_TIME - 1;



    /* ----- Trans（ID3，M3508） ----- */
    MotorInit(&DART.trans_motor, 3, 1, DJI_M3508, TRANS_DIRECTION, 1.0f, 0);
    const fp32 pid_trans_angle[3] = {
        DART_PARAM_CONFIG.dart_angel_pid_kp,
        DART_PARAM_CONFIG.dart_angel_pid_ki,
        DART_PARAM_CONFIG.dart_angel_pid_kd
    };
    const fp32 pid_trans_speed[3] = {
        DART_PARAM_CONFIG.dart_speed_pid_kp,
        DART_PARAM_CONFIG.dart_speed_pid_ki,
        DART_PARAM_CONFIG.dart_speed_pid_kd
    };
    PID_init(&DART.trans_angle_pid, PID_POSITION, pid_trans_angle, DART_ANGEL_PID_MAX_OUT, DART_ANGEL_PID_MAX_IOUT);
    PID_init(&DART.trans_speed_pid, PID_POSITION, pid_trans_speed, DART_PID_MAX_OUT, DART_PID_MAX_IOUT);
    DART.trans_last_time = osKernelSysTick() - CHANGE_TIME - 1;

#if DART_TRANS_ANGLE_TEST
    memset((void *)&DART_TRANS_ANGLE_TEST_DEBUG, 0, sizeof(DART_TRANS_ANGLE_TEST_DEBUG));
    DART_TRANS_TEST_LAST_SEQUENCE = 0;
    DART_TRANS_TEST_HAVE_SEQUENCE = false;
    DART_TRANS_TEST_TARGET_ANGLE = 0.0f;
    DART_TRANS_TEST_CONTROL_MODE = DART_TRANS_TEST_MODE_STOP;
    DART_TRANS_TEST_SYSTEM_STATE = DART_TRANS_TEST_STATE_IDLE;
    DART_TRANS_TEST_AIM_READY = false;
    DART_TRANS_TEST_LAST_LEFT_SWITCH = RC_SW_DOWN;
    DartShootSetEnabled(false);
#endif
}



/*-------------------- Set mode --------------------*/

/**
 * @brief          设置模式
 * @note           层级关系
 *                   chassis 未到位 → feed 强制停止，trans 强制停止
 *                   chassis 到位但 feed 未到位 → trans 强制停止
 *                   feed 到位后 → trans 正常运行
 * @param[in]      none
 * @retval         none
 */

void DartMainSetMode(void)
{
#if DART_TRANS_ANGLE_TEST
    DART.chassis_mode = CHASSIS_STOP;
    DART.feed_mode = FEED_STOP;
    DART.trans_mode = TRANS_STOP;
    DART.chassis_move_flag = 0;

    bool rc_online = !GetRcOffline();
    uint8_t rc_switch = (uint8_t)GetDt7RcSw(DART_TRANS_TEST_ENABLE_SWITCH);
    uint8_t left_switch = (uint8_t)GetDt7RcSw(DART_TRANS_TEST_CYCLE_SWITCH);
    uint8_t control_mode = DART_TRANS_TEST_MODE_STOP;
    if (rc_online && rc_switch == DART_TRANS_TEST_ENABLE_POSITION)
        control_mode = DART_TRANS_TEST_MODE_VISION;
    else if (rc_online && rc_switch == DART_TRANS_TEST_MANUAL_POSITION)
        control_mode = DART_TRANS_TEST_MODE_MANUAL;

    bool rc_enabled = rc_online && control_mode != DART_TRANS_TEST_MODE_STOP;
    DART_TRANS_ANGLE_TEST_DEBUG.rc_online = rc_online ? 1 : 0;
    DART_TRANS_ANGLE_TEST_DEBUG.rc_switch = rc_switch;
    DART_TRANS_ANGLE_TEST_DEBUG.rc_enabled = rc_enabled ? 1 : 0;
    DART_TRANS_ANGLE_TEST_DEBUG.control_mode = control_mode;
    DART_TRANS_ANGLE_TEST_DEBUG.system_state = DART_TRANS_TEST_SYSTEM_STATE;
    DART_TRANS_ANGLE_TEST_DEBUG.aim_ready = DART_TRANS_TEST_AIM_READY ? 1 : 0;
    DART_TRANS_ANGLE_TEST_DEBUG.cycle_active =
        DART_TRANS_TEST_SYSTEM_STATE == DART_TRANS_TEST_STATE_CYCLE ? 1 : 0;
    DART_TRANS_ANGLE_TEST_DEBUG.left_switch = left_switch;
    DART_TRANS_ANGLE_TEST_DEBUG.right_switch = rc_switch;

    if (!rc_online) {
        DartTransTestConsumeSequence();
        DartTransTestStopCycle();
        DART_TRANS_TEST_LAST_LEFT_SWITCH = left_switch;
        return;
    }

    if (left_switch == RC_SW_DOWN) {
        DartTransTestConsumeSequence();
        DartTransTestStopCycle();
        DART_TRANS_TEST_LAST_LEFT_SWITCH = left_switch;
        return;
    }

    if (DART_TRANS_TEST_SYSTEM_STATE == DART_TRANS_TEST_STATE_CYCLE) {
        DART_TRANS_TEST_LAST_LEFT_SWITCH = left_switch;
        DartTransTestUpdateCycle();
        DART_TRANS_ANGLE_TEST_DEBUG.system_state = DART_TRANS_TEST_SYSTEM_STATE;
        DART_TRANS_ANGLE_TEST_DEBUG.cycle_active =
            DART_TRANS_TEST_SYSTEM_STATE == DART_TRANS_TEST_STATE_CYCLE ? 1 : 0;
        DART_TRANS_ANGLE_TEST_DEBUG.aim_ready = DART_TRANS_TEST_AIM_READY ? 1 : 0;
        return;
    }

    bool cycle_request = left_switch == RC_SW_UP &&
                         DART_TRANS_TEST_LAST_LEFT_SWITCH != RC_SW_UP;
    DART_TRANS_TEST_LAST_LEFT_SWITCH = left_switch;
    if (cycle_request && control_mode == DART_TRANS_TEST_MODE_STOP &&
        DART_TRANS_TEST_AIM_READY) {
        DartTransTestStartCycle();
        DartTransTestUpdateCycle();
        DART_TRANS_ANGLE_TEST_DEBUG.system_state = DART_TRANS_TEST_SYSTEM_STATE;
        DART_TRANS_ANGLE_TEST_DEBUG.cycle_active = 1;
        return;
    }

    DartShootSetEnabled(false);

    if (control_mode != DART_TRANS_TEST_CONTROL_MODE) {
        uint8_t previous_control_mode = DART_TRANS_TEST_CONTROL_MODE;
        bool enter_fire_ready = control_mode == DART_TRANS_TEST_MODE_STOP &&
                                ((previous_control_mode == DART_TRANS_TEST_MODE_VISION &&
                                  DART_TRANS_TEST_AIM_READY) ||
                                 (previous_control_mode == DART_TRANS_TEST_MODE_MANUAL &&
                                  DART_TRANS_ANGLE_TEST_DEBUG.startup_initialized &&
                                  !DART.chassis_motor.offline));
        DART_TRANS_TEST_CONTROL_MODE = control_mode;
        DART_TRANS_ANGLE_TEST_DEBUG.enabled = 0;
        DART_TRANS_ANGLE_TEST_DEBUG.arrived = 0;
        DART_TRANS_ANGLE_TEST_DEBUG.timed_out = 0;
        DART_TRANS_ANGLE_TEST_DEBUG.joystick_input = 0.0f;
        PID_clear(&DART.chassis_angle_pid);
        PID_clear(&DART.chassis_speed_pid);

        if (control_mode == DART_TRANS_TEST_MODE_MANUAL &&
            DART_TRANS_ANGLE_TEST_DEBUG.startup_initialized &&
            !DART.chassis_motor.offline) {
            DART_TRANS_ANGLE_TEST_DEBUG.enabled = 1;
            DART_TRANS_TEST_AIM_READY = false;
        } else if (control_mode == DART_TRANS_TEST_MODE_VISION) {
            DART_TRANS_TEST_AIM_READY = false;
        } else {
            DART_TRANS_TEST_AIM_READY = enter_fire_ready;
        }
    }

    if (control_mode == DART_TRANS_TEST_MODE_STOP) {
        DartTransTestConsumeSequence();
        DART_TRANS_ANGLE_TEST_DEBUG.enabled = 0;
        PID_clear(&DART.chassis_angle_pid);
        PID_clear(&DART.chassis_speed_pid);
        return;
    }

    if (control_mode == DART_TRANS_TEST_MODE_MANUAL) {
        DartTransTestConsumeSequence();

        if (!DART_TRANS_ANGLE_TEST_DEBUG.startup_initialized || DART.chassis_motor.offline) {
            DartTransTestStopCycle();
            return;
        }

        fp32 joystick_input = GetDt7RcCh(RC_CH_RIGHT_HORIZONTAL);
        if (fabsf(joystick_input) < DART_TRANS_TEST_MANUAL_DEADZONE)
            joystick_input = 0.0f;
        joystick_input = DartTransTestLimitManualInput(joystick_input);
        if (joystick_input == 0.0f)
            PID_clear(&DART.chassis_speed_pid);

        DART_TRANS_ANGLE_TEST_DEBUG.joystick_input = joystick_input;
        DART_TRANS_TEST_TARGET_ANGLE = DART.chassis_fdb.angle_fdb;
        DART_TRANS_ANGLE_TEST_DEBUG.enabled = 1;
        DART.chassis_mode = CHASSIS_ANGEL;
        return;
    }

    DART_TRANS_ANGLE_TEST_DEBUG.joystick_input = 0.0f;
    uint32_t sequence = GetDartTransAngleTestSequence();
    if (!DART_TRANS_TEST_HAVE_SEQUENCE || sequence != DART_TRANS_TEST_LAST_SEQUENCE) {
        uint8_t command = GetDartTransAngleTestCommand();
        DartTransTestConsumeSequence();

        if (command == DART_TRANS_TEST_CMD_STOP) {
            DART_TRANS_ANGLE_TEST_DEBUG.enabled = 0;
            DART_TRANS_TEST_AIM_READY = false;
            PID_clear(&DART.chassis_angle_pid);
            PID_clear(&DART.chassis_speed_pid);
        } else if (command == DART_TRANS_TEST_CMD_CORRECT) {
            float yaw_error_px = GetDartTransAngleTestYawErrorPx();

            if (DART_TRANS_ANGLE_TEST_DEBUG.startup_initialized &&
                !DART.chassis_motor.offline &&
                yaw_error_px >= -DART_TRANS_TEST_MAX_YAW_ERROR_PX &&
                yaw_error_px <= DART_TRANS_TEST_MAX_YAW_ERROR_PX) {
                float base_angle = DART.chassis_fdb.angle_fdb;
                float delta_angle = atanf(yaw_error_px / DART_TRANS_TEST_CAMERA_FX_PX) *
                                    DART_TRANS_TEST_ANGLE_GAIN;
                float target_angle = base_angle + delta_angle;
                target_angle = DartTransTestLimitTarget(target_angle);

                DART_TRANS_TEST_TARGET_ANGLE = target_angle;
                DART_TRANS_ANGLE_TEST_DEBUG.last_sequence = sequence;
                DART_TRANS_ANGLE_TEST_DEBUG.command_base_angle = base_angle;
                DART_TRANS_ANGLE_TEST_DEBUG.yaw_error_px = yaw_error_px;
                DART_TRANS_ANGLE_TEST_DEBUG.delta_angle = delta_angle;
                DART_TRANS_ANGLE_TEST_DEBUG.target_angle = target_angle;
                DART_TRANS_ANGLE_TEST_DEBUG.motion_start_tick = HAL_GetTick();
                DART_TRANS_ANGLE_TEST_DEBUG.arrived = 0;
                DART_TRANS_ANGLE_TEST_DEBUG.timed_out = 0;
                DART_TRANS_ANGLE_TEST_DEBUG.enabled = 1;
                DART_TRANS_TEST_AIM_READY = false;
                PID_clear(&DART.chassis_angle_pid);
                PID_clear(&DART.chassis_speed_pid);
            } else {
                DART_TRANS_ANGLE_TEST_DEBUG.enabled = 0;
                DART_TRANS_TEST_AIM_READY = false;
                PID_clear(&DART.chassis_angle_pid);
                PID_clear(&DART.chassis_speed_pid);
            }
        } else {
            DART_TRANS_ANGLE_TEST_DEBUG.enabled = 0;
            DART_TRANS_TEST_AIM_READY = false;
            PID_clear(&DART.chassis_angle_pid);
            PID_clear(&DART.chassis_speed_pid);
        }
    }

    if (DART_TRANS_ANGLE_TEST_DEBUG.enabled) {
        DART.chassis_mode = CHASSIS_ANGEL;
        DART.chassis_ref.angle_ref = DART_TRANS_TEST_TARGET_ANGLE;
    } else {
        DART.chassis_mode = CHASSIS_STOP;
    }
    return;
#else

    // static bool last_dart_on = false;
    // bool dart_on = GetScCmdDartOn();

    // if (!dart_on) {
    //     DART.chassis_mode = CHASSIS_STOP;
    //     DART.feed_mode    = FEED_STOP;
    //     DART.trans_mode   = TRANS_STOP;
    //     last_dart_on = false;
    //     return;
    // }

    // if (dart_on && !last_dart_on) {  // 检测上升沿：dart_on 从 false 变为 true
    //     buzzer_on(50, 10000);  // 接收到上位机飞镖命令时蜂鸣器响一下
    //     DART.chassis_move_flag     = 1;
    //     DART.chassis_done_flag     = 0;
    //     DART.chassis_ref.angle_ref = 0.0f;
    //     DART.feed_move_flag        = 0;
    //     DART.feed_done_flag        = 0;
    //     DART.feed_step             = 0;
    //     DART.trans_move_flag       = 0;
    //     DART.trans_done_flag       = 0;
    // }
    // last_dart_on = dart_on;  // 保存当前状态用于下次边缘检测

    static bool last_dart_on = false;
    bool dart_on = GetScCmdDartOn();

    if (dart_on) {
        DART.chassis_mode = CHASSIS_STOP;
        DART.feed_mode    = FEED_STOP;
        DART.trans_mode   = TRANS_STOP;
        last_dart_on = false;
        return;
    }

    if (!last_dart_on && !dart_on) {
        DART.chassis_move_flag     = 1;
        DART.chassis_done_flag     = 0;
        DART.chassis_ref.angle_ref = 0.0f;
        DART.feed_move_flag        = 0;
        DART.feed_done_flag        = 0;
        DART.feed_step             = 0;
        DART.trans_move_flag       = 0;
        DART.trans_done_flag       = 0;
        DART.trans_step            = 0;
    }
    last_dart_on = !dart_on;//真正上位机的时候这个给逻辑要改
    

    /* ===== 第1层：Chassis 模式（始终运行，无前置条件） ===== */
    if (DART.chassis_done_flag)
    {
        DART.chassis_mode = CHASSIS_STOP;
    }
    else if (DART.chassis_move_flag == 1)
    {
        /* 首次进入：设置目标角度（基于当前反馈 + 增量） */
        if (DART.chassis_ref.angle_ref == 0.0f)
        {
            DART.chassis_ref.angle_ref = theta_format(DART.chassis_fdb.angle_fdb + PI*0);
        }
        DART.chassis_mode = CHASSIS_ANGEL;
    }
    else
    {
        DART.chassis_done_flag = 1;
        DART.chassis_mode      = CHASSIS_STOP;
    }

    /* ===== 第2层：Feed 模式（chassis 到位才允许） ===== */
    if (DART.chassis_move_flag != 0)
    {
        DART.feed_mode  = FEED_STOP;
        DART.trans_mode = TRANS_STOP;
        return;
    }

    if (DART.feed_done_flag)
    {
        DART.feed_mode = FEED_STOP;
    }
    else if (DART.feed_step == 2 || DART.feed_step == 4)
    {
        DART.feed_mode = FEED_STOP;
    }
    else if (DART.feed_move_flag == 1)
    {
        DART.feed_mode = FEED_ANGEL;
    }
    else if (!DART.chassis_done_flag)
    {
        DART.feed_mode = FEED_STOP;
    }
    else
    {
        DART.feed_ref.angle_ref = DART.feed_fdb.angle_fdb + DART_PARAM_CONFIG.feed_angle_step1 * PI;
        DART.feed_step          = 1;
        DART.feed_move_flag     = 1;
        DART.feed_mode          = FEED_ANGEL;
    }

    /* ===== 第3层：Trans 模式（feed 到位才允许） ===== */
    if (DART.feed_move_flag != 0)
    {
        DART.trans_mode = TRANS_STOP;
        return;
    }

    if (DART.trans_done_flag)
    {
        DART.trans_mode = TRANS_STOP;
    }
    else if (DART.trans_step == 2 || DART.trans_step == 4)
    {
        DART.trans_mode = TRANS_STOP;
    }
    else if (DART.trans_move_flag == 1)
    {
        DART.trans_mode = TRANS_ANGEL;
    }
    else if (!DART.feed_done_flag)
    {
        DART.trans_mode = TRANS_STOP;
    }
    else
    {
        DART.trans_ref.angle_ref = DART.trans_fdb.angle_fdb + DART_PARAM_CONFIG.trans_angle_step1 * PI;
        DART.trans_step          = 1;
        DART.trans_move_flag     = 1;
        DART.trans_mode          = TRANS_ANGEL;
    }
#endif
}

/*-------------------- Observer --------------------*/

/**
 * @brief          更新 chassis、feed、trans 状态量
 * @param[in]      none
 * @retval         none
 */
void DartMainObserver(void)
{
    /* ----- Chassis ----- */
    GetMotorMeasure(&DART.chassis_motor);
    DART.chassis_fdb.speed_fdb = DART.chassis_motor.fdb.vel * DART.chassis_motor.direction;

    if (DART.chassis_motor.fdb.ecd - DART.chassis_last_ecd > HALF_ECD_RANGE)
        DART.chassis_ecd_count--;
    else if (DART.chassis_motor.fdb.ecd - DART.chassis_last_ecd < -HALF_ECD_RANGE)
        DART.chassis_ecd_count++;

    if (DART.chassis_ecd_count == FULL_COUNT)
        DART.chassis_ecd_count = -(FULL_COUNT - 1);
    else if (DART.chassis_ecd_count == -FULL_COUNT)
        DART.chassis_ecd_count = FULL_COUNT - 1;

    DART.chassis_fdb.angle_fdb =
        (DART.chassis_ecd_count * (ECD_RANGE + 1) + DART.chassis_motor.fdb.ecd) *
        CHASSIS_ECD_TO_ANGLE * DART.chassis_motor.direction;
    DART.chassis_last_ecd      = DART.chassis_motor.fdb.ecd;
    DART.chassis_time          = osKernelSysTick();

    /* ----- Feed ----- */
    GetMotorMeasure(&DART.feed_motor);
    DART.feed_fdb.speed_fdb = DART.feed_motor.fdb.vel * DART.feed_motor.direction;

    if (DART.feed_motor.fdb.ecd - DART.feed_last_ecd > HALF_ECD_RANGE)
        DART.feed_ecd_count--;
    else if (DART.feed_motor.fdb.ecd - DART.feed_last_ecd < -HALF_ECD_RANGE)
        DART.feed_ecd_count++;

    DART.feed_fdb.angle_fdb = (DART.feed_ecd_count * ECD_RANGE + DART.feed_motor.fdb.ecd) * MOTOR_ECD_TO_ANGLE * DART.feed_motor.direction;
    DART.feed_last_ecd      = DART.feed_motor.fdb.ecd;
    DART.feed_time          = osKernelSysTick();

    /* ----- Trans ----- */
    GetMotorMeasure(&DART.trans_motor);
    DART.trans_fdb.speed_fdb = DART.trans_motor.fdb.vel * DART.trans_motor.direction;

    if (DART.trans_motor.fdb.ecd - DART.trans_last_ecd > HALF_ECD_RANGE)
        DART.trans_ecd_count--;
    else if (DART.trans_motor.fdb.ecd - DART.trans_last_ecd < -HALF_ECD_RANGE)
        DART.trans_ecd_count++;

    DART.trans_fdb.angle_fdb = (DART.trans_ecd_count * ECD_RANGE + DART.trans_motor.fdb.ecd) * MOTOR_ECD_TO_ANGLE * DART.trans_motor.direction;
    DART.trans_last_ecd      = DART.trans_motor.fdb.ecd;
    DART.trans_time          = osKernelSysTick();

#if DART_TRANS_ANGLE_TEST
    DART_TRANS_ANGLE_TEST_DEBUG.feedback_valid = DART.chassis_motor.offline ? 0 : 1;
    if (!DART_TRANS_ANGLE_TEST_DEBUG.startup_initialized && !DART.chassis_motor.offline) {
        DART_TRANS_ANGLE_TEST_DEBUG.startup_angle = DART.chassis_fdb.angle_fdb;
        DART_TRANS_ANGLE_TEST_DEBUG.startup_initialized = 1;
    }
#endif
}

/*-------------------- Reference --------------------*/

/**
 * @brief          设置目标量
 * @note           第1层 chassis 始终计算目标；
 *                 第2层 feed 仅在 chassis 到位后计算；
 *                 第3层 trans 仅在 feed 到位后计算。
 * @param[in]      none
 * @retval         none
 */
void DartMainReference(void)
{
#if DART_TRANS_ANGLE_TEST
    DART.chassis_ref.speed_ref = STOP_SPEED;
    DART.feed_ref.speed_ref = STOP_SPEED;
    DART.trans_ref.speed_ref = STOP_SPEED;

    if (DART_TRANS_TEST_SYSTEM_STATE == DART_TRANS_TEST_STATE_CYCLE) {
        switch (DART.feed_mode) {
        case FEED_STOP:
            if (DART.feed_step == 2 &&
                osKernelSysTick() - DART.feed_delay_start >= 3000) {
                DART.feed_ref.angle_ref = DART.feed_fdb.angle_fdb + 7 * PI / 2;
                DART.feed_step = 3;
                DART.feed_move_flag = 1;
                DART.feed_mode = FEED_ANGEL;
            } else if (DART.feed_step == 4 &&
                       osKernelSysTick() - DART.feed_delay_start >= 3000) {
                DART.feed_ref.angle_ref = DART.feed_fdb.angle_fdb - 9 * PI;
                DART.feed_step = 5;
                DART.feed_move_flag = 1;
                DART.feed_mode = FEED_ANGEL;
            }
            break;

        case FEED_ANGEL:
            if (fabsf(DART.feed_ref.angle_ref - DART.feed_fdb.angle_fdb) > ARRIVE_THRESHOLD) {
                DART.feed_move_flag = 1;
            } else if (DART.feed_step == 1) {
                DART.feed_step = 2;
                DART.feed_delay_start = osKernelSysTick();
                DART.feed_mode = FEED_STOP;
                DART.feed_move_flag = 1;
            } else if (DART.feed_step == 3) {
                DART.feed_step = 4;
                DART.feed_delay_start = osKernelSysTick();
                DART.feed_mode = FEED_STOP;
                DART.feed_move_flag = 1;
            } else {
                DART.feed_move_flag = 0;
                DART.feed_done_flag = 1;
            }
            break;

        default:
            break;
        }

        switch (DART.trans_mode) {
        case TRANS_STOP:
            if (DART.trans_step == 2 &&
                osKernelSysTick() - DART.trans_delay_start >= 3000) {
                DART.trans_ref.angle_ref = DART.trans_fdb.angle_fdb - 2 * PI;
                DART.trans_step = 3;
                DART.trans_move_flag = 1;
                DART.trans_mode = TRANS_ANGEL;
            }
            break;

        case TRANS_ANGEL:
            if (fabsf(DART.trans_ref.angle_ref - DART.trans_fdb.angle_fdb) > ARRIVE_THRESHOLD) {
                DART.trans_move_flag = 1;
            } else if (DART.trans_step == 1) {
                DART.trans_step = 2;
                DART.trans_delay_start = osKernelSysTick();
                DART.trans_mode = TRANS_STOP;
                DART.trans_move_flag = 1;
            } else {
                DART.trans_move_flag = 0;
                DART.trans_done_flag = 1;
            }
            break;

        default:
            break;
        }
    }

    if (DART_TRANS_TEST_SYSTEM_STATE != DART_TRANS_TEST_STATE_CYCLE &&
        DART_TRANS_ANGLE_TEST_DEBUG.control_mode == DART_TRANS_TEST_MODE_MANUAL)
        DART.chassis_ref.speed_ref = DART_TRANS_ANGLE_TEST_DEBUG.joystick_input *
                                     DART_TRANS_TEST_MANUAL_MAX_SPEED_RPM;
    DART_TRANS_ANGLE_TEST_DEBUG.feedback_angle = DART.chassis_fdb.angle_fdb;
    DART_TRANS_ANGLE_TEST_DEBUG.target_angle = DART_TRANS_TEST_TARGET_ANGLE;
    DART_TRANS_ANGLE_TEST_DEBUG.angle_error = DART_TRANS_TEST_TARGET_ANGLE - DART.chassis_fdb.angle_fdb;
    DART_TRANS_ANGLE_TEST_DEBUG.speed_fdb = DART.chassis_fdb.speed_fdb;
    return;
#else

    /* ===== 第1层：Chassis 目标量 ===== */
    switch (DART.chassis_mode)
    {
    case CHASSIS_STOP:
        DART.chassis_ref.speed_ref = STOP_SPEED;
        break;

    case CHASSIS_ANGEL:
        if (fabsf(theta_format(DART.chassis_ref.angle_ref - DART.chassis_fdb.angle_fdb)) > DART_PARAM_CONFIG.arrive_threshold)
            DART.chassis_move_flag = 1;
        else
            DART.chassis_move_flag = 0;
        break;

    default:
        break;
    }

    /* ===== 第2层：Feed 目标量（chassis 到位后才更新） ===== */
    switch (DART.feed_mode)
    {
    case FEED_STOP:
        DART.feed_ref.speed_ref = STOP_SPEED;
        if (DART.feed_step == 2 &&
            osKernelSysTick() - DART.feed_delay_start >= DART_PARAM_CONFIG.feed_delay_ms)
        {
            DART.feed_ref.angle_ref = DART.feed_fdb.angle_fdb + DART_PARAM_CONFIG.feed_angle_step2 * PI;
            DART.feed_step          = 3;
            DART.feed_move_flag     = 1;
            DART.feed_mode          = FEED_ANGEL;
        }
        else if (DART.feed_step == 4 &&
                 osKernelSysTick() - DART.feed_delay_start >= DART_PARAM_CONFIG.feed_delay_ms)
        {
            DART.feed_ref.angle_ref = DART.feed_fdb.angle_fdb + DART_PARAM_CONFIG.feed_angle_step3 * PI;
            DART.feed_step          = 5;
            DART.feed_move_flag     = 1;
            DART.feed_mode          = FEED_ANGEL;
        }
        break;

    case FEED_ANGEL:
        if (fabsf(DART.feed_ref.angle_ref - DART.feed_fdb.angle_fdb) > DART_PARAM_CONFIG.arrive_threshold)
        {
            DART.feed_move_flag = 1;
        }
        else
        {
            if (DART.feed_step == 1)
            {
                DART.feed_step        = 2;
                DART.feed_delay_start = osKernelSysTick();
                DART.feed_mode        = FEED_STOP;
                DART.feed_move_flag   = 1;
            }
            else if (DART.feed_step == 3)
            {
                DART.feed_step        = 4;
                DART.feed_delay_start = osKernelSysTick();
                DART.feed_mode        = FEED_STOP;
                DART.feed_move_flag   = 1;
            }
            else
            {
                DART.feed_move_flag  = 0;
                DART.feed_done_flag  = 1;
            }
        }
        break;

    default:
        break;
    }

    /* ===== 第3层：Trans 目标量（feed 到位后才更新） ===== */
    switch (DART.trans_mode)
    {
    case TRANS_STOP:
        DART.trans_ref.speed_ref = STOP_SPEED;
        if (DART.trans_step == 2 &&
            osKernelSysTick() - DART.trans_delay_start >= DART_PARAM_CONFIG.trans_delay_ms)
        {
            DART.trans_ref.angle_ref = DART.trans_fdb.angle_fdb + DART_PARAM_CONFIG.trans_angle_step2 * PI;
            DART.trans_step          = 3;
            DART.trans_move_flag     = 1;
            DART.trans_mode          = TRANS_ANGEL;
        }
        break;

    case TRANS_ANGEL:
        if (fabsf(DART.trans_ref.angle_ref - DART.trans_fdb.angle_fdb) > DART_PARAM_CONFIG.arrive_threshold)
        {
            DART.trans_move_flag = 1;
        }
        else
        {
            if (DART.trans_step == 1)
            {
                DART.trans_step        = 2;
                DART.trans_delay_start = osKernelSysTick();
                DART.trans_mode        = TRANS_STOP;
                DART.trans_move_flag   = 1;
            }
            else
            {
                DART.trans_move_flag  = 0;
                DART.trans_done_flag  = 1;
            }
        }
        break;

    default:
        break;
    }
#endif
}

/*-------------------- Console --------------------*/

/**
 * @brief          计算控制量
 * @param[in]      none
 * @retval         none
 */
void DartMainConsole(void)
{
    // PID参数热更新（每100个控制周期更新一次）
    static uint32_t pid_update_counter = 0;
    if (++pid_update_counter >= 100) {
        pid_update_counter = 0;

        // 更新Chassis PID参数
        DART.chassis_speed_pid.Kp = DART_PARAM_CONFIG.chassis_speed_pid_kp;
        DART.chassis_speed_pid.Ki = DART_PARAM_CONFIG.chassis_speed_pid_ki;
        DART.chassis_speed_pid.Kd = DART_PARAM_CONFIG.chassis_speed_pid_kd;
        DART.chassis_angle_pid.Kp = DART_PARAM_CONFIG.chassis_angel_pid_kp;
        DART.chassis_angle_pid.Ki = DART_PARAM_CONFIG.chassis_angel_pid_ki;
        DART.chassis_angle_pid.Kd = DART_PARAM_CONFIG.chassis_angel_pid_kd;

        // 更新Feed PID参数
        DART.feed_speed_pid.Kp = DART_PARAM_CONFIG.feed_speed_pid_kp;
        DART.feed_speed_pid.Ki = DART_PARAM_CONFIG.feed_speed_pid_ki;
        DART.feed_speed_pid.Kd = DART_PARAM_CONFIG.feed_speed_pid_kd;
        DART.feed_angle_pid.Kp = DART_PARAM_CONFIG.feed_angel_pid_kp;
        DART.feed_angle_pid.Ki = DART_PARAM_CONFIG.feed_angel_pid_ki;
        DART.feed_angle_pid.Kd = DART_PARAM_CONFIG.feed_angel_pid_kd;

        // 更新Trans PID参数
        DART.trans_speed_pid.Kp = DART_PARAM_CONFIG.dart_speed_pid_kp;
        DART.trans_speed_pid.Ki = DART_PARAM_CONFIG.dart_speed_pid_ki;
        DART.trans_speed_pid.Kd = DART_PARAM_CONFIG.dart_speed_pid_kd;
        DART.trans_angle_pid.Kp = DART_PARAM_CONFIG.dart_angel_pid_kp;
        DART.trans_angle_pid.Ki = DART_PARAM_CONFIG.dart_angel_pid_ki;
        DART.trans_angle_pid.Kd = DART_PARAM_CONFIG.dart_angel_pid_kd;
    }

#if DART_TRANS_ANGLE_TEST
    DART.chassis_motor.set.curr = 0.0f;
    DART.feed_motor.set.curr = 0.0f;
    DART.trans_motor.set.curr = 0.0f;
    DART_TRANS_ANGLE_TEST_DEBUG.chassis_current = 0.0f;
    DART_TRANS_ANGLE_TEST_DEBUG.feed_current = 0.0f;
    DART_TRANS_ANGLE_TEST_DEBUG.trans_current = 0.0f;

    if (DART_TRANS_TEST_SYSTEM_STATE == DART_TRANS_TEST_STATE_CYCLE) {
        PID_clear(&DART.chassis_angle_pid);
        PID_clear(&DART.chassis_speed_pid);

        if (DART.feed_mode == FEED_STOP) {
            DART.feed_motor.set.curr = PID_calc(
                &DART.feed_speed_pid, DART.feed_fdb.speed_fdb, DART.feed_ref.speed_ref);
        } else if (DART.feed_mode == FEED_ANGEL) {
            fp32 feed_delta = DART.feed_ref.angle_ref - DART.feed_fdb.angle_fdb;
            if (feed_delta > FEED_DELTA_MAX)
                feed_delta = FEED_DELTA_MAX;
            else if (feed_delta < -FEED_DELTA_MAX)
                feed_delta = -FEED_DELTA_MAX;
            DART.feed_ref.speed_ref = PID_calc(&DART.feed_angle_pid, 0, feed_delta);
            DART.feed_motor.set.curr = PID_calc(
                &DART.feed_speed_pid, DART.feed_fdb.speed_fdb, DART.feed_ref.speed_ref);
        }
        DART.feed_motor.set.curr *= DART.feed_motor.direction;

        if (DART.trans_mode == TRANS_STOP) {
            DART.trans_motor.set.curr = PID_calc(
                &DART.trans_speed_pid, DART.trans_fdb.speed_fdb, DART.trans_ref.speed_ref);
        } else if (DART.trans_mode == TRANS_ANGEL) {
            fp32 trans_delta = DART.trans_ref.angle_ref - DART.trans_fdb.angle_fdb;
            if (trans_delta > FEED_DELTA_MAX)
                trans_delta = FEED_DELTA_MAX;
            else if (trans_delta < -FEED_DELTA_MAX)
                trans_delta = -FEED_DELTA_MAX;
            DART.trans_ref.speed_ref = PID_calc(&DART.trans_angle_pid, 0, trans_delta);
            DART.trans_motor.set.curr = PID_calc(
                &DART.trans_speed_pid, DART.trans_fdb.speed_fdb, DART.trans_ref.speed_ref);
        }
        DART.trans_motor.set.curr *= DART.trans_motor.direction;
        DART_TRANS_ANGLE_TEST_DEBUG.speed_ref = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.current = DART.chassis_motor.set.curr;
        DART_TRANS_ANGLE_TEST_DEBUG.chassis_current = DART.chassis_motor.set.curr;
        DART_TRANS_ANGLE_TEST_DEBUG.feed_current = DART.feed_motor.set.curr;
        DART_TRANS_ANGLE_TEST_DEBUG.trans_current = DART.trans_motor.set.curr;
        return;
    }

    if (!DART_TRANS_ANGLE_TEST_DEBUG.enabled ||
        DART_TRANS_TEST_SYSTEM_STATE != DART_TRANS_TEST_STATE_IDLE) {
        PID_clear(&DART.chassis_angle_pid);
        PID_clear(&DART.chassis_speed_pid);
        PID_clear(&DART.feed_angle_pid);
        PID_clear(&DART.feed_speed_pid);
        PID_clear(&DART.trans_angle_pid);
        PID_clear(&DART.trans_speed_pid);
        DART_TRANS_ANGLE_TEST_DEBUG.speed_ref = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.current = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.chassis_current = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.feed_current = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.trans_current = 0.0f;
        return;
    }

    if (DART_TRANS_ANGLE_TEST_DEBUG.control_mode == DART_TRANS_TEST_MODE_MANUAL) {
        if (DART_TRANS_ANGLE_TEST_DEBUG.joystick_input != 0.0f) {
            DART.chassis_motor.set.curr = PID_calc(
                &DART.chassis_speed_pid, DART.chassis_fdb.speed_fdb,
                DART.chassis_ref.speed_ref);
            DART.chassis_motor.set.curr *= DART.chassis_motor.direction;
        } else {
            DART.chassis_motor.set.curr = 0.0f;
            PID_clear(&DART.chassis_speed_pid);
        }
        DART_TRANS_ANGLE_TEST_DEBUG.speed_ref = DART.chassis_ref.speed_ref;
        DART_TRANS_ANGLE_TEST_DEBUG.current = DART.chassis_motor.set.curr;
        DART_TRANS_ANGLE_TEST_DEBUG.chassis_current = DART.chassis_motor.set.curr;
        return;
    }

    fp32 angle_error = DART_TRANS_TEST_TARGET_ANGLE - DART.chassis_fdb.angle_fdb;
    DART_TRANS_ANGLE_TEST_DEBUG.angle_error = angle_error;

    if (HAL_GetTick() - DART_TRANS_ANGLE_TEST_DEBUG.motion_start_tick >=
        DART_TRANS_TEST_MOTION_TIMEOUT_MS) {
        DART_TRANS_ANGLE_TEST_DEBUG.enabled = 0;
        DART_TRANS_ANGLE_TEST_DEBUG.timed_out = 1;
        DART_TRANS_TEST_AIM_READY = false;
        DART.chassis_mode = CHASSIS_STOP;
        PID_clear(&DART.chassis_angle_pid);
        PID_clear(&DART.chassis_speed_pid);
        DART_TRANS_ANGLE_TEST_DEBUG.speed_ref = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.current = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.chassis_current = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.feed_current = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.trans_current = 0.0f;
        return;
    }

    if (fabsf(angle_error) <= DART_TRANS_TEST_ARRIVE_ANGLE) {
        DART_TRANS_ANGLE_TEST_DEBUG.enabled = 0;
        DART_TRANS_ANGLE_TEST_DEBUG.arrived = 1;
        DART_TRANS_TEST_AIM_READY = true;
        DART.chassis_mode = CHASSIS_STOP;
        PID_clear(&DART.chassis_angle_pid);
        PID_clear(&DART.chassis_speed_pid);
        DART_TRANS_ANGLE_TEST_DEBUG.speed_ref = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.current = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.chassis_current = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.feed_current = 0.0f;
        DART_TRANS_ANGLE_TEST_DEBUG.trans_current = 0.0f;
        return;
    }

    DART.chassis_ref.speed_ref = PID_calc(&DART.chassis_angle_pid, 0.0f, angle_error);
    if (DART.chassis_ref.speed_ref > DART_TRANS_TEST_MAX_SPEED)
        DART.chassis_ref.speed_ref = DART_TRANS_TEST_MAX_SPEED;
    else if (DART.chassis_ref.speed_ref < -DART_TRANS_TEST_MAX_SPEED)
        DART.chassis_ref.speed_ref = -DART_TRANS_TEST_MAX_SPEED;

    DART.chassis_motor.set.curr = PID_calc(
        &DART.chassis_speed_pid, DART.chassis_fdb.speed_fdb, DART.chassis_ref.speed_ref);
    DART.chassis_motor.set.curr *= DART.chassis_motor.direction;
    DART_TRANS_ANGLE_TEST_DEBUG.speed_ref = DART.chassis_ref.speed_ref;
    DART_TRANS_ANGLE_TEST_DEBUG.current = DART.chassis_motor.set.curr;
    DART_TRANS_ANGLE_TEST_DEBUG.chassis_current = DART.chassis_motor.set.curr;
    return;
#else

    /* ----- Chassis ----- */
    if (DART.chassis_mode == CHASSIS_STOP)
    {
        DART.chassis_motor.set.curr = PID_calc(&DART.chassis_speed_pid,DART.chassis_fdb.speed_fdb,DART.chassis_ref.speed_ref);
    }
    else if (DART.chassis_mode == CHASSIS_ANGEL)
    {
        chassis_delta               = theta_format(DART.chassis_ref.angle_ref - DART.chassis_fdb.angle_fdb);
        DART.chassis_ref.speed_ref  = PID_calc(&DART.chassis_angle_pid, 0, chassis_delta);
        DART.chassis_motor.set.curr = PID_calc(&DART.chassis_speed_pid,DART.chassis_fdb.speed_fdb,DART.chassis_ref.speed_ref);
    }
    DART.chassis_motor.set.curr *= DART.chassis_motor.direction;

    /* ----- Feed ----- */
    if (DART.feed_mode == FEED_STOP)
    {
        DART.feed_motor.set.curr = PID_calc(&DART.feed_speed_pid,DART.feed_fdb.speed_fdb,DART.feed_ref.speed_ref);
    }
    else if (DART.feed_mode == FEED_ANGEL)
    {
        feed_delta               = DART.feed_ref.angle_ref - DART.feed_fdb.angle_fdb;
        if (feed_delta > DART_PARAM_CONFIG.feed_delta_max)
            feed_delta = DART_PARAM_CONFIG.feed_delta_max;
        else if (feed_delta < -DART_PARAM_CONFIG.feed_delta_max)
            feed_delta = -DART_PARAM_CONFIG.feed_delta_max;
        DART.feed_ref.speed_ref  = PID_calc(&DART.feed_angle_pid, 0, feed_delta);
        DART.feed_motor.set.curr = PID_calc(&DART.feed_speed_pid,DART.feed_fdb.speed_fdb,DART.feed_ref.speed_ref);
    }
    DART.feed_motor.set.curr *= DART.feed_motor.direction;

    /* ----- Trans ----- */
    if (DART.trans_mode == TRANS_STOP)
    {
        DART.trans_motor.set.curr = PID_calc(&DART.trans_speed_pid,DART.trans_fdb.speed_fdb,DART.trans_ref.speed_ref);
    }
    else if (DART.trans_mode == TRANS_ANGEL)
    {
        trans_delta               = DART.trans_ref.angle_ref - DART.trans_fdb.angle_fdb;
        if (trans_delta > DART_PARAM_CONFIG.trans_delta_max)
            trans_delta = DART_PARAM_CONFIG.trans_delta_max;
        else if (trans_delta < -DART_PARAM_CONFIG.trans_delta_max)
            trans_delta = -DART_PARAM_CONFIG.trans_delta_max;
        DART.trans_ref.speed_ref  = PID_calc(&DART.trans_angle_pid, 0, trans_delta);
        DART.trans_motor.set.curr = PID_calc(&DART.trans_speed_pid,DART.trans_fdb.speed_fdb,DART.trans_ref.speed_ref);
    }
    DART.trans_motor.set.curr *= DART.trans_motor.direction;
#endif
}

/*-------------------- Send cmd --------------------*/

/**
 * @brief          发送控制量
 * @note           CAN 帧分配：
 *                   chassis(ID4) → CAN1 + 0x1FF（独立帧，M6020）
 *                   trans(ID3) + feed(ID2) → CAN1 + 0x200（合并帧，同一主控板）
 * @param[in]      none
 * @retval         none
 */
void DartMainSendCmd(void)
{

    CanCmdDjiMotor(CHASSIS_CAN,CHASSIS_STD_ID,DART.chassis_motor.set.curr,0,0,0); 
    CanCmdDjiMotor(DART_CAN,DART_TRANS_STD_ID,0,DART.feed_motor.set.curr, DART.trans_motor.set.curr, 0);//s

    ModifyDebugDataPackage(1, DART.chassis_ref.angle_ref, "chas_ref");
    ModifyDebugDataPackage(2, DART.chassis_fdb.angle_fdb, "chas_fdb");
    ModifyDebugDataPackage(3, DART.feed_ref.angle_ref,    "feed_ref");
    ModifyDebugDataPackage(4, DART.feed_fdb.angle_fdb,    "feed_fdb");
    ModifyDebugDataPackage(5, DART.trans_ref.angle_ref,   "trans_ref");
    ModifyDebugDataPackage(6, DART.trans_fdb.angle_fdb,   "trans_fdb");
}

#endif  // CHASSIS_TYPE == DART_CHASSIS && DART_BOARD_TYPE == DART_BOARD_MAIN
