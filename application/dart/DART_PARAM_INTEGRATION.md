# 飞镖参数在线配置集成指南

## 概述

基于 `led_diagnostics.c` 的思路，实现飞镖系统参数的在线实时调整，无需重新烧录固件。

## 实现原理

```
上位机 ──"DART_PARAM 1 150.0\n"──> USB CDC ──> 下位机解析 ──> 修改全局变量
                                                              ↓
上位机 <──"DART_PARAM_ACK 1 150.000000\n"── USB CDC <── 确认回显 ←┘
                                                              ↓
                        dart_main.c 实时读取 DART_PARAM_CONFIG <──┘
```

**核心思想**：
- 参数存储在全局结构体 `DART_PARAM_CONFIG` 中（使用 `volatile` 修饰）
- USB接收命令后立即修改全局变量
- dart_main.c 在初始化和控制循环中实时读取最新值
- 参数立即生效，无需重启

## 集成步骤

### 步骤1：修改 dart_main.c 初始化部分

在 `DartMainInit()` 函数开头添加：

```c
#include "dart_param_config.h"

void DartMainInit(void)
{
    // 【新增】初始化参数配置模块
    DartParamConfigInit();

    /* ----- Chassis（ID1，M6020） ----- */
    MotorInit(&DART.chassis_motor, 1, 1, DJI_M6020, CHASSIS_DIRECTION, 1.0f, 0);
    
    // 【修改】从全局配置读取PID参数，而不是硬编码
    const fp32 pid_chassis_angle[3] = {
        DART_PARAM_CONFIG.chassis_angel_pid_kp,  // 读取配置
        DART_PARAM_CONFIG.chassis_angel_pid_ki,
        DART_PARAM_CONFIG.chassis_angel_pid_kd
    };
    const fp32 pid_chassis_speed[3] = {
        DART_PARAM_CONFIG.chassis_speed_pid_kp,  // 读取配置
        DART_PARAM_CONFIG.chassis_speed_pid_ki,
        DART_PARAM_CONFIG.chassis_speed_pid_kd
    };
    PID_init(&DART.chassis_angle_pid, PID_POSITION, pid_chassis_angle, 
             CHASSIS_ANGEL_PID_MAX_OUT, CHASSIS_ANGEL_PID_MAX_IOUT);
    PID_init(&DART.chassis_speed_pid, PID_POSITION, pid_chassis_speed, 
             CHASSIS_PID_MAX_OUT, CHASSIS_PID_MAX_IOUT);

    // Feed 和 Trans 电机的初始化同样修改
    // ...
}
```

### 步骤2：修改 dart_main.c 控制部分

在需要使用参数的地方，从 `DART_PARAM_CONFIG` 读取：

```c
void DartMainReference(void)
{
    // 【修改】使用配置中的到位阈值
    if (fabsf(DART.feed_ref.angle_ref - DART.feed_fdb.angle_fdb) > DART_PARAM_CONFIG.arrive_threshold)
    {
        DART.feed_move_flag = 1;
    }
    
    // 【修改】使用配置中的延时参数
    if (DART.feed_step == 2 &&
        osKernelSysTick() - DART.feed_delay_start >= DART_PARAM_CONFIG.feed_delay_ms)
    {
        // ...
    }
}

void DartMainConsole(void)
{
    // 【修改】使用配置中的delta限制
    feed_delta = DART.feed_ref.angle_ref - DART.feed_fdb.angle_fdb;
    if (feed_delta > DART_PARAM_CONFIG.feed_delta_max)
        feed_delta = DART_PARAM_CONFIG.feed_delta_max;
    else if (feed_delta < -DART_PARAM_CONFIG.feed_delta_max)
        feed_delta = -DART_PARAM_CONFIG.feed_delta_max;
}
```

### 步骤3：添加PID参数热更新支持

在控制循环中添加PID参数更新逻辑：

```c
void DartMainConsole(void)
{
    // 【新增】定期更新PID参数（每100个控制周期更新一次，避免频繁修改）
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
        
        // Feed 和 Trans 同样更新
        // ...
    }

    // 原有控制逻辑
    // ...
}
```

### 步骤4：修改 usb_task.c 添加命令处理

在 `UsbReceiveData()` 函数的switch语句中添加：

```c
#include "dart_param_config.h"

static void UsbReceiveData(void)
{
    // ... 原有代码 ...
    
    while (sof_address <= rx_data_end_address) {
        // ... 原有解析代码 ...
        
        if (crc16_ok) {
            switch (data_id) {
                // ... 原有case ...
                
                case DART_PARAM_CONFIG_RECEIVE_ID: {  // 新增ID，例如 0x05
                    // 【新增】处理参数配置命令
                    DartParamConfigReceive(sof_address + 4, data_len);
                    RECEIVE_TIME = HAL_GetTick();
                } break;
                
                default:
                    break;
            }
        }
    }
}
```

### 步骤5：添加定期状态上报

在 `usb_task()` 主循环中添加：

```c
void usb_task(void const * argument)
{
    // ... 初始化代码 ...

    while (1) {
        UsbSendData();
        UsbReceiveData();
        GetCmdData();
        GetVirtualRcCtrlData();
        
        // 【新增】定期发送参数状态
#if (CHASSIS_TYPE == DART_CHASSIS)
        DartParamConfigReport();
#endif

        // ... 原有代码 ...
    }
}
```

## 参数ID对照表

| 参数ID | 参数名称 | 默认值 | 范围 | 说明 |
|--------|---------|--------|------|------|
| 1 | DART_SPEED_PID_KP | 120.0 | 0~500 | Trans速度环比例系数 |
| 2 | DART_SPEED_PID_KI | 1.0 | 0~50 | Trans速度环积分系数 |
| 3 | DART_SPEED_PID_KD | 1.0 | 0~50 | Trans速度环微分系数 |
| 4 | DART_ANGEL_PID_KP | 50.0 | 0~200 | Trans角度环比例系数 |
| 5 | DART_ANGEL_PID_KI | 0.05 | 0~10 | Trans角度环积分系数 |
| 6 | DART_ANGEL_PID_KD | 0.05 | 0~10 | Trans角度环微分系数 |
| 11-16 | Feed PID | 见代码 | - | Feed电机PID参数 |
| 21-26 | Chassis PID | 见代码 | - | Chassis电机PID参数 |
| 31 | DART_SPEED | 5.0 | 0~10 | 飞镖速度限制 |
| 32 | ARRIVE_THRESHOLD | 0.05 | 0.01~0.2 | 到位判定阈值(rad) |
| 33 | TRANS_DELTA_MAX | 2.0 | 0.5~5.0 | Trans角度变化限幅 |
| 34 | FEED_DELTA_MAX | 2.0 | 0.5~5.0 | Feed角度变化限幅 |
| 41 | CAMERA_FX_PX | 1706.0 | 500~3000 | 相机焦距(像素) |
| 42 | ANGLE_GAIN | 2.0 | 0.5~5.0 | 视觉角度增益 |
| 43 | ARRIVE_ANGLE | 0.01745 | 0.001~0.1 | 视觉到位角度(rad) |
| 51 | FEED_DELAY_MS | 3000 | 100~5000 | Feed延时(ms) |
| 52 | TRANS_DELAY_MS | 3000 | 100~5000 | Trans延时(ms) |

## 使用示例

### 命令格式

```
DART_PARAM <参数ID> <参数值>\n
```

### 示例命令

```bash
# 修改Trans速度环Kp为150.0
DART_PARAM 1 150.0

# 修改到位阈值为0.08弧度
DART_PARAM 32 0.08

# 修改视觉角度增益为2.5
DART_PARAM 42 2.5

# 修改Feed延时为2000ms
DART_PARAM 51 2000
```

### 下位机回显

```
DART_PARAM_ACK 1 150.000000
DART_PARAM_ACK 32 0.080000
DART_PARAM_ACK 42 2.500000
DART_PARAM_ACK 51 2000.000000
```

### 状态上报（每250ms轮询发送）

```
DART_PARAM_STATUS 1 150.000000
DART_PARAM_STATUS 4 50.000000
DART_PARAM_STATUS 32 0.080000
...
```

## 上位机界面（待开发）

建议在 `renderer.js` 中添加参数配置界面：

```javascript
// 发送参数配置命令
async function sendDartParam(paramId, value) {
  const command = `DART_PARAM ${paramId} ${value}\n`;
  await window.electronAPI.sendRawData(command);
}

// 监听参数ACK
window.electronAPI.onDartParamAck((paramId, value) => {
  console.log(`参数${paramId}已更新为${value}`);
  updateParamUI(paramId, value);
});

// HTML界面示例
<div class="param-config">
  <label>Trans速度Kp: <input id="param_1" type="number" step="0.1" /></label>
  <button onclick="sendDartParam(1, document.getElementById('param_1').value)">
    应用
  </button>
</div>
```

## 调试技巧

### 1. 使用串口助手测试

可以直接通过串口助手发送文本命令：
```
DART_PARAM 1 150.0
```
观察下位机回显验证功能。

### 2. 实时监控参数

在 `dart_main.c` 中添加调试输出：
```c
ModifyDebugDataPackage(1, DART_PARAM_CONFIG.dart_speed_pid_kp, "trans_kp");
ModifyDebugDataPackage(2, DART.trans_motor.set.curr, "trans_cur");
```

### 3. 参数保存与恢复

调试完成后，可以通过发送特殊命令保存参数：
```
DART_PARAM 999 1  // 保存当前参数到Flash
DART_PARAM 998 1  // 恢复默认参数
```

## 注意事项

1. **参数范围验证**：建议在 `DartParamConfigSet()` 中添加参数范围检查
2. **PID更新频率**：不要每个控制周期都更新PID参数，会影响积分项
3. **断电恢复**：当前参数断电后恢复默认值，如需持久化请实现Flash功能
4. **线程安全**：使用 `volatile` 修饰确保多线程访问安全
5. **调试优先级**：参数调试时建议先调 Kp，再调 Ki，最后调 Kd

## 编译配置

在 Keil MDK 中添加源文件：
```
Application/dart/dart_param_config.c
Application/dart/dart_param_config.h
```

在 `usb_typdef.h` 中添加：
```c
#define DART_PARAM_CONFIG_RECEIVE_ID ((uint8_t)0x05)
```

## 测试清单

- [ ] 参数配置模块初始化成功
- [ ] USB命令解析正确
- [ ] 参数设置后立即生效
- [ ] ACK回显格式正确
- [ ] 状态上报定期发送
- [ ] PID参数热更新有效
- [ ] 参数范围限制正常
- [ ] 断电后恢复默认值

## 进阶功能（可选）

1. **参数配置文件**：实现Flash读写，支持配置文件保存
2. **参数预设**：支持多组预设参数快速切换
3. **参数记录**：记录参数修改历史，方便回溯
4. **权限控制**：添加密码验证，防止误操作
5. **批量配置**：支持一次发送多个参数

---

*文档版本：v1.0 | 创建日期：2026-04*
