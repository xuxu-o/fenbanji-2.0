/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : motor.h
  * @brief          : 电机控制模块头文件
  *                   包含伺服电机控制的定义和函数声明
  *                   X轴: PB8 (TIM4_CH3, APB1)
  *                   Y轴: PC6 (TIM8_CH1, Y1/Y2脉冲硬件并联), APB2
  *                   Z轴: PA9 (TIM1_CH2, APB2)
  ******************************************************************************
  * @attention
  *
  * STM32F103C8T6 伺服电机控制系统
  * - 脉冲输出: PA8 (TIM1_CH1)
  * - 方向控制: PA7
  * - 使能控制: PA6 (光耦反向：高电平有效)
  * - 每圈脉冲数: 10000
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "mydefine.h"
/* Exported types ------------------------------------------------------------*/

/**
  * @brief  电机运行状态枚举
  */
typedef enum {
    MOTOR_STATE_IDLE = 0,    /**< 空闲状态，可接收新命令 */
    MOTOR_STATE_RUNNING      /**< 运行状态，正在执行运动命令 */
} Motor_State_t;

/**
  * @brief  电机方向枚举
  */
typedef enum {
    MOTOR_DIR_CW = 0,        /**< 顺时针（正转） */
    MOTOR_DIR_CCW            /**< 逆时针（反转） */
} Motor_Direction_t;


/**
  * @brief  电机操作状态枚举
  */
typedef enum {
    MOTOR_OK = 0,            /**< 操作成功 */
    MOTOR_BUSY,              /**< 电机忙，拒绝新命令 */
    MOTOR_INVALID_PARAM,     /**< 参数无效 */
    MOTOR_NOT_ENABLED        /**< 电机未使能 */
} Motor_Status_t;

/**
  * @brief  梯形加减速阶段枚举
  */
typedef enum {
    RAMP_IDLE = 0,           /**< 空闲（无加减速） */
    RAMP_ACCEL,              /**< 加速阶段 */
    RAMP_CRUISE,             /**< 匀速阶段 */
    RAMP_DECEL               /**< 减速阶段 */
} Ramp_Phase_t;

/**
  * @brief  电机控制句柄结构体
  */
typedef struct {
    volatile uint32_t target_pulses;      /**< 目标脉冲数 */
    volatile uint32_t current_pulses;     /**< 当前脉冲数 */
    volatile Motor_State_t state;         /**< 运行状态 */
    Motor_Direction_t direction;          /**< 当前方向 */
    uint8_t enabled;                      /**< 使能状态 (1=使能, 0=禁用) */
    void (*complete_callback)(void);      /**< 运动完成回调函数 */

    /* 梯形加减速（David Austin整数算法） */
    volatile Ramp_Phase_t ramp_phase;     /**< 当前加减速阶段 */
    volatile uint32_t ramp_step;          /**< 加速段内步号（从1开始） */
    volatile uint32_t current_period;     /**< 当前ARR值 */
    volatile int32_t  ramp_rest;          /**< 余数累积（消除整数截断误差） */
    uint32_t accel_pulses;                /**< 加速段脉冲数 */
    uint32_t decel_start_pulse;           /**< 减速起始脉冲位置 */
    uint32_t cruise_period;               /**< 匀速段ARR（目标频率对应值） */
    uint32_t start_period;                /**< 起步ARR（起步频率对应值） */
} Motor_HandleTypeDef;

/**
  * @brief  轴ID枚举（底层驱动层）
  */
typedef enum {
    AXIS_X = 0,                           /**< X轴 */
    AXIS_Y,                               /**< Y轴（TIM2双路输出：CH1和CH2） */
    AXIS_Z,                               /**< Z轴 */
    AXIS_COUNT                            /**< 轴数量 = 3 */
} Axis_ID_t;

/* Exported constants --------------------------------------------------------*/

/** @defgroup Motor_Constants 电机常量
  * @{
  */

/**
 * 各轴每圈脉冲数（电子齿轮比）
 *
 * 说明：
 * 1. 这里定义的是“驱动器每转一圈，下位机需要输出多少脉冲”
 * 2. 三轴驱动器均配置为 200步 × 16细分 = 3200 脉冲/圈：
 *    - X: 3200 脉冲/圈
 *    - Y: 3200 脉冲/圈
 *    - Z: 3200 脉冲/圈
 * 3. 这组常量是位移/速度换算的第一真值源；
 *    后续凡是 RPM/频率/位移换算，都必须与这里保持一致
 */
#define PULSES_PER_REV_X            3200U    /* X轴: 200步 × 16细分 = 3200 脉冲/圈 */
#define PULSES_PER_REV_Y            3200U    /* Y轴: 200步 × 16细分 = 3200 脉冲/圈 */
#define PULSES_PER_REV_Z            3200U    /* Z轴: 200步 × 16细分 = 3200 脉冲/圈 */

/* 兼容保留：旧通用换算默认按X轴口径解释。
 * 新功能不要再把它当“三轴统一每圈脉冲数”使用；
 * 当前 Y 轴提速主链路已经不再依赖这个宏做真值计算。 */
#define PULSES_PER_REVOLUTION       PULSES_PER_REV_X

/** 每度脉冲数（兼容保留，默认按X轴每圈脉冲数） */
#define PULSES_PER_DEGREE           (PULSES_PER_REVOLUTION / 360.0f)

/** 最小角度分辨率（度） */
#define MOTOR_MIN_ANGLE_RESOLUTION  0.036f

/** @defgroup Motor_Speed_Limits 电机速度限制
  * @{
  */
/* 轴级 RPM 上限：
 * - 三轴 PPR 统一为 3200，RPM 上限受最大脉冲频率二次限制
 * - 200kHz / 3200 × 60 = 3750 RPM 为频率上限
 * - 以下按旧导程下的最大线速度等比换算到新导程 105mm */
#define MOTOR_MIN_RPM               60U      /**< 最小转速（避免定时器溢出） */
#define MOTOR_MAX_RPM_X             476U     /**< X轴最大转速 */
#define MOTOR_MAX_RPM_Y             800U     /**< Y轴最大转速：按距选速方案下抬高天花板，供长距2倍速使用 */
#define MOTOR_MAX_RPM_Z             400U     /**< Z轴最大转速 */
/* 兼容保留：旧通用限幅默认按X轴解释。 */
#define MOTOR_MAX_RPM               MOTOR_MAX_RPM_X
#define MOTOR_DEFAULT_RPM           200U     /**< 默认转速 */
#define MOTOR_RPM_Z                 117U     /**< Z轴统一转速 */

/* 生产基准转速（按距选速的1倍速锚点）：
 * - X = 333mm/s 对应 190RPM；
 * - Y 命令 666mm/s 换算约 761RPM，但提速前一直被 400 上限钳住，
 *   实机 1 倍速行为即 400RPM，故基准钉在 400；长距 2 倍速 = 800RPM */
#define MOTOR_PROD_BASE_RPM_X       190U     /**< X轴生产基准转速（短距/原速） */
#define MOTOR_PROD_BASE_RPM_Y       400U     /**< Y轴生产基准转速（短距/原速，保持提速前钳位值） */
/* 兼容保留旧宏名，避免其他代码引用报错 */
#define MOTOR_RPM_Z_UP              MOTOR_RPM_Z
#define MOTOR_RPM_Z_DOWN            MOTOR_RPM_Z
/** @} */

/** @defgroup Motor_Frequency_Limits 电机频率限制
  * @{
  */
/* 轴级最大脉冲频率：
 * - 当前三轴仍统一按 200kHz 保护
 * - 但限制入口已经下沉到底层 Axis_SetSpeed_RPM()/Axis_MovePulses()
 *
 * 兼容提示：
 * - MOTOR_MIN_FREQ_HZ 是历史保留宏，当前主链路并不拿它给 Y 轴做起步限速
 * - Y 轴首版起步频率已单独降到 3500Hz，别把这个宏误解成“所有轴都必须 >=10kHz” */
#define MOTOR_MIN_FREQ_HZ           10000U   /**< 历史保留最小频率口径，当前不作为Y轴起步频率真值 */
#define MOTOR_MAX_FREQ_X_HZ         200000U
#define MOTOR_MAX_FREQ_Y_HZ         200000U
#define MOTOR_MAX_FREQ_Z_HZ         200000U
/* 兼容保留：旧通用频率上限默认按X轴解释。 */
#define MOTOR_MAX_FREQ_HZ           MOTOR_MAX_FREQ_X_HZ
#define MOTOR_DEFAULT_FREQ_HZ       100000U  /**< 默认频率 (100kHz) */
/** @} */

/** @defgroup Ramp_Parameters 梯形加减速参数
  * @{
  */
/* 轴级起步频率：
 * - 三轴 PPR 统一为 3200 后，起步频率需根据实际线速度重新核算
 * - 旧值基于不同 PPR 计算，当前保留待调 */
#define RAMP_START_FREQ_X_HZ        7000U
#define RAMP_START_FREQ_Y_HZ        4500U
#define RAMP_START_FREQ_Z_HZ        7000U
/* 兼容保留：旧通用起步频率默认按X轴解释。 */
#define RAMP_START_FREQ_HZ          RAMP_START_FREQ_X_HZ
#define RAMP_ACCEL_X                12500U   /**< X轴加速度 */
/* Y 轴 PPR=3200、PPM=30 */
#define RAMP_ACCEL_Y                15250U   /**< Y轴加速度 */
#define RAMP_ACCEL_Z                100000U  /**< Z轴历史基准加速度（保留兼容） */
#define RAMP_ACCEL_Z_UNIFIED        3000U    /**< Z轴统一加速度 */
/* 兼容保留旧宏名 */
#define RAMP_ACCEL_Z_UP             RAMP_ACCEL_Z_UNIFIED
#define RAMP_ACCEL_Z_DOWN           RAMP_ACCEL_Z_UNIFIED
#define RAMP_DECEL_X                12875U   /**< X轴减速度 */
#define RAMP_DECEL_Y                15250U   /**< Y轴减速度 */
#define RAMP_DECEL_Z                RAMP_ACCEL_Z
#define RAMP_DECEL_Z_UNIFIED        5000U    /**< Z轴统一减速度 */
/* 兼容保留旧宏名 */
#define RAMP_DECEL_Z_UP             RAMP_DECEL_Z_UNIFIED
#define RAMP_DECEL_Z_DOWN           RAMP_DECEL_Z_UNIFIED
#define RAMP_MAX_PERIOD             65535U   /**< 最大ARR值（16位定时器上限） */
/** @} */

/** @defgroup Motor_Pulse_Limits 电机脉冲限制
  * @{
  */
#define MOTOR_MIN_PULSES            1U       /**< 最小脉冲数 */
#define MOTOR_MAX_PULSES            1000000U /**< 最大脉冲数 */
/** @} */

/** APB2定时器时钟频率 (TIM1/TIM8: H7 400MHz SYSCLK, APB2 /2=100MHz, timer x2=200MHz) */
#define MOTOR_TIM_APB2_CLK          200000000U

/** APB1定时器时钟频率 (TIM4: H7 400MHz SYSCLK, APB1 /2=100MHz, timer x2=200MHz) */
#define MOTOR_TIM_APB1_CLK          200000000U

/** @defgroup Lead_Screw_Parameters 丝杆导轨参数
  * @{
  */
/* 各轴等效导程（含机械传动比） */
#define LEAD_SCREW_PITCH_X_MM       105.0f   /**< X轴等效导程 105mm/圈（同步带传动） */
#define LEAD_SCREW_PITCH_Y_MM       52.5f    /**< Y轴等效导程 52.5mm/圈 */
#define LEAD_SCREW_PITCH_Z_MM       75.0f    /**< Z轴等效导程 75mm/圈 */

/* 各轴每毫米脉冲数 = PULSES_PER_REV / PITCH
 *
 * 这是“位移精度是否保持”的第二真值源：
 * - 驱动器电子齿轮一旦改动，代码侧 PPM 必须同步改
 * - 三轴均 3200 脉冲/圈；X 导程 105mm，Y 导程 52.5mm，Z 导程 75mm
 * - 只要这里与驱动器保持一致，距离换算就不会出错 */
#define PULSES_PER_MM_X             30U      /**< X轴: 3200/105 = 30.48 脉冲/mm，取整为 30 */
#define PULSES_PER_MM_Y             61U      /**< Y轴: 3200/52.5 = 60.95 脉冲/mm，取整为 61 */
#define PULSES_PER_MM_Z             43U      /**< Z轴: 3200/75  = 42.67 脉冲/mm，取整为 43 */
/* 兼容保留旧宏名 */
#define PULSES_PER_MM_Z_DOWN        PULSES_PER_MM_Z
#define PULSES_PER_MM_Z_UP          PULSES_PER_MM_Z

/*
 * Z轴位移补偿（统一，不再区分上下）
 * - 由于没有刹车，上下运动特性一致
 * - 保留基础补偿，但不再分方向
 */
#define Z_MOVE_COMP_SCALE           1.0f     /**< Z轴统一位移补偿比例（无补偿） */
#define Z_MOVE_COMP_OFFSET_MM       0.0f     /**< Z轴统一位移补偿偏置（无补偿） */
/* 兼容保留旧宏名 */
#define Z_MOVE_COMP_DOWN_SCALE      Z_MOVE_COMP_SCALE
#define Z_MOVE_COMP_DOWN_OFFSET_MM  Z_MOVE_COMP_OFFSET_MM
#define Z_MOVE_COMP_UP_SCALE        Z_MOVE_COMP_SCALE
#define Z_MOVE_COMP_UP_OFFSET_MM    Z_MOVE_COMP_OFFSET_MM

/* X轴限位：垂直传送带方向
 * 回零 Phase1 搜索采用“走到传感器触发为止”语义，限位只作最大行程帽，
 * 必须大于任意起始点到传感器的最大距离；放宽到 ±2000mm 覆盖未知初始位置 */
#define MIN_POSITION_X_MM           -2000.0f /**< X轴最小位置（回零搜索最大行程帽） */
#define MAX_POSITION_X_MM           2000.0f  /**< X轴最大位置 */

/* Y轴限位：沿传送带方向（同 X，Phase1 语义为搜索到传感器为止） */
#define MIN_POSITION_Y_MM           -2000.0f /**< Y轴最小位置 */
#define MAX_POSITION_Y_MM           2000.0f  /**< Y轴最大位置（回零搜索最大行程帽） */

/* Z轴位置窗口（现行约定：正=下降，负=上升，0=上参考点P05触发位置）。
   上界 0 = 上光电限位器：允许上升到上限位，但不许越过；
   下界 +550 = 上参考点向下 550mm。
   注意：Z 参考搜索链（z_ref_ctx.active）对本窗口有豁免，回零/爬行收口不受影响；
   普通运动不看传感器，本窗口是下行唯一软件防线，+550 必须保证仍高于下硬限位/P01 并留有机械余量 */
#define MIN_POSITION_Z_MM           0.0f     /**< Z轴最小位置（上参考点，普通运动不许向上越过） */
#define MAX_POSITION_Z_MM           550.0f   /**< Z轴最大位置（上参考点向下550mm） */
/** @} */

/** @defgroup Motor_Enable_Pins 电机使能（EN）引脚配置
 * 使能=拉高，失能=拉低。Y轴一拖二：Y1/Y2 两驱动器 EN 并联共用一个脚。
 * Z 轴无 EN 线（硬件常使能），不参与。
 * 注意：CubeMX(.ioc) 未配置 PD3/PD14，GPIO 初始化在 motor.c 的 Axis_Init 中手工完成，
 *       重新生成代码不会被覆盖。
 * @{ */
#define X_EN_GPIO_Port          GPIOD
#define X_EN_Pin                GPIO_PIN_3
#define Y_EN_GPIO_Port          GPIOD
#define Y_EN_Pin                GPIO_PIN_14
#define MOTOR_EN_ENABLE_LEVEL   GPIO_PIN_SET       /**< 使能=拉高 */
#define MOTOR_EN_DISABLE_LEVEL  GPIO_PIN_RESET     /**< 失能=拉低 */
/** @} */

/** @} */


/* Exported functions prototypes ---------------------------------------------*/

/** @defgroup Motor_Conversion_Functions 单位转换函数（公共工具）
  * @{
  */

/**
  * @brief  角度转脉冲数
  * @param  angle: 角度（度）
  * @retval 脉冲数
  */
uint32_t Angle_To_Pulses(float angle);

/**
  * @brief  圈数转脉冲数
  * @param  revolutions: 圈数
  * @retval 脉冲数
  */
uint32_t Revolutions_To_Pulses(float revolutions);

/**
  * @brief  RPM转频率
  * @param  rpm: 转速（RPM）
  * @retval 频率（Hz，兼容保留，默认按X轴解释）
  */
uint32_t RPM_To_Frequency(uint16_t rpm);

/**
  * @brief  频率转定时器周期值
  * @param  freq_hz: 频率（Hz）
  * @retval 定时器周期值
  */
uint32_t Frequency_To_Period(uint32_t freq_hz, uint32_t tim_clk);

/**
  * @brief  距离转脉冲数
  * @param  distance_mm: 距离（mm）
  * @param  dir: 运动方向
  * @retval 脉冲数
  */
uint32_t Distance_mm_To_Pulses(float distance_mm, Axis_ID_t axis, Motor_Direction_t dir);

/**
  * @brief  估算指定轴完成本次位移所需时间
  * @param  axis: 轴ID
  * @param  distance_mm: 位移距离（mm，必须为非负值）
  * @param  dir: 运动方向
  * @retval 估算时间（ms）
  * @note   只读估算接口，复用底层梯形/三角形参数，不触发真实运动。
  */
uint32_t Axis_EstimateMoveTimeMs(Axis_ID_t axis, float distance_mm, Motor_Direction_t dir);

/** @} */

/* -------------------------------------------------------------------------- */
/*                              Axis层API（多轴支持）                          */
/* -------------------------------------------------------------------------- */

/** @defgroup Axis_Init_Functions Axis层初始化函数
  * @{
  */

/**
  * @brief  初始化指定轴
  * @param  axis: 轴ID (AXIS_X 或 AXIS_Y 或 AXIS_Z)
  * @retval 无
  */
void Axis_Init(Axis_ID_t axis);

/** @} */

/** @defgroup Axis_Enable_Functions Axis层使能控制函数
  * @{
  */

/**
  * @brief  使能指定轴
  * @param  axis: 轴ID
  * @retval 无
  */
void Axis_Enable(Axis_ID_t axis);

/**
  * @brief  禁用指定轴
  * @param  axis: 轴ID
  * @retval 无
  */
void Axis_Disable(Axis_ID_t axis);

/**
  * @brief  检查指定轴是否使能
  * @param  axis: 轴ID
  * @retval 1=已使能, 0=已禁用
  */
uint8_t Axis_IsEnabled(Axis_ID_t axis);

/** @} */

/** @defgroup Axis_Direction_Functions Axis层方向控制函数
  * @{
  */

/**
  * @brief  设置指定轴方向
  * @param  axis: 轴ID
  * @param  dir: 方向 (MOTOR_DIR_CW 或 MOTOR_DIR_CCW)
  * @retval 无
  */
void Axis_SetDirection(Axis_ID_t axis, Motor_Direction_t dir);

/** @} */

/** @defgroup Axis_Speed_Functions Axis层速度控制函数
  * @{
  */

/**
  * @brief  设置指定轴转速（RPM）
  * @param  axis: 轴ID
  * @param  rpm: 转速（按轴限幅）
  * @retval 无
  */
void Axis_SetSpeed_RPM(Axis_ID_t axis, uint16_t rpm);

/**
 * @brief  读取指定轴当前目标转速（RPM）
 * @param  axis: 轴ID
 * @retval 当前目标转速
 */
uint16_t Axis_GetSpeed_RPM(Axis_ID_t axis);

/**
 * @brief  设置指定轴的加减速增强标志
 * @param  axis: 轴ID
 * @param  on:   1=加减速×2（长距提速）, 0=原始加减速
 * @retval 无
 * @note   供按距选速策略使用：Axis_MovePulses（实跑）与
 *         Axis_EstimateMoveTimeMs（估时）共用同一标志，保证两者同口径。
 *         回零/慢搜等非生产链路入口必须显式清 0。
 */
void Axis_SetRampBoost(Axis_ID_t axis, uint8_t on);

/** @} */

/** @defgroup Axis_Motion_Functions Axis层运动控制函数
  * @{
  */

/**
  * @brief  按指定脉冲数移动指定轴
  * @param  axis: 轴ID
  * @param  pulses: 脉冲数
  * @param  dir: 运动方向
  * @retval Motor_Status_t 操作状态
  */
Motor_Status_t Axis_MovePulses(Axis_ID_t axis, uint32_t pulses, Motor_Direction_t dir);

/**
  * @brief  以恒速无加减速方式移动指定轴
  * @param  axis: 轴ID
  * @param  pulses: 脉冲数
  * @param  dir: 运动方向
  * @param  rpm: 目标转速（专用慢搜口径，允许低于全局MOTOR_MIN_RPM）
  * @retval Motor_Status_t 操作状态
  * @note   仅供需要“低速且不要梯形起停”的专用场景使用，普通运动仍走 Axis_MovePulses()
  */
Motor_Status_t Axis_MovePulsesConstSpeed(Axis_ID_t axis,
                                         uint32_t pulses,
                                         Motor_Direction_t dir,
                                         uint16_t rpm);

/**
  * @brief  获取指定轴状态
  * @param  axis: 轴ID
  * @retval Motor_State_t 当前状态
  */
Motor_State_t Axis_GetState(Axis_ID_t axis);

/**
  * @brief  获取指定轴当前脉冲计数
  * @param  axis: 轴ID
  * @retval 已发送的脉冲数
  */
uint32_t Axis_GetCurrentPulses(Axis_ID_t axis);

/**
  * @brief  停止指定轴（正常停止）
  * @param  axis: 轴ID
  * @retval 无
  */
void Axis_Stop(Axis_ID_t axis);

/**
  * @brief  紧急停止指定轴
  * @param  axis: 轴ID
  * @retval 无
  */
void Axis_EmergencyStop(Axis_ID_t axis);

/** @} */

/** @defgroup Axis_Callback_Functions Axis层回调函数
  * @{
  */

/**
  * @brief  注册指定轴运动完成回调函数
  * @param  axis: 轴ID
  * @param  cb: 回调函数指针，参数为完成的轴ID
  * @retval 无
  */
void Axis_RegisterCallback(Axis_ID_t axis, void (*cb)(Axis_ID_t));

/**
  * @brief  冻结轴的当前进度(用于急停)
  * @param  axis: 轴ID
  * @param  current_pulses: 输出当前脉冲数
  * @param  target_pulses: 输出目标脉冲数
  * @retval 1=有运动中的任务, 0=空闲
  */
uint8_t Axis_FreezeProgress(Axis_ID_t axis, uint32_t* current_pulses, uint32_t* target_pulses);

/** @} */

/* -------------------------------------------------------------------------- */
/*                              定时器回调函数                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief  TIM4脉冲计数和停止控制回调（X轴）
 * @note   由HAL_TIM_PeriodElapsedCallback调用
 * @retval 无
 */
void Motor_TIM4_Callback(void);

/**
 * @brief  TIM8脉冲计数和停止控制回调（Y轴）
 * @note   由HAL_TIM_PeriodElapsedCallback调用
 *         Y轴单路TIM8_CH1(PC6)输出，Y1/Y2驱动器脉冲硬件并联
 * @retval 无
 */
void Motor_TIM8_Callback(void);

/**
 * @brief  TIM1脉冲计数和停止控制回调（Z轴）
 * @note   由HAL_TIM_PeriodElapsedCallback调用
 * @retval 无
 */
void Motor_TIM1_Callback(void);

/* -------------------------------------------------------------------------- */
/*                              传送带驱动                                    */
/* -------------------------------------------------------------------------- */

/**
  * @brief  按上位机指令应用传送带速度/方向（TIM3_CH4脉冲频率，无使能线）
  * @param  direction_code: 0=停止, 1=正转, 2=反转
  * @param  speed_mm_s: 目标带速 (mm/s)，取绝对值使用
  * @retval 无
  */
void Conveyor_Apply(uint8_t direction_code, float speed_mm_s);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
