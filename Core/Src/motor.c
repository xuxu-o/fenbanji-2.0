/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : motor.c
 * @brief          : 电机控制模块实现
 *                   臂1 X=PB8/TIM16_CH1  Y=PC6/TIM8_CH1  Z=PB0/TIM3_CH3
 *                   臂2 X=PB9/TIM17_CH1  Y=PF8/TIM13_CH1 Z=PF9/TIM14_CH1
 *                   传送带 PD12/TIM4_CH1（无 UPDATE 中断，不占轴回调）
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include "xl9555_output.h"
#include "stack_diag.h"
#include "sorting_state_machine.h"
#include <math.h>

/* External variables --------------------------------------------------------*/
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;   /* 传送带 TIM4_CH1 / PD12 */
extern TIM_HandleTypeDef htim8;
extern TIM_HandleTypeDef htim13;
extern TIM_HandleTypeDef htim14;
extern TIM_HandleTypeDef htim16;
extern TIM_HandleTypeDef htim17;

/* Private types -------------------------------------------------------------*/

/**
  * @brief  轴配置结构体（只读，存放在const区）
  */
typedef struct {
    GPIO_TypeDef* srv_port;     /**< 使能GPIO端口 */
    uint16_t srv_pin;           /**< 使能GPIO引脚 */
    TIM_HandleTypeDef* htim;    /**< 定时器句柄指针 */
    uint32_t tim_channel;       /**< 定时器通道 */
    uint32_t tim_clk;           /**< 定时器时钟频率(Hz) */
} Axis_Config_t;

/** XL9555 输出方向位（port: 0=第一片 1=第二片；pin: 丝印 P0x/P1x 的低位号） */
typedef struct {
    uint8_t port;
    uint8_t pin;
} DirPin_t;

/* Private variables ---------------------------------------------------------*/

/**
  * @brief  六轴配置表（四代机：一条轴一个独立定时器，无并联、无使能线）
  * @note   方向控制走 XL9555 扩展芯片（I2C），DIR 位见 s_axis_dir[]。
  *         srv_port/srv_pin 仅为结构体兼容保留，不被使用。
  */
static const Axis_Config_t axis_config[AXIS_COUNT] = {
    /* 臂1 X：PB8  / TIM16_CH1 (APB2) */
    {NULL, 0, &htim16, TIM_CHANNEL_1, MOTOR_TIM_APB2_CLK},
    /* 臂1 Y：PC6  / TIM8_CH1  (APB2) */
    {NULL, 0, &htim8,  TIM_CHANNEL_1, MOTOR_TIM_APB2_CLK},
    /* 臂1 Z：PB0  / TIM3_CH3  (APB1) */
    {NULL, 0, &htim3,  TIM_CHANNEL_3, MOTOR_TIM_APB1_CLK},
    /* 臂2 X：PB9  / TIM17_CH1 (APB2) */
    {NULL, 0, &htim17, TIM_CHANNEL_1, MOTOR_TIM_APB2_CLK},
    /* 臂2 Y：PF8  / TIM13_CH1 (APB1) */
    {NULL, 0, &htim13, TIM_CHANNEL_1, MOTOR_TIM_APB1_CLK},
    /* 臂2 Z：PF9 / TIM14_CH1 (APB1) */
    {NULL, 0, &htim14, TIM_CHANNEL_1, MOTOR_TIM_APB1_CLK}
};

/** 六轴 DIR 静态表：DIR 序号与 PUL 序号一致。
 *  丝印无 P08/P09，故 P10~P17 从 bit8 起跳号（如 P13=(1<<11)、P17=(1<<15)）。
 *  X1 P017 / X2 P016 / Y1 P005 / Y2 P004 / Z1 P001 / Z2 P002 */
static const DirPin_t s_axis_dir[AXIS_COUNT] = {
    [AXIS_X1] = {1U, 7U},
    [AXIS_Y1] = {0U, 5U},
    [AXIS_Z1] = {0U, 1U},
    [AXIS_X2] = {1U, 6U},
    [AXIS_Y2] = {0U, 4U},
    [AXIS_Z2] = {0U, 2U}
};

static inline uint8_t IsXAxis(Axis_ID_t axis) { return (axis == AXIS_X1) || (axis == AXIS_X2); }
static inline uint8_t IsYAxis(Axis_ID_t axis) { return (axis == AXIS_Y1) || (axis == AXIS_Y2); }
static inline uint8_t IsZAxis(Axis_ID_t axis) { return (axis == AXIS_Z1) || (axis == AXIS_Z2); }

/** 把已确定的方向电平写到该轴自己的 XL9555 DIR 位。
 *  @retval HAL_OK 写入并回读校验成功；否则方向未确认，禁止发脉冲 */
static HAL_StatusTypeDef Axis_WriteDirPin(Axis_ID_t axis, GPIO_PinState state) {
    if (axis < AXIS_COUNT) {
        return XL9555_Output_WritePin(s_axis_dir[axis].port, s_axis_dir[axis].pin, state);
    }
    return HAL_ERROR;
}

/** 轴句柄数组（运行时状态） */
static Motor_HandleTypeDef axes[AXIS_COUNT];

/** 轴回调函数数组 */
static void (*axis_callbacks[AXIS_COUNT])(Axis_ID_t);

/** 轴速度数组（RPM） */
static uint16_t axis_rpm[AXIS_COUNT];
/* An emergency stop during a blocking direction write invalidates that start. */
static volatile uint32_t axis_stop_epoch[AXIS_COUNT];

/** 轴加减速增强标志（按距选速：长距运动加减速×1.5，与速度同步生效） */
static uint8_t axis_ramp_boost[AXIS_COUNT];
static uint32_t axis_ramp_accel_override[AXIS_COUNT];
static uint32_t axis_ramp_decel_override[AXIS_COUNT];
static uint8_t axis_ramp_override_valid[AXIS_COUNT];

/* Private function prototypes -----------------------------------------------*/
static void Motor_TIM_Callback_Common(Axis_ID_t axis);
static inline GPIO_PinState Axis_GetDirPinState(Axis_ID_t axis, Motor_Direction_t dir);
static inline float Axis_CompensateDistanceMm(Axis_ID_t axis, float distance_mm, Motor_Direction_t dir);
static uint32_t Axis_GetPulsesPerRevolutionLocal(Axis_ID_t axis);
static uint16_t Axis_GetMaxRpmLocal(Axis_ID_t axis);
static uint32_t Axis_GetMaxFrequencyHzLocal(Axis_ID_t axis);
static uint32_t Axis_GetRampStartFrequencyHzLocal(Axis_ID_t axis);
static uint32_t Axis_GetDecelEndFrequencyHzLocal(Axis_ID_t axis);
static uint32_t Axis_RPM_To_FrequencyLocal(Axis_ID_t axis, uint16_t rpm);

/**
 * @brief  设置轴定时器ARR和CCR（用于加减速ISR中动态修改周期）
 * @param  axis: 轴ID
 * @param  period: 新的ARR值（已限制在16位范围内）
 * @retval 无
 */
static inline void Ramp_SetPeriod(Axis_ID_t axis, uint32_t period) {
    uint16_t p  = (uint16_t)period;
    uint16_t pw = p / 2;
    __HAL_TIM_SET_AUTORELOAD(axis_config[axis].htim, p);
    __HAL_TIM_SET_COMPARE(axis_config[axis].htim, axis_config[axis].tim_channel, pw);
}

/**
 * @brief  将逻辑运动方向映射为 DIR 引脚电平
 * @note   逻辑坐标到物理方向由 APP 层统一处理，底层只写已确定的电机方向。
 *         X 类轴（X1/X2）取反；Y/Z 类极性先按同构复制，留待 S6 点动验证后再调，
 *         绝不返工去改上层坐标。
 */
static inline GPIO_PinState Axis_GetDirPinState(Axis_ID_t axis, Motor_Direction_t dir) {
  GPIO_PinState state = (dir == MOTOR_DIR_CW) ? GPIO_PIN_SET : GPIO_PIN_RESET;

  if (IsXAxis(axis)) {
    state = (state == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
  }

  return state;
}

/**
 * @brief  对目标位移做底层补偿（仅影响发脉冲数量）
 * @note   Z轴下降方向主要是整体偏大；上升方向则叠加了明显机械空程。
 *         因此下降按比例收缩，上升使用“比例 + 固定补偿”模型。
 *         这里只修正“要发多少脉冲”，不直接改上层坐标值；
 *         坐标口径依然保持物理毫米，避免状态机和规划层出现双重补偿。
 */
static inline float Axis_CompensateDistanceMm(Axis_ID_t axis, float distance_mm, Motor_Direction_t dir) {
  if (!IsZAxis(axis) || distance_mm <= 0.0f) {
    return distance_mm;
  }

  if (dir == MOTOR_DIR_CW) {
    return distance_mm * Z_MOVE_COMP_DOWN_SCALE + Z_MOVE_COMP_DOWN_OFFSET_MM;
  }

  return distance_mm * Z_MOVE_COMP_UP_SCALE + Z_MOVE_COMP_UP_OFFSET_MM;
}

/* 本地 helper：当前真正参与六轴换算的每圈脉冲真值都从这里取，
 * 避免后续逻辑再误用旧全局 PULSES_PER_REVOLUTION。 */
static uint32_t Axis_GetPulsesPerRevolutionLocal(Axis_ID_t axis) {
  switch (axis) {
    case AXIS_X1:
    case AXIS_X2: return PULSES_PER_REV_X;
    case AXIS_Y1:
    case AXIS_Y2: return PULSES_PER_REV_Y;
    case AXIS_Z1:
    case AXIS_Z2: return PULSES_PER_REV_Z;
    default:     return PULSES_PER_REV_X;
  }
}

/* 轴级 RPM 上限：
 * - X/Z 保持当前代码基线
 * - Y 单独放开
 * 注意这里只是第一道限幅，后面还会受“最大脉冲频率”约束。 */
static uint16_t Axis_GetMaxRpmLocal(Axis_ID_t axis) {
  switch (axis) {
    case AXIS_X1:
    case AXIS_X2: return MOTOR_MAX_RPM_X;
    case AXIS_Y1:
    case AXIS_Y2: return MOTOR_MAX_RPM_Y;
    case AXIS_Z1:
    case AXIS_Z2: return MOTOR_MAX_RPM_Z;
    default:     return MOTOR_MAX_RPM_X;
  }
}

/* 轴级最大脉冲频率：
 * 六轴按轴类限幅；两臂同型号，共用同一组参数。 */
static uint32_t Axis_GetMaxFrequencyHzLocal(Axis_ID_t axis) {
  switch (axis) {
    case AXIS_X1:
    case AXIS_X2: return MOTOR_MAX_FREQ_X_HZ;
    case AXIS_Y1:
    case AXIS_Y2: return MOTOR_MAX_FREQ_Y_HZ;
    case AXIS_Z1:
    case AXIS_Z2: return MOTOR_MAX_FREQ_Z_HZ;
    default:     return MOTOR_MAX_FREQ_X_HZ;
  }
}

/* 轴级梯形起步频率。
 * Y 轴在 5000 脉冲/圈下若沿用旧 7000Hz，会导致起步线速度明显变快，
 * 所以需要单独收口，别再走旧统一宏。 */
static uint32_t Axis_GetRampStartFrequencyHzLocal(Axis_ID_t axis) {
  switch (axis) {
    case AXIS_X1:
    case AXIS_X2: return RAMP_START_FREQ_X_HZ;
    case AXIS_Y1:
    case AXIS_Y2: return RAMP_START_FREQ_Y_HZ;
    case AXIS_Z1:
    case AXIS_Z2: return RAMP_START_FREQ_Z_HZ;
    default:     return RAMP_START_FREQ_X_HZ;
  }
}

/* 减速终点频率（独立收尾刹停速度下限）。
 * 2026-10-23 拆出：起步频率不再兼任减速终点，砍掉减速低速长尾。 */
static uint32_t Axis_GetDecelEndFrequencyHzLocal(Axis_ID_t axis) {
  switch (axis) {
    case AXIS_X1:
    case AXIS_X2: return RAMP_DECEL_END_FREQ_X_HZ;
    case AXIS_Y1:
    case AXIS_Y2: return RAMP_DECEL_END_FREQ_Y_HZ;
    case AXIS_Z1:
    case AXIS_Z2: return RAMP_DECEL_END_FREQ_Z_HZ;
    default:     return RAMP_DECEL_END_FREQ_X_HZ;
  }
}

/* 真正的 RPM -> STEP 频率换算入口。
 * 以后凡是六轴真实运动或估时需要频率，都应走这里：
 * 1. 先用该轴自己的每圈脉冲数换算
 * 2. 再按该轴自己的最大脉冲频率裁顶
 * 这样 Y 改电子齿轮后，真实运动与估时仍保持同源，
 * 不会再出现“命令速度看着一样，实际线速度和 ETA 却各算各的”这种破事。 */
static uint32_t Axis_RPM_To_FrequencyLocal(Axis_ID_t axis, uint16_t rpm) {
  uint64_t freq_hz;
  uint32_t max_freq_hz;

  freq_hz = ((uint64_t)rpm * (uint64_t)Axis_GetPulsesPerRevolutionLocal(axis)) / 60ULL;
  max_freq_hz = Axis_GetMaxFrequencyHzLocal(axis);
  if (freq_hz > (uint64_t)max_freq_hz) {
    freq_hz = (uint64_t)max_freq_hz;
  }

  return (uint32_t)freq_hz;
}

/* Exported functions --------------------------------------------------------*/

/* -------------------------------------------------------------------------- */
/*                              单位转换函数（公共工具）                        */
/* -------------------------------------------------------------------------- */

/**
 * @brief  角度转脉冲数
 * @param  angle: 角度（度）
 * @retval 脉冲数
 */
uint32_t Angle_To_Pulses(float angle) {
  return (uint32_t)(angle * PULSES_PER_DEGREE + 0.5f);
}

/**
 * @brief  圈数转脉冲数
 * @param  revolutions: 圈数
 * @retval 脉冲数
 */
/* 兼容保留：历史通用工具，默认按 X 轴每圈脉冲数解释。
 * 本次 Y 提速主链路不依赖这个函数，后续若有人要拿它算 Y/Z，必须先确认口径。 */
uint32_t Revolutions_To_Pulses(float revolutions) {
  return (uint32_t)(revolutions * PULSES_PER_REVOLUTION + 0.5f);
}

/**
 * @brief  RPM转频率
 * @param  rpm: 转速（RPM）
 * @retval 频率（Hz）
 */
/* 兼容保留：默认按 X 轴口径解释。
 * 新逻辑若涉及真实三轴频率换算，必须优先使用 Axis_RPM_To_FrequencyLocal(axis, rpm)。 */
uint32_t RPM_To_Frequency(uint16_t rpm) {
  return Axis_RPM_To_FrequencyLocal(AXIS_X1, rpm);
}

/**
 * @brief  频率转定时器周期值
 * @param  freq_hz: 频率（Hz）
 * @param  tim_clk: 定时器时钟频率（Hz）
 * @retval 定时器周期值（兼容TIM5的32位ARR）
 */
uint32_t Frequency_To_Period(uint32_t freq_hz, uint32_t tim_clk) {
  if (freq_hz == 0) {
    return 0xFFFFFFFFU;
  }

  uint32_t period = tim_clk / freq_hz;

  if (period == 0) {
    return 0;
  }

  return period - 1;
}

/**
 * @brief  距离转脉冲数
 * @param  distance_mm: 距离（mm）
 * @retval 脉冲数
 */
uint32_t Distance_mm_To_Pulses(float distance_mm, Axis_ID_t axis, Motor_Direction_t dir) {
  float compensated_distance_mm = Axis_CompensateDistanceMm(axis, distance_mm, dir);
  uint32_t ppm;
  switch (axis) {
    case AXIS_X1:
    case AXIS_X2: ppm = PULSES_PER_MM_X; break;
    case AXIS_Y1:
    case AXIS_Y2: ppm = PULSES_PER_MM_Y; break;
    case AXIS_Z1:
    case AXIS_Z2:
      /* 当前坐标约定：CW=下降，CCW=上升 */
      ppm = (dir == MOTOR_DIR_CW) ? PULSES_PER_MM_Z_DOWN : PULSES_PER_MM_Z_UP;
      break;
    default:     ppm = PULSES_PER_MM_Y; break;
  }
  return (uint32_t)(compensated_distance_mm * ppm + 0.5f);
}

/**
 * @brief  估算指定轴完成本次位移所需时间
 * @param  axis: 轴ID
 * @param  distance_mm: 位移距离（mm，必须为非负值）
 * @param  dir: 运动方向
 * @retval 估算时间（ms）
 * @note   复用 Axis_MovePulses() 的同一套脉冲换算、速度档和梯形参数，
 *         仅做理论估时，不修改任何运行状态。
 *         这里故意不走“经验常数估时”，因为拦截规划最终靠这条链吃饭，
 *         估时和实跑口径一旦分家，状态机恢复/重规划就迟早翻车。
 */
uint32_t Axis_EstimateMoveTimeMs(Axis_ID_t axis, float distance_mm, Motor_Direction_t dir) {
  uint32_t pulses;
  uint32_t freq_hz;
  uint32_t accel;
  uint32_t decel;
  uint32_t start_freq_hz_u32;
  uint32_t decel_end_freq_hz_u32;
  float total_time_s;
  float start_freq_hz;
  float decel_end_freq_hz;

  if (axis >= AXIS_COUNT || distance_mm <= 0.0f) {
    return 0U;
  }

  start_freq_hz_u32 = Axis_GetRampStartFrequencyHzLocal(axis);
  start_freq_hz = (float)start_freq_hz_u32;
  /* 减速终点频率（独立收尾，2026-10-23）：估时减速段须与实跑同口径，
   * 否则减速终点抬高后，估时仍按起步频率算会偏保守。 */
  decel_end_freq_hz_u32 = Axis_GetDecelEndFrequencyHzLocal(axis);
  decel_end_freq_hz = (float)decel_end_freq_hz_u32;

  /* 估时链必须和真实运动链使用同一套轴参数真值。
   * 拦截算法最终依赖这里，所以一旦 Y 的 PPR/上限/起步频率/加减速变化，
   * 只要这条链改对，拦截 ETA 就会自动跟。 */
  pulses = Distance_mm_To_Pulses(distance_mm, axis, dir);
  if (pulses == 0U) {
    return 0U;
  }

  if (IsZAxis(axis)) {
    uint16_t z_rpm = axis_rpm[axis];
    if (z_rpm == 0U) {
      z_rpm = (dir == MOTOR_DIR_CW) ? MOTOR_RPM_Z_DOWN : MOTOR_RPM_Z_UP;
    }
    freq_hz = Axis_RPM_To_FrequencyLocal(axis, z_rpm);
  } else {
    freq_hz = Axis_RPM_To_FrequencyLocal(axis, axis_rpm[axis]);
  }

  if (freq_hz == 0U) {
    return 0U;
  }

  if (IsZAxis(axis)) {
    accel = (dir == MOTOR_DIR_CW) ? RAMP_ACCEL_Z_DOWN : RAMP_ACCEL_Z_UP;
    decel = (dir == MOTOR_DIR_CW) ? RAMP_DECEL_Z_DOWN : RAMP_DECEL_Z_UP;
  } else if (IsYAxis(axis)) {
    accel = RAMP_ACCEL_Y;
    decel = RAMP_DECEL_Y;
  } else {
    accel = RAMP_ACCEL_X;
    decel = RAMP_DECEL_X;
  }

  /* 按距选速：boost 标志下加减速同步×1.5，与实跑 Axis_MovePulses 同口径 */
  if (axis_ramp_boost[axis]) {
    accel = accel * 3U / 2U;
    decel = decel * 3U / 2U;
  }

  /* 减速终点频率钳位（与实跑 Axis_MovePulses 的 decel_end_period 上限保护同口径）：
   * 目标频率低于减速终点频率时，终点退化为目标频率，减速段脉冲/时间为 0。 */
  if (decel_end_freq_hz_u32 > freq_hz) {
    decel_end_freq_hz_u32 = freq_hz;
    decel_end_freq_hz = (float)freq_hz;
  }

  if (accel == 0U || decel == 0U || freq_hz <= start_freq_hz_u32 || pulses <= 2U) {
    total_time_s = (float)pulses / (float)freq_hz;
    return (uint32_t)(total_time_s * 1000.0f + 0.5f);
  }

  {
    uint32_t accel_pulses;
    uint32_t decel_pulses;
    /* 加速段平方差：freq² - start_freq²；减速段平方差：freq² - decel_end_freq²。
     * 2026-10-23 拆出：减速终点改用独立收尾频率，与实跑 Axis_MovePulses 的 decel_end_period 同口径。 */
    uint64_t accel_f_sq_diff = (uint64_t)freq_hz * (uint64_t)freq_hz -
                               (uint64_t)start_freq_hz_u32 * (uint64_t)start_freq_hz_u32;
    uint64_t decel_f_sq_diff = (uint64_t)freq_hz * (uint64_t)freq_hz -
                               (uint64_t)decel_end_freq_hz_u32 * (uint64_t)decel_end_freq_hz_u32;

    accel_pulses = (uint32_t)(accel_f_sq_diff / (2ULL * accel));
    decel_pulses = (uint32_t)(decel_f_sq_diff / (2ULL * decel));

    if (accel_pulses == 0U && decel_pulses == 0U) {
      total_time_s = (float)pulses / (float)freq_hz;
    } else if (((uint64_t)accel_pulses + (uint64_t)decel_pulses) >= (uint64_t)pulses) {
      uint64_t accel_decel_sum = (uint64_t)accel + (uint64_t)decel;
      float peak_freq_hz;
      float accel_time_s;
      float decel_time_s;

      accel_pulses = (uint32_t)(((uint64_t)pulses * (uint64_t)decel) / accel_decel_sum);
      if (accel_pulses == 0U) {
        accel_pulses = 1U;
      } else if (accel_pulses >= pulses) {
        accel_pulses = pulses - 1U;
      }
      decel_pulses = pulses - accel_pulses;

      (void)decel_pulses;

      peak_freq_hz = sqrtf(start_freq_hz * start_freq_hz +
                           2.0f * (float)accel * (float)accel_pulses);
      accel_time_s = (peak_freq_hz - start_freq_hz) / (float)accel;
      decel_time_s = (peak_freq_hz - decel_end_freq_hz) / (float)decel;
      total_time_s = accel_time_s + decel_time_s;
    } else {
      uint32_t cruise_pulses = pulses - accel_pulses - decel_pulses;
      float target_freq_hz = (float)freq_hz;
      float accel_time_s = (target_freq_hz - start_freq_hz) / (float)accel;
      float cruise_time_s = (float)cruise_pulses / target_freq_hz;
      float decel_time_s = (target_freq_hz - decel_end_freq_hz) / (float)decel;

      total_time_s = accel_time_s + cruise_time_s + decel_time_s;
    }
  }

  return (uint32_t)(total_time_s * 1000.0f + 0.5f);
}

/* -------------------------------------------------------------------------- */
/*                              Axis层基础函数                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief  EN引脚初始化（X=PD3、Y=PD14，推挽输出，初始低电平=失能）
 * @note   CubeMX(.ioc) 未配置这两脚，在此手工初始化避免重新生成被覆盖；
 *         先写 ODR 再配模式，保证脚上电即失能态，不会闪出使能脉冲。
 *         GPIOD 时钟已在 MX_GPIO_Init 中使能。
 */
static void Motor_EnablePinsInit(void) {
  static uint8_t en_pins_inited = 0;
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if (en_pins_inited) {
    return;
  }
  en_pins_inited = 1;

  HAL_GPIO_WritePin(GPIOD, X_EN_Pin | Y_EN_Pin, MOTOR_EN_DISABLE_LEVEL);
  GPIO_InitStruct.Pin = X_EN_Pin | Y_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
}

/**
 * @brief  初始化指定轴
 * @param  axis: 轴ID（六轴之一）
 * @retval 无
 * @note   四代机六轴各自独立定时器、独立账本，不再有双驱并联。
 */
void Axis_Init(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return;
  }

  Motor_EnablePinsInit();

  /* 上电强制把脉冲定时器计数时钟纠回 20MHz（PSC=MOTOR_TIM_PSC）。
   * 放在 USER CODE 链里做，即使 CubeMX 重新生成 tim.c 把 PSC 复位成 0，
   * 这里也会覆盖回来；否则 ARR 按 20MHz 计算、实际按 200MHz 计数，
   * 真实脉冲频率会是命令值的 10 倍——会撞机的失效模式，必须兜住。
   * 此处定时器尚未启动，改 PSC 后补一个更新事件让影子寄存器立即装载。 */
  {
    TIM_HandleTypeDef* pulse_htim = axis_config[axis].htim;
    if (pulse_htim != NULL && pulse_htim->Instance->PSC != MOTOR_TIM_PSC) {
      __HAL_TIM_SET_PRESCALER(pulse_htim, MOTOR_TIM_PSC);
      (void)HAL_TIM_GenerateEvent(pulse_htim, TIM_EVENTSOURCE_UPDATE);
    }
  }

  /* 初始化轴句柄 */
  axes[axis].target_pulses = 0;
  axes[axis].current_pulses = 0;
  axes[axis].state = MOTOR_STATE_IDLE;
  axes[axis].direction = MOTOR_DIR_CW;
  axes[axis].enabled = 0;
  axes[axis].complete_callback = NULL;

  /* 初始化加减速字段 */
  axes[axis].ramp_phase        = RAMP_IDLE;
  axes[axis].ramp_step         = 0;
  axes[axis].current_period    = 0;
  axes[axis].ramp_rest         = 0;
  axes[axis].accel_pulses      = 0;
  axes[axis].decel_start_pulse = 0;
  axes[axis].cruise_period     = 0;
  axes[axis].start_period      = 0;
  axes[axis].decel_end_period  = 0;

  /* 初始化回调函数指针 */
  axis_callbacks[axis] = NULL;

  /* 设置默认速度 */
  axis_rpm[axis] = MOTOR_DEFAULT_RPM;
  axis_ramp_boost[axis] = 0U;

  GPIO_PinState dir_state = Axis_GetDirPinState(axis, MOTOR_DIR_CW);

  (void)Axis_WriteDirPin(axis, dir_state);
}

/**
 * @brief  使能指定轴
 * @param  axis: 轴ID
 * @retval 无
 * @note   四代机六轴硬件无 EN 线，这里只维护软件使能标志。
 */
void Axis_Enable(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return;
  }

  axes[axis].enabled = 1;

  /* 无 EN 线：仅置软件 enabled 标志 */
}

/**
 * @brief  禁用指定轴
 * @param  axis: 轴ID
 * @retval 无
 * @note   这里只切驱动使能，不清句柄进度；是否保留任务上下文由上层停止策略决定。
 */
void Axis_Disable(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return;
  }

  axes[axis].enabled = 0;

  /* 无 EN 线：仅清软件 enabled 标志 */
}

/**
 * @brief  检查指定轴是否使能
 * @param  axis: 轴ID
 * @retval 1=已使能, 0=已禁用
 */
uint8_t Axis_IsEnabled(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return 0;
  }
  return axes[axis].enabled;
}

/**
 * @brief  设置指定轴方向
 * @param  axis: 轴ID
 * @param  dir: 方向 (MOTOR_DIR_CW 或 MOTOR_DIR_CCW)
 * @retval MOTOR_OK 方向写成功；MOTOR_DIR_WRITE_FAIL 方向写入失败（禁止发脉冲）
 * @note   运行中拒绝切向，避免计时器已经在出脉冲时只改了半套 GPIO，
 *         每条轴只写自己的 DIR 位，避免半拍改向。
 */
Motor_Status_t Axis_SetDirection(Axis_ID_t axis, Motor_Direction_t dir) {
  if (axis >= AXIS_COUNT) {
    return MOTOR_INVALID_PARAM;
  }

  /* 运行时拒绝方向切换 */
  if (axes[axis].state == MOTOR_STATE_RUNNING) {
    return MOTOR_BUSY;
  }

  axes[axis].direction = dir;
  GPIO_PinState dir_state = Axis_GetDirPinState(axis, dir);

  if (Axis_WriteDirPin(axis, dir_state) != HAL_OK) {
    return MOTOR_DIR_WRITE_FAIL;
  }

  return MOTOR_OK;
}

/**
 * @brief  设置指定轴转速（RPM）
 * @param  axis: 轴ID
 * @param  rpm: 转速（按轴限幅）
 * @retval 无
 * @note   这里只更新“下一次运动要用的目标速度”。
 *         已经在跑的轴不会被热切速，避免中途改 ARR 破坏当前加减速状态。
 */
void Axis_SetSpeed_RPM(Axis_ID_t axis, uint16_t rpm) {
  uint16_t max_rpm;
  uint32_t max_freq_hz;
  uint32_t pulses_per_rev;
  uint16_t freq_limited_rpm;

  if (axis >= AXIS_COUNT) {
    return;
  }

  /* 这里做两层保护：
   * 1. 按轴最大 RPM 限幅
   * 2. 再按轴最大 STEP 频率折算成可接受的 RPM 限幅
   * 这样后续即便某轴的 PPR 和 max rpm 配得比较激进，也不会直接把频率顶穿。 */
  max_rpm = Axis_GetMaxRpmLocal(axis);
  max_freq_hz = Axis_GetMaxFrequencyHzLocal(axis);
  pulses_per_rev = Axis_GetPulsesPerRevolutionLocal(axis);

  if (rpm < MOTOR_MIN_RPM) {
    rpm = MOTOR_MIN_RPM;
  }
  if (rpm > max_rpm) {
    rpm = max_rpm;
  }

  freq_limited_rpm = (uint16_t)((max_freq_hz * 60ULL) / pulses_per_rev);
  if (freq_limited_rpm < MOTOR_MIN_RPM) {
    freq_limited_rpm = MOTOR_MIN_RPM;
  }
  if (rpm > freq_limited_rpm) {
    rpm = freq_limited_rpm;
  }

  axis_rpm[axis] = rpm;
}

/**
 * @brief  读取指定轴当前目标转速（RPM）
 */
uint16_t Axis_GetSpeed_RPM(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return 0U;
  }
  return axis_rpm[axis];
}

/**
 * @brief  设置指定轴的加减速增强标志
 * @note   只影响下一次运动；已在跑的轴不热切，与 Axis_SetSpeed_RPM 同语义。
 */
void Axis_SetRampBoost(Axis_ID_t axis, uint8_t on) {
  if (axis >= AXIS_COUNT) {
    return;
  }
  axis_ramp_boost[axis] = (on != 0U) ? 1U : 0U;
}

void Axis_SetRampProfileOverride(Axis_ID_t axis, uint32_t accel, uint32_t decel) {
  if (axis >= AXIS_COUNT || accel == 0U || decel == 0U) {
    return;
  }
  axis_ramp_accel_override[axis] = accel;
  axis_ramp_decel_override[axis] = decel;
  axis_ramp_override_valid[axis] = 1U;
}

void Axis_ClearRampProfileOverride(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return;
  }
  axis_ramp_accel_override[axis] = 0U;
  axis_ramp_decel_override[axis] = 0U;
  axis_ramp_override_valid[axis] = 0U;
}

/**
 * @brief  读取指定轴的加减速/定时器诊断快照（只读）
 * @note   给串口 shell 的 RAMP 命令用：把 PSC/ARR/起步频率/斜坡端点回读出来，
 *         用于在硬件上确认"改 PSC 与起步频率"这类时序参数真的生效了。
 */
uint8_t Motor_GetRampDiag(Axis_ID_t axis, Motor_RampDiag_t* out) {
  if (axis >= AXIS_COUNT || out == NULL) {
    return 0U;
  }

  out->psc           = axis_config[axis].htim->Instance->PSC;
  out->arr           = __HAL_TIM_GET_AUTORELOAD(axis_config[axis].htim);
  out->tim_clk       = axis_config[axis].tim_clk;
  out->start_freq_hz = Axis_GetRampStartFrequencyHzLocal(axis);
  out->start_period  = axes[axis].start_period;
  out->cruise_period = axes[axis].cruise_period;
  out->rpm           = axis_rpm[axis];

  return 1U;
}

/* -------------------------------------------------------------------------- */
/*                              Axis层运动控制函数                             */
/* -------------------------------------------------------------------------- */

/**
 * @brief  按指定脉冲数移动指定轴
 * @param  axis: 轴ID
 * @param  pulses: 脉冲数
 * @param  dir: 运动方向
 * @retval Motor_Status_t 操作状态
 * @note   六轴各自独立账本（target/current/ramp），一条轴一份状态。
 */
/* A shared fault may be latched while ramp calculations run after the I2C write.
 * Keep this final RAM check + PWM enable indivisible with the fault stop path. */
static Motor_Status_t Axis_StartPWMChecked(Axis_ID_t axis, uint32_t stop_epoch,
                                          uint8_t homing) {
  uint32_t primask = __get_PRIMASK();
  Motor_Status_t status;
  __disable_irq();
  if (axis_stop_epoch[axis] != stop_epoch || StackDiag_MotionBlocked() ||
      (homing && !SortingStateMachine_CanStartHomingAxis((MotorAxis_t)axis))) {
    status = MOTOR_NOT_ENABLED;
  } else if (!XL9555_Output_IsHealthy()) {
    status = MOTOR_DIR_WRITE_FAIL;
  } else if (axes[axis].state != MOTOR_STATE_RUNNING) {
    status = MOTOR_NOT_ENABLED;
  } else {
    __HAL_TIM_ENABLE_IT(axis_config[axis].htim, TIM_IT_UPDATE);
    status = (HAL_TIM_PWM_Start(axis_config[axis].htim, axis_config[axis].tim_channel) == HAL_OK)
             ? MOTOR_OK : MOTOR_NOT_ENABLED;
  }
  if (status != MOTOR_OK) {
    HAL_TIM_PWM_Stop(axis_config[axis].htim, axis_config[axis].tim_channel);
    __HAL_TIM_DISABLE_IT(axis_config[axis].htim, TIM_IT_UPDATE);
    axes[axis].state = MOTOR_STATE_IDLE;
  }
  __set_PRIMASK(primask);
  return status;
}

static Motor_Status_t Axis_MovePulsesAtRpm(Axis_ID_t axis, uint32_t pulses,
                                         Motor_Direction_t dir, uint16_t rpm,
                                         uint8_t homing) {
  uint32_t stop_epoch;

  if (axis >= AXIS_COUNT) {
    return MOTOR_INVALID_PARAM;
  }

  stop_epoch = axis_stop_epoch[axis];

  /* 检查轴是否正在运行 */
  if (axes[axis].state == MOTOR_STATE_RUNNING) {
    return MOTOR_BUSY;
  }

  /* 检查轴是否已使能 */
  if (!axes[axis].enabled) {
    return MOTOR_NOT_ENABLED;
  }

  /* 验证脉冲数参数 */
  if (pulses < MOTOR_MIN_PULSES || pulses > MOTOR_MAX_PULSES) {
    return MOTOR_INVALID_PARAM;
  }

  /* 设置方向（写失败则禁止发脉冲，方向未确认绝不让电机动起来） */
  if (Axis_SetDirection(axis, dir) != MOTOR_OK) {
    return MOTOR_DIR_WRITE_FAIL;
  }

  if (axis_stop_epoch[axis] != stop_epoch) {
    return MOTOR_NOT_ENABLED;
  }

  /* 方向建立延时 */
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP();

  /* 初始化脉冲计数器 */
  axes[axis].target_pulses = pulses;
  axes[axis].current_pulses = 0;
  axes[axis].state = MOTOR_STATE_RUNNING;

  /* 计算目标 PWM 频率：
 * - 真实运行按轴吃自己的 PPR/max freq/start freq
 * - 不再复用旧的全局 RPM/频率口径
 * 这是本次 Y 提速方案里最关键的真值链收口点。 */
  uint32_t freq_hz;
  uint32_t start_freq_hz = Axis_GetRampStartFrequencyHzLocal(axis);
  if (IsZAxis(axis)) {
    /* 当前坐标约定：CW=下降，CCW=上升；默认速度由应用层按场景写入 */
    uint16_t z_rpm = rpm;
    if (z_rpm == 0U) {
      z_rpm = (dir == MOTOR_DIR_CW) ? MOTOR_RPM_Z_DOWN : MOTOR_RPM_Z_UP;
    }
    freq_hz = Axis_RPM_To_FrequencyLocal(axis, z_rpm);
  } else {
    freq_hz = Axis_RPM_To_FrequencyLocal(axis, rpm);
  }
  uint32_t tim_clk = axis_config[axis].tim_clk;

  /* ===== 梯形加减速预计算 =====
 * 这里的 start_period / cruise_period、以及后续三角形/梯形判定，
 * 都已经切到按轴起步频率与按轴目标频率，避免“估时一套、实跑一套”。 */
  uint32_t start_period  = Frequency_To_Period(start_freq_hz, tim_clk);
  uint32_t cruise_period = Frequency_To_Period(freq_hz, tim_clk);
  if (start_period  > 0xFFFF) start_period  = 0xFFFF;
  if (cruise_period > 0xFFFF) cruise_period = 0xFFFF;

  /* 减速终点周期（独立收尾频率）：减速段 period 增到此值即刹停。
   * 2026-10-23 拆出：比 start_period 小（频率更高）→ 减速更早刹停、砍掉低速长尾。 */
  uint32_t decel_end_freq_hz = Axis_GetDecelEndFrequencyHzLocal(axis);
  uint32_t decel_end_period  = Frequency_To_Period(decel_end_freq_hz, tim_clk);
  if (decel_end_period > 0xFFFF) decel_end_period = 0xFFFF;
  /* 下限保护：终点频率不应低于起步频率（否则减速会越过起点继续放慢，语义反了） */
  if (decel_end_period > start_period) decel_end_period = start_period;
  /* 上限保护：终点频率不应高于目标频率（否则目标速度很低时，减速段 period 会反向
   * 越过 cruise_period 继续"提速"，导致短行程/低速场景下减速逻辑异常） */
  if (decel_end_period < cruise_period) decel_end_period = cruise_period;

  /* 确定本轴加/减速度 */
  uint32_t accel;
  uint32_t decel;
  if (IsZAxis(axis)) {
    accel = (dir == MOTOR_DIR_CW) ? RAMP_ACCEL_Z_DOWN : RAMP_ACCEL_Z_UP;
    decel = (dir == MOTOR_DIR_CW) ? RAMP_DECEL_Z_DOWN : RAMP_DECEL_Z_UP;
  }
  else if (IsYAxis(axis)) accel = RAMP_ACCEL_Y;
  else                     accel = RAMP_ACCEL_X;

  if (IsYAxis(axis)) decel = RAMP_DECEL_Y;
  else if (IsXAxis(axis)) decel = RAMP_DECEL_X;

  if (axis_ramp_override_valid[axis]) {
    accel = axis_ramp_accel_override[axis];
    decel = axis_ramp_decel_override[axis];
    Axis_ClearRampProfileOverride(axis);
  }

  /* 按距选速：boost 标志下加减速同步×1.5，与估时 Axis_EstimateMoveTimeMs 同口径 */
  if (axis_ramp_boost[axis]) {
    accel = accel * 3U / 2U;
    decel = decel * 3U / 2U;
  }

  uint32_t accel_pulses = 0;
  uint32_t decel_pulses = 0;
  Ramp_Phase_t initial_phase;
  uint8_t is_triangle = 0;   /* 三角形退化标志 */

  if (pulses <= 2U || freq_hz <= start_freq_hz) {
    /* 极短行程或目标频率不高于起步频率，跳过加减速 */
    initial_phase = RAMP_CRUISE;
  } else {
    /* 运动学：
     * accel_pulses = (f_target^2 - f_start^2) / (2 * accel)
     * decel_pulses = (f_target^2 - f_start^2) / (2 * decel) */
    uint64_t f_sq_diff = (uint64_t)freq_hz * freq_hz -
                         (uint64_t)start_freq_hz * (uint64_t)start_freq_hz;
    accel_pulses = (uint32_t)(f_sq_diff / (2ULL * accel));
    decel_pulses = (uint32_t)(f_sq_diff / (2ULL * decel));

    if (accel_pulses == 0U && decel_pulses == 0U) {
      initial_phase = RAMP_CRUISE;
    } else if (((uint64_t)accel_pulses + (uint64_t)decel_pulses) >= pulses) {
      /* 三角形退化：按加/减速度比例重新分配脉冲，避免强制对半分 */
      uint64_t accel_decel_sum = (uint64_t)accel + (uint64_t)decel;
      accel_pulses = (uint32_t)(((uint64_t)pulses * (uint64_t)decel) / accel_decel_sum);
      if (accel_pulses == 0U) {
        accel_pulses = 1U;
      } else if (accel_pulses >= pulses) {
        accel_pulses = pulses - 1U;
      }
      decel_pulses = pulses - accel_pulses;
      initial_phase = RAMP_ACCEL;
      is_triangle   = 1;
    } else {
      initial_phase = RAMP_ACCEL;
    }
  }

  /* decel_start_pulse 计算：
   * - 完整梯形：pulses - decel_pulses（减速脉冲数由独立decel决定）
   * - 三角形退化：decel_start = accel_pulses（加减速分配由 accel/decel 比例决定） */
  uint32_t decel_start;
  if (accel_pulses == 0U && decel_pulses == 0U) {
    decel_start = pulses;
  } else if (is_triangle) {
    decel_start = accel_pulses;
  } else {
    decel_start = (decel_pulses >= pulses) ? 0U : (pulses - decel_pulses);
  }

  /* 初始ARR：若需要加速则从低速起步，否则直接巡航 */
  uint32_t init_period = (initial_phase == RAMP_ACCEL) ? start_period : cruise_period;

  /* 写入句柄 */
  axes[axis].ramp_phase        = initial_phase;
  axes[axis].ramp_step         = 0U;
  axes[axis].ramp_rest         = 0;
  axes[axis].accel_pulses      = accel_pulses;
  axes[axis].decel_start_pulse = decel_start;
  axes[axis].cruise_period     = cruise_period;
  axes[axis].start_period      = start_period;
  axes[axis].decel_end_period  = decel_end_period;
  axes[axis].current_period    = init_period;
  /* ===== 加减速预计算结束 ===== */

  /* 单路 PWM 输出：每条轴独立定时器、独立通道 */
  uint16_t p  = (uint16_t)init_period;
  uint16_t pw = p / 2;

  __HAL_TIM_SET_AUTORELOAD(axis_config[axis].htim, p);
  __HAL_TIM_SET_COMPARE(axis_config[axis].htim, axis_config[axis].tim_channel, pw);

  /* 关键：CNT预置为ARR，确保第一拍与第一次update事件对齐 */
  __HAL_TIM_SET_COUNTER(axis_config[axis].htim, p);
  __HAL_TIM_CLEAR_FLAG(axis_config[axis].htim, TIM_FLAG_UPDATE);
  return Axis_StartPWMChecked(axis, stop_epoch, homing);
}

Motor_Status_t Axis_MovePulses(Axis_ID_t axis, uint32_t pulses, Motor_Direction_t dir) {
  if (axis >= AXIS_COUNT) return MOTOR_INVALID_PARAM;
  return Axis_MovePulsesAtRpm(axis, pulses, dir, axis_rpm[axis], 0U);
}

Motor_Status_t Axis_MovePulsesWithSpeed(Axis_ID_t axis, uint32_t pulses,
                                     Motor_Direction_t dir, uint16_t rpm) {
  if (axis >= AXIS_COUNT || rpm == 0U || rpm > Axis_GetMaxRpmLocal(axis)) {
    return MOTOR_INVALID_PARAM;
  }
  if (rpm < MOTOR_MIN_RPM) rpm = MOTOR_MIN_RPM;
  return Axis_MovePulsesAtRpm(axis, pulses, dir, rpm, 1U);
}

/**
 * @brief  以恒速模式按指定脉冲数移动指定轴
 * @param  axis: 轴ID
 * @param  pulses: 脉冲数
 * @param  dir: 运动方向
 * @param  rpm: 恒速转速
 * @retval Motor_Status_t 操作状态
 * @note   这个入口给那些不需要梯形收放的场景用，但仍然复用同一套轴级限速/限频保护。
 *         也就是说它只是“跳过 ramp”，不是绕过底层安全边界乱跑。
 */
Motor_Status_t Axis_MovePulsesConstSpeed(Axis_ID_t axis,
                                         uint32_t pulses,
                                         Motor_Direction_t dir,
                                         uint16_t rpm) {
  uint32_t stop_epoch;
  uint16_t max_rpm;
  uint32_t max_freq_hz;
  uint32_t freq_hz;
  uint32_t tim_clk;
  uint32_t cruise_period;

  if (axis >= AXIS_COUNT) {
    return MOTOR_INVALID_PARAM;
  }

  stop_epoch = axis_stop_epoch[axis];

  if (axes[axis].state == MOTOR_STATE_RUNNING) {
    return MOTOR_BUSY;
  }

  if (!axes[axis].enabled) {
    return MOTOR_NOT_ENABLED;
  }

  if (pulses < MOTOR_MIN_PULSES || pulses > MOTOR_MAX_PULSES || rpm == 0U) {
    return MOTOR_INVALID_PARAM;
  }

  max_rpm = Axis_GetMaxRpmLocal(axis);
  if (rpm > max_rpm) {
    rpm = max_rpm;
  }

  max_freq_hz = Axis_GetMaxFrequencyHzLocal(axis);
  freq_hz = Axis_RPM_To_FrequencyLocal(axis, rpm);
  if (freq_hz == 0U || freq_hz > max_freq_hz) {
    return MOTOR_INVALID_PARAM;
  }

  tim_clk = axis_config[axis].tim_clk;
  cruise_period = Frequency_To_Period(freq_hz, tim_clk);
  if (cruise_period == 0U || cruise_period > RAMP_MAX_PERIOD) {
    return MOTOR_INVALID_PARAM;
  }

  if (Axis_SetDirection(axis, dir) != MOTOR_OK) {
    return MOTOR_DIR_WRITE_FAIL;
  }

  if (axis_stop_epoch[axis] != stop_epoch) return MOTOR_NOT_ENABLED;

  __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP();

  axes[axis].target_pulses = pulses;
  axes[axis].current_pulses = 0U;
  axes[axis].state = MOTOR_STATE_RUNNING;
  axes[axis].direction = dir;
  axes[axis].ramp_phase = RAMP_CRUISE;
  axes[axis].ramp_step = 0U;
  axes[axis].ramp_rest = 0;
  axes[axis].accel_pulses = 0U;
  axes[axis].decel_start_pulse = pulses;
  axes[axis].cruise_period = cruise_period;
  axes[axis].start_period = cruise_period;
  axes[axis].current_period = cruise_period;

  uint16_t p = (uint16_t)cruise_period;
  uint16_t pw = p / 2U;

  __HAL_TIM_SET_AUTORELOAD(axis_config[axis].htim, p);
  __HAL_TIM_SET_COMPARE(axis_config[axis].htim, axis_config[axis].tim_channel, pw);
  __HAL_TIM_SET_COUNTER(axis_config[axis].htim, p);
  __HAL_TIM_CLEAR_FLAG(axis_config[axis].htim, TIM_FLAG_UPDATE);
  return Axis_StartPWMChecked(axis, stop_epoch, 0U);
}

/**
 * @brief  获取指定轴状态
 * @param  axis: 轴ID
 * @retval Motor_State_t 当前状态
 */
Motor_State_t Axis_GetState(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return MOTOR_STATE_IDLE;
  }
  return axes[axis].state;
}

/**
 * @brief  获取指定轴当前脉冲计数
 * @param  axis: 轴ID
 * @retval 已发送的脉冲数
 */
uint32_t Axis_GetCurrentPulses(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return 0;
  }
  return axes[axis].current_pulses;
}

/**
 * @brief  停止指定轴（正常停止）
 * @param  axis: 轴ID
 * @retval 无
 * @note   正常停止只负责停硬件输出并把轴状态切回 IDLE，
 *         不主动清 current/target，方便上层先 Freeze 再决定是续跑、回零还是丢任务。
 */
void Axis_Stop(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return;
  }

  axis_stop_epoch[axis]++;
  HAL_TIM_PWM_Stop(axis_config[axis].htim, axis_config[axis].tim_channel);
  __HAL_TIM_DISABLE_IT(axis_config[axis].htim, TIM_IT_UPDATE);
  __HAL_TIM_SET_COUNTER(axis_config[axis].htim, 0);

  axes[axis].state      = MOTOR_STATE_IDLE;
  axes[axis].ramp_phase = RAMP_IDLE;
}

/**
 * @brief  紧急停止指定轴
 * @param  axis: 轴ID
 * @retval 无
 * @note   和 Axis_Stop() 的边界要分清：
 *         - Stop: 停输出，但保留最后一份进度账本
 *         - EmergencyStop: 认为这段运动已彻底作废，连 current/target 一起清零
 *         上层若要做“急停后恢复”，应先 FreezeProgress 再急停，不然进度就没了。
 */
void Axis_EmergencyStop(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return;
  }

  axis_stop_epoch[axis]++;
  HAL_TIM_PWM_Stop(axis_config[axis].htim, axis_config[axis].tim_channel);
  __HAL_TIM_DISABLE_IT(axis_config[axis].htim, TIM_IT_UPDATE);
  __HAL_TIM_SET_COUNTER(axis_config[axis].htim, 0);

  axes[axis].target_pulses = 0;
  axes[axis].current_pulses = 0;
  axes[axis].state      = MOTOR_STATE_IDLE;
  axes[axis].ramp_phase = RAMP_IDLE;
}

/**
 * @brief  注册指定轴运动完成回调函数
 * @param  axis: 轴ID
 * @param  cb: 回调函数指针，参数为完成的轴ID
 * @retval 无
 */
void Axis_RegisterCallback(Axis_ID_t axis, void (*cb)(Axis_ID_t)) {
  if (axis >= AXIS_COUNT) {
    return;
  }
  axis_callbacks[axis] = cb;
}

/**
 * @brief  冻结轴的当前进度(用于急停)
 * @param  axis: 轴ID
 * @param  current_pulses: 输出当前脉冲数
 * @param  target_pulses: 输出目标脉冲数
 * @retval 1=有运动中的任务, 0=空闲
 * @note   这个函数只做原子快照，不会帮你停轴，也不会改状态；
 *         它的职责就是在真正执行 Stop/EmergencyStop 之前，把“停在半路”的账本先捞出来。
 */
uint8_t Axis_FreezeProgress(Axis_ID_t axis, uint32_t* current_pulses, uint32_t* target_pulses) {
  if (axis >= AXIS_COUNT) {
    return 0;
  }

  /* 检查是否有运动中的任务 */
  if (axes[axis].state != MOTOR_STATE_RUNNING) {
    return 0;
  }

  /* 读取当前进度(在中断禁用期间,保证原子性) */
  __disable_irq();
  *current_pulses = axes[axis].current_pulses;
  *target_pulses = axes[axis].target_pulses;
  __enable_irq();

  return 1;
}

/* -------------------------------------------------------------------------- */
/*                              定时器中断回调                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief  通用定时器回调处理函数
 * @param  axis: 轴ID
 * @retval 无
 * @note   这里是六轴统一的“出一拍脉冲后怎么收账”入口：
 *         计数、阶段切换、ARR 更新、自然完成回调，全在这一层收口。
 *         主动 Stop/EmergencyStop 不会走完成回调，避免把“中止”误判成“自然跑完”。
 */
static void Motor_TIM_Callback_Common(Axis_ID_t axis) {
  if (axes[axis].state != MOTOR_STATE_RUNNING) {
    return;
  }

  axes[axis].current_pulses++;

  /* ---- 完成检查 ---- */
  if (axes[axis].current_pulses >= axes[axis].target_pulses) {
    HAL_TIM_PWM_Stop(axis_config[axis].htim, axis_config[axis].tim_channel);
    __HAL_TIM_DISABLE_IT(axis_config[axis].htim, TIM_IT_UPDATE);
    __HAL_TIM_SET_COUNTER(axis_config[axis].htim, 0);
    axes[axis].state      = MOTOR_STATE_IDLE;
    axes[axis].ramp_phase = RAMP_IDLE;
    if (axis_callbacks[axis] != NULL) {
      axis_callbacks[axis](axis);
    }
    return;
  }

  /* ---- 阶段转换 ---- */
  if (axes[axis].ramp_phase == RAMP_ACCEL &&
      axes[axis].current_pulses >= axes[axis].accel_pulses) {
    axes[axis].ramp_rest = 0;
    if (axes[axis].decel_start_pulse > axes[axis].accel_pulses) {
      /* 完整梯形：存在巡航段，锁定到 cruise_period */
      axes[axis].ramp_phase     = RAMP_CRUISE;
      axes[axis].current_period = axes[axis].cruise_period;
      Ramp_SetPeriod(axis, axes[axis].cruise_period);
    } else {
      /* 三角形退化：无巡航段，保留当前实际 period，直接进入减速 */
      axes[axis].ramp_phase = RAMP_DECEL;
    }
  }
  if (axes[axis].ramp_phase == RAMP_CRUISE &&
      axes[axis].current_pulses >= axes[axis].decel_start_pulse) {
    axes[axis].ramp_phase = RAMP_DECEL;
    axes[axis].ramp_rest  = 0;
  }

  /* ---- David Austin 周期更新 ---- */
  uint32_t period = axes[axis].current_period;

  if (axes[axis].ramp_phase == RAMP_ACCEL) {
    /* 加速：period 减小，下限为 cruise_period */
    axes[axis].ramp_step++;
    uint32_t denom = 4U * axes[axis].ramp_step + 1U;
    int32_t  total = (int32_t)(2U * period) + axes[axis].ramp_rest;
    if (total > 0) {
      int32_t delta       = total / (int32_t)denom;
      axes[axis].ramp_rest = total % (int32_t)denom;
      if (period > (uint32_t)delta + axes[axis].cruise_period) {
        period -= (uint32_t)delta;
      } else {
        period = axes[axis].cruise_period;
      }
      axes[axis].current_period = period;
      Ramp_SetPeriod(axis, period);
    }
  } else if (axes[axis].ramp_phase == RAMP_DECEL) {
    /* 减速：period 增大，使用剩余脉冲数作为步号，上限为 decel_end_period（独立收尾频率） */
    uint32_t steps_remaining = (axes[axis].current_pulses < axes[axis].target_pulses)
                               ? (axes[axis].target_pulses - axes[axis].current_pulses) : 1U;
    uint32_t denom = 4U * steps_remaining + 1U;
    int32_t  total = (int32_t)(2U * period) + axes[axis].ramp_rest;
    if (total > 0) {
      int32_t  delta       = total / (int32_t)denom;
      axes[axis].ramp_rest  = total % (int32_t)denom;
      uint32_t max_period   = axes[axis].decel_end_period;
      if (max_period > RAMP_MAX_PERIOD) max_period = RAMP_MAX_PERIOD;
      if (period + (uint32_t)delta < max_period) {
        period += (uint32_t)delta;
      } else {
        period = max_period;
      }
      axes[axis].current_period = period;
      Ramp_SetPeriod(axis, period);
    }
  }
  /* RAMP_CRUISE 和 RAMP_IDLE：不修改周期 */
}

/**
 * @brief  六轴脉冲计数回调（由 HAL_TIM_PeriodElapsedCallback 按 Instance 分发）
 * @note   一条定时器只服务一条轴；TIM8/TIM13 共 IRQn 但 ARR 各自独立；
 *         TIM4 已改作传送带脉冲，不再有轴回调。
 */
void Motor_TIM16_Callback(void) { Motor_TIM_Callback_Common(AXIS_X1); }
void Motor_TIM17_Callback(void) { Motor_TIM_Callback_Common(AXIS_X2); }
void Motor_TIM8_Callback(void)  { Motor_TIM_Callback_Common(AXIS_Y1); }
void Motor_TIM13_Callback(void) { Motor_TIM_Callback_Common(AXIS_Y2); }
void Motor_TIM3_Callback(void)  { Motor_TIM_Callback_Common(AXIS_Z1); }
void Motor_TIM14_Callback(void) { Motor_TIM_Callback_Common(AXIS_Z2); }

/* ========== 传送带驱动（四代机：TIM4_CH1/PD12 脉冲 + XL9555 P003 方向） ==========
 * 三代机为 TIM3_CH4/PB1 + P00；四代机腾出 TIM3 给 Z1(TIM3_CH3/PB0)，
 * 脉冲迁到 TIM4_CH1、方向按 PUL1 同序号迁到 P003。 */

/**
  * @brief 实测标定锚点：PSC=22, ARR=65535 时实测带速 1.19 m/min
  * @note  分频总系数 = (PSC+1)×(ARR+1)，与带速成反比。
  *        用比例法换算不依赖定时器时钟的绝对值，
  *        标定速度处恰好复现原寄存器配置，行为不变。
  */
#define CONVEYOR_REF_DIV_TOTAL    (23.0f * 65536.0f)  /**< 标定点分频总系数 */
#define CONVEYOR_REF_SPEED_MM_S   19.83f              /**< 标定点带速 (mm/s)，即1.19 m/min */

/**
  * @brief  脉冲当量倍数：同一带速所需的脉冲频率 = 原标定值的该倍数
  * @note   2026-09-30 现场要求把传送带脉冲频率提高到 **3 倍**
  *         （同一带速下每毫米需要 3 倍的脉冲数，例如驱动细分/电机步距角变了）。
  *         **带速口径不变**：上位机下发的 mm/s 仍是真实带速，追踪账本
  *         （`Intercept_GetConveyorSpeed()` / `SortingStateMachine_SetConveyorSpeed()`）无需改动。
  *         效果（TIM4 计数时钟 20MHz，与 TIM3 同为 APB1）：50mm/s 由 PSC=9/ARR=59780/33.5Hz
  *         → **PSC=3/ARR=49816/100.4Hz**；脉冲当量 0.669 → **2.008 脉冲/mm**。
  *         ⚠️ 再改这个倍数时，`Core/Src/main.c` 里那段"上电默认 50mm/s"的
  *            PSC/ARR/CCR 必须同步（那才是真正生效的上电默认值；`tim.c` 里的同名值不生效）。
  */
#define CONVEYOR_PULSE_FREQ_SCALE 7.36f

/**
  * @brief  带速标定补偿（实测修正）
  * @note   🔴 2026-10-12 现场实测：指令带速 1.5 m/min(25mm/s) 实际只跑到 **1.43 m/min(23.83mm/s)**，
  *         即输出偏慢 **1.43/1.5 = 4.67%**。故统一把输出频率乘 **1.5/1.43 ≈ 1.0490** 补偿，
  *         使"指令带速 = 真实带速"。
  *         作用范围：**所有下发带速**（含上电默认与 0x40 指令），只缩放 TIM4 输出频率/分频；
  *         追踪账本口径（`DEFAULT_CONVEYOR_SPEED` 等 mm/s）**不变**。
  *         ⚠️ `Core/Src/main.c` 里的上电默认 PSC/ARR/CCR 是硬编码、不随本宏走，改本值必须同步重算。
  *         重新标定（如换皮带/改驱动细分）后，实测无偏差时把本值改回 **1.0f**。
  */
#define CONVEYOR_SPEED_TRIM       (1.5f / 1.43f)

/**
  * @brief  按上位机指令应用传送带速度/方向（无使能线，上电即由TIM4脉冲驱动）
  * @param  direction_code: 0=停止, 1=正转, 2=反转
  * @param  speed_mm_s: 目标带速 (mm/s)，取绝对值使用
  * @note  仅由校验通过的上位机 0x40 入口调用；同方向改速只校验，不重复写 DIR。
  * @retval HAL_OK 方向已校验（或已停止）；HAL_ERROR 校验/写入失败，禁止启动
  */
/* 四代机：传送带脉冲由 TIM3_CH4(PB1) 迁到 TIM4_CH1(PD12)。
 * TIM3/TIM4 同在 APB1、计数时钟相同 ⇒ PSC/ARR/CCR 数值及
 * CONVEYOR_PULSE_FREQ_SCALE / CONVEYOR_SPEED_TRIM / CONVEYOR_REF_* 全部沿用，不重算带速。
 * main.c 的上电默认档同步迁移（4 处）。 */
HAL_StatusTypeDef Conveyor_Apply(uint8_t direction_code, float speed_mm_s) {
    float div_total;
    uint32_t psc_plus1;
    uint32_t arr_plus1;
    uint32_t primask;
    HAL_StatusTypeDef status;

    /* Never change DIR while conveyor pulses are still active. */
    HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
    if (StackDiag_MotionBlocked()) {
        return HAL_ERROR;
    }
    if (direction_code > 2U) {
        return HAL_ERROR;
    }

    if (direction_code == 0U || speed_mm_s <= 0.0f) {
        /* 停止：切断脉冲输出 */
        HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
        return HAL_OK;
    }

    /* 方向：1=正转（与上电默认 RESET 电平同向），2=反转。
     * 写失败则禁止发脉冲（方向未确认绝不启动 TIM4），并切断输出。 */
    if (XL9555_Output_SetConveyorFromHost((direction_code == 2U) ? GPIO_PIN_SET : GPIO_PIN_RESET)
        != HAL_OK) {
        HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
        return HAL_ERROR;
    }

    /* 分频总系数与目标带速成反比，再除以脉冲当量倍数（倍数=1 时本行行为与旧版完全一致）；
     * 即同一 speed_mm_s 下输出频率 = 标定频率 × CONVEYOR_PULSE_FREQ_SCALE；
     * 最后再除以实测标定补偿 CONVEYOR_SPEED_TRIM（>1 ⇒ 频率高一档 ⇒ 带速更快）。 */
    div_total = CONVEYOR_REF_DIV_TOTAL * (CONVEYOR_REF_SPEED_MM_S / speed_mm_s)
                / CONVEYOR_PULSE_FREQ_SCALE / CONVEYOR_SPEED_TRIM;

    /* 拆分到 PSC/ARR，保证 ARR+1 <= 65536 */
    psc_plus1 = (uint32_t)(div_total / 65536.0f) + 1U;
    arr_plus1 = (uint32_t)(div_total / (float)psc_plus1 + 0.5f);
    if (arr_plus1 < 2U) {
        arr_plus1 = 2U;
    }
    if (arr_plus1 > 65536U) {
        arr_plus1 = 65536U;
    }

    __HAL_TIM_SET_PRESCALER(&htim4, psc_plus1 - 1U);
    __HAL_TIM_SET_AUTORELOAD(&htim4, arr_plus1 - 1U);
    __HAL_TIM_SetCompare(&htim4, TIM_CHANNEL_1, arr_plus1 / 2U);  /* 50%占空比 */
    (void)HAL_TIM_GenerateEvent(&htim4, TIM_EVENTSOURCE_UPDATE);  /* 产生更新事件，PSC影子寄存器立即装载 */

    primask = __get_PRIMASK();
    __disable_irq();
    status = (XL9555_Output_IsHealthy() && !StackDiag_MotionBlocked())
             ? HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) : HAL_ERROR;
    __set_PRIMASK(primask);
    return status;
}
