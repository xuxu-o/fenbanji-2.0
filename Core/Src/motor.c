/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : motor.c
 * @brief          : 电机控制模块实现
 *                   X轴: TIM4_CH3 (PB8, APB1 定时器 200MHz)
 *                   Y轴: TIM8_CH1 (PC6, APB2 定时器 200MHz, Y1/Y2脉冲硬件并联)
 *                   Z轴: TIM1_CH2 (PA9, APB2 定时器 200MHz)
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include "xl9555_output.h"
#include <math.h>

/* External variables --------------------------------------------------------*/
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim8;
extern TIM_HandleTypeDef htim3;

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

/* Private variables ---------------------------------------------------------*/

/**
  * @brief  轴配置表
  * @note   方向控制已迁移至XL9555扩展芯片（I2C），不再使用GPIO方向引脚
  *         AXIS_X: TIM4_CH3 (PB8脉冲)
  *         AXIS_Y: TIM8_CH1 (PC6脉冲, Y1/Y2两驱动器硬件并联)
  *         AXIS_Z: TIM1_CH2 (PA9脉冲)
  *         EN引脚已废弃（始终使能），srv_port/srv_pin保留结构体兼容性但不被使用
  */
static const Axis_Config_t axis_config[AXIS_COUNT] = {
    /* AXIS_X: TIM4 (APB1, 200MHz) */
    {NULL, 0, &htim4, TIM_CHANNEL_3, MOTOR_TIM_APB1_CLK},
    /* AXIS_Y: TIM8 (APB2, 200MHz)，PC6单路输出，双驱动器脉冲并联 */
    {NULL, 0, &htim8, TIM_CHANNEL_1, MOTOR_TIM_APB2_CLK},
    /* AXIS_Z: TIM1 (APB2, 200MHz) */
    {NULL, 0, &htim1, TIM_CHANNEL_2, MOTOR_TIM_APB2_CLK}
};

/** 轴句柄数组（运行时状态） */
static Motor_HandleTypeDef axes[AXIS_COUNT];

/** 轴回调函数数组 */
static void (*axis_callbacks[AXIS_COUNT])(Axis_ID_t);

/** 轴速度数组（RPM） */
static uint16_t axis_rpm[AXIS_COUNT];

/** 轴加减速增强标志（按距选速：长距运动加减速×2，与速度同步生效） */
static uint8_t axis_ramp_boost[AXIS_COUNT];

/* Private function prototypes -----------------------------------------------*/
static void Motor_TIM_Callback_Common(Axis_ID_t axis);
static inline GPIO_PinState Axis_GetDirPinState(Axis_ID_t axis, Motor_Direction_t dir);
static inline float Axis_CompensateDistanceMm(Axis_ID_t axis, float distance_mm, Motor_Direction_t dir);
static uint32_t Axis_GetPulsesPerRevolutionLocal(Axis_ID_t axis);
static uint16_t Axis_GetMaxRpmLocal(Axis_ID_t axis);
static uint32_t Axis_GetMaxFrequencyHzLocal(Axis_ID_t axis);
static uint32_t Axis_GetRampStartFrequencyHzLocal(Axis_ID_t axis);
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
 * @brief  将逻辑运动方向映射为DIR引脚电平
 * @note   当前机械安装下，X轴方向极性与逻辑坐标相反，Y轴按最新现场接线保持同向；
 *         统一在底层做一次映射，避免初始化和运行时各改各的。
 *         这里返回的是“主方向口径”：
 *         - X/Z 直接用于对应驱动器
 *         - Y 先作为 Y1 的方向，再由调用方对 Y2 做一次取反
 * @param  axis: 轴ID
 * @param  dir: 逻辑运动方向
 * @retval 对应DIR引脚应输出的电平
 */
static inline GPIO_PinState Axis_GetDirPinState(Axis_ID_t axis, Motor_Direction_t dir) {
  GPIO_PinState state = (dir == MOTOR_DIR_CW) ? GPIO_PIN_SET : GPIO_PIN_RESET;

  if (axis == AXIS_X) {
    state = (state == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
  } else if (axis == AXIS_Y) {
    state = (state == GPIO_PIN_SET) ? GPIO_PIN_SET : GPIO_PIN_RESET;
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
  if (axis != AXIS_Z || distance_mm <= 0.0f) {
    return distance_mm;
  }

  if (dir == MOTOR_DIR_CW) {
    return distance_mm * Z_MOVE_COMP_DOWN_SCALE + Z_MOVE_COMP_DOWN_OFFSET_MM;
  }

  return distance_mm * Z_MOVE_COMP_UP_SCALE + Z_MOVE_COMP_UP_OFFSET_MM;
}

/* 本地 helper：当前真正参与三轴换算的每圈脉冲真值都从这里取，
 * 避免后续逻辑再误用旧全局 PULSES_PER_REVOLUTION。 */
static uint32_t Axis_GetPulsesPerRevolutionLocal(Axis_ID_t axis) {
  switch (axis) {
    case AXIS_X: return PULSES_PER_REV_X;
    case AXIS_Y: return PULSES_PER_REV_Y;
    case AXIS_Z: return PULSES_PER_REV_Z;
    default:     return PULSES_PER_REV_X;
  }
}

/* 轴级 RPM 上限：
 * - X/Z 保持当前代码基线
 * - Y 单独放开
 * 注意这里只是第一道限幅，后面还会受“最大脉冲频率”约束。 */
static uint16_t Axis_GetMaxRpmLocal(Axis_ID_t axis) {
  switch (axis) {
    case AXIS_X: return MOTOR_MAX_RPM_X;
    case AXIS_Y: return MOTOR_MAX_RPM_Y;
    case AXIS_Z: return MOTOR_MAX_RPM_Z;
    default:     return MOTOR_MAX_RPM_X;
  }
}

/* 轴级最大脉冲频率：
 * 当前三轴仍统一按 200kHz 限制，但这里已经为后续分轴保护留好了口子。 */
static uint32_t Axis_GetMaxFrequencyHzLocal(Axis_ID_t axis) {
  switch (axis) {
    case AXIS_X: return MOTOR_MAX_FREQ_X_HZ;
    case AXIS_Y: return MOTOR_MAX_FREQ_Y_HZ;
    case AXIS_Z: return MOTOR_MAX_FREQ_Z_HZ;
    default:     return MOTOR_MAX_FREQ_X_HZ;
  }
}

/* 轴级梯形起步频率。
 * Y 轴在 5000 脉冲/圈下若沿用旧 7000Hz，会导致起步线速度明显变快，
 * 所以需要单独收口，别再走旧统一宏。 */
static uint32_t Axis_GetRampStartFrequencyHzLocal(Axis_ID_t axis) {
  switch (axis) {
    case AXIS_X: return RAMP_START_FREQ_X_HZ;
    case AXIS_Y: return RAMP_START_FREQ_Y_HZ;
    case AXIS_Z: return RAMP_START_FREQ_Z_HZ;
    default:     return RAMP_START_FREQ_X_HZ;
  }
}

/* 真正的 RPM -> STEP 频率换算入口。
 * 以后凡是三轴真实运动或估时需要频率，都应走这里：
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
  return Axis_RPM_To_FrequencyLocal(AXIS_X, rpm);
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
    case AXIS_X: ppm = PULSES_PER_MM_X; break;
    case AXIS_Y: ppm = PULSES_PER_MM_Y; break;
    case AXIS_Z:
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
  float total_time_s;
  float start_freq_hz;

  if (axis >= AXIS_COUNT || distance_mm <= 0.0f) {
    return 0U;
  }

  start_freq_hz_u32 = Axis_GetRampStartFrequencyHzLocal(axis);
  start_freq_hz = (float)start_freq_hz_u32;

  /* 估时链必须和真实运动链使用同一套轴参数真值。
   * 拦截算法最终依赖这里，所以一旦 Y 的 PPR/上限/起步频率/加减速变化，
   * 只要这条链改对，拦截 ETA 就会自动跟。 */
  pulses = Distance_mm_To_Pulses(distance_mm, axis, dir);
  if (pulses == 0U) {
    return 0U;
  }

  if (axis == AXIS_Z) {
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

  if (axis == AXIS_Z) {
    accel = (dir == MOTOR_DIR_CW) ? RAMP_ACCEL_Z_DOWN : RAMP_ACCEL_Z_UP;
    decel = (dir == MOTOR_DIR_CW) ? RAMP_DECEL_Z_DOWN : RAMP_DECEL_Z_UP;
  } else if (axis == AXIS_Y) {
    accel = RAMP_ACCEL_Y;
    decel = RAMP_DECEL_Y;
  } else {
    accel = RAMP_ACCEL_X;
    decel = RAMP_DECEL_X;
  }

  /* 按距选速：boost 标志下加减速同步×2，与实跑 Axis_MovePulses 同口径 */
  if (axis_ramp_boost[axis]) {
    accel *= 2U;
    decel *= 2U;
  }

  if (accel == 0U || decel == 0U || freq_hz <= start_freq_hz_u32 || pulses <= 2U) {
    total_time_s = (float)pulses / (float)freq_hz;
    return (uint32_t)(total_time_s * 1000.0f + 0.5f);
  }

  {
    uint32_t accel_pulses;
    uint32_t decel_pulses;
    uint64_t f_sq_diff = (uint64_t)freq_hz * (uint64_t)freq_hz -
                         (uint64_t)start_freq_hz_u32 * (uint64_t)start_freq_hz_u32;

    accel_pulses = (uint32_t)(f_sq_diff / (2ULL * accel));
    decel_pulses = (uint32_t)(f_sq_diff / (2ULL * decel));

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
      decel_time_s = (peak_freq_hz - start_freq_hz) / (float)decel;
      total_time_s = accel_time_s + decel_time_s;
    } else {
      uint32_t cruise_pulses = pulses - accel_pulses - decel_pulses;
      float target_freq_hz = (float)freq_hz;
      float accel_time_s = (target_freq_hz - start_freq_hz) / (float)accel;
      float cruise_time_s = (float)cruise_pulses / target_freq_hz;
      float decel_time_s = (target_freq_hz - start_freq_hz) / (float)decel;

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
 * @param  axis: 轴ID (AXIS_X 或 AXIS_Y 或 AXIS_Z)
 * @retval 无
 * @note   句柄层仍按“三个逻辑轴”管理；Y 虽然下面挂了两个驱动器，
 *         但上层永远只看到一个 AXIS_Y，双驱同步由本文件内部收口。
 */
void Axis_Init(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return;
  }

  Motor_EnablePinsInit();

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

  /* 初始化回调函数指针 */
  axis_callbacks[axis] = NULL;

  /* 设置默认速度 */
  axis_rpm[axis] = MOTOR_DEFAULT_RPM;
  axis_ramp_boost[axis] = 0U;

  GPIO_PinState dir_state = Axis_GetDirPinState(axis, MOTOR_DIR_CW);

  if (axis == AXIS_Y) {
    /* Y轴方向：两驱动器DIR硬件并联至P005（Y2反向由DIR线物理对调实现） */
    XL9555_Output_WritePin(0, 5, dir_state);        /* Y: P005 */
  } else if (axis == AXIS_X) {
    XL9555_Output_WritePin(1, 7, dir_state);        /* X: P017 */
  } else if (axis == AXIS_Z) {
    XL9555_Output_WritePin(1, 5, dir_state);        /* Z: P15 */
  }
}

/**
 * @brief  使能指定轴
 * @param  axis: 轴ID
 * @retval 无
 * @note   Y 轴必须双驱同时使能，否则龙门会一边抱死一边跑，机械上扛不住。
 */
void Axis_Enable(Axis_ID_t axis) {
  if (axis >= AXIS_COUNT) {
    return;
  }

  axes[axis].enabled = 1;

  /* X/Y 使能引脚真实驱动（拉高=使能）；Z 轴无 EN 线（硬件常使能），仅软件标志 */
  if (axis == AXIS_X) {
    HAL_GPIO_WritePin(X_EN_GPIO_Port, X_EN_Pin, MOTOR_EN_ENABLE_LEVEL);
  } else if (axis == AXIS_Y) {
    HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, MOTOR_EN_ENABLE_LEVEL);  /* Y1/Y2 并联 */
  }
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

  /* X/Y 使能引脚真实驱动（拉低=失能）；Z 轴无 EN 线（硬件常使能），仅软件标志 */
  if (axis == AXIS_X) {
    HAL_GPIO_WritePin(X_EN_GPIO_Port, X_EN_Pin, MOTOR_EN_DISABLE_LEVEL);
  } else if (axis == AXIS_Y) {
    HAL_GPIO_WritePin(Y_EN_GPIO_Port, Y_EN_Pin, MOTOR_EN_DISABLE_LEVEL);  /* Y1/Y2 并联 */
  }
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
 * @retval 无
 * @note   运行中拒绝切向，避免计时器已经在出脉冲时只改了半套 GPIO，
 *         特别是 Y 轴双驱场景，半拍改向就是纯给机构找麻烦。
 */
void Axis_SetDirection(Axis_ID_t axis, Motor_Direction_t dir) {
  if (axis >= AXIS_COUNT) {
    return;
  }

  /* 运行时拒绝方向切换 */
  if (axes[axis].state == MOTOR_STATE_RUNNING) {
    return;
  }

  axes[axis].direction = dir;
  GPIO_PinState dir_state = Axis_GetDirPinState(axis, dir);

  if (axis == AXIS_Y) {
    /* Y轴方向：两驱动器DIR硬件并联至P005（Y2反向由DIR线物理对调实现） */
    XL9555_Output_WritePin(0, 5, dir_state);        /* Y: P005 */
  } else if (axis == AXIS_X) {
    XL9555_Output_WritePin(1, 7, dir_state);        /* X: P017 */
  } else if (axis == AXIS_Z) {
    XL9555_Output_WritePin(1, 5, dir_state);        /* Z: P15 */
  }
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

/* -------------------------------------------------------------------------- */
/*                              Axis层运动控制函数                             */
/* -------------------------------------------------------------------------- */

/**
 * @brief  按指定脉冲数移动指定轴
 * @param  axis: 轴ID
 * @param  pulses: 脉冲数
 * @param  dir: 运动方向
 * @retval Motor_Status_t 操作状态
 * @note   Y 轴虽然是双驱 + 双通道输出，但 target/current/ramp 只维护一份逻辑状态，
 *         这样状态机冻结、恢复、估时都只用盯 AXIS_Y 这一套账本。
 */
Motor_Status_t Axis_MovePulses(Axis_ID_t axis, uint32_t pulses, Motor_Direction_t dir) {
  if (axis >= AXIS_COUNT) {
    return MOTOR_INVALID_PARAM;
  }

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

  /* 设置方向 */
  Axis_SetDirection(axis, dir);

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
  if (axis == AXIS_Z) {
    /* 当前坐标约定：CW=下降，CCW=上升；默认速度由应用层按场景写入 */
    uint16_t z_rpm = axis_rpm[axis];
    if (z_rpm == 0U) {
      z_rpm = (dir == MOTOR_DIR_CW) ? MOTOR_RPM_Z_DOWN : MOTOR_RPM_Z_UP;
    }
    freq_hz = Axis_RPM_To_FrequencyLocal(axis, z_rpm);
  } else {
    freq_hz = Axis_RPM_To_FrequencyLocal(axis, axis_rpm[axis]);
  }
  uint32_t tim_clk = axis_config[axis].tim_clk;

  /* ===== 梯形加减速预计算 =====
 * 这里的 start_period / cruise_period、以及后续三角形/梯形判定，
 * 都已经切到按轴起步频率与按轴目标频率，避免“估时一套、实跑一套”。 */
  uint32_t start_period  = Frequency_To_Period(start_freq_hz, tim_clk);
  uint32_t cruise_period = Frequency_To_Period(freq_hz, tim_clk);
  if (start_period  > 0xFFFF) start_period  = 0xFFFF;
  if (cruise_period > 0xFFFF) cruise_period = 0xFFFF;

  /* 确定本轴加/减速度 */
  uint32_t accel;
  uint32_t decel;
  if (axis == AXIS_Z) {
    accel = (dir == MOTOR_DIR_CW) ? RAMP_ACCEL_Z_DOWN : RAMP_ACCEL_Z_UP;
    decel = (dir == MOTOR_DIR_CW) ? RAMP_DECEL_Z_DOWN : RAMP_DECEL_Z_UP;
  }
  else if (axis == AXIS_Y) accel = RAMP_ACCEL_Y;
  else                     accel = RAMP_ACCEL_X;

  if (axis == AXIS_Y) decel = RAMP_DECEL_Y;
  else if (axis == AXIS_X) decel = RAMP_DECEL_X;

  /* 按距选速：boost 标志下加减速同步×2，与估时 Axis_EstimateMoveTimeMs 同口径 */
  if (axis_ramp_boost[axis]) {
    accel *= 2U;
    decel *= 2U;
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
  axes[axis].current_period    = init_period;
  /* ===== 加减速预计算结束 ===== */

  /* 单路PWM输出（Y轴双驱动器脉冲已硬件并联至PC6，与X/Z同一路径） */
  uint16_t p  = (uint16_t)init_period;
  uint16_t pw = p / 2;

  __HAL_TIM_SET_AUTORELOAD(axis_config[axis].htim, p);
  __HAL_TIM_SET_COMPARE(axis_config[axis].htim, axis_config[axis].tim_channel, pw);

  /* 关键：CNT预置为ARR，确保第一拍与第一次update事件对齐 */
  __HAL_TIM_SET_COUNTER(axis_config[axis].htim, p);
  __HAL_TIM_CLEAR_FLAG(axis_config[axis].htim, TIM_FLAG_UPDATE);
  __HAL_TIM_ENABLE_IT(axis_config[axis].htim, TIM_IT_UPDATE);
  HAL_TIM_PWM_Start(axis_config[axis].htim, axis_config[axis].tim_channel);

  return MOTOR_OK;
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
  uint16_t max_rpm;
  uint32_t max_freq_hz;
  uint32_t freq_hz;
  uint32_t tim_clk;
  uint32_t cruise_period;

  if (axis >= AXIS_COUNT) {
    return MOTOR_INVALID_PARAM;
  }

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

  Axis_SetDirection(axis, dir);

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
  __HAL_TIM_ENABLE_IT(axis_config[axis].htim, TIM_IT_UPDATE);
  HAL_TIM_PWM_Start(axis_config[axis].htim, axis_config[axis].tim_channel);

  return MOTOR_OK;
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
 * @note   这里是三轴统一的“出一拍脉冲后怎么收账”入口：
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
    /* 减速：period 增大，使用剩余脉冲数作为步号，上限为 start_period */
    uint32_t steps_remaining = (axes[axis].current_pulses < axes[axis].target_pulses)
                               ? (axes[axis].target_pulses - axes[axis].current_pulses) : 1U;
    uint32_t denom = 4U * steps_remaining + 1U;
    int32_t  total = (int32_t)(2U * period) + axes[axis].ramp_rest;
    if (total > 0) {
      int32_t  delta       = total / (int32_t)denom;
      axes[axis].ramp_rest  = total % (int32_t)denom;
      uint32_t max_period   = axes[axis].start_period;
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
 * @brief  TIM4脉冲计数和停止控制回调（X轴）
 * @note   由HAL_TIM_PeriodElapsedCallback调用
 * @retval 无
 */
void Motor_TIM4_Callback(void) {
  Motor_TIM_Callback_Common(AXIS_X);
}

/**
 * @brief  TIM8脉冲计数和停止控制回调（Y轴）
 * @note   由HAL_TIM_PeriodElapsedCallback调用
 *         Y轴Y1/Y2共享TIM8，单中断主控计数，同时控制CH2(Y1)和CH1(Y2)启停
 * @retval 无
 */
void Motor_TIM8_Callback(void) {
  Motor_TIM_Callback_Common(AXIS_Y);
}

/**
 * @brief  TIM1脉冲计数和停止控制回调（Z轴）
 * @note   由HAL_TIM_PeriodElapsedCallback调用
 * @retval 无
 */
void Motor_TIM1_Callback(void) {
  Motor_TIM_Callback_Common(AXIS_Z);
}

/* ==================== 传送带驱动（TIM3_CH4 脉冲 + XL9555 P00 方向） ==================== */

/**
  * @brief 实测标定锚点：PSC=22, ARR=65535 时实测带速 1.19 m/min
  * @note  分频总系数 = (PSC+1)×(ARR+1)，与带速成反比。
  *        用比例法换算不依赖定时器时钟的绝对值，
  *        标定速度处恰好复现原寄存器配置，行为不变。
  */
#define CONVEYOR_REF_DIV_TOTAL    (23.0f * 65536.0f)  /**< 标定点分频总系数 */
#define CONVEYOR_REF_SPEED_MM_S   19.83f              /**< 标定点带速 (mm/s)，即1.19 m/min */
#define CONVEYOR_DIR_PORT         0U                  /**< 方向引脚所在XL9555输出芯片 */
#define CONVEYOR_DIR_PIN          0U                  /**< 传送带方向引脚 P00 */

/**
  * @brief  按上位机指令应用传送带速度/方向（无使能线，上电即由TIM3脉冲驱动）
  * @param  direction_code: 0=停止, 1=正转, 2=反转
  * @param  speed_mm_s: 目标带速 (mm/s)，取绝对值使用
  * @retval 无
  */
void Conveyor_Apply(uint8_t direction_code, float speed_mm_s) {
    float div_total;
    uint32_t psc_plus1;
    uint32_t arr_plus1;

    if (direction_code == 0U || speed_mm_s <= 0.0f) {
        /* 停止：切断脉冲输出 */
        HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_4);
        return;
    }

    /* 方向：1=正转（与上电默认 RESET 电平同向），2=反转 */
    (void)XL9555_Output_WritePin(CONVEYOR_DIR_PORT, CONVEYOR_DIR_PIN,
                                 (direction_code == 2U) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* 分频总系数与目标带速成反比（目标=标定速度时还原 PSC=22/ARR=65535） */
    div_total = CONVEYOR_REF_DIV_TOTAL * (CONVEYOR_REF_SPEED_MM_S / speed_mm_s);

    /* 拆分到 PSC/ARR，保证 ARR+1 <= 65536 */
    psc_plus1 = (uint32_t)(div_total / 65536.0f) + 1U;
    arr_plus1 = (uint32_t)(div_total / (float)psc_plus1 + 0.5f);
    if (arr_plus1 < 2U) {
        arr_plus1 = 2U;
    }
    if (arr_plus1 > 65536U) {
        arr_plus1 = 65536U;
    }

    __HAL_TIM_SET_PRESCALER(&htim3, psc_plus1 - 1U);
    __HAL_TIM_SET_AUTORELOAD(&htim3, arr_plus1 - 1U);
    __HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_4, arr_plus1 / 2U);  /* 50%占空比 */
    (void)HAL_TIM_GenerateEvent(&htim3, TIM_EVENTSOURCE_UPDATE);  /* 产生更新事件，PSC影子寄存器立即装载 */

    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
}
