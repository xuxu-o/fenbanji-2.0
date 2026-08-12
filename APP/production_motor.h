/**
  ******************************************************************************
  * @file           : production_motor.h
  * @brief          : 分拣系统电机控制接口 - 三轴独立控制（精简版）
  ******************************************************************************
  * @attention
  *
  * 本模块提供面向分拣系统的三轴电机控制接口：
  * - 三轴独立控制(X/Y/Z)
  * - 三轴坐标管理
  * - 电机完成状态管理
  * - 多轴同步等待
  * - 急停功能
  *
  ******************************************************************************
  */

#ifndef __PRODUCTION_MOTOR_H__
#define __PRODUCTION_MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "production_types.h"
#include "motor.h"

/* Exported constants --------------------------------------------------------*/

/* Z轴无抱闸：始终使能，原 VERTICAL_ENABLE_DELAY_MS(205ms 松闸等待) 已删除 */

/**
  * @brief  Z轴上参考点对应的软件真值（同时也是安全位/零点）
  * @note   生产态回上点、RESET/HOMING短路完成、手动0x14最终收口都以此为真值
  */
#define Z_REFERENCE_UPPER_MM              0.0f
/**
  * @brief  Z轴下参考点对应的软件真值
  * @note   生产态下压类动作（PICKUP/PLACE/GETFOAM/COVER）统一以此为下参考收口真值
  */
#define Z_REFERENCE_LOWER_MM              46.0f
/**
  * @brief  传送带表面的Z轴坐标（需要实测标定）
  * @note   用于测距回零方案：回零前读取传感器距离，结合传送带固定坐标计算当前位置
  *         实测方法：手动移动Z轴到传送带表面，读取测距传感器值（应接近0），记录软件坐标
  */
#define CONVEYOR_Z_MM                     (-100.0f)  // TODO: 需要实测标定
/**
  * @brief  Z轴参考补找阶段的低速RPM
  * @note   仅用于参考确认/有限补找，不代表正常生产阶段的主运动速度
  */
#define Z_CORRECTION_SPEED_RPM            60U
/**
  * @brief  Z轴慢速持续上找上参考点时使用的统一RPM
  * @note   当前由 XYZ流程测试、Z往返测试、正式状态机的慢速上找共用。
  *         2026-08-07 按需求由 200 减半为 100（回零及回上参考动作随之减半）
  */
#define Z_UPPER_REF_CREEP_RPM             50U
/**
  * @brief  Z轴回零主运动段（账本导向快速段）专用RPM
  * @note   全速翻倍时钉住回零行为：主运动段不跟随生产提速，
  *         保持翻倍前的 117 RPM，避免高速命中参考传感器时过冲加大
  */
#define Z_HOME_MAIN_MOVE_RPM              117U
/**
  * @brief  拾取珍珠棉后回上参考点的专用RPM
  * @note   与正式HOMING/RESET/ESTOP恢复使用的公共上参考搜索速度解耦，便于单独调取膜上升节拍
  */
#define Z_GETFOAM_PICKUP_UPPER_REF_CREEP_RPM  130U
/**
  * @brief  正式状态机慢速上找上参考点时允许的最大搜索窗口（mm）
  * @note   与测试任务窗口分开维护，避免测试联调参数直接污染正式故障边界。
  *         上参考搜索为无限模式：每段爬行本窗口长度，走空自动续段，直到 P05 触发；
  *         已取消窗口/补找/超时失败判定，传感器失效时搜索不会自行收口，
  *         靠急停/复位中止；搜索期间软件限位不参与拦截（回零前账本不可信）
  */
#define Z_UPPER_REF_FORMAL_CREEP_MAX_TRAVEL_MM 1000.0f
/**
  * @brief  回上参考点时主运动未命中后的最大向上补找预算（mm）
  */
#define Z_CORRECTION_BUDGET_UP_MM         2.0f
/**
  * @brief  去下参考点时主运动未命中后的最大向下补找预算（mm）
  */
#define Z_CORRECTION_BUDGET_DOWN_MM       20.0f
/**
  * @brief  单轮Z轴补找的最大持续时间（ms）
  * @note   到时仍未命中目标参考点则视为位置无效故障
  */
#define Z_CORRECTION_TIMEOUT_MS           3000U
/**
  * @brief  从上参考点起步下行时，允许“仍保持上点有效”的释放窗口（mm）
  * @note   仅用于确认确实正在离开零点，不把这段静态高电平当作新命中事件
  */
#define Z_UPPER_REF_RELEASE_WINDOW_MM     15.0f
/**
  * @brief  允许直接短路认定“当前已在上参考点”的位置容差（mm）
  * @note   仅在上参考点稳定有效且当前位置位于该容差内时，才允许直接认零
  */
#define Z_HOME_NEAR_ZERO_TOLERANCE_MM     2.0f
/**
  * @brief  Z轴上参考点静态有效时的稳定确认时间（ms）
  * @note   用于避免GPIO瞬时高电平或抖动被误当成“已在零点”
  */
#define Z_REF_STABLE_CONFIRM_MS           10U
/**
  * @brief  从上参考点离开时的释放确认去抖时间（ms）
  * @note   避免一次瞬时低电平就被误判为“已经脱离上点”
  */
#define Z_REF_RELEASE_DEBOUNCE_MS         10U
/**
  * @brief  Z轴补找到位后的附加观察窗（ms）
  * @note   仅用于下参考链路；补找位移到位后，额外给目标参考一个很短的持续观察窗，
  *         以覆盖“脉冲发完后机构/光电实际命中仍有几十毫秒滞后”的现场特性。
  */
#define Z_REF_POST_REACHED_OBSERVE_MS     50U

/* Exported functions prototypes ---------------------------------------------*/

/* Z 参考动作推进结果。
 * 这不是“电机底层状态”，而是给状态机/测试任务看的上层收口结果：
 * - IDLE: 当前没有参考链在跑
 * - RUNNING: 主运动/补找仍在进行
 * - DONE: 本轮参考动作已成功收口到真值
 * - FAULT: 本轮参考动作已判定失败，调用方应转锁定故障 */
typedef enum {
    Z_REF_PROGRESS_IDLE = 0,     /**< 当前没有Z参考链在运行 */
    Z_REF_PROGRESS_RUNNING,      /**< 正在执行主运动或有限补找 */
    Z_REF_PROGRESS_DONE,         /**< 已命中目标参考点并完成软件坐标重锚定 */
    Z_REF_PROGRESS_FAULT         /**< 参考链确认失败，应由上层进入故障路径 */
} ZReferenceProgress_t;

/* Z 参考事件处理结果。
 * 给 SafetyMonitor 用来区分这次 GPIO 事件是：
 * - 可以忽略的重复/无效事件
 * - 已成功提交为一次参考命中
 * - 明确构成故障，需要上层停机 */
typedef enum {
    Z_REF_EVENT_IGNORED = 0,     /**< 当前事件不参与收口，直接忽略 */
    Z_REF_EVENT_COMMITTED,       /**< 当前事件已提交为有效参考命中 */
    Z_REF_EVENT_FAULT            /**< 当前事件与上下文冲突，属于故障 */
} ZReferenceEventResult_t;

/* Z 参考故障细分原因。
 * 这些值专门用来解释“ERROR_POSITION_INVALID 到底是怎么来的”，
 * 方便上位机日志和现场联调时快速定位是方向错、补找失败、空闲误触发，还是人工调整路径有问题。 */
typedef enum {
    Z_REF_FAULT_NONE = 0,                    /**< 当前没有记录Z参考故障 */
    Z_REF_FAULT_UPPER_ACTIVE_OUT_OF_TOL,    /**< 上参考已高电平，但当前位置不在允许零点容差内 */
    Z_REF_FAULT_RELEASE_STUCK,              /**< 从上点下行时，走完释放窗口仍未脱离上参考 */
    Z_REF_FAULT_CORRECTION_MISS,            /**< 有限补找走完仍未命中目标参考点 */
    Z_REF_FAULT_CORRECTION_TIMEOUT,         /**< 有限补找超时 */
    Z_REF_FAULT_RESUME_PREPARE_FAILED,      /**< 急停恢复时，Z轴准备阶段立即失败 */
    Z_REF_FAULT_RESUME_PREPARE_TIMEOUT,     /**< 急停恢复时，Z轴松闸准备超时 */
    Z_REF_FAULT_RESUME_MOVE_START_FAILED,   /**< 急停恢复时，重启Z运动失败 */
    Z_REF_FAULT_UNEXPECTED_UPPER_HIT,       /**< 当前上下文不应命中上参考，却收到了上参考事件 */
    Z_REF_FAULT_UNEXPECTED_LOWER_HIT,       /**< 当前上下文不应命中下参考，却收到了下参考事件 */
    Z_REF_FAULT_BOTH_ACTIVE,                /**< 上下参考同时有效 */
    Z_REF_FAULT_IDLE_UPPER_TRIGGER,         /**< 非参考搜索/人工调整场景下空闲命中上参考 */
    Z_REF_FAULT_IDLE_LOWER_TRIGGER,         /**< 非参考搜索/人工调整场景下空闲命中下参考 */
    Z_REF_FAULT_MANUAL_UPPER_WRONG_DIR,     /**< 手动垂直调整过程中，上参考命中方向与预期冲突 */
    Z_REF_FAULT_MANUAL_LOWER_WRONG_DIR,     /**< 手动垂直调整过程中，下参考命中方向与预期冲突 */
    Z_REF_FAULT_RESET_CONFIRM_NOT_READY     /**< 二次及以后RESET确认时，Z参考点未到位 */
} ZReferenceFaultReason_t;

/**
  * @brief  初始化生产线电机控制
  */
void Production_Motor_Init(void);

/**
  * @brief  电机相对位移控制
  * @param  axis: 电机轴（MOTOR_AXIS_X/Y/Z）
  * @param  distance_mm: 位移距离（mm），正值=正向，负值=反向
  * @retval Motor_Status_t 操作状态
  */
Motor_Status_t Production_Motor_MoveRelative(MotorAxis_t axis, float distance_mm);

/**
  * @brief  按距选速策略：长距(≥200mm)用2倍速+2倍加减速，短距用基准速度
  * @param  axis: 电机轴（X/Y/Z 均生效，Z 参考搜索激活期间豁免）
  * @param  abs_dist_mm: 本次行程绝对值 (mm)
  * @retval 无
  * @note   估时入口与实跑入口必须共用本函数，保证 ETA 与实际运动同口径；
  *         回零/慢搜等非生产态速度不受干预
  */
void Production_Motor_SelectMoveSpeedPolicy(MotorAxis_t axis, float abs_dist_mm);

/**
  * @brief  以恒速无加减速方式执行相对位移
  * @param  axis: 仅接受 MOTOR_AXIS_X / MOTOR_AXIS_Y
  * @param  distance_mm: 位移距离（mm），正值=正向，负值=反向
  * @param  rpm: 目标转速（专用慢搜口径，可低于全局默认最小RPM）
  * @retval Motor_Status_t 操作状态
  * @note   仅供 XY 参考慢搜专用，避免把该口径误用到普通运动或 Z 轴
  */
Motor_Status_t Production_Motor_MoveRelativeConstSpeed(MotorAxis_t axis,
                                                       float distance_mm,
                                                       uint16_t rpm);

/**
  * @brief  电机回原点(单轴)
  * @param  axis: 电机轴（MOTOR_AXIS_X/Y/Z）
  * @retval Motor_Status_t 操作状态
  */
Motor_Status_t Production_Motor_Home(MotorAxis_t axis);

/**
  * @brief  三轴并行归零
  */
void Production_Motor_HomeAll(void);

/**
  * @brief  检查电机是否到位
  * @param  axis: 电机轴（MOTOR_AXIS_X/Y/Z）
  * @retval true=已到位, false=运动中
  */
bool Production_Motor_IsReached(MotorAxis_t axis);

/**
  * @brief  立即停止指定轴（紧急冻结）
  * @param  axis: 电机轴（MOTOR_AXIS_X/Y/Z）
  * @note   用于传感器触发后立刻停轴，冻结当前位置
  */
void Production_Motor_StopAxis(MotorAxis_t axis);

/**
  * @brief  等待多轴同步到位（非阻塞检查）
  * @param  axis_mask: 轴掩码（MOTOR_DONE_X | MOTOR_DONE_Y | MOTOR_DONE_Z）
  * @retval true=所有指定轴都已到位, false=至少有一轴未到位
  */
bool Production_Motor_WaitMultiAxis(uint8_t axis_mask);

/**
  * @brief  急停所有电机
  */
void Production_Motor_EmergencyStop(void);

/**
  * @brief  恢复急停中断的电机移动
  * @retval 0=继续正常推进, 1=恢复链发生致命错误
  */
uint8_t Production_Motor_Resume(void);

/**
  * @brief  清除急停恢复标志
  * @note   用于暂停路径,避免污染真正的急停恢复
  */
void Production_Motor_ClearResume(void);

/**
  * @brief  清除单轴急停恢复标志
  * @param  axis: 目标轴
  */
void Production_Motor_ClearResumeAxis(MotorAxis_t axis);

/**
  * @brief  判断上参考点输入是否经短时稳定确认后仍有效
  * @retval 1=稳定有效, 0=未稳定有效
  */
uint8_t Production_Motor_IsZUpperReferenceStable(void);

/**
  * @brief  获取轴坐标
  * @param  axis: 电机轴（MOTOR_AXIS_X/Y/Z）
  * @param  position_mm: 输出坐标指针
  */
void Production_Motor_GetPosition(MotorAxis_t axis, float* position_mm);

/**
  * @brief  设置轴坐标(归零后调用)
  * @param  axis: 电机轴（MOTOR_AXIS_X/Y/Z）
  * @param  position_mm: 坐标值
  */
void Production_Motor_SetPosition(MotorAxis_t axis, float position_mm);

/**
  * @brief  启动单轴 XY 参考反向慢搜
  * @param  axis: 仅接受 MOTOR_AXIS_X / MOTOR_AXIS_Y
  * @param  distance_mm: 从软件0点出发的有符号慢搜距离
  * @param  search_rpm: 参考搜索恒速档位（专用慢搜口径）
  * @retval Motor_Status_t 操作状态
  * @note   内部会以尽量原子的方式完成“激活上下文 + 发起恒速搜索”，
  *         真正的命中提交仍由 EXTI -> Task_SafetyMonitor 完成。
  */
Motor_Status_t Production_Motor_StartXYReferenceSlowSearch(MotorAxis_t axis,
                                                           float distance_mm,
                                                           uint16_t search_rpm);

/**
  * @brief  取消单轴 XY 参考搜索
  * @param  axis: 仅接受 MOTOR_AXIS_X / MOTOR_AXIS_Y
  * @retval Motor_Status_t 操作状态
  * @note   取消后只保留冻结位置，不保留普通 Resume 续跑语义
  */
Motor_Status_t Production_Motor_CancelXYReferenceSearch(MotorAxis_t axis);

/**
  * @brief  提交单轴 XY 参考命中结果
  * @param  axis: 仅接受 MOTOR_AXIS_X / MOTOR_AXIS_Y
  * @param  ref_mm: 参考点坐标真值
  * @param  trigger_pulses: 触发时锁存脉冲数
  * @param  trigger_tick: 触发时锁存 tick
  * @retval Motor_Status_t 操作状态
  * @note   调用后软件坐标直接重锚定到 ref_mm，并清除该轴普通 Resume 续跑语义
  */
Motor_Status_t Production_Motor_CommitXYReferenceHit(MotorAxis_t axis,
                                                     float ref_mm,
                                                     uint32_t trigger_pulses,
                                                     uint32_t trigger_tick);

/**
  * @brief  检查单轴 XY 参考搜索是否处于激活态
  * @param  axis: 仅接受 MOTOR_AXIS_X / MOTOR_AXIS_Y
  * @retval 1=激活, 0=未激活
  */
uint8_t Production_Motor_IsXYReferenceActive(MotorAxis_t axis);

/**
  * @brief  检查单轴 XY 参考搜索是否处于低速搜索窗口
  * @param  axis: 仅接受 MOTOR_AXIS_X / MOTOR_AXIS_Y
  * @retval 1=处于窗口, 0=不在窗口
  */
uint8_t Production_Motor_IsXYReferenceInSlowWindow(MotorAxis_t axis);

/**
  * @brief  获取单轴 XY 参考搜索最近一次锁存脉冲数
  * @param  axis: 仅接受 MOTOR_AXIS_X / MOTOR_AXIS_Y
  * @retval 锁存脉冲数
  */
uint32_t Production_Motor_GetXYReferenceTriggerPulses(MotorAxis_t axis);

/**
  * @brief  启动 Z 轴上参考点搜索（当前用于正式回零）
  * @param  correction_budget_mm: 主运动未命中后的向上补找预算
  * @retval Motor_Status_t 操作状态
  * @note   统一走“主运动到目标零点 + 低速有限补找”两段式，不允许只靠旧软件坐标短路完成
  */
Motor_Status_t Production_Motor_StartZUpperReferenceSearch(float correction_budget_mm);

/**
  * @brief  启动 Z 轴下参考点搜索（用于生产态下压）
  * @param  target_mm: 下参考点坐标真值
  * @param  correction_budget_mm: 主运动未命中后的向下补找预算
  * @param  upper_release_window_mm: 离开上参考点释放确认窗口
  * @retval Motor_Status_t 操作状态
  * @note   若起步时上参考仍为高电平，会先进入“离开上点确认”阶段，避免把静态高电平误当新命中
  */
Motor_Status_t Production_Motor_StartZLowerReferenceSearch(float target_mm,
                                                           float correction_budget_mm,
                                                           float upper_release_window_mm);

/**
  * @brief  启动一轮“回上参考点”动作
  * @retval Motor_Status_t 操作状态
  * @note   内部处理“当前已在上参考点且坐标在容差内”的短路完成
  */
Motor_Status_t Production_Motor_MoveZToUpperReference(void);

/**
  * @brief  正式状态机专用：以慢速持续上找方式回到上参考点
  * @retval Motor_Status_t 操作状态
  * @note   供 HOMING / RESET安全抬升 / ESTOP恢复安全抬升 / 正式生产步骤回上点使用；
  *         手动垂直调整暂不走该接口，避免误伤现有手动语义
  */
Motor_Status_t Production_Motor_MoveZToUpperReferenceFormalCreep(void);

/**
  * @brief  GETFOAM拾取珍珠棉后专用：以慢速持续上找方式回到上参考点
  * @retval Motor_Status_t 操作状态
  * @note   仅用于已吸住珍珠棉后的上升收口；ESTOP恢复仍走正式公共上参考搜索速度
  */
Motor_Status_t Production_Motor_MoveZToUpperReferenceAfterFoamPickup(void);

/**
  * @brief  启动一轮“去下参考点”动作
  * @retval Motor_Status_t 操作状态
  */
Motor_Status_t Production_Motor_MoveZToLowerReference(void);

/**
  * @brief  以固定低速向上爬行搜索上参考点
  * @param  max_travel_mm: 最大上行搜索距离（正值，单位mm）
  * @param  creep_rpm: 爬行速度（RPM）
  * @retval Motor_Status_t 操作状态
  * @note   供测试任务和正式状态机专用上升封装复用；
  *         调用方负责选择合适的最大窗口参数
  */
Motor_Status_t Production_Motor_StartZUpperReferenceCreepSearch(float max_travel_mm,
                                                                uint16_t creep_rpm);

/**
  * @brief  推进 Z 轴参考搜索状态
  * @retval ZReferenceProgress_t 当前进度
  * @note   主运动完成后由此函数负责切入有限补找；补找失败则返回 FAULT
  */
ZReferenceProgress_t Production_Motor_ProcessZReferenceSearch(void);

/**
  * @brief  推进当前 Z 轴参考动作并返回统一进度
  * @retval ZReferenceProgress_t 当前进度
  * @note   给状态机/测试任务使用的包装接口；
  *         会把“搜索状态推进 + 运动已停但上下文已收口”统一折成 DONE。
  */
ZReferenceProgress_t Production_Motor_AdvanceZReferenceMove(void);

/**
  * @brief  取消当前 Z 轴参考搜索
  * @retval Motor_Status_t 操作状态
  * @note   取消后仅保留冻结位置，不保留普通 Resume 续跑语义
  */
Motor_Status_t Production_Motor_CancelZReferenceSearch(void);

/**
  * @brief  提交 Z 轴参考命中结果
  * @param  ref_mm: 参考点坐标真值
  * @param  trigger_pulses: 触发时锁存脉冲数
  * @param  trigger_tick: 触发时锁存 tick
  * @retval Motor_Status_t 操作状态
  */
Motor_Status_t Production_Motor_CommitZReferenceHit(float ref_mm,
                                                    uint32_t trigger_pulses,
                                                    uint32_t trigger_tick);

/**
  * @brief  直接按参考点真值收口 Z 轴当前位置
  * @param  ref_mm: 参考点坐标真值
  * @retval Motor_Status_t 操作状态
  * @note   用于手动校准等非参考搜索场景的专用收口
  */
Motor_Status_t Production_Motor_FinalizeZReferencePosition(float ref_mm);

/**
  * @brief  将当前 Z 轴参考搜索置为故障
  * @retval Motor_Status_t 操作状态
  */
Motor_Status_t Production_Motor_FaultZReferenceSearch(void);

/**
  * @brief  检查 Z 轴参考搜索是否处于激活态
  * @retval 1=激活, 0=未激活
  */
uint8_t Production_Motor_IsZReferenceActive(void);

/**
  * @brief  处理一条 Z 轴参考事件
  * @param  gpio_pin: 触发引脚
  * @param  trigger_pulses: 触发时锁存脉冲数
  * @param  trigger_tick: 触发时锁存 tick
  * @retval ZReferenceEventResult_t 处理结果
  */
ZReferenceEventResult_t Production_Motor_HandleZReferenceEvent(uint16_t gpio_pin,
                                                               uint32_t trigger_pulses,
                                                               uint32_t trigger_tick);

/**
  * @brief  判断当前 Z 参考事件是否属于已确认命中后的重复触发
  * @param  gpio_pin: 触发引脚
  * @retval 1=应忽略, 0=不应忽略
  */
uint8_t Production_Motor_ShouldIgnoreZReferenceEvent(uint16_t gpio_pin);

/**
  * @brief  获取最近一次 Z 参考故障原因
  * @retval ZReferenceFaultReason_t 故障原因
  */
ZReferenceFaultReason_t Production_Motor_GetZReferenceFaultReason(void);

/**
  * @brief  覆盖记录最近一次 Z 参考故障原因
  * @param  reason: 故障原因
  */
void Production_Motor_SetZReferenceFaultReason(ZReferenceFaultReason_t reason);

/**
  * @brief  将当前位置重新标定为软件零点
  * @retval Motor_Status_t 操作状态
  * @note   仅允许在三轴均空闲时调用
  */
Motor_Status_t Production_Motor_SetCurrentPositionAsZero(void);

/**
  * @brief  准备垂直轴运动（使能并等待刹车松开）
  * @param  axis: 电机轴（仅接受MOTOR_AXIS_Z，Z轴有刹车）
  * @retval Motor_Status_t: MOTOR_OK=成功, MOTOR_INVALID_PARAM=参数错误, MOTOR_BUSY=轴正在准备中
  * @note   X/Y轴常驻使能，无需调用此函数
  */
Motor_Status_t Production_Motor_PrepareVertical(MotorAxis_t axis);

/**
  * @brief  完成垂直轴运动（禁用并抱死刹车）
  * @param  axis: 电机轴（仅接受MOTOR_AXIS_Z，Z轴有刹车）
  * @note   X/Y轴常驻使能，无需调用此函数
  */
void Production_Motor_FinishVertical(MotorAxis_t axis);

/**
  * @brief  检查垂直轴是否准备好运动（刹车是否已松开）
  * @param  axis: 电机轴（仅接受MOTOR_AXIS_Z，Z轴有刹车）
  * @retval true=已准备好（已过200ms），false=未准备好
  * @note   X/Y轴常驻使能，无需调用此函数
  */
bool Production_Motor_IsVerticalReady(MotorAxis_t axis);

/**
  * @brief  XY 限位触发锁存：急停 + 失能 XY（安全监控任务专用）
  * @note   解除唯一入口是 ClearXYLimitFault（上位机复位链）
  */
void Production_Motor_LatchXYLimitFault(void);

/**
  * @brief  解除 XY 限位失能锁存（仅上位机复位链调用）
  */
void Production_Motor_ClearXYLimitFault(void);

/**
  * @brief  查询 XY 限位失能锁存状态
  * @retval 1=已锁存（XY失能中）, 0=未锁存
  */
uint8_t Production_Motor_IsXYLimitLatched(void);

/**
  * @brief  XY 使能联动评估（状态机任务每轮泵一次）
  * @param  xy_required: 1=当前状态需要XY参与（TRACK/MOVE），全程保持使能
  * @note   使能条件：无锁存 且 (Z上限位P05触发 或 xy_required)；失能只在XY空闲时执行
  */
void Production_Motor_UpdateXYEnable(uint8_t xy_required);

/**
  * @brief  获取电机完成标志（临时接口）
  * @note   待状态机模块实现后，此接口将被移除
  */
uint8_t Production_Motor_GetDoneFlags(void);

/**
  * @brief  设置电机完成标志（临时接口）
  * @note   待状态机模块实现后，此接口将被移除
  */
void Production_Motor_SetDoneFlags(uint8_t flags);

#ifdef __cplusplus
}
#endif

#endif /* __PRODUCTION_MOTOR_H__ */
