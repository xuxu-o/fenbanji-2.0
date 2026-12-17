/**
  ******************************************************************************
  * @file           : sorting_state_machine.c
  * @brief          : 分拣状态机模块实现
  ******************************************************************************
  * @attention
  *
  * 本模块实现分拣系统的核心状态机：
  *
  * 工作状态流程：
 * IDLE → [区域首次PREMEASURE] → TRACK → PICKUP → MOVE → PLACE → GETFOAM → COVER → IDLE
  *
  * 系统状态：
  * STANDBY / RUNNING / PAUSE / HOMING / ERROR / ESTOP
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "sorting_state_machine.h"
#include "rival_protocol.h"
#include "zone_manager.h"
#include "modbus_sensor.h"
#include "XL9555.h"
#include "xl9555_output.h"
#include "stack_diag.h"
#include "main.h"
#include "motor.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <math.h>
#include <stdio.h>
#include "shell.h"
#include "uart_ring.h"

/* ============================================================================
 * 四代机双臂：本文件所有 Z 轴操作一律按“当前实例所属臂”寻址
 * - 臂1 实例 arm_id=0 → Z1；臂2 实例 arm_id=1 → Z2
 * 说明：三代机代码里 Z 轴全部硬编码 Z1（MotorAxis_t 与 Axis_ID_t 两套），这里用统一宏收口，
 *       后续若再增臂，只改 ARM_COUNT 与 AxisOf 映射即可。
 * ============================================================================ */
#define SM_ZAXIS(sm)      AxisOf((sm)->arm_id, MOTOR_AXIS_Z1)
#define SM_ZAXIS_ID(sm)   ((Axis_ID_t)AxisOf((sm)->arm_id, MOTOR_AXIS_Z1))
/* XY 同理：本地轴 X1/Y1 → 本实例所属臂的真实轴（臂2 为 X2/Y2） */
#define SM_XAXIS(sm)      AxisOf((sm)->arm_id, MOTOR_AXIS_X1)
#define SM_YAXIS(sm)      AxisOf((sm)->arm_id, MOTOR_AXIS_Y1)
#define SM_XAXIS_ID(sm)   ((Axis_ID_t)AxisOf((sm)->arm_id, MOTOR_AXIS_X1))
#define SM_YAXIS_ID(sm)   ((Axis_ID_t)AxisOf((sm)->arm_id, MOTOR_AXIS_Y1))
/* 完成标志按臂取位：arm0 = bit0/1/2（X/Y/Z），arm1 = bit3/4/5（X2/Y2/Z2） */
#define SM_DONE_XY(sm)    ((uint8_t)((MOTOR_DONE_X | MOTOR_DONE_Y) << ((sm)->arm_id * 3U)))
#define SM_DONE_Z(sm)     ((uint8_t)(MOTOR_DONE_Z << ((sm)->arm_id * 3U)))
/* Z 限位：XL9555 输入位与虚拟引脚同样按臂取 */
#define SM_Z_BIT_UPPER(sm)  (((sm)->arm_id == 0U) ? XL9555_BIT_Z_UPPER : XL9555_BIT_Z2_UPPER)
#define SM_Z_BIT_LOWER(sm)  (((sm)->arm_id == 0U) ? XL9555_BIT_Z_LOWER : XL9555_BIT_Z2_LOWER)
#define SM_Z_PIN_UPPER(sm)  (((sm)->arm_id == 0U) ? Z_REF_UPPER_Pin : Z2_UPPER_Pin)
#define SM_Z_PIN_LOWER(sm)  (((sm)->arm_id == 0U) ? Z_REF_LOWER_Pin : Z2_LOWER_Pin)

/* 双臂坐标变换收口（P2）：
 * - SM_TARGET_ARM_X/Y：机台系目标 -> 本臂账本目标，只用于 dx/dy 的被减数；
 * - SM_GRIPPER_MACHINE_X/Y：本臂账本当前位置 -> 机台系，只用于 Intercept_Calculate 的 gripper。
 * ARM_COORD_ENABLE=0 时全部展开为恒等式，不产生任何额外运算与类型提升。
 * ⚠️ current_x/current_y 本身必须保持账本系（同一函数后面的 dx 还要用它当减数），
 *    换算结果一律写进新的局部变量，禁止就地改写。 */
#if ARM_COORD_ENABLE
#define SM_TARGET_ARM_X(sm, mx)      Production_Motor_MachineXToArm((sm)->arm_id, (mx))
#define SM_TARGET_ARM_Y(sm, my)      Production_Motor_MachineYToArm((sm)->arm_id, (my))
#define SM_GRIPPER_MACHINE_X(sm, x)  Production_Motor_ArmXToMachine((sm)->arm_id, (x))
#define SM_GRIPPER_MACHINE_Y(sm, y)  Production_Motor_ArmYToMachine((sm)->arm_id, (y))
#else
#define SM_TARGET_ARM_X(sm, mx)      (mx)
#define SM_TARGET_ARM_Y(sm, my)      (my)
#define SM_GRIPPER_MACHINE_X(sm, x)  (x)
#define SM_GRIPPER_MACHINE_Y(sm, y)  (y)
#endif

/*
 * ============================= 阅读地图 ==================================
 *
 * 这份文件虽然名字叫 state_machine，但它不只是“几个状态切换分支”。
 * 它同时承接了四类职责：
 *
 * 1. 主生产链
 *    IDLE -> [first-zone PREMEASURE] -> TRACK -> PICKUP -> MOVE -> PLACE -> GETFOAM -> COVER -> IDLE
 *
 * 2. 控制链
 *    START / PAUSE / RESET / ESTOP / HOMING / 手动调整 / 上位机命令受理
 *
 * 3. 真值维护链
 *    样品队列推进、皮带改速重规划、XY参考校准、Z参考收口、故障快照
 *
 * 4. 异常恢复链
 *    ESTOP 后继续 / 重追 / safe-raise，或 RESET 后正式恢复
 *
 * 推荐阅读顺序：
 * - 先看 SortingStateMachine_Run()，搞清每轮主循环先做什么
 * - 再看 State_Idle()/State_Track()，这是样品处理主入口
 * - 然后看 PICKUP/MOVE/PLACE/GETFOAM/COVER，理解一颗样品完整工艺
 * - 最后再看 ESTOP/RESET/HOMING/XYRef，这些是现场异常时怎么收口
 *
 * 这文件里最容易看晕的，不是单个 if，而是几组字段语义容易串：
 * - current_sample / sample_queue:
 *   一个是“当前运行态镜像”，一个是“账本里的样品记录”
 * - pause_pending / pause_context_*:
 *   不是立刻停，而是“当前样品正常收尾后要不要暂停，以及为什么”
 * - reset_* / estop_*:
 *   前者服务 RESET 恢复链，后者服务 ESTOP 后继续/重追/安全抬升
 * - xy_ref_*:
 *   是 XY 参考校准的独立子状态机，不等于主 work_state
 * ========================================================================
 */

/* 真空电磁阀硬件定义（四代机双臂）
 * 臂1：PF14 直驱继电器（高电平=吸附，低电平=关闭）
 * 臂2：PF13 直驱继电器（同极性）
 * 保留 VacuumOn/VacuumOff 业务抽象，上层状态机语义不变；按 arm 选引脚。
 */
#define VACUUM_RELAY_PortOf(arm)   (((arm) == 0U) ? VACUUM_RELAY_GPIO_Port : VACUUM_RELAY2_GPIO_Port)
#define VACUUM_RELAY_PinOf(arm)    (((arm) == 0U) ? VACUUM_RELAY_Pin : VACUUM_RELAY2_Pin)

/* Private defines -----------------------------------------------------------*/
/* 上电启动模式开关：
 * 1 = 上电自动执行回零流程，成功后进入待机（正式产线配置）
 * 0 = 跳过自动回零，上电直接进待机（裸板调试用）
 * 注意：未接 X/Y 原点光电传感器时必须置 0，否则低电平假触发会导致
 *       回零失败、系统锁死进 ERROR 状态（上位机显示 ALARM）。
 *       置 0 时坐标为软件记账值，未经真实机械原点校准，仅可用于通信/点动调试。 */
#define AUTO_HOMING_ON_BOOT         1

#define Z_SAFE_HEIGHT            0.0f    /**< 软件安全位；当前与Z_REFERENCE_UPPER_MM保持一致，仅用于状态机语义表达 */
#define VISION_MACHINE_X_LIMIT_MM 570.0f  /**< 视觉有效机台 X 半宽：|机台X|>570 判越界不入队。
                                           *   🔴 2026-11-18 现场改值 550 → 570（用户指令，电气未接好、A1/A2 未标定）。
                                           *   视觉侧归一化 [-1,1] 线性映射 [-600,600] mm 后发帧；相机物理覆盖 ±600。
                                           *   判的是 ic.c 换算后的机台系 sample.camera_x（现 = 视觉X + 0，2026-11-18 去负号）。
                                           *   历史：11-12 定 550（±600 两端各 50mm 避让带）；电气接通后随 A4 一并实测重标。 */
#define INTER_ARM_ADMIT_ENABLE    1U     /**< 跨臂准入调度总闸（2026-11-12 P4）：
                                           *   0 = 选样逻辑与现状逐字节一致（只按 Y 最大挑料，不管另一臂）；
                                           *   1 = 起步前先判「这一轮能不能去抓」，输出 去/换一颗/等。
                                           *   ⚠ 本开关判的是「能不能起步」，**不是撞了就急停**，
                                           *     全程不产生任何停机/急停动作。 */
#define INTER_ARM_MIN_DIST_MM     350.0f  /**< 两臂最小间距 (mm)：二维圆判据 ΔX²+ΔY² ≥ 350² 即安全。
                                           *   二维的意义：ΔX 落在危险带内但 ΔY 拉开足够时，仍可并行抓取。 */
#define INTER_ARM_XY_MARGIN_MS    800U    /**< t_need 里的 XY 行程保守余量 (ms)。
                                           *   ⚠ 不用 EstimateAxisMoveTimeMs：它是 intercept_calculator.c 内的 static，
                                           *     本文件不可见；且它经 SelectMoveSpeedPolicy → Axis_SetSpeed_RPM()
                                           *     会实写速度档，多候选反复调用会引起速度抖动。此处用保守常量，联调再定。 */
#define INTER_ARM_GRASP_RADIUS_MM 0.0f   /**< 预留：抓取点外扩半径 (mm)，本期不启用（恒 0）。
                                           *   350 是机械臂本体最小间距；抓料时吸盘伸出臂外，
                                           *   若现场见撞再启用此项。 */
#define INTER_ARM_REQUIRE_CALIB_READY 1U  /**< 准入判据生效前是否要求坐标标定就绪：
                                           *   1 = 要求 ARM_COORD_ENABLE=1 且两臂标定都写入
                                           *       (Production_Motor_ArmCoordReady()==1)；
                                           *   否则一律按「放行」处理（等价于不开闸）。
                                           *   原因：b 未填时两臂账本都读 0 → 圆距算成 0 →
                                           *   双方全判冲突 → 两臂互相死等，整机停摆。 */

#if INTER_ARM_ADMIT_ENABLE
/* 方案一：臂1提交抓取后，臂2优先读取这份实时预约，避免继续使用旧快照。 */
static uint8_t s_arm0_reservation_valid;
static float s_arm0_reservation_x;
static float s_arm0_reservation_y;
static void SetArm0Reservation(SortingStateMachine_t* sm);
#endif
#define PICKUP_VACUUM_EXTRA_LEAD_MS 200U /**< 抓料开阀相对PICKUP触发额外提前时间(ms)，两臂共用 */
#define VACUUM_SUCTION_DELAY_MS  200U    /**< 抓料/取棉Z轴下压到位后的吸附稳定等待时间 (ms) */
#define VACUUM_RELEASE_DELAY_MS  250U    /**< 真空关闭后的释放稳定等待时间 (ms) */
#define VACUUM_RELEASE_EARLY_MM   5.0f   /**< 放料/盖棉最后下压段剩余5mm时提前关阀 */
#define TRI_LED_ACTIVE_LOW         1U     /**< 1=低电平点亮；实测反了改 0 */
#define TRI_LED_BLINK_MS           300U   /**< 黄灯闪烁半周期 (ms) */
#define DEFAULT_ZONE_HEIGHT_MM      60.0f    /**< 各样品区域上电初始高度(mm) */
#define ZONE_EMPTY_DESCENT_MM       450.0f   /**< 空料区下降距离(mm)：路径扫掠判定中，未测量邻区按空料处理，不参与钳制Z提前量 */
#define ZONE_HEIGHT_REFRESH_SETTLE_MS 200U   /**< 摆放回升后重新测距前的稳定等待(ms) */
#define MOVE_SETTLE_DELAY_MS      200U    /**< XY 到位后电机稳定等待时间 (ms)，确保机械振动收敛且测距传感器稳定后再读取 */
#define RIVAL_SAMPLE_ZONE_COMPENSATION_DISTANCE_MM 3U  /**< 样品放入样品区后的补偿距离 (mm) */
#define PHYSICAL_BUTTON_DEBOUNCE_MS 50U  /**< XL9555 物理按键消抖时间 */
#define XL9555_BIT_START_BUTTON    (1U << 9)   /**< P11：启动 */
#define XL9555_BIT_PAUSE_BUTTON    (1U << 8)   /**< P10：暂停 */
#define XL9555_BIT_RESET_BUTTON    (1U << 10)  /**< P12：复位 */
/* PICKUP_FIXED_DESCENT_MM 已移至 production_types.h（拦截计算器估算下降时间也要用） */

/* Modbus 测距传感器 → Z 轴动态下降距离转换参数
 * 说明：侧链升降平台已移除，改为由主控通过 Modbus 测距传感器读取目标区域高度，
 *       再换算成 Z 轴实际下降距离。 */
/* 传感器安装高度偏移 = 传感器安装面比吸盘口高出的距离，属**机械尺寸**；
 * 吸盘口到被测面的真实距离 = 读数 − 本值。
 * 2026-09-30 现场改了传感器安装几何：由 52 → 42 → **40**（传感器相对吸盘共降 12mm）。
 * 🔴 2026-10-12 现场实测三轮修正（连续多压）：
 *    第 1 轮：多压 2mm ⇒ **35 → 37**（偏移 +N 即下降 −Nmm）；
 *    第 2 轮：再多压 2mm ⇒ **37 → 39**；
 *    第 3 轮：再多压 3mm ⇒ **39 → 42**。
 *    ⚠️ 历史遗留：代码里长期是 35、注释写 40（不一致）；现按实测到 **42**。
 * 🔴 2026-11-01 现场更换**加长吸盘**：吸盘口比原吸盘低 12mm，即传感器到吸盘口距离
 *    42 → **54**。激光测距传感器本身未动（读数含义不变），故本值 +12 即可让三种动作
 *    同时上抬 12mm —— 这是"机械尺寸变化"，不该在三个动作的尾量里各写一遍。
 * ⚠️ 本值是三种动作的共用基准，改它三者的下降距离同步平移（当前口径）：
 *    臂1：取料 读数−44+7 = 读数−37；取棉 读数−44+18 = 读数−26；放置 读数−44−40 = 读数−84。
 *    臂2：取料 读数−57+8 = 读数−49；取棉 读数−57+16 = 读数−41；放置 读数−57−40 = 读数−97。
 *    2026-11-24：臂2 安装偏移 54→57；抓取尾量臂1 2→6→8→10 / 臂2 2→4→6→9。
 *    2026-11-25：抓取尾量臂1 10→7→5→7 / 臂2 9→5→3→6。 */
/* ---- Z 测距几何量已按臂拆分（2026-11-21），逻辑改读 g_zcfg[]，下列宏仅留作对照 ----
 *   旧宏名                        拆分前值  含义 / 拆分后两臂现取值
 *   SENSOR_HEIGHT_OFFSET_MM       54.0f    传感器安装高度偏移（44 / 57）
 *   MODBUS_Z_DESCENT_OFFSET_MM   -50.0f    放置安全余量现为4cm（-40 / -40）
 *   MODBUS_Z_DESCENT_MIN_MM        2.0f    最小下降（2 / 2）
 *   PICKUP_SENSOR_MIN_MM           52U     抓取读数下限（52 / 52）
 *   PICKUP_SENSOR_MAX_MM          120U     抓取读数上限（**175 / 158**，11-22 14:59 臂2 152→158）
 *   PICKUP_DISTANCE_CLAMP_MAX_MM   98U     抓取读数钳位（**171 / 148**，11-21 16:45 改）
 *   STACK_HIGH_ALARM_MM          230.0f    料堆超高阈值（230 / 230）
 *   READ_FAR_LIMIT_MM             380U     放置/取棉读数上限（**490 / 475**，11-21 22:18 改；原 430/430）
 * ⚠️ 改上面这些名字**不会生效**（宏已停用），请改本文件下方的 g_zcfg[]。
 *    两臂独立取值；时间类参数（超时/稳定延时/重试间隔）仍为单一宏，未拆分。 */
#define MODBUS_Z_READ_TIMEOUT_MS        1000U   /**< Modbus读数超时时间(ms) */
#define MODBUS_SENSOR_STABLE_DELAY_MS   200U    /**< Modbus测距传感器稳定等待时间 (ms)：每次发起读取前需等待传感器稳定 */
#define PICKUP_MEASURE_DELAY_MS         100U    /**< 到拦截区后开始PICKUP测距前的等待时间(ms) */
#define PICKUP_MEASURE_RETRY_INTERVAL_MS 100U   /**< PICKUP测距失败后的重试间隔(ms) */
/* 抓取读数下限 52：臂1安装偏移44，臂2安装偏移57。
 *    当前读数 52 时，臂1 下降 52−44+7 = 15mm；臂2下降 52−57+8 = 3mm，
 *    两臂在窗口下限均不会触发 min_descent_mm（2mm）钳位。
 *    调整下限、偏移或尾量后，须重新核对窗口下限处的下降距离。
 * ⚠️ 2026-11-21：52/120 两个窗口值已移入 g_zcfg[]（pickup_win_min_mm / pickup_win_max_mm）。
 *    同日 16:45 窗口上限按臂改为 **臂1=175 / 臂2=152**（下限仍 52）；
 *    2026-11-22 14:59 臂2 上限 **152 → 158**。 */
/* 🔴 2026-10-01 现场要求：**PICKUP 的测距值不得高于 94mm，高于 94 一律按 94 计算**。
 *    🔴 2026-10-08 用户要求：上限 **94 → 98mm**（>98 一律按 98 算）。
 *    作用：给取料下压深度设一道硬上限 —— 最大下降 = 本臂钳位 − 安装偏移 + 抓取尾量
 *          （历史 98 钳位、54 偏移、+2 尾量口径下 = **46mm**）。
 *    位置：在**有效性判据之后**钳位 ⇒ 窗口本身不变，只是窗口内超过钳位的那段被压平。
 *          读数超出窗口上限仍判无效并重试（保留"传感器没读到物体"的保护）。
 * ⚠️ 2026-11-21：98 已移入 g_zcfg[]（pickup_clamp_max_mm），须 ≤ pickup_win_max_mm。
 *    同日 16:45 按臂改为 **臂1=171 / 臂2=148**；2026-11-26 偏移/尾量调整后最大下降
 *    **臂1 = 171−44+7 = 134mm、臂2 = 148−57+8 = 99mm**（拆分前 46mm）。
 *    窗口上限：臂1 175（余量 4mm）、臂2 **158**（2026-11-22 由 152 提到 158，余量变 10mm）。 */

/* ---- 料堆超高预警（2026-10-15 新增，仅提示、不影响运行）----
 * 口径：直接看"放料并复测"换算出来的下降距离（臂1 = 复测读数−84；臂2 = 复测读数−97）。
 *   2026-11-24 臂2 安装偏移 54→57，同一读数的换算值减少 3mm；阈值仍为 230mm。
 *   ⚠️ 2026-11-01 换加长吸盘（偏移 42→54）后，该换算值整体比此前小 12mm ⇒ 本阈值等于被变相降低了 12mm，
 *      报警会比改造前提前约 12mm 触发。若要维持原报警灵敏度，需把阈值同步下调到 218。
 *   料堆越堆越高 → 复测换算值越来越小（回落）：
 *     复测换算值 ≤ stack_alarm_mm → 该区域标记超高：红灯常亮 + 蜂鸣器长鸣
 *       （报警整体只显示 STACK_ALARM_DURATION_MS=60s，满 60s 后自动熄灭/静音）；
 *     复测换算值 > stack_alarm_mm（料被取走、复测值回升）→ 自动解除（下次触发重新计时）。
 * 只在"放料并复测"链路评估；不改变 sys_state、不调故障函数，机器照常工作。 */
#define STACK_ALARM_DURATION_MS         60000U   /**< 料堆超高报警显示时长(ms)：红灯+蜂鸣只显示 60s，之后自动熄灭/静音 */

/* ============================================================================
 * Z 测距按臂参数表（2026-11-21 新增）
 * ----------------------------------------------------------------------------
 * 为什么按臂：两臂的传感器支架高度、吸盘长度是两套独立机械，差 1mm 就会让
 *   「读数 − 偏移」整体偏 1mm —— 这是系统性偏差，改尾量、重测都消不掉，只能按臂给值。
 * 只拆几何量：时间类参数（超时/稳定延时/重试间隔）与机械无关，仍是单一宏。
 * 两臂初值完全相同；当前按各臂实测独立配置，调值须核对对应动作的换算结果。
 * ========================================================================= */
typedef struct {
    float    sensor_height_offset_mm;  /**< 默认56/56，工程维护可改：真实距离 = 读数 − 本值 */
    float    pickup_extra_mm;          /**< 默认+5/+4，工程维护可改：抓取压入尾量（臂1/臂2） */
    float    place_offset_mm;          /**< -40  放置安全余量（留 4cm，不压到底） */
    float    foam_extra_mm;            /**< 默认+18/+16，工程维护可改：取棉压入尾量（臂1/臂2） */
    float    min_descent_mm;           /**< 2    最小下降（防误触/读数异常撞机） */
    float    stack_alarm_mm;           /**< 230  料堆超高阈值（复测换算值 ≤ 本值即报警） */
    uint16_t pickup_win_min_mm;        /**< 52   抓取读数有效下限（两臂同） */
    uint16_t pickup_win_max_mm;        /**< 175/158  抓取读数有效上限（臂1/臂2，超出判无效重试）
                                        *   拆分前两臂同为 120；2026-11-21 16:45 按臂改（175/152）；
                                        *   2026-11-22 14:59 臂2 **152 → 158**。 */
    uint16_t pickup_clamp_max_mm;      /**< 171/148  抓取读数上限钳位（臂1/臂2，超过则按本值算）
                                        *   拆分前两臂同为 98（最大下降 46mm）；
                                        *   现最大下降 = 本臂钳位 − 安装偏移 + 抓取尾量 ⇒ 臂1 134mm / 臂2 99mm。
                                        *   ⚠️ 必须 ≤ pickup_win_max_mm。若配成大于窗口上限，钳位永不触发
                                        *      （进入的读数都已 ≤ win_max），最大下降会静默变深，**不会报错**；
                                        *      若配成小于 win_min，则所有读数被钳到同一值 → 抓取恒为同一深度
                                        *      （现象：抓不到料/压得过浅），这是最容易发现的一种配错。
                                        *   现余量：臂1 4mm（175−171）、臂2 **10mm（158−148）**。
                                        *   ⚠️ 2026-11-22 臂2 窗口由 152 提到 158，钳位仍 148 ⇒ 读数 (148,158]
                                        *      现在**判有效但按 148 算**（以前 (152,158] 直接判无效重试）。
                                        *      若希望继续"只放 4mm 余量"，需把臂2 钳位同步提到 154，请现场确认。 */
    uint16_t read_far_limit_mm;        /**< 放置/取棉读数有效上限（按臂：臂1 490 / 臂2 475；拆分前为硬编码 380U）
                                        *   2026-11-21 22:18 用户改值：430/430 → **490/475**。
                                        *   ⚠️ 放到 490/475 后，"空测到远处"的读数也会被当作有效料面：
                                        *      以下按上限读数保守估算（实际有效整数读数须 < 上限）：
                                        *      放置下降 = 上限−本臂安装偏移−40 → 臂1 406mm / 臂2 378mm；
                                        *      取棉下降 = 上限−本臂安装偏移+取棉尾量 → 臂1 464mm / 臂2 434mm。
                                        *      Z 软限位 0~550 ⇒ 保守放置起点须 ≤144mm（臂1）/172mm（臂2），
                                        *      保守取棉起点须 ≤86mm（臂1）/116mm（臂2），防止越过软限位。 */
} ZMeasureCfg_t;

/* 工程维护仅开放高度偏移、抓取尾量、取棉尾量；其余保护参数保持固件配置。
 * 修改仅在RAM生效，上电仍使用下列默认值。 */
static ZMeasureCfg_t g_zcfg[ARM_COUNT] = {
    /* 臂1：偏移56、抓取尾量+5、取棉尾量+18；窗口/钳位/远端上限不开放 */
    { 95.0f, 12.0f, -40.0f, 18.0f, 2.0f, 230.0f, 52U, 175U, 171U, 490U },
    /* 臂2：偏移56、抓取尾量+4、取棉尾量+16；窗口/钳位/远端上限不开放 */
    { 95.0f, 12.0f, -40.0f, 16.0f, 2.0f, 230.0f, 52U, 158U, 148U, 475U },
};

/**
  * @brief  取指定臂的 Z 测距参数（越界兜底回臂1，不返回 NULL）
  * @note   用函数而不是宏：避免 arm 表达式被求值两次（arm_idx++ 会出错），且带类型检查。
  * @note   工程维护写入入口校验开放参数；本函数仍只提供只读视图。保护参数必须保证
  *         `pickup_clamp_max_mm ≤ pickup_win_max_mm`，配反了不会报错、只会静默改深度，
  *         调值后请对照结构体注释自查一次。
  */
static const ZMeasureCfg_t *ZCfg_Get(uint8_t arm) {
    return &g_zcfg[(arm < ARM_COUNT) ? arm : 0U];
}

/* ---- 取珍珠棉（GETFOAM）专用参数（2026-10-01 现场要求）---- */
/** GETFOAM 回升：前 GETFOAM_RISE_SLOW_MM 用慢速抬起（让吸盘/珍珠棉从棉面柔和剥离），
  * 剩余行程再按正常按距分档收回。 */
#define GETFOAM_RISE_SLOW_MM            40.0f
/** GETFOAM 回升慢速段使用的转速：**与 Z 回零同速**（Z_UPPER_REF_CREEP_RPM = 100RPM ≈ 124.0mm/s）。
  * ⚠️ 不能用 Production_Motor_ArmZSpeedOverride（Z 非参考搜索态下会被按距分档覆盖，是死档），
  *    必须走 Production_Motor_ArmZSpeedEx / ClearZSpeedEx 这一对。 */
#define GETFOAM_RISE_SLOW_RPM           Z_UPPER_REF_CREEP_RPM
/** GETFOAM 回升慢速段到位后的停顿时长(ms)：慢速抬起 20mm 后停一下，
  * 让被吸力连带带起的相邻/下一块珍珠棉靠自重脱落，再继续收回剩余行程。
  * 2026-10-15 新增，解决"取棉时带着下一块一起运动"的问题。 */
#define GETFOAM_RISE_DWELL_MS           350U

/* ===================== PF12 转动控制（旋转控制，2026-09-30） =====================
 * 语义（由上位机 0x60 的 orientation_flag 驱动；2026-11-16 横竖板逻辑对调后定稿）：
 *   - 引脚**默认低电平 = 线圈断电 = 默认姿态**（fail-safe、不发热）；高电平 = 通电转 90°。
 *   - 🔴 2026-11-16 横竖板对调 + 5 区统一逻辑（终态）：
 *       · 横板(orientation_flag==0)：在"样品被取出、准备处理"那一刻（State_Idle 标记
 *         has_current_sample 之后）置高转 90°；抓取保持高；**抬起后（PICKUP step5）立即回低**；
 *         之后搬运/摆放/放料全程默认姿态，不再翻转。
 *       · 竖板(orientation_flag==1)：全程默认姿态、不转 PF12。
 *       · 泡沫棉区(6)横放：取棉前后都不转。
 *       · 异常路径（abort / 锁故障 / ESTOP）无条件 EnsureDefault() 回低。
 *     实现：选中判定由原 `(flag!=0)?1:0` 改为 `(flag==0)?1:0`（PICKUP 入口兜底同步取反），
 *     两张旋转表 g_rot_defer_zones / g_rot_cross_zones 区1~5 全 0 ⇒ 延后复位与摆区再转
 *     两类额外翻转均关闭，IsDeferredSample/IsCrossBoardRotateSample 恒返回 0。
 *   - ⚠️ 每次电平翻转后，**下一次 Z 轴运动**必须至少间隔 ROTATION_Z_SETTLE_MS，
 *     给转动机构留 settle 时间；XY / 通讯 / 皮带都不受影响。
 *   - 🔑 **PICKUP 处的 settle 是"确定性等满"的**：`EnterState(PICKUP)` 会调
 *     `RotationCtl_RearmSettle(sm->arm_id)` 把起算点重设到进 PICKUP 那一刻，所以**每次进 PICKUP
 *     都会实打实等满 ROTATION_Z_SETTLE_MS**，与机器负载无关。
 *     ⇒ 因此下压提前量 L 里**必须**保留 `+ ROTATION_Z_SETTLE_MS`（三处 pickup_lead_time_ms）。
 *   - 历史：2026-09-30 实现时 3000ms；2026-10-01 改 1000ms；2026-10-12 首次现场去等待 ⇒ 0ms；
 *     2026-10-13 极性翻转（默认低）；2026-11-16 横竖板对调 + 5 区统一逻辑。 */
/* 转动控制（四代机双臂）
 * 臂1：PF12（推挽输出，上电默认低=断电=默认姿态）
 * 臂2：PF11（同极性、同语义）
 */
#define ROTATION_CTRL_PortOf(arm)       (((arm) == 0U) ? PF12_OUTPUT_GPIO_Port : PF11_OUTPUT_GPIO_Port)
#define ROTATION_CTRL_PinOf(arm)        (((arm) == 0U) ? PF12_OUTPUT_Pin : PF11_OUTPUT_Pin)
#define ROTATION_Z_SETTLE_MS            0U      /**< PF12 变电平后 Z 轴的最小静默间隔 (ms)
                                                  *  🔴 2026-10-12 现场要求**去掉这 1s**（原 1000）：现为 **0 = 完全不等待**。
                                                  *  ⚠️ 代价：Z 可能在转动机构还没到位时就下压。若现场出现压到未转正的
                                                  *     板子 / 干涉碰撞，把本值改回 **1000U** 即可恢复。
                                                  *  本值同时被"下压提前量 L"引用（三处），改这里两处自动保持一致；
                                                  *  **不要只删 L 里那一项**——那会变成"实际等 1s、但提前量没算"，
                                                  *   正是注释里记的"抓取偏晚约 5cm"老毛病。 */
/* 旋转适用区（2026-11-12 按臂化，2026-11-16 区域规划重排）：取代原四个连续区间宏 ROTATION_*_ZONE_MIN/MAX。
 * 下标直接用本臂 zone_id(1~8)，[arm][0] 恒 0；总量仍 8（区7空洞、区8预留），故维度 [9] 不变。
 * 2026-11-16 横竖板对调 + 统一逻辑：横板 1~5 抓取前转 H、抬起即回 L，竖板全程 L，棉区横放 ⇒
 *   延后复位与横板转90°两类"额外翻转"全部关闭，两表区1~5 全 0；两函数因此恒返回 0，
 *   PLACE/COVER/GETFOAM 的额外转 H 分支均不触发。将来现场若恢复某区旋转，须连同
 *   IsDeferredSample/IsCrossBoardRotateSample 内部的板型过滤一起按新板型重配（清单 §11.7 决策②）。 */
static const uint8_t g_rot_defer_zones[ARM_COUNT][ZONE_TOTAL_COUNT + 1U] = {
    { 0U, 0U,0U,0U,0U,0U, 0U,0U,0U },   /* 臂1：区1~5 竖板延后复位全关 */
    { 0U, 0U,0U,0U,0U,0U, 0U,0U,0U },   /* 臂2：同 */
};
static const uint8_t g_rot_cross_zones[ARM_COUNT][ZONE_TOTAL_COUNT + 1U] = {
    { 0U, 0U,0U,0U,0U,0U, 0U,0U,0U },   /* 臂1：区1~5 横板摆区转90°全关 */
    { 0U, 0U,0U,0U,0U,0U, 0U,0U,0U },   /* 臂2：同 */
};

/* PF12 门控状态（整机单实例，无需塞进 sm） */
static uint8_t  g_rotctl_active[ARM_COUNT] = {0U};          /**< 该臂转动控制是否处于"竖板转动姿态"（默认姿态=低=断电） */
static uint8_t  g_rotctl_gate_armed[ARM_COUNT] = {0U};      /**< 该臂上次变电平后还没放行过 Z 运动，需拦 ROTATION_Z_SETTLE_MS */
static uint32_t g_rotctl_edge_tick_ms[ARM_COUNT] = {0U};    /**< 该臂最近一次转动控制电平翻转的时刻 */

/**
  * @brief  设置某臂转动控制姿态（只在电平真的变化时才算一次边沿）
  * @param  arm: 机械臂编号 0=臂1(PF12) 1=臂2(PF11)
  * @param  want_active: 1=竖板转动姿态，0=默认姿态
  * @note   【2026-10-13 极性翻转】原语义"1=拉低/0=恢复高"已改为姿态语义，物理电平整体反相：
  *         - 默认姿态（横板/待机）= 引脚**低** = 线圈**断电**（不发热，fail-safe）
  *         - 竖板转动姿态 = 引脚**高** = 线圈**通电**（仅取料那一段短暂得电）
  *         因此：want_active=1 → 写 SET(高)；want_active=0 → 写 RESET(低)。
  *         业务调用点（IDLE/EnterState/GETFOAM 传 1，EnsureDefault 传 0）全部不变，
  *         只有这里写引脚的方向反相，配合硬件驱动极性也反相 ⇒ 横竖板逻辑完全不变。
  * @note   电平没变时直接返回：既不重复写引脚，也不刷新 settle 计时。
  *         这点很关键——调用点（如 PICKUP step0）可能因轴忙被反复执行，
  *         若每次都重新计时，settle 会被无限推迟。
  */
static void RotationCtl_SetLevel(uint8_t arm, uint8_t want_active) {
    uint8_t active = (want_active != 0U) ? 1U : 0U;

    arm = (arm < (uint8_t)ARM_COUNT) ? arm : 0U;

    if (active == g_rotctl_active[arm]) {
        return;
    }

    g_rotctl_active[arm] = active;
    /* 翻转后：active=1(竖板姿态) → 高电平(SET)；active=0(默认姿态) → 低电平(RESET) */
    HAL_GPIO_WritePin(ROTATION_CTRL_PortOf(arm), ROTATION_CTRL_PinOf(arm),
                      (active != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    g_rotctl_edge_tick_ms[arm] = osKernelGetTickCount();
    g_rotctl_gate_armed[arm]   = 1U;
}

/**
  * @brief  询问"现在允许发起 Z 轴运动吗"（PF12 settle 门控）
  * @retval 1=允许（并消费掉本次闸门），0=还没满 settle，调用方应留在本步下一轮再试
  * @note   非阻塞：返回 0 只是本轮不发起运动，XY / 通讯 / 皮带照常推进。
  */
static uint8_t RotationCtl_ZMotionAllowed(uint8_t arm) {
    arm = (arm < (uint8_t)ARM_COUNT) ? arm : 0U;

    if (g_rotctl_gate_armed[arm] == 0U) {
        return 1U;  /* 没有待放行的闸门 */
    }

    if ((osKernelGetTickCount() - g_rotctl_edge_tick_ms[arm]) < ROTATION_Z_SETTLE_MS) {
        return 0U;  /* 还没满 settle（当前 ROTATION_Z_SETTLE_MS=0，此分支恒不成立） */
    }

    g_rotctl_gate_armed[arm] = 0U;  /* 本次闸门已放行，消费掉（只拦"下一次"Z 运动） */
    return 1U;
}

/**
  * @brief  转动控制兜底：确保 PF12 回到默认姿态（低电平、线圈断电）
  * @note   用于 PICKUP 正常收尾与 abort / fault / ESTOP 等异常退出，
  *         避免转动机构长期停在竖板姿态（通电发热）。本来就是默认时是空操作（不产生边沿）。
  */
static void RotationCtl_EnsureDefault(uint8_t arm) {
    RotationCtl_SetLevel(arm, 0U);
}

/**
  * @brief  强制重新起算 settle 计时（**不改变引脚电平**，因此不产生新边沿）
  * @note   用途：转动已提前到"样品被取出"时发生，但 PICKUP 处仍需要**确定性地**
  *         等满一个 settle（ROTATION_Z_SETTLE_MS）—— 因为下压提前量 L 是静态常量，
  *         只有"每次进 PICKUP 都等满同样的时长"才能让 L 与真实时序严格对齐。
  *         ⚠️ 若不做这一步，settle 是否已耗尽会取决于样品出队时刻（机器负载），
  *            L 就会时而偏高、时而偏低（实测表现为"抓取偏晚约 5cm"）。
  */
static void RotationCtl_RearmSettle(uint8_t arm) {
    arm = (arm < (uint8_t)ARM_COUNT) ? arm : 0U;
    g_rotctl_edge_tick_ms[arm] = osKernelGetTickCount();
    g_rotctl_gate_armed[arm]   = 1U;
}

/**
  * @brief  判断当前样品是否属于"PF12 延后复位"的一类
 * @retval 1=是（旧口径：竖板 且 摆放编号 4~6），0=否
 * @note   历史：2026-10-01 现场要求竖板 4/5/6 "延后复位"（取起后保持姿态到 PLACE step7，
 *         盖棉时 GETFOAM step8 再置高）。
 *         🔴 2026-11-16 横竖板对调 + 5 区统一逻辑：g_rot_defer_zones 区1~5 已全 0 ⇒ 本函数恒返回 0，
 *         PICKUP step5 抬起即回默认、GETFOAM step8 不再额外转 H。函数体与板型过滤（flag==0→0）暂不改动
 *         （清单 §11.7 决策②），将来现场若恢复某区"延后复位"，须连同表值与板型过滤一起按新板型重配。
 */
static uint8_t RotationCtl_IsDeferredSample(const SortingStateMachine_t* sm) {
    if (sm == NULL || sm->has_current_sample == 0U) {
        return 0U;
    }
    if (sm->current_sample.orientation_flag == 0U) {
        return 0U;
    }
    uint8_t zid = sm->current_sample.zone_id;
    uint8_t arm = (sm->arm_id < ARM_COUNT) ? sm->arm_id : 0U;
    if (zid == 0U || zid > ZONE_TOTAL_COUNT) {
        return 0U;
    }
    return g_rot_defer_zones[arm][zid];
}

/**
 * @brief  判断当前样品是否属于"旧口径：区域 4/5/6 横板需到摆区转 90° 放料"的一类
 * @retval 1=是（旧口径：横板 且 摆放编号 4~6），0=否
 * @note   历史：2026-10-13 现场新增横板"到摆放区域再转 90°"、2026-10-15 扩到 zone6、盖棉前再翻一次。
 *         🔴 2026-11-16 横竖板对调 + 5 区统一逻辑：g_rot_cross_zones 区1~5 已全 0 ⇒ 本函数恒返回 0，
 *         PLACE step0 与 COVER step1/step3 均不再额外转 H（横板只在选出时转、抬起即回 L）。
 *         函数体与板型过滤（flag!=0→0）暂不改动（清单 §11.7 决策②），将来现场若恢复某区转向，
 *         须连同表值与板型过滤一起按新板型重配。 */
static uint8_t RotationCtl_IsCrossBoardRotateSample(const SortingStateMachine_t* sm) {
    if (sm == NULL || sm->has_current_sample == 0U) {
        return 0U;
    }
    if (sm->current_sample.orientation_flag != 0U) {
        return 0U;  /* 只针对横板；竖板走 IsDeferredSample 那套 */
    }
    uint8_t zid = sm->current_sample.zone_id;
    uint8_t arm = (sm->arm_id < ARM_COUNT) ? sm->arm_id : 0U;
    if (zid == 0U || zid > ZONE_TOTAL_COUNT) {
        return 0U;
    }
    return g_rot_cross_zones[arm][zid];
}

/* 状态超时时间定义（ms） */
#define TIMEOUT_IDLE_MS         60000   /**< IDLE状态超时 (60秒) */
#define TIMEOUT_PREMEASURE_MS   10000   /**< 摆放点预测距移动阶段超时 (10秒)，测距重试阶段不超时 */
#define TIMEOUT_TRACK_MS        10000   /**< TRACK状态超时 (10秒) */
#define TIMEOUT_PICKUP_MS       5000    /**< PICKUP状态超时 (5秒) */
#define TIMEOUT_MOVE_MS         10000   /**< MOVE状态超时 (10秒) */
#define TIMEOUT_PLACE_MS        5000    /**< PLACE状态超时 (5秒) */
#define TIMEOUT_GETFOAM_MS      10000   /**< GETFOAM状态超时 (10秒) */
#define TIMEOUT_COVER_MS        10000   /**< COVER状态超时 (10秒) */
#define TRACK_REPLAN_MIN_INTERVAL_MS   50U    /**< TRACK重规划最小间隔，防止连续改速时一轮循环内反复重算 */
#define TRACK_REPLAN_SPEED_DELTA_MM_S  2.0f   /**< 触发TRACK重规划的绝对速度变化阈值 (mm/s) */
#define TRACK_REPLAN_SPEED_DELTA_RATIO 0.05f  /**< 触发TRACK重规划的相对速度变化阈值（相对旧速度比例） */
#define TRACK_REPLAN_TARGET_DELTA_MM   20.0f  /**< 新旧拦截点偏移小于该值时不改目标，避免为小抖动频繁修正 */
#define TRACK_REPLAN_GUARD_MS          150U   /**< 距离下压窗口过近时的保护裕量，避免来不及改目标又强行重规划 */
#define XY_REF_IDLE_ARM_MS             500U     /**< 空闲持续达到该时间后，才允许发起自动维护校准 */
#define FULL_AXIS_HOME_IDLE_TIMEOUT_MS 180000U  /**< RUNNING状态无物料空闲达到180秒后执行全轴回零 */
#define Z_ONLY_HOME_SAMPLE_INTERVAL    10U      /**< 每完成10个样品执行一次Z轴单轴回零 */
#define XY_REF_PROCESSED_THRESHOLD     200U     /**< 距上次成功校准后累计处理样品数达到该值，允许触发维护校准 */
#define XY_REF_MAX_INTERVAL_MS         600000U  /**< 距上次成功校准的最长允许间隔；超时后空闲时优先补校 */
#define X_REF_WINDOW_START_MM          10.0f    /**< X轴正式/维护校准接近段的窗口前沿坐标绝对值 */
#define Y_REF_WINDOW_START_MM          10.0f    /**< Y轴正式/维护校准接近段的窗口前沿坐标绝对值 */
#define X_REF_EXTEND_BUDGET_MM         10.0f    /**< X轴已到软件预期零点仍未命中后的最大有限补找预算 */
#define Y_REF_EXTEND_BUDGET_MM         10.0f    /**< Y轴已到软件预期零点仍未命中后的最大有限补找预算 */
#define XY_REF_NEAR_ZERO_TOLERANCE_MM  2.0f     /**< 允许直接短路认定“当前已在XY零点”的位置容差 */
/* XY_REF_DEBOUNCE_MS 已移至 sorting_state_machine.h */
#define XY_REF_SOFT_HOME_SETTLE_MS     200U     /**< XY软件回零到位后的静稳确认窗口：
                                                     不是“死等200ms后只读一次”，
                                                     而是到位后最多观察200ms；
                                                     期间一旦光电稳定有效就直接认零，
                                                     只有整窗都没命中才进入现有找补链 */
#define X_REF_SEARCH_RPM               15U      /**< X轴低速认点/补找阶段的搜索RPM，半速档：30→15 */
#define Y_REF_SEARCH_RPM               30U      /**< Y轴低速认点/补找阶段的搜索RPM，半速档：60→30 */
#define XY_SOFT_HOME_SPEED_X_RPM       93U      /**< XY软回零主运动段X轴速度，半速档：187→93 */
#define XY_SOFT_HOME_SPEED_Y_RPM       190U     /**< XY软回零主运动段Y轴速度，半速档：381→190 */
#define XY_REF_ABORT_REASON_NONE       0U       /**< 本轮XY校准未记录中止原因 */
#define XY_REF_ABORT_REASON_SAMPLE     1U       /**< 自动维护校准被新样品到来打断 */
#define XY_REF_ABORT_REASON_ESTOP      2U       /**< 自动维护校准被ESTOP打断 */
#define Z_HOME_NEAR_ZERO_TOLERANCE_MM  2.0f     /**< 状态机侧判断“当前已在Z零点附近”的容差 */
#define MANUAL_VERTICAL_ADJUST_TIMEOUT_MS 15000U /**< 手动0x14垂直调整整轮超时护栏（准备/运动/参考回零共用） */
#define MANUAL_AXIS_ADJUST_TIMEOUT_MS     10000U /**< 手动0x15/0x16单轴位移整轮超时护栏 */

/* 调试观察开关：验证视觉帧 zone_id 等字段时保持启用，
 * 验证完把下一行注释掉重新编译，整块代码随预处理消失，零残留 */
#define DEBUG_ZONE_WATCH
#ifdef DEBUG_ZONE_WATCH
typedef struct {
    uint8_t zone_id;      /**< 区域ID */
    float   camera_x;     /**< 视觉X坐标 (mm) */
    uint8_t orientation_flag; /**< 0=横板 / 1=竖板（2026-09-30 新增，Watch 里确认上位机是否真的在送） */
} DbgZoneRecord_t;

static DbgZoneRecord_t g_dbg_zone_record[ARM_COUNT][2]; /**< [arm][0]=上上一帧, [arm][1]=上一帧，按臂隔离 */
static uint32_t        g_dbg_zone_frame_count[ARM_COUNT]; /**< 各臂累计收到的视觉帧数（不涨=帧没到达） */
#endif
#define RIVAL_HOMING_COMPLETE_DELAY_MS    400U   /**< Z回零完成后延迟发送0x78，给区域升降触发留出机械收敛裕量 */
#define RIVAL_RESUME_READY_TIMEOUT_MS   50000U   /**< START 已进入升降等待链后，READY_TO_RUN 最大等待时间 */

/* Private function prototypes -----------------------------------------------*/
#if INTER_ARM_ADMIT_ENABLE
/* P4 同轮意图快照：定义在文件后部的准入模块内，SortingStateMachine_Run() 需前置声明 */
static void CaptureArmIntents(void);
#endif
static void State_Idle(SortingStateMachine_t* sm);
static void State_Premeasure(SortingStateMachine_t* sm);
static void State_Track(SortingStateMachine_t* sm);
static void State_Pickup(SortingStateMachine_t* sm);
static void State_Move(SortingStateMachine_t* sm);
static void State_Place(SortingStateMachine_t* sm);
static void State_GetFoam(SortingStateMachine_t* sm);
static void State_Cover(SortingStateMachine_t* sm);
static float CalculatePlaceZDescent(uint8_t arm, uint16_t sensor_distance_mm);
static uint8_t IsSampleZoneHeightValid(uint8_t zone_id);
static float GetSampleZoneHeight(const SortingStateMachine_t* sm, uint8_t zone_id);
static void UpdateSampleZoneHeight(SortingStateMachine_t* sm, uint8_t zone_id, float height_mm);
static void ContinueAfterPlace(SortingStateMachine_t* sm);
static uint8_t StartZoneHeightRead(SortingStateMachine_t* sm);

static void EnterState(SortingStateMachine_t* sm, WorkState_t new_state);
static void ResetWorkSteps(SortingStateMachine_t* sm);
static void ShiftPauseTimers(SortingStateMachine_t* sm, uint32_t pause_ticks);
static uint8_t CompletePauseResume(SortingStateMachine_t* sm);
static void StartNewMaterialBuzzer(SortingStateMachine_t* sm);
static void StartAlarmSoundLight(SortingStateMachine_t* sm);
#if !DUAL_ARM_FIX_ENABLE
static void ProcessNewMaterialBuzzer(SortingStateMachine_t* sm, uint32_t now_tick);
static void TriLed_Apply(SortingStateMachine_t* sm, uint32_t now_tick);
#endif
#if DUAL_ARM_FIX_ENABLE
static void TriLed_ApplyGlobal(uint32_t now_tick);
static void Buzzer_ApplyGlobal(uint32_t now_tick);
#endif
static uint8_t RemoveCurrentSampleFromQueue(SortingStateMachine_t* sm, uint8_t* zone_id);
static void ClearCurrentSampleContext(SortingStateMachine_t* sm);
static void ClearPauseContext(SortingStateMachine_t* sm);
static uint8_t ShouldSkipFoamFlowOnZoneFull(const SortingStateMachine_t* sm);
static uint8_t ShouldSkipFoamFlowForCurrentSample(const SortingStateMachine_t* sm);
static void CompleteCurrentSampleAndHandlePause(SortingStateMachine_t* sm);
static void AbortCurrentSample(SortingStateMachine_t* sm, ErrorCode_t error, uint8_t complete_reason);
static void CompleteCurrentPickupCancel(SortingStateMachine_t* sm);
#if DUAL_ARM_FIX_ENABLE
static uint8_t FindLatestIndexByZone(SortingStateMachine_t* sm, uint8_t zone_id);
static uint8_t ShouldDeferPickupCancel(const SortingStateMachine_t* sm);
static uint8_t CancelCurrentPickup(SortingStateMachine_t* sm, uint8_t zone_id);
#endif
static void EnterLatchedFault(SortingStateMachine_t* sm, ErrorCode_t error);
static void ClearFaultDetailSnapshot(SortingStateMachine_t* sm);
static void CaptureFaultDetailSnapshot(SortingStateMachine_t* sm, ErrorCode_t error);
static void BuildFaultDetail(const SortingStateMachine_t* sm,
                             ErrorCode_t error,
                             uint8_t* detail_domain,
                             uint8_t* detail_code,
                             uint8_t* detail_axis);
static void ClearResetRetryConfirmFlag(SortingStateMachine_t* sm);
static void ClearRivalResumeGate(SortingStateMachine_t* sm);
static uint8_t IsRivalResumeBusyTransition(const SortingStateMachine_t* sm);
static void NotifyHostLiftingStatus(SortingStateMachine_t* sm);
static void AbortRivalDeferredStateOnLower(SortingStateMachine_t* sm);
static void CheckRivalResumeReadyTimeout(SortingStateMachine_t* sm);
static uint8_t ShouldSuppressRepeatedFaultReport(SystemState_t previous_sys_state,
                                                 ErrorCode_t previous_error,
                                                 uint8_t previous_domain,
                                                 uint8_t previous_code,
                                                 uint8_t previous_axis,
                                                 ErrorCode_t error,
                                                 uint8_t detail_domain,
                                                 uint8_t detail_code,
                                                 uint8_t detail_axis);
static uint8_t StartXYCornerHoming(SortingStateMachine_t* sm);
static void SetXYCornerHomingMotionProfile(MotorAxis_t x_axis, MotorAxis_t y_axis);
static void SetXYCornerSecondStageMotionProfile(MotorAxis_t x_axis, MotorAxis_t y_axis);
static uint8_t StartZOnlyHoming(SortingStateMachine_t* sm);
static void FinishZOnlyHoming(SortingStateMachine_t* sm);
static uint8_t StartXYSafetyHoming(SortingStateMachine_t* sm);
static void FinishXYSafetyHoming(SortingStateMachine_t* sm);
static uint8_t TryStartXYMoveWithSafety(SortingStateMachine_t* sm,
                                        float dx,
                                        float dy);
static void VacuumOn(uint8_t arm);
static void VacuumOff(uint8_t arm);
static void ReleaseVacuumNearZTarget(SortingStateMachine_t* sm);
static void SendZoneCompensationCommand(uint8_t zone_id, uint16_t distance_mm);
static uint8_t IsManualAdjustSceneClear(const SortingStateMachine_t* sm);
static void ForceManualAdjustSafeState(SortingStateMachine_t* sm);
static uint8_t CheckStateTimeout(SortingStateMachine_t* sm);

/* One whole-machine reset. Only the state-machine task advances its phases. */
typedef enum {
    RESET_ALL_IDLE = 0, RESET_ALL_PREPARING, RESET_ALL_RAISE_Z,
    RESET_ALL_HOME_XY1, RESET_ALL_HOME_XY2, RESET_ALL_FINISH
} ResetAllPhase_t;
typedef struct {
    volatile ResetAllPhase_t phase;
    volatile uint8_t requested;
    volatile uint8_t cancelled;
    volatile uint8_t automatic; /* 0=explicit RESET, 1=whole-machine idle homing */
    volatile uint32_t epoch;
    uint8_t z_ready_mask;
    uint8_t xy_ready_mask;
    uint32_t phase_start_tick;
} ResetAllContext_t;
static ResetAllContext_t s_reset_all;
#define RESET_ALL_ARMS_MASK ((uint8_t)((1U << ARM_COUNT) - 1U))
#define RESET_ALL_Z_TIMEOUT_MS 60000U
static uint8_t ResetAllIsActive(void);
static uint8_t ResetAllStillValid(uint32_t epoch);
static uint8_t ResetAllSetPhase(ResetAllPhase_t phase, uint32_t epoch, uint32_t tick);
static void CancelResetAll(void);
static void StartXYAfterZReady(SortingStateMachine_t* sm, uint32_t epoch);
static void HomingMoveDiag(SortingStateMachine_t* sm, uint8_t stage,
                           MotorAxis_t axis, uint16_t rpm, Motor_Status_t status);
static void ClearFullHomeIdleTracking(SortingStateMachine_t* sm);
static uint8_t FullHomeIdleSceneIsClear(const SortingStateMachine_t* sm);
static uint8_t TryRequestIdleFullHoming(uint32_t now_tick);

static void ClearFullHomeIdleTracking(SortingStateMachine_t* sm) {
    if (sm == NULL) return;
    sm->full_home_idle_start_tick = 0U;
    sm->auto_idle_home_done_for_empty_period = 0U;
    sm->auto_idle_home_resume_running = 0U;
}

static void FinishFormalHoming(SortingStateMachine_t* sm);
static AckResultCode_t RequestVerticalAdjust(SortingStateMachine_t* sm, float protocol_delta_mm);
static AckResultCode_t RequestAxisAdjust(SortingStateMachine_t* sm, MotorAxis_t axis, float delta_mm);
static AckResultCode_t RequestZoneLiftAdjust(SortingStateMachine_t* sm,
                                             uint8_t zone_id,
                                             uint8_t direction,
                                             float distance_mm);
static void ProcessVerticalAdjust(SortingStateMachine_t* sm);
static void ProcessAxisAdjust(SortingStateMachine_t* sm);
static uint8_t HasCapturedPayload(const SortingStateMachine_t* sm);
static uint8_t ZEstopShouldSkipMotorResume(const SortingStateMachine_t* sm);
static uint8_t PickupCanRetrackAfterEstop(const SortingStateMachine_t* sm);
static uint8_t PremeasureCanRetrackAfterEstop(const SortingStateMachine_t* sm);
static uint8_t TrackMoveInFlightCanRetrackAfterEstop(const SortingStateMachine_t* sm);
static uint8_t TrackWindowCanRetrackAfterEstop(const SortingStateMachine_t* sm);
static uint8_t ShouldPreserveZoneFullPauseContextOnEstop(const SortingStateMachine_t* sm);
static uint8_t PlaceDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm);
static uint8_t GetFoamDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm);
static uint8_t CoverDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm);
static uint8_t RequeueCurrentSampleForRetrack(SortingStateMachine_t* sm, uint32_t now_tick);
static uint8_t ProcessEstopResumeSafeRaise(SortingStateMachine_t* sm);
static void AdvanceTrackedSamples(SortingStateMachine_t* sm, uint32_t now_tick);
static void ApplyPendingConveyorSpeedUpdate(SortingStateMachine_t* sm, uint32_t now_tick);
static void UpdateTrackTimeout(SortingStateMachine_t* sm, uint32_t eta_ms);
static uint8_t TryReplanTrack(SortingStateMachine_t* sm,
                              float current_x,
                              float current_y,
                              uint32_t now_tick);
static uint8_t XYRefInputIsActive(MotorAxis_t axis);
static uint8_t XYRefInputIsStable(MotorAxis_t axis);
static uint16_t XYRefSearchRpm(MotorAxis_t axis);
static uint16_t XYRefDefaultRpm(MotorAxis_t axis);
static void XYRefRestoreDefaultSpeeds(uint8_t arm);
static float XYRefExtendBudgetMm(MotorAxis_t axis);
static uint32_t* XYRefSoftHomeSettleTickPtr(SortingStateMachine_t* sm, MotorAxis_t axis);
static uint8_t XYRefStartFormalHomeAxis(SortingStateMachine_t* sm, MotorAxis_t axis);
static uint8_t XYRefAdvanceFormalHomeAxis(SortingStateMachine_t* sm, MotorAxis_t axis);
static uint8_t XYRefFormalHomeCompleted(const SortingStateMachine_t* sm);
static void XYRefNoteProcessedSample(SortingStateMachine_t* sm);
static void XYRefFinalizeSuccess(SortingStateMachine_t* sm, TickType_t now_tick);
static uint8_t XYRefShouldStartAutoMaint(const SortingStateMachine_t* sm, TickType_t now_tick);
static uint8_t XYRefStartAutoMaint(SortingStateMachine_t* sm);
static void XYRefAbortAutoMaint(SortingStateMachine_t* sm, uint8_t abort_reason);

typedef enum {
    ZONE_HEIGHT_READ_WAIT = 0,
    ZONE_HEIGHT_READ_SUCCESS,
    ZONE_HEIGHT_READ_RETRY
} ZoneHeightReadResult_t;

static ZoneHeightReadResult_t PollZoneHeightRead(SortingStateMachine_t* sm);

/** @brief TRACK步骤：计算拦截点并启动XY移动 */
#define TRACK_STEP_PLAN_AND_MOVE  0U
/** @brief TRACK步骤：XY到位后等待样品进入下压窗口 */
#define TRACK_STEP_WAIT_SAMPLE    1U

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化分拣系统全局单例子模块（上电只调用一次）
  * @note   区域表 / 拦截计算器 / 六轴电机底层都是全工程单例，且
  *         Production_Motor_Init() 会重置 motor_done_flags 与全部 xy_ref_ctx，
  *         重复调用会抹掉另一臂正在进行的回零上下文。因此必须在创建任一
  *         状态机实例之前统一调用一次；单臂热重置不得再走这里。
  */
void SortingStateMachine_GlobalInit(void) {
    ZoneManager_Init();  /* 固定区域表初始化（一个ID一个区域，替代动态规划） */
    Intercept_Init();
    Production_Motor_Init();
}

/**
  * @brief  初始化分拣状态机
  */
void SortingStateMachine_Init(SortingStateMachine_t* sm,
                              UART_HandleTypeDef* huart,
                              uint8_t arm_id) {
    uint8_t zone_index;

    if (sm == NULL) {
        return;
    }

    /* 清零结构体 */
    memset(sm, 0, sizeof(SortingStateMachine_t));

    /* 臂号必须在 memset 之后、任何按臂初始化之前落定：
     * 下面的 VacuumOff() 以及后续所有按臂寻址都依赖它。 */
    sm->arm_id = (arm_id < (uint8_t)ARM_COUNT) ? arm_id : 0U;
    /* 设备地址同样按臂派生：臂1=0x01、臂2=0x02，用于让上位机区分两臂的上报。 */
    sm->dev_addr = (uint8_t)(DEVICE_ADDRESS + sm->arm_id);

    /* 只初始化本实例私有子模块；三个全局单例已由 GlobalInit() 上电统一初始化，
     * 此处不可重复调用，否则会重置另一臂的电机回零上下文。 */
    SampleQueue_Init(&sm->sample_queue);
    VacuumOff(sm->arm_id);

    /* 设置串口句柄 */
    sm->huart = huart;

    for (zone_index = 0U; zone_index < ZONE_SAMPLE_COUNT; ++zone_index) {
        sm->zone_height_mm[zone_index] = DEFAULT_ZONE_HEIGHT_MM;
        sm->zone_height_valid[zone_index] = 0U;
        sm->zone_foam_required[zone_index] = 0U;  /* 上电默认不取棉；上位机可通过 0x61 按区域开启 */
    }

    /* 初始化状态 */
    sm->sys_state = SYS_STATE_STANDBY;
    sm->work_state = WORK_STATE_IDLE;
    sm->state_enter_time = osKernelGetTickCount();

    /* 初始化标志 */
    sm->pause_pending = 0;
    sm->pause_enter_tick = 0U;
    sm->new_material_buzzer_off_tick = 0U;
    sm->pause_context_reason = PAUSE_CONTEXT_NONE;
    sm->pause_context_zone_id = 0U;
    sm->estop_deferred_pause_pending = 0;
    sm->reset_pending = 0;
    sm->reset_retry_requires_manual_confirm = 0;
    sm->pause_context_sample_timestamp = 0U;
    sm->pause_context_sample_sequence = 0U;
    sm->sensor_triggered_motor_id = 0;
    sm->homing_complete_delay_start_tick = 0U;
    sm->z_only_homing_active = 0U;
    sm->xy_safety_home_active = 0U;
    sm->xy_safety_home_start_tick = 0U;
    Production_Motor_ClearXYSafetyHomeRequest();
    sm->xy_safety_resume_sys_state = SYS_STATE_RUNNING;
    sm->xy_safety_resume_work_state = WORK_STATE_IDLE;
    sm->completed_samples_since_z_home = 0U;
    sm->rival_resume_gate_pending = 0U;
    sm->rival_resume_ready_received = 0U;
    sm->rival_resume_start_accepted = 0U;
    sm->rival_resume_gate_motor_id = 0U;
    sm->rival_resume_expected_motor_id = 0U;
    sm->rival_resume_wait_start_tick = 0U;
    sm->vertical_adjust_pending = 0;
    sm->vertical_adjust_step = 0;
    sm->vertical_adjust_motor_delta_mm = 0.0f;
    sm->vertical_adjust_start_tick = 0U;
    sm->axis_adjust_pending = 0;
    sm->axis_adjust_step = 0;
    sm->axis_adjust_axis = MOTOR_AXIS_X1;
    sm->axis_adjust_delta_mm = 0.0f;
    sm->axis_adjust_start_tick = 0U;
    sm->xy_ref_active = 0;
    sm->xy_ref_mode = XY_REF_MODE_NONE;
    sm->xy_ref_x_state = XY_REF_AXIS_IDLE;
    sm->xy_ref_y_state = XY_REF_AXIS_IDLE;
    sm->xy_ref_x_need_recalib = 0;
    sm->xy_ref_y_need_recalib = 0;
    sm->xy_ref_x_refine_from_positive = 1U;
    sm->xy_ref_y_refine_from_positive = 1U;
    sm->xy_ref_x_soft_home_settle_start_tick = 0U;
    sm->xy_ref_y_soft_home_settle_start_tick = 0U;
    sm->xy_ref_last_success_tick = 0;
    sm->xy_ref_processed_count_since_last_success = 0;
    sm->xy_ref_idle_armed_tick = 0;
    sm->full_home_idle_start_tick = 0U;
    sm->auto_idle_home_resume_running = 0U;
    sm->z_only_homing_active = 0U;
    sm->auto_idle_home_done_for_empty_period = 0U;
    sm->completed_samples_since_z_home = 0U;
    sm->xy_ref_pending_abort_reason = 0;
    sm->xy_ref_last_diag_reason = XY_REF_DIAG_NONE;
    sm->xy_ref_last_diag_axis = MOTOR_AXIS_MAX;
    sm->xy_ref_last_diag_tick = 0U;
    sm->formal_homing_restart_required = 0;
    sm->reset_safe_raise_pending = 0;
    sm->reset_safe_raise_step = 0;
    sm->estop_resume_safe_raise_pending = 0;
    sm->estop_resume_safe_raise_step = 0;
    sm->estop_restart_place_pending = 0;
    sm->estop_restart_getfoam_pending = 0;
    sm->estop_restart_cover_pending = 0;
    sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
    sm->z_ref_last_fault_tick = 0U;
    sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_NONE;
    sm->fault_detail_code = 0U;
    sm->fault_detail_axis = 0xFFU;
    sm->pending_conveyor_speed_mm_s = 0.0f;
    sm->conveyor_speed_update_pending = 0;
    sm->track_replan_pending = 0;
    sm->track_last_plan_tick_ms = 0;

    /* 初始化测距回零相关变量 */
    sm->homing_sensor_read_step = 0U;
    sm->homing_calculated_distance = 0.0f;
    sm->homing_sensor_start_tick = 0U;

#if AUTO_HOMING_ON_BOOT
    /* 启动后统一先走一次回零流程，再进入待机 */
    sm->sys_state = SYS_STATE_HOMING;
#else
    /* 裸板调试：跳过自动回零，上电直接进待机（坐标为软件记账值，未经机械原点校准） */
    sm->sys_state = SYS_STATE_STANDBY;
#endif
}

/**
  * @brief  挂起“当前样品完成后跳过珍珠棉流程”的暂停上下文
  * @note   这里只给“当前正在处理的样品、且所在样品区刚好就是触发满框的 zone”
  *         发许可证，避免别的区域乱报/抖动把上下文串脏。
  */
void SortingStateMachine_ArmZoneFullPauseContext(SortingStateMachine_t* sm, uint8_t zone_id) {
    if (sm == NULL) {
        return;
    }

    if (!sm->has_current_sample ||
        sm->current_sample.zone_id != zone_id ||
        (sm->work_state != WORK_STATE_PLACE &&
         sm->work_state != WORK_STATE_GETFOAM)) {
        return;
    }

    sm->pause_context_reason = PAUSE_CONTEXT_ZONE_FULL_SKIP_FOAM;
    sm->pause_context_zone_id = zone_id;
    sm->pause_context_sample_timestamp = sm->current_sample_timestamp;
    sm->pause_context_sample_sequence = sm->current_sample_sequence;
}

static void ClearRivalResumeGate(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->rival_resume_gate_pending = 0U;
    sm->rival_resume_ready_received = 0U;
    sm->rival_resume_start_accepted = 0U;
    sm->rival_resume_gate_motor_id = 0U;
    sm->rival_resume_expected_motor_id = 0U;
    sm->rival_resume_wait_start_tick = 0U;
}

static uint8_t IsRivalResumeBusyTransition(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 0U;
    }

    return (sm->rival_resume_gate_pending != 0U &&
            sm->rival_resume_start_accepted != 0U &&
            sm->rival_resume_ready_received == 0U &&
            sm->sys_state == SYS_STATE_PAUSE) ? 1U : 0U;
}

static void NotifyHostLiftingStatus(SortingStateMachine_t* sm) {
    if (sm == NULL || sm->huart == NULL) {
        return;
    }

    Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
}

static void AbortRivalDeferredStateOnLower(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    if (sm->rival_resume_gate_pending == 0U || sm->rival_resume_start_accepted != 0U) {
        return;
    }

#if ENABLE_RIVAL_LINK
    (void)RivalProtocol_SendAbortDeferred(RIVAL_LINK_UART);
#endif
}

static void CheckRivalResumeReadyTimeout(SortingStateMachine_t* sm) {
    uint32_t elapsed;

    if (sm == NULL) {
        return;
    }

    if (sm->sys_state != SYS_STATE_PAUSE ||
        sm->rival_resume_gate_pending == 0U ||
        sm->rival_resume_start_accepted == 0U ||
        sm->rival_resume_ready_received != 0U ||
        sm->rival_resume_wait_start_tick == 0U) {
        return;
    }

    elapsed = osKernelGetTickCount() - sm->rival_resume_wait_start_tick;
    if (elapsed < RIVAL_RESUME_READY_TIMEOUT_MS) {
        return;
    }

#if ENABLE_RIVAL_LINK
    (void)RivalProtocol_SendAbortDeferred(RIVAL_LINK_UART);
#endif
    ClearRivalResumeGate(sm);
    EnterLatchedFault(sm, ERROR_RIVAL_READY_TIMEOUT);
}

/*
 * ============================= 样品/上下文清理辅助 =========================
 *
 * 这一组函数不直接推进生产动作，主要负责“收账”和“清现场”：
 * - 从队列里删哪颗样品
 * - 当前样品上下文什么时候清掉
 * - pause 上下文什么时候保留、什么时候作废
 * - 正常完成 / 放弃样品 / 进入故障时统一补哪些副作用
 *
 * 主流程里很多状态跳转看着分散，实际上最终都尽量收敛到这里。
 * ========================================================================
 */

/**
  * @brief  清理队列中的过期样品（内部辅助函数）
  * @note   统一的队列清理逻辑，避免代码重复
  * @note   在所有系统状态下都需要调用此函数（传送带持续运动）
  */
static void CleanupExpiredSamples(SortingStateMachine_t* sm) {
    SampleData_t removed_samples[SAMPLE_QUEUE_SIZE];
    uint8_t removed_count;

    if (sm == NULL) {
        return;
    }

    removed_count = SampleQueue_RemoveExpiredDetailed(&sm->sample_queue,
                                                      Intercept_GetConveyorSpeed(),
                                                      osKernelGetTickCount(),
                                                      removed_samples,
                                                      SAMPLE_QUEUE_SIZE);

    for (uint8_t i = 0; i < removed_count; i++) {
        /*
         * 只为待处理队列中的过期样品补发失败通知。
         * 当前正在处理的样品仍由原有 TRACK/超时路径负责上报，避免重复统计。
         */
        if (removed_samples[i].status != SAMPLE_STATUS_PENDING) {
            continue;
        }

        if (removed_samples[i].zone_id >= 1 && removed_samples[i].zone_id <= ZONE_SAMPLE_COUNT) {
            Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
        }
    }
}

/**
  * @brief  重置工作状态的步骤计数器
  * @note   这里只清“子状态步进”，不改 sys_state/work_state/当前样品语义。
  *         这样异常恢复、回队列重追、正常完成这几条链都能复用它，而不会顺手把别的上下文抹掉。
  */
static void ResetWorkSteps(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->homing_step = 0;
    sm->track_step = 0;
    sm->pickup_step = 0;
    sm->pickup_z_descent_mm = 0.0f;
    sm->pickup_measure_start_tick = 0U;
    sm->pickup_measure_retry_count = 0U;
    sm->premeasure_step = 0;
    sm->place_step = 0;
    sm->getfoam_step = 0;
    sm->cover_step = 0;
    sm->move_step = 0;
    sm->homing_complete_delay_start_tick = 0U;
}

static void FinishFormalHoming(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    if (ResetAllIsActive()) {
        if (!s_reset_all.cancelled && !s_reset_all.requested &&
            sm->sys_state == SYS_STATE_HOMING &&
            (sm->homing_step == 2U || sm->homing_step == 7U) &&
            ((s_reset_all.phase == RESET_ALL_HOME_XY1 && sm->arm_id == 0U) ||
             (s_reset_all.phase == RESET_ALL_HOME_XY2 && sm->arm_id == 1U))) {
            s_reset_all.xy_ready_mask |= (uint8_t)(1U << sm->arm_id);
            sm->homing_step = 8U; /* Await completion of both arms; no production speed yet. */
        }
        return;
    }

    /* 这里是正式HOMING的统一收尾口。
     * 之所以单独抽函数，是因为：
     * 1. 无 sensor 触发时，Z到位后可直接收尾
     * 2. 有 sensor 触发时，要先经过 200ms 非阻塞延后，再走同一套收尾
     * 这样能保证 0x78 / 0xBB / PAUSE-STANDBY 切换始终只有一个出口，后续维护不容易漏改。 */
    /* 回零收口统一恢复 XY 生产速度，防止角落搜索的低速残留到正常运动 */
    XYRefRestoreDefaultSpeeds(sm->arm_id);

    sm->homing_step = 0U;
    sm->homing_sensor_read_step = 0U;
    sm->homing_calculated_distance = 0.0f;
    sm->homing_sensor_start_tick = 0U;
    sm->homing_complete_delay_start_tick = 0U;
    sm->z_only_homing_active = 0U;
    sm->completed_samples_since_z_home = 0U;
    sm->xy_ref_mode = XY_REF_MODE_NONE;
    sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
    sm->z_ref_last_fault_tick = 0U;
    sm->homed = 1U;
    XL9555_TraceZReferenceRecovered(sm->arm_id);
    sm->pause_enter_tick = 0U;
    ClearFaultDetailSnapshot(sm);
    ClearPauseContext(sm);

    if (sm->sensor_triggered_motor_id != 0U) {
        sm->rival_resume_expected_motor_id = sm->sensor_triggered_motor_id;
#if ENABLE_RIVAL_LINK
        RivalProtocol_SendHomingComplete(RIVAL_LINK_UART, sm->sensor_triggered_motor_id);
#endif
        sm->sensor_triggered_motor_id = 0U;
    } else {
        sm->rival_resume_expected_motor_id = 0U;
    }

    if (sm->pause_pending) {
        sm->auto_idle_home_resume_running = 0U;
        sm->pause_pending = 0U;
        sm->sys_state = SYS_STATE_PAUSE;
        Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
    } else if (sm->reset_pending) {
        sm->auto_idle_home_resume_running = 0U;
        sm->reset_pending = 0U;
        sm->sys_state = SYS_STATE_PAUSE;
        ClearResetRetryConfirmFlag(sm);
        Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
    } else if (sm->auto_idle_home_resume_running) {
        /* 仅180秒无料触发的自动回零在成功后直接恢复生产运行。 */
        sm->auto_idle_home_resume_running = 0U;
        sm->sys_state = SYS_STATE_RUNNING;
        sm->full_home_idle_start_tick = 0U;
        Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
    } else {
        sm->sys_state = SYS_STATE_STANDBY;
    }
}

void SortingStateMachine_HandleRivalDeferredState(SortingStateMachine_t* sm,
                                                  uint8_t phase,
                                                  uint8_t motor_id) {
    if (sm == NULL) {
        return;
    }

    if (motor_id < 1U || motor_id > ZONE_TOTAL_COUNT) {
        return;
    }

    if (phase == RIVAL_DEFERRED_PHASE_HAS_SAMPLE) {
        if (sm->sys_state != SYS_STATE_HOMING && sm->sys_state != SYS_STATE_PAUSE) {
            return;
        }

        if (sm->rival_resume_expected_motor_id == 0U ||
            sm->rival_resume_expected_motor_id != motor_id) {
            return;
        }

        if (sm->rival_resume_gate_pending != 0U) {
            if (sm->rival_resume_gate_motor_id == motor_id) {
                return;
            }
            return;
        }

        sm->rival_resume_gate_pending = 1U;
        sm->rival_resume_ready_received = 0U;
        sm->rival_resume_start_accepted = 0U;
        sm->rival_resume_gate_motor_id = motor_id;
        return;
    }

    if (phase == RIVAL_DEFERRED_PHASE_READY_TO_RUN) {
        if (sm->rival_resume_gate_pending == 0U ||
            sm->rival_resume_gate_motor_id != motor_id) {
            return;
        }

        sm->rival_resume_ready_received = 1U;

        if (sm->rival_resume_start_accepted != 0U &&
            sm->sys_state == SYS_STATE_PAUSE) {
            ClearRivalResumeGate(sm);
            (void)CompletePauseResume(sm);
        }
    }
}

/**
  * @brief  从队列中移除当前正在处理的样品
  * @retval 1=已找到并移除, 0=未找到
  * @note   zone_id 先默认取 current_sample，再尽量从队列槽位快照覆盖，
  *         这样即便运行态镜像和队列项出现轻微脱节，完成/失败通知也优先以队列真值为准。
  */
static uint8_t RemoveCurrentSampleFromQueue(SortingStateMachine_t* sm, uint8_t* zone_id) {
    uint8_t index;

    if (sm == NULL) {
        return 0;
    }

    if (zone_id != NULL) {
        *zone_id = sm->current_sample.zone_id;
    }

    index = SampleQueue_FindByIdentifier(&sm->sample_queue,
                                         sm->current_sample_timestamp,
                                         sm->current_sample_sequence);
    if (index == 0xFF) {
        return 0;
    }

    if (zone_id != NULL) {
        SampleData_t sample_snapshot;
        if (SampleQueue_PeekAt(&sm->sample_queue, index, &sample_snapshot) == 0) {
            *zone_id = sample_snapshot.zone_id;
        }
    }

    SampleQueue_RemoveAt(&sm->sample_queue, index);
    return 1;
}

/**
  * @brief  清理当前样品上下文
  */
static void ClearCurrentSampleContext(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->has_current_sample = 0;
    sm->cancel_pickup_pending = 0U;
#if INTER_ARM_ADMIT_ENABLE
    if (sm->arm_id == 0U) {
        s_arm0_reservation_valid = 0U;
    }
#endif
    sm->current_sample_timestamp = 0;
    sm->current_sample_sequence = 0;
    sm->current_sample_foam_required = 1U;
    sm->estop_restart_place_pending = 0U;
    sm->estop_restart_getfoam_pending = 0U;
    sm->estop_restart_cover_pending = 0U;
    sm->place_height_refresh_pending = 0U;
    sm->place_distance_valid = 0U;
    sm->place_z_descent_mm = 0.0f;
    sm->sample_place_z_descent_mm = 0.0f;
    sm->track_timeout_ms = 0;
    sm->track_replan_pending = 0;
    sm->track_last_plan_tick_ms = 0;
    ClearPauseContext(sm);
}

/**
  * @brief  清掉 Pause 的细分上下文
  * @note   和 pause_pending 不同，这里只清“为什么停、停的是哪颗样品”这层语义，
  *         不代表一定取消 Pause 本身。
  */
static void ClearPauseContext(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->pause_context_reason = PAUSE_CONTEXT_NONE;
    sm->pause_context_zone_id = 0U;
    sm->pause_context_sample_timestamp = 0U;
    sm->pause_context_sample_sequence = 0U;
}

/**
  * @brief  判断当前是否应因样品区满框而跳过珍珠棉流程
  * @note   只允许“当前样品区满框 + 已挂起暂停 + 尚未吸住珍珠棉”的收口特例，
   *         避免把人工暂停、珍珠棉区触发或其他区域事件误判成提前完成。
   *         这里必须同时校验：
   *         1. 当前样品仍是当初那一颗（timestamp/sequence 一致）
   *         2. zone_id 仍是当初触发满框的那一个
   *         3. 当前还没吸住珍珠棉（vacuum_on=0）
   *         否则就宁可不跳，也别把后续流程短路错了。
  */
static uint8_t ShouldSkipFoamFlowForCurrentSample(const SortingStateMachine_t* sm) {
    if (sm == NULL || sm->has_current_sample == 0U) {
        return 0U;
    }
    return (sm->current_sample_foam_required == 0U) ? 1U : 0U;
}

static uint8_t ShouldSkipFoamFlowOnZoneFull(const SortingStateMachine_t* sm) {
    if (sm == NULL || !sm->has_current_sample) {
        return 0U;
    }

    if (sm->pause_pending == 0U || sm->vacuum_on != 0U) {
        return 0U;
    }

    /* zone_id 现在是物料种类标识，无需验证区域有效性 */

    if (sm->pause_context_reason != PAUSE_CONTEXT_ZONE_FULL_SKIP_FOAM ||
        sm->pause_context_zone_id != sm->target_zone_id ||
        sm->pause_context_sample_timestamp != sm->current_sample_timestamp ||
        sm->pause_context_sample_sequence != sm->current_sample_sequence ||
        sm->current_sample.zone_id != sm->target_zone_id) {
        return 0U;
    }

    return 1U;
}

/**
  * @brief  判断是否需要在ESTOP后补回“完成当前样品后暂停”的意图
  * @note   只覆盖吸附/搬运收尾链路，避免污染 TRACK/IDLE/HOMING/RESET 语义
  */
static uint8_t ShouldLatchDeferredPauseOnEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->sys_state != SYS_STATE_RUNNING ||
        sm->pause_pending == 0U) {
        return 0U;
    }

    switch (sm->work_state) {
        case WORK_STATE_PICKUP:
        case WORK_STATE_MOVE:
        case WORK_STATE_PLACE:
        case WORK_STATE_GETFOAM:
        case WORK_STATE_COVER:
            return 1U;

        default:
            return 0U;
    }
}

/**
  * @brief  判断当前是否已吸住载荷
  * @note   TRACK预吸附不算载荷；取棉须下压到位并开阀，其他阶段沿用vacuum_on判断。
  */
static uint8_t HasCapturedPayload(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 0;
    }

    if (sm->vacuum_on == 0U || sm->work_state == WORK_STATE_TRACK) {
        return 0U;
    }

    if (sm->work_state == WORK_STATE_GETFOAM) {
        /* step5是下压中：仅完成位已置位时保留吸附，避免到位尚未切step6时误关阀。 */
        if (sm->getfoam_step == 5U) {
            return Production_Motor_IsReached(SM_ZAXIS(sm)) ? 1U : 0U;
        }
        if (sm->getfoam_step <= 4U || sm->getfoam_step == 9U) {
            return 0U;
        }
    }

    return 1U;
}

/**
  * @brief  判断ESTOP后当前Z状态是否禁止按普通剩余位移续跑
  * @note   覆盖文档8.5的场景A/B：命中已确认待收口、或停在下点稳定窗口
  */
static uint8_t ZEstopShouldSkipMotorResume(const SortingStateMachine_t* sm) {
    uint8_t z_hit_confirmed;

    if (sm == NULL) {
        return 0U;
    }

    z_hit_confirmed = (!Production_Motor_IsZReferenceActive(sm->arm_id) &&
                       Production_Motor_IsReached(SM_ZAXIS(sm))) ? 1U : 0U;

    switch (sm->work_state) {
        case WORK_STATE_PICKUP:
            return ((sm->pickup_step == 2U && z_hit_confirmed) ||
                    (sm->pickup_step == 3U) ||
                    (sm->pickup_step == 5U && z_hit_confirmed)) ? 1U : 0U;

        case WORK_STATE_PLACE:
            return ((sm->place_step == 4U && z_hit_confirmed) ||
                    (sm->place_step == 5U) ||
                    (sm->place_step == 7U && z_hit_confirmed)) ? 1U : 0U;

        case WORK_STATE_GETFOAM:
            return ((sm->getfoam_step == 4U && z_hit_confirmed) ||
                    (sm->getfoam_step == 5U) ||
                    (sm->getfoam_step == 7U && z_hit_confirmed)) ? 1U : 0U;

        case WORK_STATE_COVER:
            return ((sm->cover_step == 4U && z_hit_confirmed) ||
                    (sm->cover_step == 5U && z_hit_confirmed) ||
                    (sm->cover_step == 7U && z_hit_confirmed)) ? 1U : 0U;

        default:
            return 0U;
    }
}

/**
  * @brief  判断PICKUP急停时是否仍可按“未吸住样品，回队列重追”处理
  * @note   若下参考点已命中并待进入专用收口，则必须保留现场，不能误回滚为重追
  */
static uint8_t PickupCanRetrackAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL || sm->work_state != WORK_STATE_PICKUP || HasCapturedPayload(sm)) {
        return 0U;
    }

    if (sm->pickup_step != 2U) {
        return 1U;
    }

    if (Production_Motor_IsZReferenceActive(sm->arm_id)) {
        return 1U;
    }

    return Production_Motor_IsReached(SM_ZAXIS(sm)) ? 0U : 1U;
}

/**
  * @brief  摆放点预测距期间急停时，将尚未吸取的样品退回队列重新评估
  */
static uint8_t PremeasureCanRetrackAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->work_state != WORK_STATE_PREMEASURE ||
        !sm->has_current_sample ||
        HasCapturedPayload(sm)) {
        return 0U;
    }

    return 1U;
}

/**
  * @brief  判断TRACK去拦截点途中是否可在ESTOP后回队列重追
   * @note   这里覆盖的是“旧拦截计划已经发给 XY，但机械手还没真正到位”的半路中断。
   *         当前实现里 TRACK_STEP_PLAN_AND_MOVE 很快就会切到 WAIT_SAMPLE，
   *         所以真正现场大多数“去拦截点路上被急停”的时刻，看到的其实是
   *         WAIT_SAMPLE + XY 未到位。这里把这两种状态统一收口为“回队列重追”，
   *         不再硬续旧拦截计划。
  */
static uint8_t TrackMoveInFlightCanRetrackAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->work_state != WORK_STATE_TRACK ||
        !sm->has_current_sample ||
        HasCapturedPayload(sm)) {
        return 0U;
    }

    if (sm->track_step != TRACK_STEP_PLAN_AND_MOVE &&
        sm->track_step != TRACK_STEP_WAIT_SAMPLE) {
        return 0U;
    }

    return Production_Motor_WaitMultiAxis(SM_DONE_XY(sm)) ? 0U : 1U;
}

/**
  * @brief  判断TRACK等窗场景是否可在ESTOP后回队列重追
   * @note   这和 TrackMoveInFlightCanRetrackAfterEstop() 的区别在于：
   *         这里只处理“XY 已经真的到拦截点，当前纯粹是在等样品进窗口”的场景。
   *         一旦 XY 已到位而 Z 还没开始，恢复后继续等旧窗口没有意义，
   *         直接回队列重追更稳。
  */
static uint8_t TrackWindowCanRetrackAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->work_state != WORK_STATE_TRACK ||
        sm->track_step != TRACK_STEP_WAIT_SAMPLE ||
        !sm->has_current_sample ||
        HasCapturedPayload(sm)) {
        return 0U;
    }

    return Production_Motor_WaitMultiAxis(SM_DONE_XY(sm)) ? 1U : 0U;
}

/**
  * @brief  判断ESTOP时是否要保留“满框后跳过珍珠棉”的 Pause 上下文
  * @note   只有当 pause_pending 已经挂起、上下文绑定的就是当前这颗样品，
  *         才允许跨 ESTOP 保留；否则统一清掉，避免陈年上下文污染下一轮流程。
  */
static uint8_t ShouldPreserveZoneFullPauseContextOnEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->pause_pending == 0U ||
        sm->pause_context_reason != PAUSE_CONTEXT_ZONE_FULL_SKIP_FOAM ||
        !sm->has_current_sample) {
        return 0U;
    }

    /* zone_id 现在是物料种类标识，无需验证区域有效性 */

    return (sm->pause_context_zone_id == sm->current_sample.zone_id &&
            sm->pause_context_sample_timestamp == sm->current_sample_timestamp &&
            sm->pause_context_sample_sequence == sm->current_sample_sequence) ? 1U : 0U;
}

/**
  * @brief  判断PLACE下压中途被ESTOP打断后是否必须回上参考并重启放样
   * @note   只收口“已吸住样品且 Z 正在下参考搜索”的半路中断，避免误伤未下压场景。
   *         一旦命中这条语义，恢复后绝不能按普通剩余位移继续向下，
   *         而是要先回上参考，再把本次 PLACE 从头重启。
  */
static uint8_t PlaceDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->estop_resume_safe_raise_pending != 0U ||
        sm->work_state != WORK_STATE_PLACE ||
        (sm->place_step != 3U && sm->place_step != 4U) ||
        sm->vacuum_on == 0U) {
        return 0U;
    }

    return 1U;
}

/**
  * @brief  判断GETFOAM下压取膜阶段被ESTOP打断后是否必须回上参考并重启取膜
   * @note   棉区已到位但尚未取到棉：准备/测距/下压途中均先回上参考，再重新取棉。
   *         取棉只在step5下压到位后开阀；已开阀取到棉则保留吸附和原步骤。
  */
static uint8_t GetFoamDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->estop_resume_safe_raise_pending != 0U ||
        sm->work_state != WORK_STATE_GETFOAM ||
        HasCapturedPayload(sm)) {
        return 0U;
    }

    return (sm->getfoam_step == 2U || sm->getfoam_step == 9U || sm->getfoam_step == 3U ||
            sm->getfoam_step == 4U || sm->getfoam_step == 5U) ? 1U : 0U;
}

/**
  * @brief  判断COVER下压中途被ESTOP打断后是否必须回上参考并重启覆盖下压
   * @note   只收口“珍珠棉仍吸在夹具上、Z 正在向样品区下参考搜索”的半路中断。
   *         一旦命中这条语义，恢复后绝不能按普通剩余位移继续向下，
   *         而是要先回上参考，再把本次 COVER 的下压步骤重新开始。
  */
static uint8_t CoverDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->work_state != WORK_STATE_COVER ||
        sm->cover_step != 3U ||
        sm->vacuum_on == 0U ||
        sm->estop_resume_safe_raise_pending != 0U) {
        return 0U;
    }

    return Production_Motor_IsZReferenceActive(sm->arm_id) ? 1U : 0U;
}

/**
  * @brief  放弃当前样品并继续运行
  */
static void AbortCurrentSample(SortingStateMachine_t* sm, ErrorCode_t error, uint8_t complete_reason) {
    uint8_t zone_id = 0;

    if (sm == NULL) {
        return;
    }

    sm->last_error = error;

    /* TRACK阶段的失败只影响当前样品，停止残余运动后继续处理下一颗 */
#if DUAL_ARM_FIX_ENABLE
    Production_Motor_StopArm(sm->arm_id);
#else
    Production_Motor_EmergencyStop();
#endif
    Production_Motor_ClearResume();

    if (sm->vacuum_on) {
        VacuumOff(sm->arm_id);
        sm->vacuum_on = 0;
    }

    /* 转动控制兜底：异常中止时确保 PF12 回到默认姿态（低电平断电），避免转动机构停在竖板姿态通电发热 */
    RotationCtl_EnsureDefault(sm->arm_id);

    RemoveCurrentSampleFromQueue(sm, &zone_id);
    ResetWorkSteps(sm);
    ClearCurrentSampleContext(sm);

    if (zone_id >= 1 && zone_id <= ZONE_SAMPLE_COUNT) {
        Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
    }

    XYRefNoteProcessedSample(sm);
    EnterState(sm, WORK_STATE_IDLE);
}

#if DUAL_ARM_FIX_ENABLE
/**
  * @brief  按区号找本臂队列中"最近一次"（sequence_number 最大）样品的逻辑索引
  * @param  zone_id: 目标区号（1~ZONE_SAMPLE_COUNT）
  * @retval 逻辑索引（0=队首）；0xFF=该区无料
  * @note   2026-11-17 §12.7 乙方案新增。仅读队列、不改状态；"最近一次"按全局递增
  *         sequence_number 判定（不按 timestamp_ms，避免回绕/并列）。不与当前锁定料
  *         做任何区号绑定——只返回该区最新一颗的索引，由调用方分流。
  */
static uint8_t FindLatestIndexByZone(SortingStateMachine_t* sm, uint8_t zone_id) {
    uint8_t i;
    uint8_t count;
    uint8_t best_index = 0xFF;
    uint16_t best_sequence = 0U;

    if (sm == NULL) {
        return 0xFF;
    }

    count = SampleQueue_GetCount(&sm->sample_queue);
    for (i = 0U; i < count; ++i) {
        SampleData_t sample;
        if (SampleQueue_PeekAt(&sm->sample_queue, i, &sample) != 0U) {
            continue;
        }
        if (sample.zone_id != zone_id) {
            continue;
        }
        if (best_index == 0xFFU || sample.sequence_number > best_sequence) {
            best_index = i;
            best_sequence = sample.sequence_number;
        }
    }
    return best_index;
}

static uint8_t ShouldDeferPickupCancel(const SortingStateMachine_t* sm) {
    if (sm == NULL || sm->sys_state != SYS_STATE_RUNNING) {
        return 0U;
    }

    if (sm->work_state == WORK_STATE_TRACK) {
        return (sm->track_step == TRACK_STEP_WAIT_SAMPLE) ? 1U : 0U;
    }
    if (sm->work_state == WORK_STATE_PREMEASURE) {
        return (sm->premeasure_step == 1U ||
                sm->premeasure_step == 2U ||
                sm->premeasure_step == 3U) ? 1U : 0U;
    }
    if (sm->work_state == WORK_STATE_PICKUP) {
        return (sm->pickup_step == 0U ||
                sm->pickup_step == 1U ||
                sm->pickup_step == 6U ||
                sm->pickup_step == 7U) ? 1U : 0U;
    }

    return 0U;
}

#endif

static void CompleteCurrentPickupCancel(SortingStateMachine_t* sm) {
    uint8_t zone_id_from_queue = 0U;

    if (sm == NULL || sm->has_current_sample == 0U) {
        return;
    }

    sm->cancel_pickup_pending = 0U;
    Production_Motor_StopArm(sm->arm_id);
    Production_Motor_ClearResume();

    if (sm->vacuum_on != 0U) {
        VacuumOff(sm->arm_id);
        sm->vacuum_on = 0U;
    }

    RotationCtl_EnsureDefault(sm->arm_id);
    RemoveCurrentSampleFromQueue(sm, &zone_id_from_queue);
    ResetWorkSteps(sm);
    ClearCurrentSampleContext(sm);

    if (zone_id_from_queue >= 1U && zone_id_from_queue <= ZONE_SAMPLE_COUNT) {
        Production_UART_SendSysState(sm->huart, sm->dev_addr,
                                     (uint8_t)sm->sys_state, sm->homed, 0U);
    }

    XYRefNoteProcessedSample(sm);
    EnterState(sm, WORK_STATE_IDLE);
}

#if DUAL_ARM_FIX_ENABLE
/**
  * @brief  按区取消抓取（上位机 0x62 1B zone_id 主动请求，正常操作）
  * @param  zone_id: 目标区号（case 层已校验 1~ZONE_SAMPLE_COUNT）
  * @retval 1=命中并取消；0=该区无料（case 层据此回 INVALID_STATE）
  * @note   2026-11-17 §12.7 乙方案改造。与 AbortCurrentSample 清理动作一致但语义不同：
  *         上位机主动取消（视觉发错料要撤回），不写 last_error、不进故障、不上报故障。
  *         命中当前锁定料时，TRACK 等当前对准移动完成，PREMEASURE/PICKUP 等当前测距完成，
  *         再清理当前料；队列中的其他 PENDING 料只删除命中的该项。
  */
static uint8_t CancelCurrentPickup(SortingStateMachine_t* sm, uint8_t zone_id) {
    uint8_t index;

    if (sm == NULL) {
        return 0U;
    }

    index = FindLatestIndexByZone(sm, zone_id);
    if (index == 0xFFU) {
        return 0U;  /* 该区无料 */
    }

    if (sm->has_current_sample != 0U) {
        SampleData_t target;
        if (SampleQueue_PeekAt(&sm->sample_queue, index, &target) == 0U &&
            target.timestamp_ms == sm->current_sample_timestamp &&
            target.sequence_number == sm->current_sample_sequence) {
            if (ShouldDeferPickupCancel(sm) != 0U) {
                sm->cancel_pickup_pending = 1U;
            } else {
                CompleteCurrentPickupCancel(sm);
            }
            return 1U;
        }
    }

    /* --- 命中的是队列 PENDING 料（非当前锁定）：只删该项，不动机构、不推 0xF0 --- */
    (void)SampleQueue_RemoveAt(&sm->sample_queue, index);
    return 1U;
}
#endif

/**
  * @brief  进入锁定型故障，等待上位机复位后回零
  */
static void EnterLatchedFault(SortingStateMachine_t* sm, ErrorCode_t error) {
    uint8_t had_payload;
    SystemState_t previous_sys_state;
    ErrorCode_t previous_error;
    uint8_t previous_domain;
    uint8_t previous_code;
    uint8_t previous_axis;
    uint8_t detail_domain = FAULT_DETAIL_DOMAIN_NONE;
    uint8_t detail_code = 0U;
    uint8_t detail_axis = 0xFFU;
    uint8_t suppress_report;

    if (sm == NULL) {
        return;
    }
    /* Preserve the first fault and its detail snapshot until explicit reset. */
    if (sm->sys_state == SYS_STATE_ERROR && sm->last_error != ERROR_NONE) {
        Production_Motor_EmergencyStop();
        return;
    }
    CancelResetAll();

    /* 停轴/取消参考搜索可能置完成位，须在这些操作之前判断是否已取到棉。 */
    had_payload = HasCapturedPayload(sm);
    sm->homed = 0U;
    /* 转动控制兜底：进锁定故障时确保 PF12 回到默认高电平 */
    RotationCtl_EnsureDefault(sm->arm_id);
    previous_sys_state = sm->sys_state;
    previous_error = sm->last_error;
    previous_domain = sm->fault_detail_domain;
    previous_code = sm->fault_detail_code;
    previous_axis = sm->fault_detail_axis;
    AbortRivalDeferredStateOnLower(sm);
    ClearRivalResumeGate(sm);

    if (previous_sys_state != SYS_STATE_ERROR) {
        ClearResetRetryConfirmFlag(sm);
    }
    if (sm->reset_pending) {
        sm->reset_retry_requires_manual_confirm = 1U;
    }

    sm->last_error = error;
    if (error == ERROR_POSITION_INVALID) {
        sm->z_ref_last_fault_reason = (uint8_t)Production_Motor_GetZReferenceFaultReason(sm->arm_id);
        sm->z_ref_last_fault_tick = osKernelGetTickCount();
    } else {
        sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
        sm->z_ref_last_fault_tick = 0U;
    }
    CaptureFaultDetailSnapshot(sm, error);
    BuildFaultDetail(sm, error, &detail_domain, &detail_code, &detail_axis);
    suppress_report = ShouldSuppressRepeatedFaultReport(previous_sys_state,
                                                       previous_error,
                                                       previous_domain,
                                                       previous_code,
                                                       previous_axis,
                                                       error,
                                                       detail_domain,
                                                       detail_code,
                                                       detail_axis);
    sm->sys_state = SYS_STATE_ERROR;

    if (previous_sys_state != SYS_STATE_ERROR) {
        StartAlarmSoundLight(sm);
    }

    Production_Motor_EmergencyStop();
    Production_Motor_ClearResume();
    (void)Production_Motor_CancelXYReferenceSearch(SM_XAXIS(sm));
    (void)Production_Motor_CancelXYReferenceSearch(SM_YAXIS(sm));
    (void)Production_Motor_CancelZReferenceSearch(sm->arm_id);
    XYRefRestoreDefaultSpeeds(sm->arm_id);

    /* 无吸附载荷时强制关阀；有载荷时保持现场，交给人工检查后复位 */
    if (!had_payload) {
        VacuumOff(sm->arm_id);
        sm->vacuum_on = 0;
    }

    sm->pause_pending = 0;
    sm->estop_deferred_pause_pending = 0;
    sm->reset_pending = 0;
    sm->vertical_adjust_pending = 0;
    sm->vertical_adjust_step = 0;
    sm->vertical_adjust_motor_delta_mm = 0.0f;
    sm->vertical_adjust_start_tick = 0U;
    sm->axis_adjust_pending = 0;
    sm->axis_adjust_step = 0;
    sm->axis_adjust_axis = MOTOR_AXIS_X1;
    sm->axis_adjust_delta_mm = 0.0f;
    sm->axis_adjust_start_tick = 0U;
    sm->xy_ref_active = 0;
    sm->xy_ref_mode = XY_REF_MODE_NONE;
    sm->xy_ref_x_state = XY_REF_AXIS_FAULT;
    sm->xy_ref_y_state = XY_REF_AXIS_FAULT;
    sm->xy_ref_processed_count_since_last_success = 0;
    sm->xy_ref_idle_armed_tick = 0;
    sm->full_home_idle_start_tick = 0U;
    sm->auto_idle_home_resume_running = 0U;
    sm->z_only_homing_active = 0U;
    sm->completed_samples_since_z_home = 0U;
    sm->xy_ref_pending_abort_reason = XY_REF_ABORT_REASON_NONE;
    sm->xy_ref_x_refine_from_positive = 1U;
    sm->xy_ref_y_refine_from_positive = 1U;
    sm->xy_ref_x_soft_home_settle_start_tick = 0U;
    sm->xy_ref_y_soft_home_settle_start_tick = 0U;
    sm->sensor_triggered_motor_id = 0U;
    sm->homing_complete_delay_start_tick = 0U;
    sm->formal_homing_restart_required = 0;
    sm->reset_safe_raise_pending = 0;
    sm->reset_safe_raise_step = 0;
    sm->estop_resume_safe_raise_pending = 0;
    sm->estop_resume_safe_raise_step = 0;
    sm->estop_restart_place_pending = 0;
    sm->estop_restart_getfoam_pending = 0;
    sm->estop_restart_cover_pending = 0;
    ClearPauseContext(sm);

    if (!suppress_report) {
        /* Capture only the confirmed fault, after stopping; the snapshot is RAM-only. */
        if (error == ERROR_POSITION_INVALID) {
            switch ((ZReferenceFaultReason_t)sm->z_ref_last_fault_reason) {
                case Z_REF_FAULT_RELEASE_STUCK:
                case Z_REF_FAULT_UNEXPECTED_UPPER_HIT:
                case Z_REF_FAULT_UNEXPECTED_LOWER_HIT:
                case Z_REF_FAULT_BOTH_ACTIVE:
                case Z_REF_FAULT_MANUAL_UPPER_WRONG_DIR:
                case Z_REF_FAULT_MANUAL_LOWER_WRONG_DIR:
                    XL9555_TraceZReferenceFault(sm->arm_id, sm->z_ref_last_fault_reason);
                    break;
                default:
                    break;
            }
        }
        Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, (uint16_t)error);
    }

    /* 故障保持在 ERROR，等待人工排除现场问题并由上位机发送 RESET。
     * 相同故障的重复触发由 suppress_report 抑制，不会反复上报。 */
}

static void ClearFaultDetailSnapshot(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_NONE;
    sm->fault_detail_code = 0U;
    sm->fault_detail_axis = 0xFFU;
}

static void CaptureFaultDetailSnapshot(SortingStateMachine_t* sm, ErrorCode_t error) {
    if (sm == NULL) {
        return;
    }

    ClearFaultDetailSnapshot(sm);

    if (error != ERROR_POSITION_INVALID) {
        return;
    }

    if (sm->xy_ref_last_diag_reason == XY_REF_DIAG_RESET_CONFIRM_NOT_READY) {
        sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_XY_REF;
        sm->fault_detail_code = sm->xy_ref_last_diag_reason;
        sm->fault_detail_axis = (sm->xy_ref_last_diag_axis < MOTOR_AXIS_MAX) ?
                                sm->xy_ref_last_diag_axis :
                                0xFFU;
        return;
    }

    if (sm->xy_ref_active &&
        sm->xy_ref_last_diag_reason != XY_REF_DIAG_NONE) {
        sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_XY_REF;
        sm->fault_detail_code = sm->xy_ref_last_diag_reason;
        sm->fault_detail_axis = (sm->xy_ref_last_diag_axis < MOTOR_AXIS_MAX) ?
                                sm->xy_ref_last_diag_axis :
                                0xFFU;
        return;
    }

    if ((Production_Motor_IsZReferenceActive(sm->arm_id) ||
         sm->z_ref_last_fault_reason != Z_REF_FAULT_NONE)) {
        sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_Z_REF;
        sm->fault_detail_code = sm->z_ref_last_fault_reason;
        sm->fault_detail_axis = (uint8_t)SM_ZAXIS(sm);
        return;
    }

    sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_GENERIC_POSITION;
}

static void BuildFaultDetail(const SortingStateMachine_t* sm,
                             ErrorCode_t error,
                             uint8_t* detail_domain,
                             uint8_t* detail_code,
                             uint8_t* detail_axis) {
    if (detail_domain == NULL || detail_code == NULL || detail_axis == NULL) {
        return;
    }

    *detail_domain = FAULT_DETAIL_DOMAIN_NONE;
    *detail_code = 0U;
    *detail_axis = 0xFFU;

    if (sm == NULL || error != ERROR_POSITION_INVALID) {
        return;
    }

    *detail_domain = sm->fault_detail_domain;
    *detail_code = sm->fault_detail_code;
    *detail_axis = sm->fault_detail_axis;
}

/**
  * @brief  清掉“复位失败后需人工确认”的挂起标志
  * @note   这是 reset 流程的附加语义，不属于通用 fault/pause 上下文。
  */
static void ClearResetRetryConfirmFlag(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->reset_retry_requires_manual_confirm = 0U;
}

static uint8_t ShouldSuppressRepeatedFaultReport(SystemState_t previous_sys_state,
                                                 ErrorCode_t previous_error,
                                                 uint8_t previous_domain,
                                                 uint8_t previous_code,
                                                 uint8_t previous_axis,
                                                 ErrorCode_t error,
                                                 uint8_t detail_domain,
                                                 uint8_t detail_code,
                                                 uint8_t detail_axis) {
    if (previous_sys_state != SYS_STATE_ERROR) {
        return 0U;
    }

    return (previous_error == error &&
            previous_domain == detail_domain &&
            previous_code == detail_code &&
            previous_axis == detail_axis) ? 1U : 0U;
}

/*
 * ============================= RESET / ESTOP / 恢复辅助 ====================
 *
 * 这一组函数回答的是“中断之后怎么接”：
 * - 当前样品要不要回队列重追
 * - Z 轴要不要先 safe-raise 再说
 * - RESET 后是完整恢复，还是只做人工确认式 reset
 * - TRACK 里皮带改速后要不要重规划
 *
 * 真正现场最容易翻车的，多半都在这一段边界条件里。
 * ========================================================================
 */

static void SetXYCornerHomingMotionProfile(MotorAxis_t x_axis, MotorAxis_t y_axis) {
    /* 第一阶段：Y轴加减速同步减半、X轴保持原参数。
     * 2026-11-18 换规格：等效导程 X/Y 均 22mm，保原线速度（X82.5/Y165mm/s），
     * 速度改为 X/Y 各自独立宏（旧为共用 CORNER_HOME_SPEED_RPM=90）。 */
    Axis_SetRampBoost((Axis_ID_t)x_axis, 0U);
    Axis_SetRampBoost((Axis_ID_t)y_axis, 0U);
    Axis_SetSpeed_RPM((Axis_ID_t)x_axis, CORNER_HOME_SPEED_X_RPM);
    Axis_SetSpeed_RPM((Axis_ID_t)y_axis, CORNER_HOME_SPEED_Y_RPM);
    Axis_SetRampProfileOverride((Axis_ID_t)y_axis, RAMP_ACCEL_Y / 2U, RAMP_DECEL_Y / 2U);
}

static void SetXYCornerSecondStageMotionProfile(MotorAxis_t x_axis, MotorAxis_t y_axis) {
    /* 第二阶段：X/Y 速度、加减速参数与第一阶段交换。
     * 2026-11-18 换规格：去掉旧 `*2U`（旧二段 X=90×2=180RPM@55mm=165mm/s），
     * 二段 X 改取 Y 宏 450（@22mm=165mm/s）、Y 取 Y 宏 450（@22mm=165mm/s），保原线速度。 */
    SetXYCornerHomingMotionProfile(x_axis, y_axis);
    Axis_SetSpeed_RPM((Axis_ID_t)x_axis, CORNER_HOME_SPEED_Y_RPM);
    Axis_SetSpeed_RPM((Axis_ID_t)y_axis, CORNER_HOME_SPEED_Y_RPM);
    Axis_SetRampProfileOverride((Axis_ID_t)x_axis, RAMP_ACCEL_Y, RAMP_DECEL_Y);
    Axis_SetRampProfileOverride((Axis_ID_t)y_axis, RAMP_ACCEL_X, RAMP_DECEL_X);
}

static uint8_t StartXYCornerHoming(SortingStateMachine_t* sm) {
    uint32_t reset_epoch = s_reset_all.epoch;
    float current_x = 0.0f;
    float current_y = 0.0f;
    float x_home_delta;
    float y_home_delta;
    uint8_t x_triggered;
    uint8_t y_triggered;
    Motor_Status_t sx = MOTOR_OK;
    Motor_Status_t sy = MOTOR_OK;
    MotorAxis_t x_axis;
    MotorAxis_t y_axis;
    Axis_ID_t x_id;
    Axis_ID_t y_id;

    if (sm == NULL) {
        return 0U;
    }

    if (sm->sys_state != SYS_STATE_HOMING || s_reset_all.cancelled ||
        s_reset_all.requested) return 0U;
    if (ResetAllIsActive() &&
        !((s_reset_all.phase == RESET_ALL_HOME_XY1 && sm->arm_id == 0U) ||
          (s_reset_all.phase == RESET_ALL_HOME_XY2 && sm->arm_id == 1U))) return 0U;

    /* 四代机双臂：按本实例负责的臂取全局轴。
     * xy_ref_* 均为 sm 成员、每实例一份，两臂可并行回零；
     * 找限位按臂朝各自外侧、二段按臂朝中心回收，急停/暂停为整机级同时生效。 */
    x_axis = AxisOf(sm->arm_id, MOTOR_AXIS_X1);
    y_axis = AxisOf(sm->arm_id, MOTOR_AXIS_Y1);
    x_id = (Axis_ID_t)x_axis;
    y_id = (Axis_ID_t)y_axis;

    if (Axis_GetState(x_id) == MOTOR_STATE_RUNNING ||
        Axis_GetState(y_id) == MOTOR_STATE_RUNNING) return 0U;

    SortingStateMachine_ClearXYReferenceDiag(sm);
    sm->xy_ref_active = 1U;
    sm->xy_ref_mode = XY_REF_MODE_CORNER_HOME;
    sm->xy_ref_x_state = XY_REF_AXIS_SOFT_HOME;
    sm->xy_ref_y_state = XY_REF_AXIS_SOFT_HOME;
    sm->homing_sensor_start_tick = osKernelGetTickCount();

    SetXYCornerHomingMotionProfile(x_axis, y_axis);
    Axis_Enable(x_id);
    Axis_Enable(y_id);

    Production_Motor_GetPosition(x_axis, &current_x);
    Production_Motor_GetPosition(y_axis, &current_y);
    x_triggered = XYRefInputIsActive(x_axis);
    y_triggered = XYRefInputIsActive(y_axis);
    /* 两臂 X 限位分别装在各自外侧：臂1 在 +X 端、臂2 在 -X 端，
     * 故找限位行程按臂取对应软限位端点（臂1 +4000、臂2 -4000）；
     * Y 两臂同向，仍统一朝 -Y 端找。 */
    x_home_delta = ((sm->arm_id == 0U) ? MAX_POSITION_X_MM
                                       : MIN_POSITION_X_MM) - current_x;
    y_home_delta = MIN_POSITION_Y_MM - current_y;

    if (x_triggered) {
        Production_Motor_StopAxis(x_axis);
        Production_Motor_SetPosition(x_axis, 0.0f);
        sm->xy_ref_x_state = XY_REF_AXIS_DONE;
    } else {
        sx = Production_Motor_MoveRelativeWithSpeed(x_axis, x_home_delta, CORNER_HOME_SPEED_X_RPM);
        HomingMoveDiag(sm, 1U, x_axis, CORNER_HOME_SPEED_X_RPM, sx);
        if (sm->sys_state != SYS_STATE_HOMING || s_reset_all.cancelled ||
            s_reset_all.requested || s_reset_all.epoch != reset_epoch) return 0U;
        if (sx == MOTOR_BUSY) return 0U;
        if (sx != MOTOR_OK) {
            sm->xy_ref_active = 0U;
            sm->xy_ref_mode = XY_REF_MODE_NONE;
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return 0U;
        }
    }

    if (sm->sys_state != SYS_STATE_HOMING || s_reset_all.cancelled ||
        s_reset_all.requested || s_reset_all.epoch != reset_epoch) return 0U;

    if (y_triggered) {
        Production_Motor_StopAxis(y_axis);
        Production_Motor_SetPosition(y_axis, 0.0f);
        sm->xy_ref_y_state = XY_REF_AXIS_DONE;
    } else {
        sy = Production_Motor_MoveRelativeWithSpeed(y_axis, y_home_delta, CORNER_HOME_SPEED_Y_RPM);
        HomingMoveDiag(sm, 1U, y_axis, CORNER_HOME_SPEED_Y_RPM, sy);
    }

    if (sm->sys_state != SYS_STATE_HOMING || s_reset_all.cancelled ||
        s_reset_all.requested || s_reset_all.epoch != reset_epoch) return 0U;
    if (sx == MOTOR_BUSY || sy == MOTOR_BUSY) {
        Production_Motor_StopArm(sm->arm_id);
        return 0U;
    }
    if (sx != MOTOR_OK || sy != MOTOR_OK) {
        sm->xy_ref_active = 0U;
        sm->xy_ref_mode = XY_REF_MODE_NONE;
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return 0U;
    }

    sm->homing_step = 1U;
    return 1U;
}

/**
  * @brief  将当前样品回退到队列，恢复后重新TRACK
  * @retval 1=回队列成功, 0=队列项缺失，保持上层按保守现场语义处理
   * @note   这条链会同时做三件事：
   *         1. 把当前样品推进到 now_tick 的实时位置
   *         2. 队列状态打回 PENDING
   *         3. 清掉当前 work_state/sample 上下文，让后续统一从 IDLE -> TRACK 重来
   *         所以调用方不需要再手搓第二套“回队列重追”的清理逻辑。
  */
static uint8_t RequeueCurrentSampleForRetrack(SortingStateMachine_t* sm, uint32_t now_tick) {
    uint8_t index;

    if (sm == NULL || !sm->has_current_sample) {
        return 0U;
    }

    Intercept_AdvanceSampleToTime(&sm->current_sample,
                                  Intercept_GetConveyorSpeed(),
                                  now_tick);

    index = SampleQueue_FindByIdentifier(&sm->sample_queue,
                                         sm->current_sample_timestamp,
                                         sm->current_sample_sequence);
    if (index == 0xFF) {
        return 0U;
    }

    (void)SampleQueue_UpdateRealtimePosition(&sm->sample_queue,
                                             index,
                                             sm->current_sample.current_y_mm,
                                             sm->current_sample.last_update_tick_ms);
    (void)SampleQueue_UpdateStatus(&sm->sample_queue, index, SAMPLE_STATUS_PENDING);

    /* TRACK预吸附尚无载荷：回队列前关阀，避免切IDLE后被误判为持料。 */
    if (sm->work_state == WORK_STATE_TRACK && sm->vacuum_on != 0U) {
        VacuumOff(sm->arm_id);
        sm->vacuum_on = 0U;
    }

    ResetWorkSteps(sm);
    ClearCurrentSampleContext(sm);
    sm->work_state = WORK_STATE_IDLE;
    return 1U;
}

/**
  * @brief  ESTOP恢复运行后，先将Z轴抬到安全高度再重新进入正常流程
   * @retval 1=本轮已处理/仍在执行, 0=无需此流程
   * @note   这条 safe raise 不是普通 Z 上升动作，它的职责是把“ESTOP 时停在半路的 Z”
   *         收回到一个可继续决策的安全真值。当前主要被两类场景复用：
   *         1. PICKUP 未吸住样品后要重追
   *         2. PLACE / GETFOAM / COVER 下压半路被打断后，要先回上参考再重做这次下压
   *         所以这里完成后只负责清 safe raise 本身；后续是回 IDLE 重追，还是重启对应工序，
   *         由挂在状态机里的 pending 决定。
  */
static uint8_t ProcessEstopResumeSafeRaise(SortingStateMachine_t* sm) {
    uint8_t z_state;
    Motor_Status_t st;

    if (sm == NULL || !sm->estop_resume_safe_raise_pending) {
        return 0;
    }

    if (sm->estop_resume_safe_raise_step == 0) {
        st = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->estop_resume_safe_raise_step = 1;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return 1;
    }

    if (sm->estop_resume_safe_raise_step == 1) {
        if (!Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
            return 1;
        }

        /* ESTOP 恢复运行前同样先回上参考点。
         * 这里的目标不是“恢复到原账本高度”，而是先把 Z 轴收回安全真值，再决定后续流程。 */
        if (Production_Motor_MoveZToUpperReferenceFormalCreep(sm->arm_id) == MOTOR_OK) {
            sm->estop_resume_safe_raise_step = 2;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return 1;
    }

    if (sm->estop_resume_safe_raise_step == 2) {
        ZReferenceProgress_t z_progress = Production_Motor_AdvanceZReferenceMove(sm->arm_id);
        z_state = (z_progress == Z_REF_PROGRESS_DONE) ? 2U :
                  (z_progress == Z_REF_PROGRESS_FAULT) ? 0U : 1U;
        if (z_state == 0U) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return 1;
        }
        if (z_state == 2U) {
            Production_Motor_FinishVertical(SM_ZAXIS(sm));
            sm->estop_resume_safe_raise_pending = 0;
            sm->estop_resume_safe_raise_step = 0;
            if (sm->estop_restart_place_pending &&
                sm->work_state == WORK_STATE_PLACE) {
                sm->place_step = 0U;
                sm->state_enter_time = osKernelGetTickCount();
            }
            if (sm->estop_restart_getfoam_pending &&
                sm->work_state == WORK_STATE_GETFOAM) {
                sm->getfoam_step = 1U;
                sm->state_enter_time = osKernelGetTickCount();
            }
            if (sm->estop_restart_cover_pending &&
                sm->work_state == WORK_STATE_COVER) {
                /* COVER 蛙跳半路被打断：Z 已 safe raise 回上参考，XY 可能停在半路。
                 * 复位蛙跳标志并从 step0 重新发 XY（重新计算 dx/dy），避免 step1 死等一个没在动的 XY。 */
                sm->cover_leapfrog_active = 0U;
#if DUAL_ARM_FIX_ENABLE
                Production_Motor_SetCoverLeapfrog(sm->arm_id, 0U);
#else
                Production_Motor_SetCoverLeapfrog(0U);
#endif
                sm->cover_step = 0U;
                sm->state_enter_time = osKernelGetTickCount();
            }
            sm->estop_restart_place_pending = 0U;
            sm->estop_restart_getfoam_pending = 0U;
            sm->estop_restart_cover_pending = 0U;
        }
        return 1;
    }

    sm->estop_resume_safe_raise_pending = 0;
    sm->estop_resume_safe_raise_step = 0;
    sm->estop_restart_place_pending = 0;
    sm->estop_restart_getfoam_pending = 0;
    sm->estop_restart_cover_pending = 0;
    return 0;
}

/**
  * @brief  推进队列中待处理样品与当前TRACK样品的位置
  * @note   队列账本和 current_sample 运行态镜像必须在同一个 now_tick 口径下推进，
  *         否则重规划、回队列、过期清理这些逻辑就会各拿各的时间快照。
  */
static void AdvanceTrackedSamples(SortingStateMachine_t* sm, uint32_t now_tick) {
    float conveyor_speed;

    if (sm == NULL) {
        return;
    }

    conveyor_speed = Intercept_GetConveyorSpeed();
    SampleQueue_AdvancePendingToNow(&sm->sample_queue, conveyor_speed, now_tick);

    if (sm->has_current_sample &&
        (sm->work_state == WORK_STATE_PREMEASURE ||
         sm->work_state == WORK_STATE_TRACK)) {
        Intercept_AdvanceSampleToTime(&sm->current_sample, conveyor_speed, now_tick);
    }
}

/**
  * @brief  在状态机任务上下文内应用待生效的传送带速度
  * @note   换速前先把所有样品推进到 old_speed 下的 now_tick，再切换新速度。
  *         这样能保证速度切换点前后的位移账本连续，不会凭空多走或少走一截。
  */
static void ApplyPendingConveyorSpeedUpdate(SortingStateMachine_t* sm, uint32_t now_tick) {
    float old_speed;
    float new_speed;
    float speed_delta;
    float speed_ratio;

    if (sm == NULL || sm->conveyor_speed_update_pending == 0) {
        return;
    }

#if DUAL_ARM_FIX_ENABLE
    /* F4-b：用挂起瞬间冻结的旧值，不用现读的全局值（arm0 可能已改写） */
    old_speed = sm->pending_conveyor_old_speed_mm_s;
#else
    old_speed = Intercept_GetConveyorSpeed();
#endif
    new_speed = sm->pending_conveyor_speed_mm_s;

    SampleQueue_AdvancePendingToNow(&sm->sample_queue, old_speed, now_tick);
    if (sm->has_current_sample &&
        (sm->work_state == WORK_STATE_PREMEASURE ||
         sm->work_state == WORK_STATE_TRACK)) {
        Intercept_AdvanceSampleToTime(&sm->current_sample, old_speed, now_tick);
    }

#if DUAL_ARM_FIX_ENABLE
    /* F4-b：全局速度只由 arm0 写一次；arm1 仍用自己冻结的 old_speed 完成补推与重规划判定 */
    if (sm->arm_id == 0U) {
        Intercept_SetConveyorSpeed(new_speed);
    }
#else
    Intercept_SetConveyorSpeed(new_speed);
#endif
    sm->conveyor_speed_update_pending = 0;

    speed_delta = fabsf(new_speed - old_speed);
    speed_ratio = (old_speed > 0.0f) ? (speed_delta / old_speed) : 1.0f;
    if (sm->has_current_sample &&
        sm->work_state == WORK_STATE_TRACK &&
        (speed_delta >= TRACK_REPLAN_SPEED_DELTA_MM_S ||
         speed_ratio >= TRACK_REPLAN_SPEED_DELTA_RATIO)) {
        sm->track_replan_pending = 1;
    }
}

/**
  * @brief  更新TRACK动态超时
  * @note   这里的超时不是单纯拿 ETA 当 deadline，而是额外叠加下抓提前量和缓冲。
  *         否则慢皮带或临界重规划场景里，TRACK 很容易还没真正错过窗口就被提前判死。
  */
static void UpdateTrackTimeout(SortingStateMachine_t* sm, uint32_t eta_ms) {
    uint32_t pickup_lead_time_ms;

    if (sm == NULL) {
        return;
    }

    /* PICKUP进入后还要先稳定0.5秒再测距，这段确定性等待必须计入拦截提前量，
     * 否则样品到达拦截点时才开始等待，测距和下压会整体滞后。 */
    /* 竖板：PICKUP 一进拦截点就要**确定性地等满一次 settle**（由 EnterState 里的
     * RotationCtl_RearmSettle(sm->arm_id) 保证起算点 = 进 PICKUP 那一刻），这 1s 必须算进提前量，
     * 触发才会相应提前，否则下压会迟到约 1s（50mm/s 下 = 50mm）。
     * 横板不加（PF12 不变电平 → 无 settle 等待）。
     * ⚠️ 2026-10-01 教训：曾因"转动已提前到取料前、以为 settle 早就走完"而删掉本项，
     *    结果机器带载时样品出队偏晚 → PICKUP 处照样要等 settle → **抓取偏晚约 5cm**。 */
    pickup_lead_time_ms = (uint32_t)Intercept_GetZDescentTimeMs() +
                          PICKUP_MEASURE_DELAY_MS +
                          ((sm->current_sample.orientation_flag == 0U) ? ROTATION_Z_SETTLE_MS : 0U);
    sm->track_timeout_ms = eta_ms + pickup_lead_time_ms + 1000U;
    if (sm->track_timeout_ms < TIMEOUT_TRACK_MS) {
        sm->track_timeout_ms = TIMEOUT_TRACK_MS;
    }
}

/*
 * ============================= XY 参考校准子状态机 ==========================
 *
 * XYRef 不是主 work_state 的一部分，它是一条并行的“真值重建链”：
 * - 正式回零时，属于 HOMING 的前半段
 * - 自动维护时，只能在 RUNNING + IDLE + 队列空 的窗口偷偷跑
 *
 * 这里修的不是“去某个位置”，而是“把软件坐标重新钉回物理参考真值”。
 * 读这一段时重点盯住三步：
 * - SOFT_HOME: 先按软件坐标回 0
 * - SOFT_HOME_SETTLE: 给传感器一个静稳观察窗
 * - SLOW_SEARCH: 观察窗还没命中，才进入慢搜补找
 * ========================================================================
 */

static uint8_t XYRefInputIsActive(MotorAxis_t axis) {
    switch (axis) {
        case MOTOR_AXIS_X1:
            return XL9555_ReadPin(XL9555_BIT_X_RIGHT);   /* P03 - 臂1 X 外侧回零（11-20 由 P17 换入） */
        case MOTOR_AXIS_Y1:
            return XL9555_ReadPin(XL9555_BIT_Y_REF);     /* P16 - 臂1 Y 回零（11-20 由 P04 换入） */
        case MOTOR_AXIS_X2:
            return XL9555_ReadPin(XL9555_BIT_X2_RIGHT);  /* P02 - 臂2 X 外侧回零（11-21 12:22 位值改回 bit2） */
        case MOTOR_AXIS_Y2:
            return XL9555_ReadPin(XL9555_BIT_Y2_REF);    /* P13 - 臂2 Y 回零 */
        default:
            return 0U;
    }
}

static uint8_t XYRefInputIsStable(MotorAxis_t axis) {
    if (!XYRefInputIsActive(axis)) {
        return 0U;
    }

    osDelay(XY_REF_DEBOUNCE_MS);
    return XYRefInputIsActive(axis);
}

static uint16_t XYRefSearchRpm(MotorAxis_t axis) {
    return (MotorIsXAxis(axis)) ? X_REF_SEARCH_RPM : Y_REF_SEARCH_RPM;
}

static uint16_t XYRefDefaultRpm(MotorAxis_t axis) {
    /* 回零后恢复的生产速度 = 按距选速的基准速度（短距原速），
     * 与 Production_Motor_Init / SelectMoveSpeedPolicy 同口径；
     * Y 基准钉在 400（提速前钳位实跑值），不随上限抬高而变 */
    return (MotorIsXAxis(axis)) ? MOTOR_PROD_BASE_RPM_X : MOTOR_PROD_BASE_RPM_Y;
}

static void XYRefRestoreDefaultSpeeds(uint8_t arm) {
    Axis_ID_t x_id;
    Axis_ID_t y_id;
    if (arm >= ARM_COUNT) return;
    x_id = (Axis_ID_t)AxisOf(arm, MOTOR_AXIS_X1);
    y_id = (Axis_ID_t)AxisOf(arm, MOTOR_AXIS_Y1);
    Axis_SetSpeed_RPM(x_id, XYRefDefaultRpm(MOTOR_AXIS_X1));
    Axis_SetSpeed_RPM(y_id, XYRefDefaultRpm(MOTOR_AXIS_Y1));
    Axis_SetRampBoost(x_id, 0U);
    Axis_SetRampBoost(y_id, 0U);
}

static uint32_t* XYRefSoftHomeSettleTickPtr(SortingStateMachine_t* sm, MotorAxis_t axis) {
    if (sm == NULL) {
        return NULL;
    }

    /* 这两个 tick 只服务“软件回零完成后的静稳窗口”。
     * 不单独再造一套 X/Y 分支代码，统一靠 axis 映射到对应字段。 */
    return (axis == MOTOR_AXIS_X1) ?
           &sm->xy_ref_x_soft_home_settle_start_tick :
           &sm->xy_ref_y_soft_home_settle_start_tick;
}

static float XYRefExtendBudgetMm(MotorAxis_t axis) {
    return (MotorIsXAxis(axis)) ? X_REF_EXTEND_BUDGET_MM : Y_REF_EXTEND_BUDGET_MM;
}

/**
  * @brief  启动某一轴的正式 XY 回零链
  * @retval 1=已成功进入本轴回零流程, 0=启动失败
  * @note   先尝试“起点已在参考附近”的短路成功，其余情况统一进入
  *         soft-home -> 观察窗 -> 必要时慢搜找补 这条链。
  */
static uint8_t XYRefStartFormalHomeAxis(SortingStateMachine_t* sm, MotorAxis_t axis) {
    float current_pos = 0.0f;
    Motor_Status_t st;
    uint8_t* axis_state;
    uint8_t* refine_from_positive;
    uint32_t* settle_start_tick;
    MotorAxis_t gaxis;      /* 本地轴(X1/Y1) → 本实例所属臂的真实轴 */

    if (sm == NULL) {
        return 0U;
    }

    gaxis = AxisOf(sm->arm_id, axis);
    axis_state = (axis == MOTOR_AXIS_X1) ? &sm->xy_ref_x_state : &sm->xy_ref_y_state;
    refine_from_positive = (axis == MOTOR_AXIS_X1) ?
                           &sm->xy_ref_x_refine_from_positive :
                           &sm->xy_ref_y_refine_from_positive;
    settle_start_tick = XYRefSoftHomeSettleTickPtr(sm, axis);

    Production_Motor_GetPosition(gaxis, &current_pos);
    /* 仅“起始已稳定停在参考点附近”这一种短路场景允许在状态机内直接认零；
     * 运动过程中的命中提交统一走 EXTI + Task_SafetyMonitor 事件链。 */
    if (XYRefInputIsStable(gaxis) && fabsf(current_pos) <= XY_REF_NEAR_ZERO_TOLERANCE_MM) {
        Production_Motor_SetPosition(gaxis, 0.0f);
        Production_Motor_ClearResumeAxis(gaxis);
        if (settle_start_tick != NULL) {
            /* 起点直接短路成功时，明确把窗口 tick 清零，
             * 避免上一轮残留值让后面的人调试时看不懂。 */
            *settle_start_tick = 0U;
        }
        *axis_state = XY_REF_AXIS_DONE;
        return 1U;
    }

    /* 统一语义改为“先按软件账本回0，再按回零反方向做本地找补”。
     * 这里提前记住原本位于零点哪一侧，后续一旦200ms观察窗失败，
     * 就直接从软件0点朝另一侧做固定窗口慢搜。 */
    *refine_from_positive = (current_pos >= 0.0f) ? 1U : 0U;
    if (settle_start_tick != NULL) {
        /* 发起新一轮软件回零前先清零窗口 tick。
         * 这一步是为了保证“是否已进入200ms观察窗”只由当前轮状态决定，
         * 不受上一轮成功/失败/中止残留影响。 */
        *settle_start_tick = 0U;
    }
    /* 软回零主运动段钉住翻倍前的生产默认速度，不跟随生产提速；
     * 回零结束/中止时由 XYRefRestoreDefaultSpeeds() 统一恢复生产速度 */
    Axis_SetSpeed_RPM((Axis_ID_t)gaxis,
                      MotorIsXAxis(axis) ? XY_SOFT_HOME_SPEED_X_RPM : XY_SOFT_HOME_SPEED_Y_RPM);
    /* 清掉按距选速的加减速增强标志，软回零全程用原始加减速 */
    Axis_SetRampBoost((Axis_ID_t)gaxis, 0U);
    st = Production_Motor_Home(gaxis);
    if (st == MOTOR_OK || st == MOTOR_BUSY) {
        *axis_state = XY_REF_AXIS_SOFT_HOME;
        return 1U;
    }

    SortingStateMachine_RecordXYReferenceDiag(sm, gaxis, XY_REF_DIAG_WINDOW_MOVE_START_FAILED);
    *axis_state = XY_REF_AXIS_FAULT;
    return 0U;
}

/**
  * @brief  推进某一轴的正式 XY 回零链
  * @retval 1=本轴仍在正常推进或已完成, 0=本轴失败/中止
  * @note   这里本质是在跑一个小状态机：
  *         软件回零先把账本拉回近零，再给参考输入一个静稳观察窗，
  *         观察窗还没命中时才做小范围慢搜找补。
  */
static uint8_t XYRefAdvanceFormalHomeAxis(SortingStateMachine_t* sm, MotorAxis_t axis) {
    uint8_t* axis_state;
    uint8_t from_positive;
    uint32_t* settle_start_tick;
    float current_pos = 0.0f;
    float search_distance_mm;
    Motor_Status_t st;
    MotorAxis_t gaxis;      /* 本地轴(X1/Y1) → 本实例所属臂的真实轴 */

    if (sm == NULL) {
        return 0U;
    }

    gaxis = AxisOf(sm->arm_id, axis);
    axis_state = (axis == MOTOR_AXIS_X1) ? &sm->xy_ref_x_state : &sm->xy_ref_y_state;
    from_positive = (axis == MOTOR_AXIS_X1) ?
                    sm->xy_ref_x_refine_from_positive :
                    sm->xy_ref_y_refine_from_positive;
    settle_start_tick = XYRefSoftHomeSettleTickPtr(sm, axis);
    if (*axis_state == XY_REF_AXIS_DONE) {
        return 1U;
    }
    if (*axis_state == XY_REF_AXIS_FAULT || *axis_state == XY_REF_AXIS_ABORTED) {
        return 0U;
    }

    Production_Motor_GetPosition(gaxis, &current_pos);

    if (*axis_state == XY_REF_AXIS_SOFT_HOME) {
        if (!Production_Motor_IsReached(gaxis)) {
            /* 软件回零主运动还没结束，先等，不启动静稳窗口。 */
            return 1U;
        }

        if (settle_start_tick == NULL) {
            *axis_state = XY_REF_AXIS_FAULT;
            return 0U;
        }

        if (*settle_start_tick == 0U) {
            /* 这里是本轮 soft-home 到位后的“第一拍”：
             * 1. 先把软件坐标收口到0
             * 2. 清掉普通 Resume 语义，避免后续把参考校准误当成普通续跑
             * 3. 只记录观察窗起点，不立刻冲去找补
             *
             * 这正是这次补丁的核心：
             * 给机械停稳/光电延迟一个缓冲窗口，压住“刚到位但传感器慢半拍”造成的误找补。 */
            Production_Motor_SetPosition(gaxis, 0.0f);
            Production_Motor_ClearResumeAxis(gaxis);
            *settle_start_tick = osKernelGetTickCount();
            return 1U;
        }

        Production_Motor_GetPosition(gaxis, &current_pos);
        if (XYRefInputIsStable(gaxis)) {
            /* 观察窗内命中参考点，直接以当前零点收口成功，不再进入找补。 */
            *settle_start_tick = 0U;
            *axis_state = XY_REF_AXIS_DONE;
            return 1U;
        }

        if ((osKernelGetTickCount() - *settle_start_tick) < (XY_REF_SOFT_HOME_SETTLE_MS)) {
            /* 观察窗还没到期，继续等。
             * 这里保持 axis_state 仍是 XY_REF_AXIS_SOFT_HOME，
             * 是为了最小化改动，复用现有 SafetyMonitor 对 SOFT_HOME 的白名单放宽。 */
            return 1U;
        }

        /* 观察窗走完仍未命中时，直接从软件0点按回零反方向做一段固定窗口慢搜。
         * 不再先回同侧窗口边缘再横穿另一侧，避免把“安全小窗找补”做成大范围兜底。 */
        if (XYRefInputIsStable(gaxis)) {
            *settle_start_tick = 0U;
            *axis_state = XY_REF_AXIS_DONE;
            return 1U;
        }

        search_distance_mm = from_positive ? -XYRefExtendBudgetMm(axis) : XYRefExtendBudgetMm(axis);
        st = Production_Motor_StartXYReferenceSlowSearch(gaxis,
                                                         search_distance_mm,
                                                         XYRefSearchRpm(axis));
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            *settle_start_tick = 0U;
            *axis_state = XY_REF_AXIS_SLOW_SEARCH;
            return 1U;
        }

        *settle_start_tick = 0U;
        SortingStateMachine_RecordXYReferenceDiag(sm, gaxis, XY_REF_DIAG_SEARCH_MOVE_START_FAILED);
        *axis_state = XY_REF_AXIS_FAULT;
        return 0U;
    }

    if (*axis_state == XY_REF_AXIS_SLOW_SEARCH) {
        if (!Production_Motor_IsXYReferenceActive(gaxis)) {
            if (fabsf(current_pos) <= 0.01f) {
                *axis_state = XY_REF_AXIS_DONE;
                return 1U;
            }
            SortingStateMachine_RecordXYReferenceDiag(sm, gaxis, XY_REF_DIAG_ACTIVE_STATE_LOST);
            *axis_state = XY_REF_AXIS_FAULT;
            return 0U;
        }

        /* 轮询兜底：即使 XL9555 的 PC8 中断丢失，只要缓存中的限位电平稳定命中，
         * 仍然使用与中断路径相同的提交函数完成回零收口。 */
        if (Production_Motor_IsXYReferenceInSlowWindow(gaxis) &&
            XYRefInputIsStable(gaxis)) {
            if (Production_Motor_CommitXYReferenceHit(
                    gaxis,
                    0.0f,
                    Axis_GetCurrentPulses((Axis_ID_t)gaxis),
                    osKernelGetTickCount()) == MOTOR_OK) {
                *axis_state = XY_REF_AXIS_DONE;
                return 1U;
            }
            SortingStateMachine_RecordXYReferenceDiag(sm, gaxis, XY_REF_DIAG_COMMIT_FAILED);
            *axis_state = XY_REF_AXIS_FAULT;
            return 0U;
        }

        if (Production_Motor_IsReached(gaxis)) {
            (void)Production_Motor_CancelXYReferenceSearch(gaxis);
            SortingStateMachine_RecordXYReferenceDiag(sm, gaxis, XY_REF_DIAG_SEARCH_MISS);
            *axis_state = XY_REF_AXIS_FAULT;
            return 0U;
        }
    }

    return 1U;
}

/**
  * @brief  判断 X/Y 两轴正式回零链是否都已完成
  * @note   这里只看“流程状态是否 done”，不额外读 GPIO/位置，
  *         因为这些真值已经在各自轴状态机里收口过一遍了。
  */
static uint8_t XYRefFormalHomeCompleted(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 0U;
    }

    return (sm->xy_ref_x_state == XY_REF_AXIS_DONE &&
            sm->xy_ref_y_state == XY_REF_AXIS_DONE) ? 1U : 0U;
}

static void XYRefNoteProcessedSample(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    if (sm->xy_ref_processed_count_since_last_success < UINT32_MAX) {
        sm->xy_ref_processed_count_since_last_success++;
    }
}

/**
  * @brief  将当前样品按正常完成收账，并在需要时切入暂停回零
  * @note   这里统一复用 COVER 末尾的完成副作用，避免 PLACE 特例另抄半套逻辑。
  */
static void CompleteCurrentSampleAndHandlePause(SortingStateMachine_t* sm) {
    uint8_t completed_zone_id;
    uint8_t complete_reason = 0U;
    uint8_t index;

    if (sm == NULL || !sm->has_current_sample) {
        return;
    }

    completed_zone_id = sm->current_sample.zone_id;

    index = SampleQueue_FindByIdentifier(&sm->sample_queue,
                                         sm->current_sample_timestamp,
                                         sm->current_sample_sequence);
    if (index != 0xFF) {
        SampleData_t sample_snapshot;

        if (SampleQueue_PeekAt(&sm->sample_queue, index, &sample_snapshot) == 0) {
            completed_zone_id = sample_snapshot.zone_id;
        }

        SampleQueue_RemoveAt(&sm->sample_queue, index);
    }

    if (completed_zone_id >= 1U && completed_zone_id <= ZONE_SAMPLE_COUNT) {
        Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
    }

    ResetWorkSteps(sm);
    ClearCurrentSampleContext(sm);
    XYRefNoteProcessedSample(sm);
    if (sm->completed_samples_since_z_home < UINT16_MAX) {
        sm->completed_samples_since_z_home++;
    }

    if (!sm->pause_pending &&
        sm->completed_samples_since_z_home >= Z_ONLY_HOME_SAMPLE_INTERVAL) {
        sm->completed_samples_since_z_home = 0U;
        if (StartZOnlyHoming(sm)) {
            return;
        }
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return;
    }

    if (sm->pause_pending) {
        if (sm->vacuum_on) {
            VacuumOff(sm->arm_id);
            sm->vacuum_on = 0U;
        }

        sm->work_state = WORK_STATE_IDLE;
        sm->sys_state = SYS_STATE_STANDBY;
        SortingStateMachine_StartHoming(sm);
        return;
    }

    EnterState(sm, WORK_STATE_IDLE);
}

static void XYRefFinalizeSuccess(SortingStateMachine_t* sm, TickType_t now_tick) {
    if (sm == NULL) {
        return;
    }

    /* 成功后的收尾口径统一固定：
     * - 清掉 need_recalib
     * - 重置样品计数和空闲计时
     * - 恢复生产态默认速度
     * 避免把校准态的慢速/待维护标记遗留到正常生产。 */
    sm->xy_ref_active = 0U;
    sm->xy_ref_mode = XY_REF_MODE_NONE;
    sm->xy_ref_x_need_recalib = 0U;
    sm->xy_ref_y_need_recalib = 0U;
    sm->xy_ref_x_refine_from_positive = 1U;
    sm->xy_ref_y_refine_from_positive = 1U;
    /* 成功收尾后必须把窗口 tick 也清掉。
     * 否则下一轮校准即便状态已重置，调试时也会看到一个“看起来还在观察窗”的脏时间戳。 */
    sm->xy_ref_x_soft_home_settle_start_tick = 0U;
    sm->xy_ref_y_soft_home_settle_start_tick = 0U;
    sm->xy_ref_last_success_tick = (uint32_t)now_tick;
    sm->xy_ref_processed_count_since_last_success = 0U;
    sm->xy_ref_idle_armed_tick = (uint32_t)now_tick;
    sm->xy_ref_pending_abort_reason = XY_REF_ABORT_REASON_NONE;
    XYRefRestoreDefaultSpeeds(sm->arm_id);
}

/**
  * @brief  判断当前是否满足启动一次自动 XY 维护校准的空窗条件
  * @note   重点不是“够不够久”，而是“当前有没有别的事绝对不能打断”。
  *         所以它会把样品、暂停、人工调整、参考链等现场全排干净再放行。
  */
static uint8_t XYRefShouldStartAutoMaint(const SortingStateMachine_t* sm, TickType_t now_tick) {
    if (sm == NULL) {
        return 0U;
    }

    /* 二代机禁用自动维护校准：
     * 二代机使用角落回零建立坐标系，零点在分拣区域中心，
     * 自动维护会误触发移动到限位点（角落），导致生产中机器突然跑偏。
     * 如需重新校准坐标系，应通过上位机发送回零命令。 */
    (void)now_tick;  /* 消除未使用参数警告 */
    return 0U;

#if 0  /* 以下为一代机自动维护逻辑，二代机不再使用 */
    /* 自动维护只允许在“运行中但完全空闲”的窗口触发：
     * 没有当前样品、没有排队样品、没有暂停/复位/人工调整、也没有正在跑的参考链。 */
    if (sm->sys_state != SYS_STATE_RUNNING ||
        sm->work_state != WORK_STATE_IDLE ||
        sm->has_current_sample ||
        sm->pause_pending ||
        sm->reset_pending ||
        sm->vertical_adjust_pending ||
        sm->axis_adjust_pending ||
        sm->xy_ref_active ||
        SampleQueue_GetCount(&sm->sample_queue) != 0U) {
        return 0U;
    }

    if (sm->xy_ref_x_need_recalib || sm->xy_ref_y_need_recalib) {
        return 1U;
    }

    if (sm->xy_ref_processed_count_since_last_success >= XY_REF_PROCESSED_THRESHOLD) {
        return 1U;
    }

    if (sm->xy_ref_last_success_tick != 0U &&
        ((uint32_t)now_tick - sm->xy_ref_last_success_tick) >= (XY_REF_MAX_INTERVAL_MS)) {
        return 1U;
    }

    return 0U;
#endif
}

/**
  * @brief  判断当前是否允许进入手动调整场景
  * @note   手动调整只接受一个“完全干净的现场”：
  *         不能挂着样品、不能挂着自动维护、不能挂着 estop/homing 残留参考链。
  *         这里拦的几个特殊标志各有来头：
  *         - estop_deferred_pause_pending: 说明 ESTOP 前还有“当前样品收尾后暂停”的业务意图没兑现
  *         - formal_homing_restart_required: 说明正式回零链被打断，后面还欠一轮重启
  *         - estop_resume_safe_raise_pending / ZReferenceActive: 说明 Z 还有未收口的安全抬升或参考链
  *         这些东西只要还有一个没收完，人工调整进去就容易和恢复/回零链打架。
  */
static uint8_t IsManualAdjustSceneClear(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 0U;
    }

    if (sm->work_state != WORK_STATE_IDLE ||
        sm->has_current_sample ||
        SampleQueue_GetCount(&sm->sample_queue) != 0U ||
        sm->vacuum_on ||
        sm->vertical_adjust_pending ||
        sm->axis_adjust_pending ||
        sm->xy_ref_active ||
        sm->estop_deferred_pause_pending ||
        sm->formal_homing_restart_required ||
        sm->estop_resume_safe_raise_pending ||
        Production_Motor_IsZReferenceActive(sm->arm_id)) {
        return 0U;
    }

    return 1U;
}

/**
  * @brief  启动一次自动 XY 维护校准
  * @retval 1=已成功进入自动维护流程, 0=启动失败
  * @note   这里本质是“调度层”，不是完整事务管理器。
  *         它负责决定这轮是全量 X/Y 重跑，还是只补 need_recalib 的那一轴；
  *         但如果某轴启动失败，不会在这里强行回滚另一轴，而是交还给上层统一故障收口。
  */
static uint8_t XYRefStartAutoMaint(SortingStateMachine_t* sm) {
    uint8_t partial_recalib_only;
    uint8_t start_x;
    uint8_t start_y;

    if (sm == NULL) {
        return 0U;
    }

    /* 若某轴只是被中止/诊断打脏，则允许只补那一轴；
     * 否则按整套 X/Y 正式参考重新走一轮。 */
    partial_recalib_only = (sm->xy_ref_x_need_recalib || sm->xy_ref_y_need_recalib) ? 1U : 0U;
    start_x = partial_recalib_only ? sm->xy_ref_x_need_recalib : 1U;
    start_y = partial_recalib_only ? sm->xy_ref_y_need_recalib : 1U;

    SortingStateMachine_ClearXYReferenceDiag(sm);
    sm->xy_ref_active = 1U;
    sm->xy_ref_mode = XY_REF_MODE_AUTO_MAINT;
    sm->xy_ref_pending_abort_reason = XY_REF_ABORT_REASON_NONE;
    sm->xy_ref_x_state = XY_REF_AXIS_IDLE;
    sm->xy_ref_y_state = XY_REF_AXIS_IDLE;
    /* 自动维护和正式回零共用同一套 XY 引擎。
     * 每次起新一轮前都先清零观察窗 tick，避免上一轮未跑完的软回零窗口串进本轮。 */
    sm->xy_ref_x_soft_home_settle_start_tick = 0U;
    sm->xy_ref_y_soft_home_settle_start_tick = 0U;

    if (start_x) {
        if (!XYRefStartFormalHomeAxis(sm, MOTOR_AXIS_X1)) {
            return 0U;
        }
    } else {
        sm->xy_ref_x_state = XY_REF_AXIS_DONE;
    }

    if (start_y) {
        if (!XYRefStartFormalHomeAxis(sm, MOTOR_AXIS_Y1)) {
            return 0U;
        }
    } else {
        sm->xy_ref_y_state = XY_REF_AXIS_DONE;
    }

    return 1U;
}

/**
  * @brief  中止当前自动 XY 维护流程
  * @param  sm: 状态机上下文
  * @param  abort_reason: 中止原因
  * @note   Abort 的口径不是“一刀切全部打脏”：
  *         已经 DONE 的轴保留成果，未完成的轴才重新挂 need_recalib。
  *         这样做是为了下次空窗维护时尽量只补缺口，别每次都把整套 X/Y 再重走一遍。
  */
static void XYRefAbortAutoMaint(SortingStateMachine_t* sm, uint8_t abort_reason) {
    if (sm == NULL) {
        return;
    }

#if DUAL_ARM_FIX_ENABLE
    Production_Motor_StopArm(sm->arm_id);
#else
    Production_Motor_EmergencyStop();
#endif
    Production_Motor_ClearResume();

    if (sm->xy_ref_x_state != XY_REF_AXIS_DONE) {
        (void)Production_Motor_CancelXYReferenceSearch(SM_XAXIS(sm));
        sm->xy_ref_x_state = XY_REF_AXIS_ABORTED;
        sm->xy_ref_x_need_recalib = 1U;
    }

    if (sm->xy_ref_y_state != XY_REF_AXIS_DONE) {
        (void)Production_Motor_CancelXYReferenceSearch(SM_YAXIS(sm));
        sm->xy_ref_y_state = XY_REF_AXIS_ABORTED;
        sm->xy_ref_y_need_recalib = 1U;
    }

    sm->xy_ref_active = 0U;
    sm->xy_ref_mode = XY_REF_MODE_NONE;
    sm->xy_ref_idle_armed_tick = 0U;
    sm->xy_ref_pending_abort_reason = abort_reason;
    sm->xy_ref_x_refine_from_positive = 1U;
    sm->xy_ref_y_refine_from_positive = 1U;
    /* 自动维护被样品/急停等外部事件打断时，
     * 这轮 soft-home 观察窗口也随之作废，必须一起清掉。 */
    sm->xy_ref_x_soft_home_settle_start_tick = 0U;
    sm->xy_ref_y_soft_home_settle_start_tick = 0U;
    XYRefRestoreDefaultSpeeds(sm->arm_id);
}

/**
  * @brief  TRACK阶段尝试受控重规划
  * @retval 1=本轮已处理（含重新下发XY或失败退出）, 0=继续走后续逻辑
  * @note   这不是“每个周期都重算一遍”，而是在传送带速度变化已超过阈值时，
  *         才尝试把当前TRACK样品重新算一遍拦截点，并且受最小间隔/下压保护窗口双重约束。
  */
static uint8_t TryReplanTrack(SortingStateMachine_t* sm,
                              float current_x,
                              float current_y,
                              uint32_t now_tick) {
    InterceptPlan_t new_plan;
    uint8_t result;
    float target_dx;
    float target_dy;
    uint32_t pickup_lead_time_ms;

    if (sm == NULL || !sm->has_current_sample || sm->track_replan_pending == 0) {
        return 0;
    }

    if ((now_tick - sm->track_last_plan_tick_ms) < TRACK_REPLAN_MIN_INTERVAL_MS) {
        return 0;
    }

    /* gripper_x/y 需与机台系 intercept_x/y 同尺估 ETA；
     * current_x/current_y 保持账本系，后面 2536 附近的 dx 还要用它当减数 */
    float plan_gripper_x = SM_GRIPPER_MACHINE_X(sm, current_x);
    float plan_gripper_y = SM_GRIPPER_MACHINE_Y(sm, current_y);
    result = Intercept_Calculate(&sm->current_sample,
                                 now_tick,
                                 plan_gripper_x,
                                 plan_gripper_y,
                                 sm->arm_id,
                                 &new_plan);
    if (result != 0 || !new_plan.reachable) {
        AbortCurrentSample(sm, ERROR_INTERCEPT_FAIL, 2);
        return 1;
    }

    /* 竖板：PICKUP 一进拦截点就要**确定性地等满一次 settle**（由 EnterState 里的
     * RotationCtl_RearmSettle(sm->arm_id) 保证起算点 = 进 PICKUP 那一刻），这 1s 必须算进提前量，
     * 触发才会相应提前，否则下压会迟到约 1s（50mm/s 下 = 50mm）。
     * 横板不加（PF12 不变电平 → 无 settle 等待）。
     * ⚠️ 2026-10-01 教训：曾因"转动已提前到取料前、以为 settle 早就走完"而删掉本项，
     *    结果机器带载时样品出队偏晚 → PICKUP 处照样要等 settle → **抓取偏晚约 5cm**。 */
    pickup_lead_time_ms = (uint32_t)Intercept_GetZDescentTimeMs() +
                          PICKUP_MEASURE_DELAY_MS +
                          ((sm->current_sample.orientation_flag == 0U) ? ROTATION_Z_SETTLE_MS : 0U);
    target_dx = (float)new_plan.intercept_x - (float)sm->intercept_plan.intercept_x;
    target_dy = (float)new_plan.intercept_y - (float)sm->intercept_plan.intercept_y;

    if ((fabsf(target_dx) < TRACK_REPLAN_TARGET_DELTA_MM &&
         fabsf(target_dy) < TRACK_REPLAN_TARGET_DELTA_MM) ||
        new_plan.eta_ms <= (pickup_lead_time_ms + TRACK_REPLAN_GUARD_MS)) {
        sm->track_replan_pending = 0;
        sm->track_last_plan_tick_ms = now_tick;
        sm->intercept_plan.eta_ms = Intercept_CalculateSampleArrivalTime(
            &sm->current_sample,
            now_tick,
            (float)sm->intercept_plan.intercept_y
        );
        UpdateTrackTimeout(sm, sm->intercept_plan.eta_ms);
        return 0;
    }

    {
        float dx = SM_TARGET_ARM_X(sm, (float)new_plan.intercept_x) - current_x;
        float dy = SM_TARGET_ARM_Y(sm, (float)new_plan.intercept_y) - current_y;
        const float x_eps = 0.5f / PULSES_PER_MM_X;
        const float y_eps = 0.5f / PULSES_PER_MM_Y;
        uint8_t need_x = (fabsf(dx) >= x_eps);
        uint8_t need_y = (fabsf(dy) >= y_eps);

        if (need_x || need_y) {
            if (!TryStartXYMoveWithSafety(sm, dx, dy)) {
                return 0;
            }
        }
    }

    sm->intercept_plan = new_plan;
    UpdateTrackTimeout(sm, sm->intercept_plan.eta_ms);
    sm->track_last_plan_tick_ms = now_tick;
    sm->track_replan_pending = 0;
    return 1;
}

/**
  * @brief  状态机主循环
  * @note   这函数是整机唯一的大路由。每轮固定做三件事：
  *         1. 先应用皮带改速，并把样品推进到统一 now_tick
  *         2. 再按 sys_state 处理 ESTOP / ERROR / PAUSE / HOMING / STANDBY / RUNNING
  *         3. 只有 RUNNING 下，才继续按 work_state 推进具体工艺
  *
  *         所以后面某个子状态里看到的 current_sample、队列位置、ETA、超时口径，
  *         都默认已经被这一轮主循环预处理过一次。
  */
void SortingStateMachine_Run(SortingStateMachine_t* sm) {
    uint32_t now_tick;
    uint32_t reset_epoch = s_reset_all.epoch;

    if (sm == NULL) {
        return;
    }

    if (s_reset_all.requested || s_reset_all.cancelled ||
        s_reset_all.phase == RESET_ALL_PREPARING) return;

    if (StackDiag_MotionBlocked()) {
        if (sm->sys_state != SYS_STATE_ERROR) {
            EnterLatchedFault(sm, (ErrorCode_t)StackDiag_FaultCode());
        }
        return;
    }

#if INTER_ARM_ADMIT_ENABLE
    /* 每轮开始冻结两臂意图：freertos.c 的 for 从 arm=0 起、单任务串行，
     * arm=0 先执行故由它捕获；本轮两臂的准入判据都读同一份快照。 */
    if (sm->arm_id == 0U) {
        CaptureArmIntents();
    }
#endif

    now_tick = osKernelGetTickCount();
#if DUAL_ARM_FIX_ENABLE
    /* F5：灯/蜂鸣是全局 GPIO，两臂各写一次会互相覆盖；利用 for arm=0..1 串行，
     * 只在最后一个实例里收敛写一次（不动 freertos.c）。 */
    if (sm->arm_id == (uint8_t)(ARM_COUNT - 1U)) {
        TriLed_ApplyGlobal(now_tick);
        Buzzer_ApplyGlobal(now_tick);
    }
#else
    TriLed_Apply(sm, now_tick);
    ProcessNewMaterialBuzzer(sm, now_tick);
#endif
    ApplyPendingConveyorSpeedUpdate(sm, now_tick);
    AdvanceTrackedSamples(sm, now_tick);

    /* 系统状态检查 */
    if (sm->sys_state == SYS_STATE_ESTOP) {
        /* 急停状态下也要清理过期样品（传送带继续运动） */
        CleanupExpiredSamples(sm);
        ProcessVerticalAdjust(sm);
        ProcessAxisAdjust(sm);
        return;
    }

    if (sm->sys_state == SYS_STATE_ERROR) {
        /* 故障状态下也要清理过期样品（传送带继续运动） */
        CleanupExpiredSamples(sm);
        ProcessVerticalAdjust(sm);
        ProcessAxisAdjust(sm);
        return;
    }

    if (sm->sys_state == SYS_STATE_PAUSE) {
        /* 暂停状态下也要清理过期样品（传送带继续运动） */
        CleanupExpiredSamples(sm);

        /* 允许在暂停态执行一次性Z轴垂直调整 */
        ProcessVerticalAdjust(sm);
        ProcessAxisAdjust(sm);
        CheckRivalResumeReadyTimeout(sm);

        /* 不执行工作状态机 */
        return;
    }

    if (sm->sys_state == SYS_STATE_HOMING) {
        /* 回零状态下也要清理过期样品（传送带继续运动） */
        CleanupExpiredSamples(sm);

        if (sm->xy_safety_home_active) {
            if ((osKernelGetTickCount() - sm->xy_safety_home_start_tick) >= 10000U) {
                (void)Production_Motor_FaultZReferenceSearch(sm->arm_id);
                sm->xy_safety_home_active = 0U;
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }
            if (sm->homing_step == 0U) {
                Motor_Status_t prepare_status = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
                if (prepare_status == MOTOR_OK || prepare_status == MOTOR_BUSY) {
                    sm->homing_step = 1U;
                } else {
                    sm->xy_safety_home_active = 0U;
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                }
            } else if (sm->homing_step == 1U) {
                if (!Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
                    return;
                }
                if (Production_Motor_IsZUpperReferenceStable(sm->arm_id)) {
                    if (Production_Motor_FinalizeZReferencePosition(sm->arm_id, Z_REFERENCE_UPPER_MM) == MOTOR_OK) {
                        FinishXYSafetyHoming(sm);
                    } else {
                        sm->xy_safety_home_active = 0U;
                        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                    }
                    return;
                }
                {
                    Motor_Status_t z_start = Production_Motor_MoveZToUpperReferenceFormalCreep(sm->arm_id);
                    if (z_start == MOTOR_OK) {
                        sm->homing_step = 2U;
                    } else if (z_start != MOTOR_BUSY) {
                        (void)Production_Motor_FaultZReferenceSearch(sm->arm_id);
                        sm->xy_safety_home_active = 0U;
                        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                    }
                }
            } else if (sm->homing_step == 2U) {
                ZReferenceProgress_t z_progress = Production_Motor_AdvanceZReferenceMove(sm->arm_id);
                if (z_progress == Z_REF_PROGRESS_FAULT) {
                    sm->xy_safety_home_active = 0U;
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                } else if (z_progress == Z_REF_PROGRESS_DONE) {
                    FinishXYSafetyHoming(sm);
                }
            }
            return;
        }

        if (sm->z_only_homing_active) {
            /* 每完成指定数量样品后的维护回零：只推进Z轴，不触碰X/Y。 */
            if (sm->homing_step == 0U) {
                Motor_Status_t prepare_status = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
                if (prepare_status == MOTOR_OK || prepare_status == MOTOR_BUSY) {
                    sm->homing_step = 1U;
                } else {
                    sm->z_only_homing_active = 0U;
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                }
            } else if (sm->homing_step == 1U) {
                Motor_Status_t z_start;

                if (!Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
                    return;
                }

                /* 维护回零时物理参考点优先于累计的软件坐标。
                 * P05已经稳定有效就直接重新锚定Z=0，避免坐标轻微漂移被误报为故障。 */
                if (Production_Motor_IsZUpperReferenceStable(sm->arm_id)) {
                    if (Production_Motor_FinalizeZReferencePosition(sm->arm_id, Z_REFERENCE_UPPER_MM) == MOTOR_OK) {
                        FinishZOnlyHoming(sm);
                    } else {
                        sm->z_only_homing_active = 0U;
                        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                    }
                    return;
                }

                z_start = Production_Motor_MoveZToUpperReferenceFormalCreep(sm->arm_id);
                if (z_start == MOTOR_OK) {
                    sm->homing_step = 2U;
                } else if (z_start != MOTOR_BUSY) {
                    sm->z_only_homing_active = 0U;
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                }
            } else if (sm->homing_step == 2U) {
                ZReferenceProgress_t z_progress = Production_Motor_AdvanceZReferenceMove(sm->arm_id);
                if (z_progress == Z_REF_PROGRESS_FAULT) {
                    sm->z_only_homing_active = 0U;
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                } else if (z_progress == Z_REF_PROGRESS_DONE) {
                    FinishZOnlyHoming(sm);
                }
            }
            return;
        }

        /* 正式回零链固定分三段（Z 先行，先把垂直轴收到上参考安全高度）：
         * 1. Z 上参考收口（慢速爬行找 P05）
         * 2. X/Y 角落回零（向角落运动→传感器触发→锚定→移动到零点）
         * 3. 完成收口（侧链触发时延迟）
         * 任一环失败都直接转锁定故障，不做“半截自愈”。 */

        if (sm->homing_step == 0) {
            Motor_Status_t st;
            uint8_t z_upper_stable = Production_Motor_IsZUpperReferenceStable(sm->arm_id);
            if (sm->sys_state != SYS_STATE_HOMING || s_reset_all.cancelled ||
                s_reset_all.requested || s_reset_all.epoch != reset_epoch) return;

            /* 急停冻结后软件坐标可能与P05物理真值存在偏差。
             * 若上参考已经稳定有效，就直接重锚定Z=0，避免RESET反复报位置错误。 */
            if (z_upper_stable) {
                if (XL9555_ReadPin(SM_Z_BIT_LOWER(sm))) {
                    Production_Motor_SetZReferenceFaultReason(sm->arm_id, Z_REF_FAULT_BOTH_ACTIVE);
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                    return;
                }
                if (Production_Motor_FinalizeZReferencePosition(sm->arm_id, Z_REFERENCE_UPPER_MM) != MOTOR_OK) {
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                    return;
                }
                StartXYAfterZReady(sm, reset_epoch);
                return;
            }

            /* P05未触发时才慢速向上搜索；BUSY表示尚未成功启动参考搜索，留在本步骤重试。 */
            st = Production_Motor_MoveZToUpperReferenceHoming(sm->arm_id);
            if (sm->sys_state != SYS_STATE_HOMING || s_reset_all.cancelled ||
                s_reset_all.requested || s_reset_all.epoch != reset_epoch) return;
            if (st == MOTOR_OK) {
                sm->homing_step = 5U;
            } else if (st != MOTOR_BUSY) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        } else if (sm->homing_step == 1) {
            /* 第2段推进：轮询传感器触发，停轴锚定 */
            MotorAxis_t x_axis = AxisOf(sm->arm_id, MOTOR_AXIS_X1);
            MotorAxis_t y_axis = AxisOf(sm->arm_id, MOTOR_AXIS_Y1);
            uint8_t x_triggered = XYRefInputIsActive(x_axis);
            uint8_t y_triggered = XYRefInputIsActive(y_axis);
            uint8_t x_done = Production_Motor_IsReached(x_axis);
            uint8_t y_done = Production_Motor_IsReached(y_axis);

            /* 超时检查 */
            if ((osKernelGetTickCount() - sm->homing_sensor_start_tick) >= CORNER_HOME_TIMEOUT_MS) {
                Production_Motor_StopAxis(x_axis);
                Production_Motor_StopAxis(y_axis);
                sm->xy_ref_active = 0U;
                sm->xy_ref_mode = XY_REF_MODE_NONE;
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }

            /* 传感器触发 → 立刻停轴 + 锚定坐标为 0 */
            if (x_triggered && sm->xy_ref_x_state != XY_REF_AXIS_DONE) {
                Production_Motor_StopAxis(x_axis);
                Production_Motor_SetPosition(x_axis, 0.0f);
                sm->xy_ref_x_state = XY_REF_AXIS_DONE;
            }
            if (y_triggered && sm->xy_ref_y_state != XY_REF_AXIS_DONE) {
                Production_Motor_StopAxis(y_axis);
                Production_Motor_SetPosition(y_axis, 0.0f);
                sm->xy_ref_y_state = XY_REF_AXIS_DONE;
            }

            /* 两轴都完成 → 二段沿 X 朝机台中心回收，离开限位并留出安全间距 */
            if (sm->xy_ref_x_state == XY_REF_AXIS_DONE &&
                sm->xy_ref_y_state == XY_REF_AXIS_DONE) {
                SetXYCornerSecondStageMotionProfile(x_axis, y_axis);
                /* 回收方向与找限位相反：臂1 朝 -X（-900）、臂2 朝 +X（+900）；
                 * 两臂共用 CORNER_HOME_OFFSET_X_MM，按臂符号取反。
                 * 2026-11-18：回收距离 300→900mm（回零位置待实测确定，见 sm.h:67）。 */
                float x_backoff = (sm->arm_id == 0U) ? -CORNER_HOME_OFFSET_X_MM
                                                     :  CORNER_HOME_OFFSET_X_MM;
                Motor_Status_t mx = Production_Motor_MoveRelativeWithSpeed(x_axis, x_backoff,
                    CORNER_HOME_SPEED_Y_RPM);
                Motor_Status_t my;
                HomingMoveDiag(sm, 2U, x_axis, CORNER_HOME_SPEED_Y_RPM, mx);
                if (sm->sys_state != SYS_STATE_HOMING || s_reset_all.cancelled ||
                    s_reset_all.requested || s_reset_all.epoch != reset_epoch) return;
                if (mx != MOTOR_OK) {
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                    return;
                }
                my = Production_Motor_MoveRelativeWithSpeed(y_axis,
                    CORNER_HOME_OFFSET_Y_MM, CORNER_HOME_SPEED_Y_RPM);
                HomingMoveDiag(sm, 2U, y_axis, CORNER_HOME_SPEED_Y_RPM, my);
                if (sm->sys_state != SYS_STATE_HOMING || s_reset_all.cancelled ||
                    s_reset_all.requested || s_reset_all.epoch != reset_epoch) return;

                if (mx != MOTOR_OK || my != MOTOR_OK) {
                    sm->xy_ref_active = 0U;
                    sm->xy_ref_mode = XY_REF_MODE_NONE;
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                } else {
                    sm->homing_step = 2;
                }
            } else if ((x_done && sm->xy_ref_x_state != XY_REF_AXIS_DONE) ||
                       (y_done && sm->xy_ref_y_state != XY_REF_AXIS_DONE)) {
                /* 某轴到了软件限位但传感器没触发 → 失败 */
                Production_Motor_StopAxis(x_axis);
                Production_Motor_StopAxis(y_axis);
                sm->xy_ref_active = 0U;
                sm->xy_ref_mode = XY_REF_MODE_NONE;
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        } else if (sm->homing_step == 2) {
            /* 第3段：等待 XY 小退到位完成，整条回零链收口 */
            MotorAxis_t x_axis = AxisOf(sm->arm_id, MOTOR_AXIS_X1);
            MotorAxis_t y_axis = AxisOf(sm->arm_id, MOTOR_AXIS_Y1);
            if (Production_Motor_IsReached(x_axis) &&
                Production_Motor_IsReached(y_axis)) {
                /* 二段回收到位后把账本锚回 0：这个 0 代表“限位点朝中心 900mm 的停靠点”，
                 * 不是限位开关本身；两臂停靠点仍不重合，避免回零后相撞。
                 * 2026-11-18：300→900mm，回零位置待实测最终确定。 */
                Production_Motor_SetPosition(x_axis, 0.0f);
                Production_Motor_SetPosition(y_axis, 0.0f);
                Production_Motor_ClearResumeAxis(x_axis);
                Production_Motor_ClearResumeAxis(y_axis);
                sm->xy_ref_active = 0U;
                sm->xy_ref_mode = XY_REF_MODE_NONE;
                sm->xy_ref_last_success_tick = osKernelGetTickCount();
                sm->xy_ref_processed_count_since_last_success = 0U;
                sm->xy_ref_idle_armed_tick = sm->xy_ref_last_success_tick;
                sm->xy_ref_pending_abort_reason = XY_REF_ABORT_REASON_NONE;
                sm->xy_ref_x_need_recalib = 0U;
                sm->xy_ref_y_need_recalib = 0U;
                sm->formal_homing_restart_required = 0U;
                if (sm->sensor_triggered_motor_id != 0U) {
                    sm->homing_complete_delay_start_tick = osKernelGetTickCount();
                    sm->homing_step = 7U;
                } else {
                    FinishFormalHoming(sm);
                }
            }
        } else if (sm->homing_step == 5U) {
            /* 第1段推进：等待 Z 上参考闭环收口完成（慢速爬行），随后启动 XY 角落回零 */
            ZReferenceProgress_t z_progress = Production_Motor_ProcessZReferenceSearch(sm->arm_id);
        
            if (z_progress == Z_REF_PROGRESS_FAULT) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }
        
            if (z_progress == Z_REF_PROGRESS_DONE ||
                (!Production_Motor_IsZReferenceActive(sm->arm_id) && Production_Motor_IsReached(SM_ZAXIS(sm)))) {
                /* 上电、人工复位和报警自动恢复都从这里进入同一套 XY 回零动作。 */
                StartXYAfterZReady(sm, reset_epoch);
            }
        } else if (sm->homing_step == 7U) {
            /* 第3段收尾：侧链触发的延后处理 */
            uint32_t elapsed = osKernelGetTickCount() - sm->homing_complete_delay_start_tick;
        
            if (elapsed >= RIVAL_HOMING_COMPLETE_DELAY_MS) {
                FinishFormalHoming(sm);
            }
        }
        return;
    }

    /* STANDBY状态：待机期间继续清理过期样品（传送带继续运动） */
    if (sm->sys_state == SYS_STATE_STANDBY) {
        CleanupExpiredSamples(sm);
        ProcessVerticalAdjust(sm);
        ProcessAxisAdjust(sm);
        return;
    }

    if (ResetAllIsActive()) return;
    if (sm->sys_state != SYS_STATE_RUNNING) {
        /* 非运行状态，不执行工作状态机 */
        return;
    }

    /* ESTOP恢复后的续跑需要跨多个周期推进，尤其 Z 轴要先完成松闸准备。
     * 所以这里每轮都先 pump 一下 Resume，而不是假设 START 那一刻已经全恢复完。 */
    if (Production_Motor_Resume() != 0U) {
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return;
    }

    /* RUNNING状态：正常工作期间定期清理过期样品 */
    CleanupExpiredSamples(sm);

    /*
     * ESTOP恢复后，如果急停发生在PICKUP未吸住阶段，必须先把Z轴抬回安全位，
     * 再允许重新进入IDLE/TRACK。不能带着半蹲姿态直接去重新追样品。
     */
    if (ProcessEstopResumeSafeRaise(sm)) {
        return;
    }

    /* 检查状态超时（除了IDLE状态） */
    if (sm->work_state != WORK_STATE_IDLE) {
        if (CheckStateTimeout(sm)) {
            /* 超时已处理，直接返回 */
            return;
        }
    }

    /* 工作状态机 */
    switch (sm->work_state) {
        case WORK_STATE_IDLE:
            State_Idle(sm);
            break;

        case WORK_STATE_PREMEASURE:
            State_Premeasure(sm);
            break;

        case WORK_STATE_TRACK:
            State_Track(sm);
            break;

        case WORK_STATE_PICKUP:
            State_Pickup(sm);
            break;

        case WORK_STATE_MOVE:
            State_Move(sm);
            break;

        case WORK_STATE_PLACE:
            State_Place(sm);
            break;

        case WORK_STATE_GETFOAM:
            State_GetFoam(sm);
            break;

        case WORK_STATE_COVER:
            State_Cover(sm);
            break;

        default:
            EnterState(sm, WORK_STATE_IDLE);
            break;
    }
}

/*
 * ============================= 上位机命令入口 ===============================
 *
 * 这一段负责把协议包翻译成状态机动作：
 * - 先做 frame 长度和当前场景合法性判断
 * - 再回 ACK / ACKResult
 * - 最后才真正触发 Start/Pause/Reset/手调等动作
 *
 * 这样做的目的很直接：别一边回“已接受”，一边底层状态其实根本不允许执行。
 * ========================================================================
 */

/**
  * @brief  解析样品包的 ACK 结果
  * @note   这里只负责把 AddSample() 的返回值翻译成协议层 ACKResult，
  *         不直接发串口，让 ProcessCommand() 保持统一回复出口。
  */
static AckResultCode_t ResolveSampleDataAckResult(SortingStateMachine_t* sm, const UartFrame_t* frame) {
    VisionCoordinatePacket_t* packet;
    uint8_t add_result;

    if (sm == NULL || frame == NULL || frame->payload_len != sizeof(VisionCoordinatePacket_t)) {
        return ACK_RESULT_INVALID_PARAM;
    }

    /* 暂停及暂停恢复联动期间仍要接收视觉数据并存入样品队列。
     * 这些数据只入账，不会在 PAUSE 状态下启动机械动作。 */

    packet = (VisionCoordinatePacket_t*)frame->payload;

#ifdef DEBUG_ZONE_WATCH
    /* 滚动记录本臂最近两帧，供 Watch 同屏对比；按臂隔离避免两实例互相覆盖 */
    {
        uint8_t dbg_arm = (sm->arm_id < ARM_COUNT) ? sm->arm_id : 0U;
        g_dbg_zone_record[dbg_arm][0] = g_dbg_zone_record[dbg_arm][1];
        g_dbg_zone_record[dbg_arm][1].zone_id  = packet->zone_id;
        g_dbg_zone_record[dbg_arm][1].camera_x = packet->camera_x;
        g_dbg_zone_record[dbg_arm][1].orientation_flag = packet->orientation_flag;
        g_dbg_zone_frame_count[dbg_arm]++;
    }
#endif

    if (packet->new_material_flag > 1U) {
        return ACK_RESULT_INVALID_PARAM;
    }

    /* 旋转控制标志：只接受 0(横板)/1(竖板)，其余按参数错误处理 */
    if (packet->orientation_flag > 1U) {
        return ACK_RESULT_INVALID_PARAM;
    }

    add_result = SortingStateMachine_AddSample(sm, 
                                               packet->zone_id, 
                                               packet->camera_x,
                                               packet->orientation_flag);
    if (packet->new_material_flag != 0U && add_result != 2U && add_result != 3U) {
        StartNewMaterialBuzzer(sm);
    }
    if (add_result == 0U) {
        return ACK_RESULT_ACCEPTED;
    }
    if (add_result == 1U) {
        return ACK_RESULT_QUEUE_FULL;
    }
    if (add_result == 3U) {
        return ACK_RESULT_OUT_OF_RANGE;   /* 视野越界（|机台X|>500），不入队 */
    }
    return ACK_RESULT_INVALID_PARAM;
}

/**
  * @brief  解析 START 命令的 ACK 结果
  * @note   START 能不能受理，不只看 sys_state：
  *         - 手动调整忙时要拒绝
  *         - HOMING 过渡中要拒绝
  *         - 只有 STANDBY / PAUSE / ESTOP 这些“可起跑”态才会返回 ACCEPTED
  */
static AckResultCode_t ResolveStartAckResult(SortingStateMachine_t* sm, const UartFrame_t* frame) {
    if (sm == NULL) {
        return ACK_RESULT_INVALID_STATE;
    }

    if (frame == NULL || frame->payload_len != 0U) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (sm->vertical_adjust_pending || sm->axis_adjust_pending) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    if (IsRivalResumeBusyTransition(sm)) {
        return ACK_RESULT_BUSY_TRANSITION;
    }

    if (sm->sys_state == SYS_STATE_HOMING) {
        return ACK_RESULT_BUSY_TRANSITION;
    }

    if (sm->rival_resume_gate_pending != 0U &&
        sm->rival_resume_start_accepted == 0U &&
        sm->sys_state == SYS_STATE_PAUSE) {
        return ACK_RESULT_ACCEPTED;
    }

    if (sm->sys_state == SYS_STATE_STANDBY ||
        sm->sys_state == SYS_STATE_PAUSE ||
        sm->sys_state == SYS_STATE_ESTOP) {
        return ACK_RESULT_ACCEPTED;
    }

    return ACK_RESULT_INVALID_STATE;
}

/**
  * @brief  判断本实例是否应当为该命令回 ACK
  * @note   整机安全命令（急停/暂停）会放行所有实例执行，但 ACK 只由"被寻址实例"回；
  *         广播帧 0x00 两臂都回，各带自己的 dev_addr。
  *         这样单播 0x01 时不会凭空多出一条 0x02 的 ACK。
  */
static uint8_t ShouldSendCommandAck(const SortingStateMachine_t* sm,
                                    const UartFrame_t* frame) {
    if (sm == NULL || frame == NULL) {
        return 0U;
    }
    return (frame->address == 0x00U || frame->address == sm->dev_addr) ? 1U : 0U;
}

/**
  * @brief  从缓存读取两臂状态，回复一次整机心跳，不进行I2C读取
  */
HAL_StatusTypeDef SortingStateMachine_SendHeartbeatAll(SortingStateMachine_t *arms,
                                                       const UartFrame_t *frame) {
    HeartbeatArmSnapshot_t snapshot[ARM_COUNT];
    uint32_t primask;
    if (arms == NULL || frame == NULL) {
        return HAL_ERROR;
    }
    /* Copy only cached fields. Mapping and UART enqueue happen outside the lock. */
    primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t arm = 0U; arm < ARM_COUNT; arm++) {
        snapshot[arm].address = arms[arm].dev_addr;
        snapshot[arm].sys_state = (uint8_t)arms[arm].sys_state;
        snapshot[arm].homed = arms[arm].homed;
        snapshot[arm].last_error = (uint16_t)arms[arm].last_error;
    }
    __set_PRIMASK(primask);
    return Production_UART_SendHeartbeatAll(arms[0].huart, frame, snapshot, ARM_COUNT);
}

/* Engineering maintenance: wire values are signed micrometres, stored as mm.
 * Keep the state check and one-item commit in the same short critical section.
 * UART enqueue and all hardware I/O stay outside it. */
static int32_t Engineering_ReadI32LE(const uint8_t *data) {
    uint32_t raw = (uint32_t)data[0] | ((uint32_t)data[1] << 8U) |
                   ((uint32_t)data[2] << 16U) | ((uint32_t)data[3] << 24U);
    int32_t value;
    memcpy(&value, &raw, sizeof(value));
    return value;
}

static void Engineering_WriteI32LE(uint8_t *data, int32_t value) {
    uint32_t raw = (uint32_t)value;
    for (uint8_t i = 0U; i < 4U; i++) {
        data[i] = (uint8_t)(raw >> (i * 8U));
    }
}

static int32_t Engineering_GetValueUm(uint8_t id) {
    float value_mm = 0.0f;
    switch (id) {
        case ENGINEERING_PARAM_SENSOR_HEIGHT_ARM1:
        case ENGINEERING_PARAM_SENSOR_HEIGHT_ARM2:
            value_mm = g_zcfg[id - ENGINEERING_PARAM_SENSOR_HEIGHT_ARM1].sensor_height_offset_mm;
            break;
        case ENGINEERING_PARAM_PICKUP_EXTRA_ARM1:
        case ENGINEERING_PARAM_PICKUP_EXTRA_ARM2:
            value_mm = g_zcfg[id - ENGINEERING_PARAM_PICKUP_EXTRA_ARM1].pickup_extra_mm;
            break;
        case ENGINEERING_PARAM_FOAM_EXTRA_ARM1:
        case ENGINEERING_PARAM_FOAM_EXTRA_ARM2:
            value_mm = g_zcfg[id - ENGINEERING_PARAM_FOAM_EXTRA_ARM1].foam_extra_mm;
            break;
        case ENGINEERING_PARAM_CAMERA_OFFSET:
            value_mm = Intercept_GetCameraOffset();
            break;
        case ENGINEERING_PARAM_X_COMP_ARM1:
        case ENGINEERING_PARAM_X_COMP_ARM2:
            value_mm = Intercept_GetXCompensationMm(id - ENGINEERING_PARAM_X_COMP_ARM1);
            break;
        default:
            break;
    }
    return (int32_t)roundf(value_mm * 1000.0f);
}

static AckResultCode_t Engineering_ValidateValue(uint8_t id, int32_t value_um) {
    int32_t min_um = 0;
    int32_t max_um;
    if (id >= ENGINEERING_PARAM_SENSOR_HEIGHT_ARM1 && id <= ENGINEERING_PARAM_SENSOR_HEIGHT_ARM2) {
        max_um = 200000;
    } else if (id >= ENGINEERING_PARAM_PICKUP_EXTRA_ARM1 && id <= ENGINEERING_PARAM_FOAM_EXTRA_ARM2) {
        max_um = 50000;
    } else if (id == ENGINEERING_PARAM_CAMERA_OFFSET) {
        max_um = 2000000;
    } else if (id >= ENGINEERING_PARAM_X_COMP_ARM1 && id <= ENGINEERING_PARAM_X_COMP_ARM2) {
        min_um = -200000;
        max_um = 200000;
    } else {
        return ACK_RESULT_INVALID_PARAM;
    }
    if (value_um < min_um || value_um > max_um) {
        return ACK_RESULT_OUT_OF_RANGE;
    }
    /* SampleData_t.initial_y is int16 mm; reject fractions instead of silently truncating. */
    if (id == ENGINEERING_PARAM_CAMERA_OFFSET && value_um % 1000 != 0) {
        return ACK_RESULT_INVALID_PARAM;
    }
    return ACK_RESULT_ACCEPTED;
}

static AckResultCode_t Engineering_CheckIdle(void) {
    if (ResetAllIsActive()) {
        return ACK_RESULT_BUSY_TRANSITION;
    }
    for (uint8_t arm = 0U; arm < ARM_COUNT; arm++) {
        const SortingStateMachine_t *other = &g_state_machine[arm];
        if (other->sys_state != SYS_STATE_STANDBY && other->sys_state != SYS_STATE_PAUSE) {
            return ACK_RESULT_INVALID_STATE;
        }
        if (other->vertical_adjust_pending || other->axis_adjust_pending) {
            return ACK_RESULT_ADJUST_BUSY;
        }
        if (other->reset_pending || other->pause_pending || other->reset_safe_raise_pending ||
            other->estop_resume_safe_raise_pending || other->xy_ref_active ||
            other->rival_resume_start_accepted || other->conveyor_speed_update_pending ||
            Production_Motor_IsZReferenceActive(arm) ||
            Production_Motor_IsXYReferenceActive(SM_XAXIS(other)) ||
            Production_Motor_IsXYReferenceActive(SM_YAXIS(other))) {
            return ACK_RESULT_BUSY_TRANSITION;
        }
        /* No queued material may carry an old camera origin or cached descent. */
        if (other->work_state != WORK_STATE_IDLE || other->has_current_sample ||
            other->vacuum_on || SampleQueue_GetCount(&other->sample_queue) != 0U) {
            return ACK_RESULT_WORK_NOT_IDLE;
        }
        if (Axis_GetState(SM_XAXIS_ID(other)) != MOTOR_STATE_IDLE ||
            Axis_GetState(SM_YAXIS_ID(other)) != MOTOR_STATE_IDLE ||
            Axis_GetState(SM_ZAXIS_ID(other)) != MOTOR_STATE_IDLE ||
            !Production_Motor_IsReached(SM_XAXIS(other)) ||
            !Production_Motor_IsReached(SM_YAXIS(other)) ||
            !Production_Motor_IsReached(SM_ZAXIS(other))) {
            return ACK_RESULT_AXIS_NOT_READY;
        }
    }
    return ACK_RESULT_ACCEPTED;
}

static void Engineering_SetValueUm(uint8_t id, int32_t value_um) {
    float value_mm = (float)value_um / 1000.0f;
    switch (id) {
        case ENGINEERING_PARAM_SENSOR_HEIGHT_ARM1:
        case ENGINEERING_PARAM_SENSOR_HEIGHT_ARM2: {
            uint8_t arm = id - ENGINEERING_PARAM_SENSOR_HEIGHT_ARM1;
            if (g_zcfg[arm].sensor_height_offset_mm != value_mm) {
                SortingStateMachine_t *other = &g_state_machine[arm];
                g_zcfg[arm].sensor_height_offset_mm = value_mm;
                /* Next material must remeasure; old heights used the old sensor offset. */
                memset(other->zone_height_valid, 0, sizeof(other->zone_height_valid));
                other->place_distance_valid = 0U;
                other->place_height_refresh_pending = 0U;
                other->place_z_descent_mm = 0.0f;
                other->sample_place_z_descent_mm = 0.0f;
            }
            break;
        }
        case ENGINEERING_PARAM_PICKUP_EXTRA_ARM1:
        case ENGINEERING_PARAM_PICKUP_EXTRA_ARM2:
            g_zcfg[id - ENGINEERING_PARAM_PICKUP_EXTRA_ARM1].pickup_extra_mm = value_mm;
            break;
        case ENGINEERING_PARAM_FOAM_EXTRA_ARM1:
        case ENGINEERING_PARAM_FOAM_EXTRA_ARM2:
            g_zcfg[id - ENGINEERING_PARAM_FOAM_EXTRA_ARM1].foam_extra_mm = value_mm;
            break;
        case ENGINEERING_PARAM_CAMERA_OFFSET:
            Intercept_SetCameraOffset(value_mm);
            break;
        case ENGINEERING_PARAM_X_COMP_ARM1:
        case ENGINEERING_PARAM_X_COMP_ARM2:
            Intercept_SetXCompensationMm(id - ENGINEERING_PARAM_X_COMP_ARM1, value_mm);
            break;
        default:
            break;
    }
}

static void Engineering_ProcessCommand(SortingStateMachine_t *sm, const UartFrame_t *frame) {
    AckResultCode_t result = ACK_RESULT_INVALID_PARAM;
    /* One shared entry for both arms. Broadcasts and address2 are deliberately ignored. */
    if (sm->arm_id != 0U || frame->address != DEVICE_ADDRESS) {
        return;
    }
    if (frame->cmd == CMD_QUERY_ENGINEERING_PARAMS && frame->payload_len == 0U) {
        uint8_t reply[ENGINEERING_PARAMS_REPLY_LEN];
        reply[0] = ACK_RESULT_ACCEPTED;
        reply[1] = ENGINEERING_PARAMS_VERSION;
        reply[2] = ENGINEERING_PARAM_COUNT;
        taskENTER_CRITICAL();
        for (uint8_t i = 0U; i < ENGINEERING_PARAM_COUNT; i++) {
            uint8_t offset = 3U + i * ENGINEERING_PARAM_ENTRY_LEN;
            reply[offset] = i + 1U;
            Engineering_WriteI32LE(&reply[offset + 1U], Engineering_GetValueUm(i + 1U));
        }
        taskEXIT_CRITICAL();
        Production_UART_SendFrame(sm->huart, sm->dev_addr, frame->sequence,
                                  CMD_QUERY_ENGINEERING_PARAMS | 0x80U, reply, sizeof(reply));
        return;
    }
    if (frame->cmd == CMD_SET_ENGINEERING_PARAM && frame->payload_len == ENGINEERING_PARAM_ENTRY_LEN) {
        uint8_t id = frame->payload[0];
        int32_t value_um = Engineering_ReadI32LE(&frame->payload[1]);
        uint8_t reply[ENGINEERING_PARAM_SET_REPLY_LEN];
        result = Engineering_ValidateValue(id, value_um);
        if (result == ACK_RESULT_ACCEPTED) {
            taskENTER_CRITICAL();
            result = Engineering_CheckIdle();
            if (result == ACK_RESULT_ACCEPTED) {
                Engineering_SetValueUm(id, value_um);
                reply[0] = ACK_RESULT_ACCEPTED;
                reply[1] = ACK_STAGE_COMPLETED;
                reply[2] = id;
                Engineering_WriteI32LE(&reply[3], Engineering_GetValueUm(id));
            }
            taskEXIT_CRITICAL();
            if (result == ACK_RESULT_ACCEPTED) {
                Production_UART_SendFrame(sm->huart, sm->dev_addr, frame->sequence,
                                          CMD_SET_ENGINEERING_PARAM | 0x80U, reply, sizeof(reply));
                return;
            }
        }
    }
    Production_UART_SendACK(sm->huart, sm->dev_addr, frame->cmd, frame->sequence,
                            result, ACK_STAGE_COMPLETED);
}

/**
  * @brief  处理接收到的命令
  * @note   这是串口协议层到状态机的主入口。每个 case 都可以理解成：
  *         “这条命令允许在什么场景进来，先回什么 ACK，再驱动哪个状态机 API”。
  */
void SortingStateMachine_ProcessCommand(SortingStateMachine_t* sm, const UartFrame_t* frame) {
    if (sm == NULL || frame == NULL) {
        return;
    }

    if (frame->cmd == CMD_RESET_DEVICE && frame->address != 0x00U &&
        frame->address != g_state_machine[0].dev_addr &&
        frame->address != g_state_machine[1].dev_addr) return;
    if (frame->cmd == CMD_CONVEYOR_CONTROL && frame->address != 0x00U &&
        frame->address != g_state_machine[0].dev_addr &&
        frame->address != g_state_machine[1].dev_addr) return;

    /* 地址过滤（四代机双臂：臂1=0x01、臂2=0x02、0x00=广播）。
     * Q6 例外：急停/暂停是整机级安全命令（已拍板"一臂急停两臂同停"），
     * 即使上位机单播到某一臂，两个实例也必须各自进入 ESTOP/PAUSE。
     * 否则会出现：电机被全局 Production_Motor_EmergencyStop() 停掉，
     * 但另一臂 sys_state 仍是 RUNNING，下一 tick 由 ProcessResume 自动续跑。
     * 两个实例各执行一次完整现场裁决（队列/样品/回零上下文各自收口）；
     * 全局电机停对已停轴幂等（Axis_EmergencyStop 会清 target_pulses），
     * 且两臂都进 ESTOP 后本来就不应自动续跑，ClearResume 全清与语义一致。
     * 这两条命令的 ACK 由 ShouldSendCommandAck() 抑制，避免单播回两条。 */
    {
#if DUAL_ARM_FIX_ENABLE
        /* F4-a：0x40 也是整机级命令——真皮带与 g_conveyor_speed 都只有一份，
         * 单播时两实例也必须各自挂起本臂队列的换速，否则另一臂漏补推/漏重规划。 */
        uint8_t global_safety_cmd = (frame->cmd == CMD_RESET_DEVICE ||
                                      frame->cmd == CMD_EMERGENCY_STOP ||
                                     frame->cmd == CMD_PAUSE_PRODUCTION ||
                                     frame->cmd == CMD_CONVEYOR_CONTROL) ? 1U : 0U;
#else
        uint8_t global_safety_cmd = (frame->cmd == CMD_RESET_DEVICE ||
                                      frame->cmd == CMD_EMERGENCY_STOP ||
                                     frame->cmd == CMD_PAUSE_PRODUCTION) ? 1U : 0U;
#endif
        if (!global_safety_cmd &&
            frame->address != sm->dev_addr && frame->address != 0x00U) {
            return;
        }
    }

    switch (frame->cmd) {

        case CMD_QUERY_ENGINEERING_PARAMS:
        case CMD_SET_ENGINEERING_PARAM:
            Engineering_ProcessCommand(sm, frame);
            break;

        /* ---- 身份查询 ---- */
        case CMD_QUERY_IDENTITY:
        {
            /* payload = [0x00] + "型号|MCU|序列号|固件版本" UTF-8（不含\0） */
            const char* id_str = IDENTITY_STRING;
            uint16_t str_len = (uint16_t)strlen(id_str);
            uint8_t id_buf[1 + 64];
            id_buf[0] = 0x00;  /* result_code = 成功 */
            memcpy(&id_buf[1], id_str, str_len);
            Production_UART_SendFrame(sm->huart, sm->dev_addr, frame->sequence,
                                      CMD_QUERY_IDENTITY | 0x80,
                                      id_buf, 1 + str_len);
            break;
        }

        /* ---- 心跳 ----
         * 上位机对心跳应答走 _handle_status_payload，不走 _handle_command_ack。
         * 必须返回 result_code + 简要状态（state/homed/emergency/alarm），
         * 否则上位机认为格式无效，3 秒后判定通信断开。 */
        case CMD_HEARTBEAT:
        {
#if UART_RING_DIAG_ENABLE
            uart_ring_diag_heartbeat(sm->dev_addr, frame->sequence, CMD_HEARTBEAT);
#endif
            uint8_t hb_buf[6];
            hb_buf[0] = 0x00;  /* result_code = 成功 */
            hb_buf[1] = Production_UART_MapSystemState(sm->sys_state);
            hb_buf[2] = sm->homed;
            hb_buf[3] = (sm->sys_state == SYS_STATE_ESTOP) ? 1U : 0U;
            hb_buf[4] = 0x00;  /* alarm_code low byte */
            hb_buf[5] = 0x00;  /* alarm_code high byte */
            Production_UART_SendFrame(sm->huart, sm->dev_addr, frame->sequence,
                                      CMD_HEARTBEAT | 0x80, hb_buf, sizeof(hb_buf));
            break;
        }

        /* ---- 查询完整状态 ---- */
        case CMD_QUERY_FULL_STATUS:
            Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
            break;

        /* ---- 视觉坐标/样品数据 ----
         * 四代机双臂：视觉帧必须**单播**（0x01 或 0x02）。
         * 若上位机发广播 0x00，只允许臂1 入口处理一次，
         * 否则两臂各调一次 AddSample → 同一颗样品被入队两次。
         * 实际归属由 AddSample 内部按机台 X 再分派。 */
        case CMD_SEND_VISION_COORD: {
            if (frame->address == 0x00U && sm->arm_id != 0U) {
                break;
            }
            AckResultCode_t result = ResolveSampleDataAckResult(sm, frame);
            Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_SEND_VISION_COORD, frame->sequence,
                                    (uint8_t)result, ACK_STAGE_COMPLETED);
            break;
        }

        /* ---- 珍珠棉状态 ---- */
        case CMD_SET_FOAM_STATUS:
        {
            AckResultCode_t result = ACK_RESULT_INVALID_PARAM;
            /* 2026-11-16 区域规划：0x61 由 6B 改 5B（5 个物料区），用宏更抗后续改动。 */
            if (frame->payload_len == ZONE_SAMPLE_COUNT) {
                uint8_t valid = 1U;
                uint8_t i;
                for (i = 0U; i < ZONE_SAMPLE_COUNT; ++i) {
                    uint8_t value = frame->payload[i];
                    if ((value / 10U) != (uint8_t)(i + 1U) ||
                        (value % 10U) > 1U) {
                        valid = 0U;
                        break;
                    }
                }
                if (valid != 0U) {
                    for (i = 0U; i < ZONE_SAMPLE_COUNT; ++i) {
                        /* 状态0=不需要珍珠棉，状态1=需要珍珠棉 */
                        sm->zone_foam_required[i] = (frame->payload[i] % 10U) ? 1U : 0U;
                    }
                    result = ACK_RESULT_ACCEPTED;
                }
            }
            Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_SET_FOAM_STATUS, frame->sequence,
                                    (uint8_t)result, ACK_STAGE_COMPLETED);
            break;
        }
#if DUAL_ARM_FIX_ENABLE
        /* ---- 按区取消抓取（0x62，2026-11-17 §12.7 由 0B 改为 1B 按区）----
         * payload = 1B zone_id（1~ZONE_SAMPLE_COUNT）；非法区号/长度回 INVALID_PARAM。
         * 按臂业务操作：单播只作用于寻址臂、广播两臂各查各队列，不进 global_safety_cmd。
         * CancelCurrentPickup 按"该区最近一次"命中；若命中当前料且正对准/测距，先完成当前子动作再清理。
         * 队列 PENDING 料只删命中的该项；其它区域与该区后续新料不受影响。 */
        case CMD_CANCEL_PICKUP:
        {
            AckResultCode_t result;
            uint8_t zone;
            if (frame->payload_len != 1U) {
                result = ACK_RESULT_INVALID_PARAM;
            } else {
                zone = frame->payload[0];
                if (zone < 1U || zone > ZONE_SAMPLE_COUNT) {
                    result = ACK_RESULT_INVALID_PARAM;
                } else if (CancelCurrentPickup(sm, zone) == 0U) {
                    result = ACK_RESULT_INVALID_STATE;  /* 该区无料 */
                } else {
                    result = ACK_RESULT_ACCEPTED;
                }
            }
            Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_CANCEL_PICKUP, frame->sequence,
                                    (uint8_t)result, ACK_STAGE_COMPLETED);
            break;
        }
#endif
        case CMD_START_PRODUCTION:
            /* START 受理与对手机链路解耦：无论 ENABLE_RIVAL_LINK 与否都正常 ACK 并启动；
             * 仅对手机清报警通知（RIVAL_LINK_UART 为 NULL）仍由 ENABLE_RIVAL_LINK 门控 */
            {
                AckResultCode_t result = ResolveStartAckResult(sm, frame);
                Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_START_PRODUCTION, frame->sequence,
                                        (uint8_t)result, ACK_STAGE_COMPLETED);
                if (result == ACK_RESULT_ACCEPTED) {
#if ENABLE_RIVAL_LINK
                    RivalProtocol_SendClearAlarm(RIVAL_LINK_UART);
#endif
                    (void)SortingStateMachine_Start(sm);
                }
            }
            break;

        /* ---- 暂停生产（整机级：两臂同时，ACK 只由被寻址实例回） ---- */
        case CMD_PAUSE_PRODUCTION:
            if (IsRivalResumeBusyTransition(sm)) {
                if (ShouldSendCommandAck(sm, frame)) {
                    Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_PAUSE_PRODUCTION, frame->sequence,
                                            ACK_RESULT_BUSY_TRANSITION, ACK_STAGE_COMPLETED);
                }
                break;
            }
            {
                uint8_t pause_result = SortingStateMachine_Pause(sm);
                /* Pause 内部会主动推一条带本臂 dev_addr 的状态帧，两个实例各推一条，
                 * 上位机因此能看到两臂都进了 PAUSE；这里只抑制重复的命令 ACK。 */
                if (ShouldSendCommandAck(sm, frame)) {
                    Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_PAUSE_PRODUCTION, frame->sequence,
                                            (pause_result == 0U) ? ACK_RESULT_ACCEPTED : ACK_RESULT_INVALID_STATE,
                                            ACK_STAGE_COMPLETED);
                }
            }
            break;

        /* ---- 急停（整机级：两臂同时，ACK 只由被寻址实例回） ---- */
        case CMD_EMERGENCY_STOP:
            if (IsRivalResumeBusyTransition(sm)) {
                if (ShouldSendCommandAck(sm, frame)) {
                    Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_EMERGENCY_STOP, frame->sequence,
                                            ACK_RESULT_BUSY_TRANSITION, ACK_STAGE_COMPLETED);
                }
                break;
            }
            SortingStateMachine_EmergencyStop(sm);
            if (ShouldSendCommandAck(sm, frame)) {
                Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_EMERGENCY_STOP, frame->sequence,
                                        ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            }
            break;

        /* ---- 复位 ---- */
        case CMD_RESET_DEVICE:
            {
                /* One controller entry accepts the whole-machine reset and
                 * replies once, including when the host broadcasts to 0x00. */
                if (sm->arm_id != 0U) break;
                uint8_t result = SortingStateMachine_Reset(sm);
                Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_RESET_DEVICE,
                    frame->sequence, result == 0U ? ACK_RESULT_ACCEPTED : ACK_RESULT_INVALID_STATE,
                    result == 0U ? ACK_STAGE_ACCEPTED : ACK_STAGE_COMPLETED);
            }
            break;

        /* ---- 传送带控制 ---- */
        case CMD_CONVEYOR_CONTROL: {
            ConveyorControlPacket_t packet;
            uint8_t command_bytes[7U + sizeof(ConveyorControlPacket_t)];
            float speed_mm_s;
            AckResultCode_t result = ACK_RESULT_ACCEPTED;
#if DUAL_ARM_FIX_ENABLE
            /* One validated command, one hardware operation; update both tracking queues here. */
            if (sm->arm_id != 0U) {
                break;
            }
#endif
            if (frame->version != PROTOCOL_VERSION ||
                frame->payload_len != sizeof(ConveyorControlPacket_t)) {
                result = ACK_RESULT_INVALID_PARAM;
                goto conveyor_ack;
            }
            memcpy(&packet, frame->payload, sizeof(packet));
            /* Recheck the copied command at the authorization boundary, after RX parsing. */
            command_bytes[0] = frame->version;
            command_bytes[1] = frame->address;
            command_bytes[2] = (uint8_t)frame->sequence;
            command_bytes[3] = (uint8_t)(frame->sequence >> 8);
            command_bytes[4] = frame->cmd;
            command_bytes[5] = (uint8_t)frame->payload_len;
            command_bytes[6] = (uint8_t)(frame->payload_len >> 8);
            memcpy(&command_bytes[7], &packet, sizeof(packet));
            if (Production_UART_CalculateCRC(command_bytes, sizeof(command_bytes)) != frame->crc) {
                result = ACK_RESULT_INVALID_PARAM;
                goto conveyor_ack;
            }
            if (packet.direction_code > 2U) {
                result = ACK_RESULT_INVALID_PARAM;
                goto conveyor_ack;
            }
            /* Convert before taking absolute value, including INT32_MIN without integer overflow. */
            speed_mm_s = (float)packet.speed_um_s / 1000.0f;
            if (speed_mm_s < 0.0f) {
                speed_mm_s = -speed_mm_s;
            }
            if (packet.direction_code != 0U && speed_mm_s > 0.0f &&
                (speed_mm_s < MIN_CONVEYOR_SPEED || speed_mm_s > MAX_CONVEYOR_SPEED)) {
                result = ACK_RESULT_OUT_OF_RANGE;
                goto conveyor_ack;
            }
#if DUAL_ARM_FIX_ENABLE
            for (uint8_t arm = 0U; arm < ARM_COUNT; arm++) {
                if (IsRivalResumeBusyTransition(&g_state_machine[arm])) {
                    result = ACK_RESULT_BUSY_TRANSITION;
                    goto conveyor_ack;
                }
            }
#else
            if (IsRivalResumeBusyTransition(sm)) {
                result = ACK_RESULT_BUSY_TRANSITION;
                goto conveyor_ack;
            }
#endif
            if (Conveyor_Apply(packet.direction_code, speed_mm_s) != HAL_OK) {
                SortingStateMachine_ForceDirectionFault();
                result = ACK_RESULT_INVALID_STATE;
                goto conveyor_ack;
            }
            if (packet.direction_code == 1U && speed_mm_s > 0.0f) {
#if DUAL_ARM_FIX_ENABLE
                for (uint8_t arm = 0U; arm < ARM_COUNT; arm++) {
                    SortingStateMachine_SetConveyorSpeed(&g_state_machine[arm], speed_mm_s);
                }
#else
                SortingStateMachine_SetConveyorSpeed(sm, speed_mm_s);
#endif
            }
conveyor_ack:
#if DUAL_ARM_FIX_ENABLE
            if (frame->address == 0x00U) {
                for (uint8_t arm = 0U; arm < ARM_COUNT; arm++) {
                    Production_UART_SendACK(sm->huart, g_state_machine[arm].dev_addr,
                                            CMD_CONVEYOR_CONTROL, frame->sequence,
                                            (uint8_t)result, ACK_STAGE_COMPLETED);
                }
            } else {
                Production_UART_SendACK(sm->huart, frame->address, CMD_CONVEYOR_CONTROL,
                                        frame->sequence, (uint8_t)result, ACK_STAGE_COMPLETED);
            }
#else
            Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_CONVEYOR_CONTROL, frame->sequence,
                                    (uint8_t)result, ACK_STAGE_COMPLETED);
#endif
            break;
        }

        /* ---- 点动轴 (合并旧 VERTICAL/X/Y/ZONE_LIFT_ADJUST) ---- */
        case CMD_JOG_AXIS: {
            AckResultCode_t result = ACK_RESULT_INVALID_PARAM;
            if (frame->payload_len >= sizeof(JogAxisPacket_t)) {
                JogAxisPacket_t* pkt = (JogAxisPacket_t*)frame->payload;
                /* 单位转换: μm → mm, μm/s → mm/s */
                float distance_mm = (float)pkt->step_um / 1000.0f * pkt->direction;
                switch (pkt->axis_id) {
                    case 1: /* X */
                        result = RequestAxisAdjust(sm, MOTOR_AXIS_X1, distance_mm);
                        break;
                    case 2: /* Y */
                        result = RequestAxisAdjust(sm, MOTOR_AXIS_Y1, distance_mm);
                        break;
                    case 3: /* Z */
                        result = RequestVerticalAdjust(sm, distance_mm);
                        break;
                    default:
                        result = ACK_RESULT_INVALID_PARAM;
                        break;
                }
            }
            Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_JOG_AXIS, frame->sequence,
                                    (uint8_t)result, ACK_STAGE_COMPLETED);
            break;
        }

        /* ---- 单轴回零 ---- */
        case CMD_HOME_AXIS: {
            AckResultCode_t result = ACK_RESULT_INVALID_PARAM;
            if (frame->payload_len >= 1) {
                uint8_t axis_id = frame->payload[0];
                if (axis_id == 1 || axis_id == 2) {
                    /* X/Y 单轴回零 — 仅在 HOMING 或 PAUSE 状态下允许 */
                    if (sm->sys_state == SYS_STATE_HOMING ||
                        sm->sys_state == SYS_STATE_PAUSE) {
                        MotorAxis_t axis = (axis_id == 1) ? MOTOR_AXIS_X1 : MOTOR_AXIS_Y1;
                        uint8_t ok = XYRefStartFormalHomeAxis(sm, axis);
                        result = ok ? ACK_RESULT_ACCEPTED : ACK_RESULT_INVALID_STATE;
                    } else {
                        result = ACK_RESULT_INVALID_STATE;
                    }
                } else if (axis_id == 3) {
                    /* Z 轴回零 — Z 回零嵌入全轴流程，单独请求时启动全轴回零 */
                    if (sm->sys_state == SYS_STATE_STANDBY) {
                        uint8_t ok = SortingStateMachine_StartHoming(sm);
                        result = ok ? ACK_RESULT_ACCEPTED : ACK_RESULT_INVALID_STATE;
                    } else {
                        result = ACK_RESULT_INVALID_STATE;
                    }
                } else {
                    result = ACK_RESULT_INVALID_PARAM;
                }
            }
            Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_HOME_AXIS, frame->sequence,
                                    (uint8_t)result, ACK_STAGE_COMPLETED);
            break;
        }

        /* ---- 全轴回零 ---- */
        case CMD_HOME_ALL_AXES: {
            AckResultCode_t result = ACK_RESULT_INVALID_STATE;
            if (sm->sys_state == SYS_STATE_STANDBY) {
                uint8_t ok = SortingStateMachine_StartHoming(sm);
                result = ok ? ACK_RESULT_ACCEPTED : ACK_RESULT_INVALID_STATE;
            }
            Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_HOME_ALL_AXES, frame->sequence,
                                    (uint8_t)result, ACK_STAGE_COMPLETED);
            break;
        }

        /* ---- 停止所有轴 ---- */
        case CMD_STOP_ALL_AXES:
            Production_Motor_EmergencyStop();
            Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_STOP_ALL_AXES, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;

        /* ---- 设置数字输出 (stub) ---- */
        case CMD_SET_DIGITAL_OUTPUT:
            Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_SET_DIGITAL_OUTPUT, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;

        /* ---- 查询轴状态 (stub) ---- */
        case CMD_QUERY_AXIS_STATUS:
            Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_QUERY_AXIS_STATUS, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;

        /* ---- 查询 IO 状态 (stub) ---- */
        case CMD_QUERY_IO:
            Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_QUERY_IO, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;

        /* Independent raw direction stream; address 1 only, never broadcasts twice. */
        case CMD_DIRECTION_TRACE: {
            XL9555_TraceBatch_t batch;
            if (sm->arm_id != 0U || frame->address != DEVICE_ADDRESS) {
                break;
            }
            if (frame->payload_len > 1U ||
                (frame->payload_len == 1U && frame->payload[0] > 1U)) {
                Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_DIRECTION_TRACE,
                                        frame->sequence, ACK_RESULT_INVALID_PARAM, ACK_STAGE_COMPLETED);
                break;
            }
            if (frame->payload_len == 1U) {
                XL9555_TraceSetEnabled(frame->payload[0]);
            }
            XL9555_TracePeek(&batch, 0U);
            batch.message_type = 2U;
            Production_UART_SendFrame(sm->huart, sm->dev_addr, frame->sequence,
                                      CMD_DIRECTION_TRACE | 0x80U,
                                      (const uint8_t *)&batch, 24U);
            break;
        }

        /* Direction diagnostics are independent of optional RS485 tracing. */
        case CMD_QUERY_DIRECTION_DIAG: {
            XL9555_OutputDiag_t diag;
            if (frame->payload_len != 0U) {
                Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_QUERY_DIRECTION_DIAG,
                                        frame->sequence, ACK_RESULT_INVALID_PARAM, ACK_STAGE_COMPLETED);
                break;
            }
            XL9555_Output_GetDiag(&diag); /* RAM only: no I2C, no motion side effects */
            Production_UART_SendFrame(sm->huart, sm->dev_addr, frame->sequence,
                                      CMD_QUERY_DIRECTION_DIAG | 0x80U,
                                      (const uint8_t *)&diag, (uint16_t)sizeof(diag));
            break;
        }

        /* Snapshot only: sampling stays in the watchdog task, independent of UART load. */
        case CMD_QUERY_STACK_DIAG: {
            uint8_t page = (frame->payload_len == 0U) ? 0U : frame->payload[0];
            if (frame->payload_len > 1U || page > 1U) {
                Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_QUERY_STACK_DIAG,
                                        frame->sequence, ACK_RESULT_INVALID_PARAM, ACK_STAGE_COMPLETED);
                break;
            }
            if (page == 0U) {
                StackDiag_t diag;
                StackDiag_GetSnapshot(&diag);
                Production_UART_SendFrame(sm->huart, sm->dev_addr, frame->sequence,
                                          CMD_QUERY_STACK_DIAG | 0x80U,
                                          (const uint8_t *)&diag, (uint16_t)sizeof(diag));
            } else {
                StackDiagFault_t diag;
                StackDiag_GetFaultSnapshot(&diag);
                Production_UART_SendFrame(sm->huart, sm->dev_addr, frame->sequence,
                                          CMD_QUERY_STACK_DIAG | 0x80U,
                                          (const uint8_t *)&diag, (uint16_t)sizeof(diag));
            }
            break;
        }

#if UART_RING_DIAG_ENABLE
        /* ---- 查询 RS485 链路诊断（仅调试观测，不改变任何通讯行为） ---- */
        case CMD_QUERY_DIAG:
            {
                uart_ring_diag_t diag;
                if (uart_ring_get_diag(&diag) == HAL_OK) {
                    /* 小端序结构化上报，上位机按 uart_ring_diag_t 字段序解析。
                     * 应答命令码带 0x80 位（与心跳/身份应答一致），否则上位机
                     * _handle_frame 会当作无法匹配的命令码丢弃。 */
                    Production_UART_SendFrame(sm->huart, sm->dev_addr, frame->sequence,
                                              CMD_QUERY_DIAG | 0x80, (const uint8_t*)&diag,
                                              (uint16_t)sizeof(diag));
                } else {
                    Production_UART_SendACK(sm->huart, sm->dev_addr, CMD_QUERY_DIAG, frame->sequence,
                                            ACK_RESULT_INVALID_STATE, ACK_STAGE_COMPLETED);
                }
            }
            break;

        case CMD_QUERY_DIAG_TRACE:
            {
                /* USART2 history is shared by both arms; broadcast gets one reply. */
                if (frame->address == 0x00U && sm->arm_id != 0U) {
                    break;
                }
                Production_UART_SendDiagTrace(sm->huart, sm->dev_addr, frame);
            }
            break;
#endif

        default:
            break;
    }
}

/**
  * @brief  添加样品到队列
  * @note   满框检测由本臂 PLACE 复测堆高判定（g_zcfg[].stack_alarm_mm），旧侧链 0x77 已停用。
  *         满框只触发红灯/蜂鸣 60s 窗口 + 0xFE 事件上报，不中断生产，接着抓下一颗。
  * @note   这里做的是“入账”，不是立刻开始追踪。
  *         真正何时进入 TRACK，要等 IDLE 按 current_y 从队列里挑出最该先处理的那颗。
  */
uint8_t SortingStateMachine_AddSample(SortingStateMachine_t* sm,
                                      uint8_t zone_id,
                                      float camera_x,
                                      uint8_t orientation_flag) {
    if (sm == NULL) {
        return 1;
    }

    /* 固定区域：zone_id 仅 1~5 有效（2026-11-16 规划：5 物料区），一个ID对应一个固定区域 */
    if (ZoneManager_IsValidSampleZone(zone_id) == 0U) {
        return 2;
    }

    /* 创建样品数据 */
    SampleData_t sample;
    Intercept_CreateSampleData(&sample, zone_id, camera_x, orientation_flag, osKernelGetTickCount());

    /* 视野越界判定（🔴 2026-11-18 改值：有效半宽 550 → 570，视觉原点 363.5 → 0）。
     * 换算后的 sample.camera_x 已是机台系（现 = 视觉X + 0，2026-11-18 去负号），
     * |机台X| > 570 的物料不入队、不抓取、不外推，计入漏抓（Q7 同口径）。
     * 电气接通、A1/A2 标定后须对 A4/A5 实测重标；当前为电气未接时的临时值。 */
    if (sample.camera_x > VISION_MACHINE_X_LIMIT_MM ||
        sample.camera_x < -VISION_MACHINE_X_LIMIT_MM) {
        sm->last_error = ERROR_SAMPLE_LOST;
        return 3;   /* 内部约定：视野越界（ResolveSampleDataAckResult 译为 OUT_OF_RANGE） */
    }

    /* 四代机双臂样品分派：按**换算后的机台 X** 归属到对应臂。
     * camera_x > 0 → 臂1（+X 端），<= 0 → 臂2（−X 端），无死区。
     * 🔴 2026-11-19 反转（用户口径）：本判据原为 `camera_x < 0 → 臂1`，那是配旧公式
     *   `机台X = −camera_x + 363.5` 写的（旧公式下 机台X<0 ⟺ camera_x>363.5 → 臂1，
     *   与上位机方案 §0.3 一致）。11-18 去负号后公式改 `机台X = camera_x`，
     *   判据未同步翻转，导致与机械布局相反（臂1 限位在 +X 端 sm.c:1804、
     *   放置区 +900/+1200 zone_manager.c:41；臂2 镜像到 −900/−1200）。翻转后两臂各守半场、路径不交叉。
     *   详见技术文档 §10.15。0 点归臂2 保持不变。
     * 允许视觉数据从任一实例入口进来，这里统一转到正确的队列；
     * 转发后目标实例的 arm_id 已等于目标臂，不会再进本分支（无递归风险）。 */
    {
        uint8_t target_arm = (sample.camera_x > 0.0f) ? 0U : 1U;

        if (target_arm != sm->arm_id) {
            return SortingStateMachine_AddSample(&g_state_machine[target_arm],
                                                 zone_id,
                                                 camera_x,
                                                 orientation_flag);
        }
    }

    /* 入队 */
    if (SampleQueue_Push(&sm->sample_queue, &sample) != 0) {
        /* 队列已满：记录错误但不打断整机，也不上报0xCC触发上位机fault */
        sm->last_error = ERROR_QUEUE_FULL;
        return 1;  /* 返回队列满，但系统继续运行 */
    }

    return 0;
}

/**
  * @brief  开始工作
  * @note   START 的职责不是粗暴把 sys_state 改成 RUNNING，而是按当前现场裁决：
  *         - STANDBY / PAUSE 直接切 RUNNING
  *         - ESTOP 先判断能不能 Resume
  *         - 若正式 HOMING 曾被 ESTOP 打断，则必须先整轮重跑 HOMING
  */
uint8_t SortingStateMachine_Start(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 1;
    }
    if (ResetAllIsActive()) return 1U;

    /* 保存旧状态(用于判断是否从ESTOP恢复) */
    SystemState_t prev_state = sm->sys_state;

    /* 允许从 STANDBY、PAUSE 或 ESTOP 启动 */
    if (prev_state == SYS_STATE_STANDBY ||
        prev_state == SYS_STATE_PAUSE ||
        prev_state == SYS_STATE_ESTOP) {
        /* A new START never inherits idle time from before a pause/reset/ESTOP. */
        ClearFullHomeIdleTracking(sm);
        if (prev_state == SYS_STATE_PAUSE &&
            sm->rival_resume_gate_pending != 0U) {
            sm->rival_resume_start_accepted = 1U;
            sm->rival_resume_wait_start_tick = osKernelGetTickCount();
            NotifyHostLiftingStatus(sm);
            if (sm->rival_resume_ready_received != 0U) {
                ClearRivalResumeGate(sm);
                (void)CompletePauseResume(sm);
            }
            return 0;
        }

        if (prev_state == SYS_STATE_PAUSE) {
            (void)CompletePauseResume(sm);
            return 0;
        }

        sm->rival_resume_expected_motor_id = 0U;

        /* 如果从 ESTOP 恢复，先判定是否允许普通 Resume。
         * 若正式 HOMING 曾被打断，则必须先重走 HOMING，不能带着半截参考链直接 RUNNING。 */
        if (prev_state == SYS_STATE_ESTOP) {
            if (sm->formal_homing_restart_required) {
                sm->formal_homing_restart_required = 0U;
                sm->estop_deferred_pause_pending = 0U;
                /* ESTOP 打断正式 HOMING 后，START 的第一步只是重新跑完整回零链。
                 * 这轮 START 不会直接进入 RUNNING，因此这里借用 pause_pending
                 * 让回零完成后明确给上位机回一个 PAUSED 终态，避免前台只能靠超时猜。 */
                sm->pause_pending = 1U;
                sm->sys_state = SYS_STATE_STANDBY;
                SortingStateMachine_StartHoming(sm);
                return 0;
            }
            if (Production_Motor_Resume() != 0U) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return 0;
            }
            if (sm->estop_deferred_pause_pending) {
                sm->pause_pending = 1U;
                sm->estop_deferred_pause_pending = 0U;
            }
        }

        sm->sys_state = SYS_STATE_RUNNING;
        Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
        return 0;
    }

    return 1;
}

typedef struct {
    uint8_t last_pressed;
    uint8_t stable_pressed;
    uint32_t change_tick;
} PhysicalButtonState_t;

void SortingStateMachine_ProcessPhysicalButtons(SortingStateMachine_t* sm) {
    /* 启动/暂停/复位为整机级物理按键（启动P11/暂停P10/复位P12，两臂共用同一组 XL9555 输入）。
     * 不选臂：检测到一次按下，就对 g_state_machine[0..ARM_COUNT-1] 全部实例
     * 执行同一动作 —— 点启动两臂一起启动，点复位两臂一起复位。
     *
     * 防边沿丢失说明：
     * - 消抖状态只保留一份共享 static（三个按键各一份 last_pressed / stable_pressed），
     *   本函数在 freertos.c 的 10ms 周期里只被调用一次，靠「pressed 变化才刷新
     *   change_tick + 去抖期满才更新 stable」的标准边沿检测，不会丢按下沿、
     *   也不会在同一周期重复触发；
     * - 传入的 sm 仅作空指针防御，实际分发目标固定为两臂实例，不依赖调用者的 arm_id。 */
    static PhysicalButtonState_t buttons_state[3] = {{0U}};
    PhysicalButtonState_t* buttons[3];
    const uint16_t masks[3] = {
        XL9555_BIT_START_BUTTON,
        XL9555_BIT_PAUSE_BUTTON,
        XL9555_BIT_RESET_BUTTON
    };
    uint8_t pressed_event[3] = {0U, 0U, 0U};
    uint32_t now_tick;
    uint8_t i;

    if (sm == NULL) {
        return;
    }

    buttons[0] = &buttons_state[0];
    buttons[1] = &buttons_state[1];
    buttons[2] = &buttons_state[2];

    now_tick = osKernelGetTickCount();
    for (i = 0U; i < 3U; ++i) {
        uint8_t pressed = XL9555_ReadPin(masks[i]) ? 1U : 0U;

        if (pressed != buttons[i]->last_pressed) {
            buttons[i]->last_pressed = pressed;
            buttons[i]->change_tick = now_tick;
        }

        if (buttons[i]->stable_pressed != buttons[i]->last_pressed &&
            (now_tick - buttons[i]->change_tick) >= PHYSICAL_BUTTON_DEBOUNCE_MS) {
            buttons[i]->stable_pressed = buttons[i]->last_pressed;
            if (buttons[i]->stable_pressed != 0U) {
                pressed_event[i] = 1U;
            }
        }
    }

    /* 同一周期多键按下时按 RESET > PAUSE > START 处理，避免启动抢先执行。
     * 检测结果广播到全部臂实例，实现「点启动两臂启动、点复位两臂复位」。 */
    if (pressed_event[2] != 0U) {
        (void)SortingStateMachine_Reset(&g_state_machine[0]);
    } else if (pressed_event[1] != 0U) {
        for (i = 0U; i < ARM_COUNT; ++i) {
            (void)SortingStateMachine_Pause(&g_state_machine[i]);
        }
    } else if (pressed_event[0] != 0U) {
        for (i = 0U; i < ARM_COUNT; ++i) {
            (void)SortingStateMachine_Start(&g_state_machine[i]);
        }
    }
}

/**
  * @brief  暂停工作
  * @note   立即冻结各轴并保留 work_state、步骤号、当前样品和剩余位移；
  *         后续 START 从原步骤和剩余行程继续。
  */
uint8_t SortingStateMachine_Pause(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 1;
    }

    if (sm->sys_state == SYS_STATE_RUNNING) {
        /* 暂停只冻结当前现场：不清步骤、不丢当前样品、不触发回零。
         * EmergencyStop 会保存每个轴的剩余位移，START 再由 Resume 续跑。 */
        Production_Motor_EmergencyStop();
        ClearFullHomeIdleTracking(sm);
        sm->pause_enter_tick = osKernelGetTickCount();
        sm->sys_state = SYS_STATE_PAUSE;
        Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
        return 0;
    }

    return 1;
}

/**
  * @brief  恢复工作
  * @note   RESUME 只服务 PAUSE -> RUNNING 这条窄链路。
  *         真正的 ESTOP 恢复入口仍然是 START，而不是这个函数。
  */
uint8_t SortingStateMachine_Resume(SortingStateMachine_t* sm) {
    return SortingStateMachine_Start(sm);
}

/**
  * @brief  急停
  * @note   这是整文件里语义最重的入口之一。
  *         它不是简单“所有电机停掉”就完了，而是要现场裁决：
  *         - 当前有没有载荷
  *         - 当前样品还能不能回队列重追
  *         - Z 轴后续要不要 safe-raise
  *         - 正式 homing / 自动维护有没有被打断
  *         - 满框暂停上下文、sensor_triggered 是否要跨 ESTOP 保留
  */
void SortingStateMachine_EmergencyStop(SortingStateMachine_t* sm) {
    uint32_t now_tick;
    uint8_t had_payload;
    uint8_t pickup_without_payload;
    uint8_t premeasure_retrack;
    uint8_t track_move_retrack;
    uint8_t track_window_retrack;
    uint8_t retrack_requeued;
    uint8_t z_skip_motor_resume;
    uint8_t latch_deferred_pause;
    uint8_t preserve_zone_full_pause_context;
    uint8_t preserve_sensor_triggered;
    uint8_t xy_ref_interrupted;
    uint8_t formal_homing_interrupted;
    uint8_t auto_maint_interrupted;
    uint8_t place_restart_after_raise;
    uint8_t getfoam_restart_after_raise;
    uint8_t cover_restart_after_raise;
    uint8_t x_done_before_abort;
    uint8_t y_done_before_abort;

    if (sm == NULL) {
        return;
    }
    CancelResetAll();
    had_payload = HasCapturedPayload(sm);
    now_tick = osKernelGetTickCount();
    ClearFullHomeIdleTracking(sm);
    sm->pause_enter_tick = 0U;
    sm->homed = 0U;
    sm->auto_idle_home_resume_running = 0U;
    sm->z_only_homing_active = 0U;
    AbortRivalDeferredStateOnLower(sm);
    ClearRivalResumeGate(sm);
    pickup_without_payload = PickupCanRetrackAfterEstop(sm);
    premeasure_retrack = PremeasureCanRetrackAfterEstop(sm);
    track_move_retrack = TrackMoveInFlightCanRetrackAfterEstop(sm);
    track_window_retrack = TrackWindowCanRetrackAfterEstop(sm);
    retrack_requeued = 0U;
    z_skip_motor_resume = ZEstopShouldSkipMotorResume(sm);
    latch_deferred_pause = ShouldLatchDeferredPauseOnEstop(sm);
    preserve_zone_full_pause_context = ShouldPreserveZoneFullPauseContextOnEstop(sm);
    xy_ref_interrupted = (sm->xy_ref_active != 0U) ? 1U : 0U;
    formal_homing_interrupted = ((sm->sys_state == SYS_STATE_HOMING) ||
                                 (sm->xy_ref_mode == XY_REF_MODE_FORMAL_HOME) ||
                                 (sm->xy_ref_mode == XY_REF_MODE_CORNER_HOME)) ? 1U : 0U;
    preserve_sensor_triggered = (sm->sensor_triggered_motor_id != 0U &&
                                 (sm->pause_pending != 0U || formal_homing_interrupted)) ? 1U : 0U;
    auto_maint_interrupted = (sm->xy_ref_mode == XY_REF_MODE_AUTO_MAINT) ? 1U : 0U;
    place_restart_after_raise = PlaceDownstrokeShouldRestartAfterEstop(sm);
    getfoam_restart_after_raise = GetFoamDownstrokeShouldRestartAfterEstop(sm);
    cover_restart_after_raise = CoverDownstrokeShouldRestartAfterEstop(sm);
    x_done_before_abort = (sm->xy_ref_x_state == XY_REF_AXIS_DONE) ? 1U : 0U;
    y_done_before_abort = (sm->xy_ref_y_state == XY_REF_AXIS_DONE) ? 1U : 0U;

    /*
     * ESTOP语义：
     * 1. 已吸住载荷：保留现场，START后继续原步骤；
     * 2. PICKUP未吸住：样品仍在皮带上跑，不能原步骤续跑，回队列重追；
     * 3. TRACK等窗且XY已到位：当前样品回队列，恢复后重新追踪；
     * 4. 其他情况：保持当前最小现场，不引入额外回滚。
     */
    sm->estop_resume_safe_raise_pending = 0;
    sm->estop_resume_safe_raise_step = 0;
    sm->estop_restart_place_pending = 0;
    sm->estop_restart_getfoam_pending = 0;
    sm->estop_restart_cover_pending = 0;
    sm->estop_deferred_pause_pending = latch_deferred_pause;

    if (pickup_without_payload) {
        retrack_requeued = RequeueCurrentSampleForRetrack(sm, now_tick);
        if (retrack_requeued) {
            sm->estop_resume_safe_raise_pending = 1;
            sm->estop_resume_safe_raise_step = 0;
        }
    } else if (premeasure_retrack) {
        retrack_requeued = RequeueCurrentSampleForRetrack(sm, now_tick);
    } else if (track_move_retrack) {
        retrack_requeued = RequeueCurrentSampleForRetrack(sm, now_tick);
    } else if (track_window_retrack) {
        retrack_requeued = RequeueCurrentSampleForRetrack(sm, now_tick);
    } else if (place_restart_after_raise) {
        sm->estop_restart_place_pending = 1U;
        sm->estop_resume_safe_raise_pending = 1U;
        sm->estop_resume_safe_raise_step = 0U;
    } else if (getfoam_restart_after_raise) {
        sm->estop_restart_getfoam_pending = 1U;
        sm->estop_resume_safe_raise_pending = 1U;
        sm->estop_resume_safe_raise_step = 0U;
    } else if (cover_restart_after_raise) {
        sm->estop_restart_cover_pending = 1U;
        sm->estop_resume_safe_raise_pending = 1U;
        sm->estop_resume_safe_raise_step = 0U;
    }

    sm->sys_state = SYS_STATE_ESTOP;
    Production_Motor_EmergencyStop();
    /* 急停立即失效 COVER 蛙跳：Z 并行下降语义作废，恢复时统一走 safe raise 抬 Z。 */
    sm->cover_leapfrog_active = 0U;
#if DUAL_ARM_FIX_ENABLE
    Production_Motor_SetCoverLeapfrog(sm->arm_id, 0U);
#else
    Production_Motor_SetCoverLeapfrog(0U);
#endif
    /* 转动控制兜底：急停时确保 PF12 回到默认高电平 */
    RotationCtl_EnsureDefault(sm->arm_id);
    if (z_skip_motor_resume) {
        Production_Motor_ClearResumeAxis(SM_ZAXIS(sm));
    }
    if (pickup_without_payload && retrack_requeued) {
        (void)Production_Motor_CancelZReferenceSearch(sm->arm_id);
        Production_Motor_ClearResume();
    } else if (place_restart_after_raise) {
        (void)Production_Motor_CancelZReferenceSearch(sm->arm_id);
        Production_Motor_ClearResumeAxis(SM_ZAXIS(sm));
    } else if (getfoam_restart_after_raise) {
        (void)Production_Motor_CancelZReferenceSearch(sm->arm_id);
        Production_Motor_ClearResumeAxis(SM_ZAXIS(sm));
    } else if (cover_restart_after_raise) {
        (void)Production_Motor_CancelZReferenceSearch(sm->arm_id);
        Production_Motor_ClearResumeAxis(SM_ZAXIS(sm));
    } else if (retrack_requeued) {
        Production_Motor_ClearResume();
    }
    if (xy_ref_interrupted) {
        /* XY参考链被 ESTOP 打断后不能走普通 Resume：
         * 已完成的轴保留 DONE，未完成的轴打成 ABORTED；
         * 如果打断的是自动维护，再把 need_recalib 重新挂回去，等空闲后补校准。 */
        (void)Production_Motor_CancelXYReferenceSearch(SM_XAXIS(sm));
        (void)Production_Motor_CancelXYReferenceSearch(SM_YAXIS(sm));
        Production_Motor_ClearResume();
        XYRefRestoreDefaultSpeeds(sm->arm_id);
        sm->xy_ref_active = 0U;
        sm->xy_ref_mode = XY_REF_MODE_NONE;
        sm->xy_ref_x_state = x_done_before_abort ? XY_REF_AXIS_DONE : XY_REF_AXIS_ABORTED;
        sm->xy_ref_y_state = y_done_before_abort ? XY_REF_AXIS_DONE : XY_REF_AXIS_ABORTED;
        /* 急停会把本轮 XY 参考链整体中止，所以 soft-home 观察窗时间戳也必须一起作废。 */
        sm->xy_ref_x_soft_home_settle_start_tick = 0U;
        sm->xy_ref_y_soft_home_settle_start_tick = 0U;
        sm->xy_ref_pending_abort_reason = auto_maint_interrupted ?
                                          XY_REF_ABORT_REASON_ESTOP :
                                          XY_REF_ABORT_REASON_NONE;
        if (auto_maint_interrupted) {
            if (!x_done_before_abort) {
                sm->xy_ref_x_need_recalib = 1U;
            }
            if (!y_done_before_abort) {
                sm->xy_ref_y_need_recalib = 1U;
            }
            sm->xy_ref_idle_armed_tick = 0U;
        }
        sm->homing_step = 0U;
    }
    if (formal_homing_interrupted) {
        /* 正式 HOMING 被急停打断后，恢复前必须完整重走一轮，
         * 不允许从半截补找状态继续拼，省得把参考链搞成四不像。 */
        (void)Production_Motor_CancelZReferenceSearch(sm->arm_id);
        Production_Motor_ClearResume();
        sm->formal_homing_restart_required = 1U;
    }

    /* GETFOAM按停轴前快照判断；TRACK回队列时已自行关闭预吸附。 */
    if (!had_payload) {
        VacuumOff(sm->arm_id);
        sm->vacuum_on = 0;
    }

    /* ===== 清除pending标志(避免干扰) ===== */
    sm->pause_pending = 0;
    sm->reset_pending = 0;
    sm->vertical_adjust_pending = 0;
    sm->vertical_adjust_step = 0;
    sm->vertical_adjust_motor_delta_mm = 0.0f;
    sm->vertical_adjust_start_tick = 0U;
    sm->axis_adjust_pending = 0U;
    sm->axis_adjust_step = 0U;
    sm->axis_adjust_axis = MOTOR_AXIS_X1;
    sm->axis_adjust_delta_mm = 0.0f;
    sm->axis_adjust_start_tick = 0U;
    if (!preserve_sensor_triggered) {
        sm->sensor_triggered_motor_id = 0U;
    }
    if (!preserve_zone_full_pause_context) {
        ClearPauseContext(sm);
    }
    sm->reset_safe_raise_pending = 0;
    sm->reset_safe_raise_step = 0;

    Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
}

/**
  * @brief  复位
  * @note   RESET 的语义是“清掉当前故障现场，再走标准恢复链”，不是继续旧动作。
  *         所以这里会把当前样品、参考状态、调整状态、diag、pending 全部重清理一遍。
  */
static uint8_t ResetAllIsActive(void) {
    return (s_reset_all.requested || s_reset_all.cancelled ||
            s_reset_all.phase != RESET_ALL_IDLE) ? 1U : 0U;
}

static uint8_t ResetAllStillValid(uint32_t epoch) {
    return (!s_reset_all.cancelled && s_reset_all.epoch == epoch &&
            s_reset_all.phase != RESET_ALL_IDLE) ? 1U : 0U;
}

static uint8_t ResetAllSetPhase(ResetAllPhase_t phase, uint32_t epoch, uint32_t tick) {
    uint8_t changed = 0U;
    taskENTER_CRITICAL();
    if (ResetAllStillValid(epoch)) {
        s_reset_all.phase = phase;
        s_reset_all.phase_start_tick = tick;
        changed = 1U;
    }
    taskEXIT_CRITICAL();
    return changed;
}

static void CancelResetAll(void) {
    taskENTER_CRITICAL();
    if (ResetAllIsActive() && !s_reset_all.cancelled) {
        s_reset_all.cancelled = 1U;
        s_reset_all.requested = 0U;
        s_reset_all.epoch++;
    }
    taskEXIT_CRITICAL();
}

static void HomingMoveDiag(SortingStateMachine_t* sm, uint8_t stage,
                           MotorAxis_t axis, uint16_t rpm, Motor_Status_t status) {
    char buf[112];
    snprintf(buf, sizeof(buf), "[HOME DBG] arm=%u stage=%u axis=%u rpm=%u ret=%u\r\n",
             (unsigned)sm->arm_id + 1U, (unsigned)stage, (unsigned)axis,
             (unsigned)rpm, (unsigned)status);
    Shell_Print(buf);
}

static void StartXYAfterZReady(SortingStateMachine_t* sm, uint32_t epoch) {
    if (sm->sys_state != SYS_STATE_HOMING) return;
    if (ResetAllIsActive()) {
        if (!ResetAllStillValid(epoch) || s_reset_all.phase != RESET_ALL_RAISE_Z) return;
        s_reset_all.z_ready_mask |= (uint8_t)(1U << sm->arm_id);
        sm->homing_step = 6U; /* All Z up, then XY1 followed by XY2. */
        return;
    }
    (void)StartXYCornerHoming(sm);
}

/* RAM-only guard called immediately before enabling homing PWM. */
uint8_t SortingStateMachine_CanStartHomingAxis(MotorAxis_t axis) {
    uint8_t arm;
    SortingStateMachine_t* sm;
    if (axis >= MOTOR_AXIS_MAX || s_reset_all.requested || s_reset_all.cancelled) return 0U;
    arm = (axis >= MOTOR_AXIS_X2) ? 1U : 0U;
    sm = &g_state_machine[arm];
    if (sm->sys_state != SYS_STATE_HOMING) return 0U;
    if (MotorIsZAxis(axis)) {
        return (!ResetAllIsActive() || s_reset_all.phase == RESET_ALL_RAISE_Z) ? 1U : 0U;
    }
    if (sm->xy_ref_mode != XY_REF_MODE_CORNER_HOME) return 0U;
    return (!ResetAllIsActive() ||
            (s_reset_all.phase == RESET_ALL_HOME_XY1 && arm == 0U) ||
            (s_reset_all.phase == RESET_ALL_HOME_XY2 && arm == 1U)) ? 1U : 0U;
}

uint8_t SortingStateMachine_Reset(SortingStateMachine_t* sm) {
    uint8_t requested = 0U;
    if (sm == NULL) return 1U;
    taskENTER_CRITICAL();
    if (!ResetAllIsActive() || s_reset_all.cancelled) {
        s_reset_all.requested = 1U;
        s_reset_all.cancelled = 0U;
        s_reset_all.automatic = 0U;
        s_reset_all.epoch++;
        requested = 1U;
    } else {
        /* Explicit RESET wins over idle homing: complete this round in PAUSE. */
        requested = s_reset_all.automatic ? 2U : 0U;
        s_reset_all.automatic = 0U;
    }
    taskEXIT_CRITICAL();
    if (requested != 0U) {
        Shell_Print((requested == 1U) ? "[RESET ALL] requested: explicit RESET\r\n" :
                                       "[RESET ALL] explicit RESET merged into AUTO HOME\r\n");
    }
    return 0U; /* Accepted (including an in-flight duplicate), not completed. */
}

static void PrepareResetArm(SortingStateMachine_t* sm, uint32_t epoch) {
    ClearFullHomeIdleTracking(sm);
    if (sm->sys_state == SYS_STATE_ERROR) {
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
        sm->new_material_buzzer_off_tick = 0U;
    }

    /* 复位必须完整回零，不能沿用此前回零失败留下的人工确认捷径。 */
    sm->homed = 0U;
    ClearResetRetryConfirmFlag(sm);
    ClearRivalResumeGate(sm);
    /* 关闭真空 */
    VacuumOff(sm->arm_id);
    sm->vacuum_on = 0;

    /* 丢弃故障现场正在处理的样品，避免复位后残留PROCESSING僵尸项 */
    if (sm->has_current_sample) {
        (void)RemoveCurrentSampleFromQueue(sm, NULL);
    }

    /* RESET 的口径是“清掉当前故障现场，然后重新走标准回零”。
     * 这里故意做重清理，宁可啰嗦，也别把上一轮故障链的 pending/diag/校准状态带过去。 */
    sm->work_state = WORK_STATE_IDLE;
    ClearCurrentSampleContext(sm);
    sm->cover_leapfrog_active = 0U;
    sm->cover_leapfrog_advanced_mm = 0.0f;
#if DUAL_ARM_FIX_ENABLE
    Production_Motor_SetCoverLeapfrog(sm->arm_id, 0U);
#else
    Production_Motor_SetCoverLeapfrog(0U);
#endif
    Production_Motor_ClearZSpeedEx(sm->arm_id);
    sm->last_error = ERROR_NONE;
    sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
    sm->z_ref_last_fault_tick = 0U;
    Production_Motor_SetZReferenceFaultReason(sm->arm_id, Z_REF_FAULT_NONE);
#if DUAL_ARM_FIX_ENABLE
    Production_Motor_ClearXYLimitFault(sm->arm_id);
#else
    Production_Motor_ClearXYLimitFault();
#endif
    /* 限位报警会切断 X/Y 使能；复位清除锁存后必须恢复使能，
     * 否则 Z 能回升但 XY 回零启动会直接返回 MOTOR_NOT_ENABLED。 */
    Axis_Enable(SM_XAXIS_ID(sm));
    Axis_Enable(SM_YAXIS_ID(sm));
    ClearFaultDetailSnapshot(sm);

    /* 重置所有步骤计数器 */
    ResetWorkSteps(sm);

    /* 设置复位待处理标志 */
    sm->reset_pending = 1;

    /* 清除pause_pending(避免干扰) */
    sm->pause_pending = 0;
    sm->pause_enter_tick = 0U;
    sm->estop_deferred_pause_pending = 0;
    ClearPauseContext(sm);
    sm->vertical_adjust_pending = 0;
    sm->vertical_adjust_step = 0;
    sm->vertical_adjust_motor_delta_mm = 0.0f;
    sm->vertical_adjust_start_tick = 0U;
    sm->axis_adjust_pending = 0U;
    sm->axis_adjust_step = 0U;
    sm->axis_adjust_axis = MOTOR_AXIS_X1;
    sm->axis_adjust_delta_mm = 0.0f;
    sm->axis_adjust_start_tick = 0U;
    (void)Production_Motor_CancelXYReferenceSearch(SM_XAXIS(sm));
    (void)Production_Motor_CancelXYReferenceSearch(SM_YAXIS(sm));
    (void)Production_Motor_CancelZReferenceSearch(sm->arm_id);
    sm->xy_ref_active = 0U;
    /* 与上电初始化保持一致：正式回零启动前不预置 XY 回零子状态。 */
    sm->xy_ref_mode = XY_REF_MODE_NONE;
    sm->xy_ref_x_state = XY_REF_AXIS_IDLE;
    sm->xy_ref_y_state = XY_REF_AXIS_IDLE;
    sm->xy_ref_x_need_recalib = 0U;
    sm->xy_ref_y_need_recalib = 0U;
    sm->xy_ref_x_refine_from_positive = 1U;
    sm->xy_ref_y_refine_from_positive = 1U;
    /* RESET 的目标是“清现场再重走正式回零”，
     * 所以前一轮 soft-home 观察窗无论跑到哪一步，都不能带进 RESET 之后的新链路。 */
    sm->xy_ref_x_soft_home_settle_start_tick = 0U;
    sm->xy_ref_y_soft_home_settle_start_tick = 0U;
    sm->xy_ref_processed_count_since_last_success = 0U;
    sm->xy_ref_idle_armed_tick = 0U;
    sm->xy_ref_pending_abort_reason = XY_REF_ABORT_REASON_NONE;
    SortingStateMachine_ClearXYReferenceDiag(sm);
    sm->sensor_triggered_motor_id = 0U;
    sm->homing_complete_delay_start_tick = 0U;
    sm->formal_homing_restart_required = 0;
    sm->estop_resume_safe_raise_pending = 0;
    sm->estop_resume_safe_raise_step = 0;
    sm->estop_restart_place_pending = 0;
    sm->estop_restart_getfoam_pending = 0;
    sm->estop_restart_cover_pending = 0;

    /* ESTOP may preempt cleanup; never overwrite its terminal state afterwards. */
    taskENTER_CRITICAL();
    if (!ResetAllStillValid(epoch)) {
        taskEXIT_CRITICAL();
        return;
    }
    sm->xy_safety_home_active = 0U;
    sm->z_only_homing_active = 0U;
    sm->auto_idle_home_resume_running = 0U;
    sm->sys_state = SYS_STATE_STANDBY;
    taskEXIT_CRITICAL();

    /* 与上电自动回零完全走同一入口：homing_step=0 时先找 Z 上参考，
     * Z 完成后再由正式 HOMING 分支启动 X/Y 角落回零。 */
    sm->reset_safe_raise_pending = 0;
    sm->reset_safe_raise_step = 0;

}

static void AbortResetAll(void) {
    uint8_t arm;
    uint8_t fault = 0U;
    uint8_t automatic;
    uint32_t epoch;
    taskENTER_CRITICAL();
    /* A newer explicit reset must be prepared on the next cycle, not discarded. */
    if (s_reset_all.requested) {
        taskEXIT_CRITICAL();
        return;
    }
    s_reset_all.cancelled = 1U;
    epoch = s_reset_all.epoch;
    automatic = s_reset_all.automatic;
    taskEXIT_CRITICAL();
    for (arm = 0U; arm < ARM_COUNT; arm++) {
        if (g_state_machine[arm].sys_state == SYS_STATE_ERROR) fault = 1U;
    }
    Production_Motor_EmergencyStop();
    Production_Motor_ClearResume();
    for (arm = 0U; arm < ARM_COUNT; arm++) {
        SortingStateMachine_t* sm = &g_state_machine[arm];
        if (s_reset_all.requested || s_reset_all.epoch != epoch) return;
        ClearFullHomeIdleTracking(sm);
        (void)Production_Motor_CancelXYReferenceSearch(SM_XAXIS(sm));
        (void)Production_Motor_CancelXYReferenceSearch(SM_YAXIS(sm));
        (void)Production_Motor_CancelZReferenceSearch(arm);
        sm->homed = 0U;
        sm->reset_pending = 0U;
        sm->homing_step = 0U;
        sm->xy_ref_active = 0U;
        sm->xy_ref_mode = XY_REF_MODE_NONE;
        if (fault) {
            if (sm->sys_state != SYS_STATE_ERROR)
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        } else {
            /* The actual ESTOP command has already stopped both axes. Do not
             * cancel a newer reset request by re-entering the command handler. */
            sm->sys_state = SYS_STATE_ESTOP;
            Production_UART_SendSysState(sm->huart, sm->dev_addr,
                (uint8_t)SYS_STATE_ESTOP, 0U, 0U);
        }
    }
    taskENTER_CRITICAL();
    if (s_reset_all.epoch == epoch && !s_reset_all.requested) {
        s_reset_all.phase = RESET_ALL_IDLE;
        s_reset_all.cancelled = 0U;
        s_reset_all.automatic = 0U;
        s_reset_all.z_ready_mask = 0U;
        s_reset_all.xy_ready_mask = 0U;
    }
    taskEXIT_CRITICAL();
    Shell_Print(automatic ? "[AUTO HOME] aborted\r\n" : "[RESET ALL] aborted\r\n");
}

static void CompleteResetAll(uint32_t epoch) {
    uint8_t arm;
    uint8_t automatic;
    taskENTER_CRITICAL();
    if (!ResetAllStillValid(epoch) || s_reset_all.phase != RESET_ALL_FINISH ||
        s_reset_all.xy_ready_mask != RESET_ALL_ARMS_MASK ||
        g_state_machine[0].sys_state != SYS_STATE_HOMING ||
        g_state_machine[1].sys_state != SYS_STATE_HOMING) {
        taskEXIT_CRITICAL();
        return;
    }
    automatic = s_reset_all.automatic;
    /* Commit both terminal states together. No UART/I2C/blocking work here. */
    for (arm = 0U; arm < ARM_COUNT; arm++) {
        SortingStateMachine_t* sm = &g_state_machine[arm];
        XYRefRestoreDefaultSpeeds(arm);
        ResetWorkSteps(sm);
        sm->homing_sensor_read_step = 0U;
        sm->homing_calculated_distance = 0.0f;
        sm->homing_sensor_start_tick = 0U;
        sm->z_only_homing_active = 0U;
        sm->completed_samples_since_z_home = 0U;
        sm->xy_ref_mode = XY_REF_MODE_NONE;
        sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
        sm->z_ref_last_fault_tick = 0U;
        sm->homed = 1U;
        XL9555_TraceZReferenceRecovered(sm->arm_id);
        sm->pause_enter_tick = 0U;
        ClearFullHomeIdleTracking(sm);
        sm->auto_idle_home_done_for_empty_period = automatic ? 1U : 0U;
        sm->reset_pending = 0U;
        sm->pause_pending = 0U;
        ClearFaultDetailSnapshot(sm);
        ClearPauseContext(sm);
        ClearResetRetryConfirmFlag(sm);
        sm->sys_state = automatic ? SYS_STATE_RUNNING : SYS_STATE_PAUSE;
    }
    s_reset_all.phase = RESET_ALL_IDLE;
    s_reset_all.automatic = 0U;
    taskEXIT_CRITICAL();
    for (arm = 0U; arm < ARM_COUNT; arm++) {
        SortingStateMachine_t* sm = &g_state_machine[arm];
        if (s_reset_all.epoch != epoch || ResetAllIsActive() ||
            sm->sys_state != (automatic ? SYS_STATE_RUNNING : SYS_STATE_PAUSE) ||
            !sm->homed) return;
        Production_UART_SendSysState(sm->huart, sm->dev_addr,
            (uint8_t)sm->sys_state, sm->homed, 0U);
    }
    Shell_Print(automatic ? "[AUTO HOME] completed, RUNNING\r\n" :
                            "[RESET ALL] completed, PAUSED\r\n");
}

void SortingStateMachine_ProcessResetAll(void) {
    uint8_t arm;
    uint32_t epoch;
    uint32_t now;
    if (!ResetAllIsActive()) return;
    if (s_reset_all.requested) {
        XL9555_OutputDiag_t diag;
        taskENTER_CRITICAL();
        s_reset_all.requested = 0U;
        s_reset_all.phase = RESET_ALL_PREPARING;
        s_reset_all.z_ready_mask = 0U;
        s_reset_all.xy_ready_mask = 0U;
        epoch = s_reset_all.epoch;
        taskEXIT_CRITICAL();
        Production_Motor_EmergencyStop();
        Production_Motor_ClearResume();
        if (s_reset_all.automatic && StackDiag_MotionBlocked()) {
            AbortResetAll();
            return;
        }
        XL9555_Output_GetDiag(&diag);
        if (diag.fault_latched) {
            if (s_reset_all.automatic) {
                SortingStateMachine_ForceDirectionFault();
                AbortResetAll();
                return; /* automatic homing never acknowledges or recovers a latched fault */
            }
            HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
            if (XL9555_Output_Recover() != HAL_OK) {
                SortingStateMachine_ForceDirectionFault();
                AbortResetAll();
                return;
            }
        }
        for (arm = 0U; arm < ARM_COUNT; arm++) {
            if (!ResetAllStillValid(epoch)) return;
            PrepareResetArm(&g_state_machine[arm], epoch);
        }
        if (!ResetAllStillValid(epoch)) return;
        if (!s_reset_all.automatic) StackDiag_AcknowledgeOverflow();
        if (!ResetAllSetPhase(RESET_ALL_RAISE_Z, epoch, osKernelGetTickCount())) return;
        for (arm = 0U; arm < ARM_COUNT; arm++) {
            if (!ResetAllStillValid(epoch)) return;
            SortingStateMachine_StartHoming(&g_state_machine[arm]);
            Production_UART_SendSysState(g_state_machine[arm].huart,
                g_state_machine[arm].dev_addr, (uint8_t)SYS_STATE_HOMING, 0U, 0U);
        }
        Shell_Print(s_reset_all.automatic ? "[AUTO HOME] both Z up first\r\n" :
                                           "[RESET ALL] both Z up first\r\n");
        return;
    }
    if (s_reset_all.cancelled) {
        AbortResetAll();
        return;
    }
    for (arm = 0U; arm < ARM_COUNT; arm++) {
        if (g_state_machine[arm].sys_state != SYS_STATE_HOMING) {
            AbortResetAll();
            return;
        }
    }
    epoch = s_reset_all.epoch;
    now = osKernelGetTickCount();
    if ((now - s_reset_all.phase_start_tick) >=
        ((s_reset_all.phase == RESET_ALL_RAISE_Z) ? RESET_ALL_Z_TIMEOUT_MS : CORNER_HOME_TIMEOUT_MS)) {
        arm = (s_reset_all.phase == RESET_ALL_HOME_XY2) ? 1U : 0U;
        if (s_reset_all.phase == RESET_ALL_RAISE_Z) {
            for (arm = 0U; arm < ARM_COUNT; arm++) {
                if (!(s_reset_all.z_ready_mask & (uint8_t)(1U << arm))) break;
            }
            if (arm >= ARM_COUNT) arm = 0U;
        }
        EnterLatchedFault(&g_state_machine[arm], ERROR_POSITION_INVALID);
        AbortResetAll();
        return;
    }
    if (s_reset_all.phase == RESET_ALL_RAISE_Z) {
        if (s_reset_all.z_ready_mask != RESET_ALL_ARMS_MASK) return;
        if (!ResetAllSetPhase(RESET_ALL_HOME_XY1, epoch, now)) return;
        Shell_Print(s_reset_all.automatic ? "[AUTO HOME] XY arm1\r\n" :
                                           "[RESET ALL] XY arm1\r\n");
    }
    if (s_reset_all.phase == RESET_ALL_HOME_XY1 || s_reset_all.phase == RESET_ALL_HOME_XY2) {
        for (arm = 0U; arm < ARM_COUNT; arm++) {
            if (!Production_Motor_IsZUpperLimitActive(arm)) {
                EnterLatchedFault(&g_state_machine[arm], ERROR_POSITION_INVALID);
                AbortResetAll();
                return;
            }
        }
        arm = (s_reset_all.phase == RESET_ALL_HOME_XY1) ? 0U : 1U;
        if (s_reset_all.xy_ready_mask & (uint8_t)(1U << arm)) {
            if (arm == 0U) {
                if (!ResetAllSetPhase(RESET_ALL_HOME_XY2, epoch, now)) return;
                Shell_Print(s_reset_all.automatic ? "[AUTO HOME] XY arm2\r\n" :
                                                   "[RESET ALL] XY arm2\r\n");
                return;
            }
            if (!ResetAllSetPhase(RESET_ALL_FINISH, epoch, now)) return;
        } else if (g_state_machine[arm].homing_step == 6U) {
            (void)StartXYCornerHoming(&g_state_machine[arm]);
            return;
        }
    }
    if (s_reset_all.phase == RESET_ALL_FINISH) {
        CompleteResetAll(epoch);
    }
}

/**
  * @brief  开始回零
  * @note   这里只负责把 sys_state 切到 HOMING 并把 homing_step 归零，
  *         真正的 XY/Z 推进逻辑统一放在 SortingStateMachine_Run() 的 HOMING 分支。
  */
uint8_t SortingStateMachine_StartHoming(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 1;
    }

    if (sm->sys_state == SYS_STATE_STANDBY) {
        sm->formal_homing_restart_required = 0U;
        sm->homing_step = 0U;
        sm->homing_complete_delay_start_tick = 0U;
        sm->sys_state = SYS_STATE_HOMING;
        return 0;
    }

    return 1;
}

/**
  * @brief  启动Z轴单轴回零
  * @note   仅在一个样品完全收尾后调用；X/Y保持当前位置，不进入角落回零。
  */
static uint8_t StartZOnlyHoming(SortingStateMachine_t* sm) {
    if (sm == NULL || sm->sys_state != SYS_STATE_RUNNING ||
        sm->has_current_sample || sm->vacuum_on ||
        sm->xy_ref_active || Production_Motor_IsZReferenceActive(sm->arm_id)) {
        return 0U;
    }

    sm->z_only_homing_active = 1U;
    sm->homing_step = 0U;
    sm->homed = 0U;
    Production_Motor_SetZReferenceFaultReason(sm->arm_id, Z_REF_FAULT_NONE);
    EnterState(sm, WORK_STATE_IDLE);
    sm->sys_state = SYS_STATE_HOMING;
    Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0U);
    return 1U;
}

static uint8_t StartXYSafetyHoming(SortingStateMachine_t* sm) {
    if (sm == NULL || sm->xy_safety_home_active != 0U ||
        sm->sys_state != SYS_STATE_RUNNING ||
        sm->xy_ref_active != 0U || sm->z_only_homing_active != 0U ||
        Production_Motor_IsZReferenceActive(sm->arm_id)) {
        return 0U;
    }

    sm->xy_safety_home_active = 1U;
    sm->xy_safety_home_start_tick = osKernelGetTickCount();
    sm->xy_safety_resume_sys_state = (uint8_t)sm->sys_state;
    sm->xy_safety_resume_work_state = (uint8_t)sm->work_state;
    sm->homing_step = 0U;
    sm->homed = 0U;
    Production_Motor_ClearXYSafetyHomeRequest();
    Production_Motor_SetZReferenceFaultReason(sm->arm_id, Z_REF_FAULT_NONE);
    sm->sys_state = SYS_STATE_HOMING;
    Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0U);
    return 1U;
}

static void FinishXYSafetyHoming(SortingStateMachine_t* sm) {
    WorkState_t resume_work_state;

    if (sm == NULL) {
        return;
    }

    resume_work_state = (WorkState_t)sm->xy_safety_resume_work_state;
    Production_Motor_FinishVertical(SM_ZAXIS(sm));
    sm->xy_safety_home_active = 0U;
    sm->xy_safety_home_start_tick = 0U;
    sm->homing_step = 0U;
    sm->homed = 1U;
    XL9555_TraceZReferenceRecovered(sm->arm_id);
    sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
    sm->z_ref_last_fault_tick = 0U;
    sm->sys_state = (SystemState_t)sm->xy_safety_resume_sys_state;
    Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0U);
    EnterState(sm, resume_work_state);
}

static uint8_t TryStartXYMoveWithSafety(SortingStateMachine_t* sm,
                                        float dx,
                                        float dy) {
    Motor_Status_t sx = MOTOR_OK;
    Motor_Status_t sy = MOTOR_OK;
    uint8_t need_x;
    uint8_t need_y;

    if (sm == NULL) {
        return 0U;
    }

    need_x = (fabsf(dx) >= (0.5f / PULSES_PER_MM_X)) ? 1U : 0U;
    need_y = (fabsf(dy) >= (0.5f / PULSES_PER_MM_Y)) ? 1U : 0U;
    if (!need_x && !need_y) {
        return 1U;
    }

    if (!Production_Motor_IsZUpperLimitActive(sm->arm_id)) {
        if (!StartXYSafetyHoming(sm)) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return 0U;
    }

    sx = need_x ? Production_Motor_MoveRelative(SM_XAXIS(sm), dx) : MOTOR_OK;
    sy = need_y ? Production_Motor_MoveRelative(SM_YAXIS(sm), dy) : MOTOR_OK;
    if (sx == MOTOR_Z_NOT_SAFE || sy == MOTOR_Z_NOT_SAFE) {
        if (!StartXYSafetyHoming(sm)) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return 0U;
    }
    if (sx == MOTOR_BUSY || sy == MOTOR_BUSY) {
        return 0U;
    }
    if (sx != MOTOR_OK || sy != MOTOR_OK) {
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return 0U;
    }
    return 1U;
}

static void FinishZOnlyHoming(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    Production_Motor_FinishVertical(SM_ZAXIS(sm));
    sm->z_only_homing_active = 0U;
    sm->homing_step = 0U;
    sm->homed = 1U;
    XL9555_TraceZReferenceRecovered(sm->arm_id);
    sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
    sm->z_ref_last_fault_tick = 0U;
    EnterState(sm, WORK_STATE_IDLE);
    sm->sys_state = SYS_STATE_RUNNING;
    Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0U);
}

/**
  * @brief  强制进入锁定故障
  * @note   给 SafetyMonitor 或其他辅助路径一个统一入口，
  *         避免外部模块各自手改 sys_state / fault snapshot。
  */
void SortingStateMachine_ForceFault(SortingStateMachine_t* sm, ErrorCode_t error) {
    if (sm == NULL) {
        return;
    }

    EnterLatchedFault(sm, error);
}

void SortingStateMachine_ForceDirectionFault(void) {
    uint8_t arm;
    HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
    Production_Motor_EmergencyStop();
    for (arm = 0U; arm < ARM_COUNT; arm++) {
        EnterLatchedFault(&g_state_machine[arm], ERROR_DIR_WRITE_FAIL);
    }
}

void SortingStateMachine_ClearXYReferenceDiag(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    /* 诊断信息按“一轮参考链”维度记录，新的正式回零/自动维护开始前必须先清空。 */
    sm->xy_ref_last_diag_reason = XY_REF_DIAG_NONE;
    sm->xy_ref_last_diag_axis = MOTOR_AXIS_MAX;
    sm->xy_ref_last_diag_tick = 0U;
}

void SortingStateMachine_RecordXYReferenceDiag(SortingStateMachine_t* sm,
                                               MotorAxis_t axis,
                                               XYRefDiagReason_t reason) {
    if (sm == NULL) {
        return;
    }

    /* 只保留最近一次诊断，目的是给上位机/现场调试一个最直接的失败原因，
     * 不在下位机这里维护复杂历史。 */
    sm->xy_ref_last_diag_reason = (uint8_t)reason;
    sm->xy_ref_last_diag_axis = (axis < MOTOR_AXIS_MAX) ? (uint8_t)axis : (uint8_t)MOTOR_AXIS_MAX;
    sm->xy_ref_last_diag_tick = osKernelGetTickCount();
}

/**
  * @brief  判断某个 XY 参考高电平在当前上下文里是否合法
  * @note   这个函数主要给 SafetyMonitor 做“输入关系仲裁”：
  *         不是单纯引脚高就合法，而是要结合当前参考链阶段和软件坐标一起判断。
  */
uint8_t SortingStateMachine_IsXYReferenceLevelLegal(const SortingStateMachine_t* sm,
                                                    MotorAxis_t axis) {
    const uint8_t* axis_state;
    float current_pos = 0.0f;

    if (sm == NULL) {
        return 0U;
    }

    if (!MotorIsXAxis(axis) && !MotorIsYAxis(axis)) {
        return 0U;
    }

    /* 这个判断专门给 SafetyMonitor 用：
     * 当同一臂 X/Y 两路同时高电平时，不是一刀切全判故障，而是结合当前轴状态决定是否合法。 */
    if (!sm->xy_ref_active) {
        return 0U;
    }

    axis_state = MotorIsXAxis(axis) ? &sm->xy_ref_x_state : &sm->xy_ref_y_state;
    if (*axis_state == XY_REF_AXIS_SOFT_HOME) {
        Production_Motor_GetPosition(axis, &current_pos);
        return (fabsf(current_pos) <= XY_REF_NEAR_ZERO_TOLERANCE_MM) ? 1U : 0U;
    }

    if (*axis_state == XY_REF_AXIS_SLOW_SEARCH) {
        return 1U;
    }

    if (*axis_state == XY_REF_AXIS_DONE) {
        Production_Motor_GetPosition(axis, &current_pos);
        return (fabsf(current_pos) <= XY_REF_NEAR_ZERO_TOLERANCE_MM) ? 1U : 0U;
    }

    return 0U;
}

/**
  * @brief  处理手动垂直调整过程中命中的 Z 参考事件
  * @note   手调 Z 时，参考点命中会直接决定怎么收尾：
  *         - 上参考且方向合法：可直接以上参考真值收口
  *         - 下参考且方向合法：切到“再回上参考”的后半链
  *         - 方向不对：立刻转位置故障
  */
void SortingStateMachine_HandleVerticalAdjustReferenceHit(SortingStateMachine_t* sm, uint16_t gpio_pin) {
    if (sm == NULL || !sm->vertical_adjust_pending) {
        return;
    }

    /* 手动垂直调整不是“撞到哪个参考都算帮你收口”。
     * 它的步骤语义其实分两段：
     * 1. step0-2: 执行用户请求的相对位移
     * 2. step3-5: 若途中确认到下参考，则再强制回上参考，最终以上参考安全位收口
     * 所以参考事件虽然允许直接改写软件真值，但方向和所处阶段必须对得上。 */
    if (gpio_pin == SM_Z_PIN_UPPER(sm)) {
        if (sm->vertical_adjust_motor_delta_mm > 0.0f) {
            Production_Motor_SetZReferenceFaultReason(sm->arm_id, Z_REF_FAULT_MANUAL_UPPER_WRONG_DIR);
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return;
        }
        (void)Production_Motor_FinalizeZReferencePosition(sm->arm_id, Z_REFERENCE_UPPER_MM);
        sm->vertical_adjust_pending = 0U;
        sm->vertical_adjust_step = 0U;
        sm->vertical_adjust_motor_delta_mm = 0.0f;
        sm->vertical_adjust_start_tick = 0U;
        return;
    }

    if (gpio_pin == SM_Z_PIN_LOWER(sm)) {
        if (sm->vertical_adjust_motor_delta_mm < 0.0f ||
            sm->vertical_adjust_step >= 3U) {
            Production_Motor_SetZReferenceFaultReason(sm->arm_id, Z_REF_FAULT_MANUAL_LOWER_WRONG_DIR);
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return;
        }
        (void)Production_Motor_FinalizeZReferencePosition(sm->arm_id, Z_REFERENCE_LOWER_MM);
        sm->vertical_adjust_step = 3U;
    }
}

/*
 * ============================= 对外查询 / 参数入口 ==========================
 *
 * 这一段是给其他模块读状态、写运行参数的轻量接口：
 * - 读系统状态、工作状态、队列深度、错误码
 * - 写皮带速度、相机偏移、Z 下抓时间
 *
 * 这些接口不直接推进动作，只是更新状态机运行所需的配置或查询当前快照。
 * ========================================================================
 */

/**
  * @brief  获取当前系统状态
  */
SystemState_t SortingStateMachine_GetSystemState(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return SYS_STATE_ERROR;
    }
    return sm->sys_state;
}

/**
  * @brief  获取当前工作状态
  */
WorkState_t SortingStateMachine_GetWorkState(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return WORK_STATE_IDLE;
    }
    return sm->work_state;
}

/**
  * @brief  获取队列中样品数量
  */
uint8_t SortingStateMachine_GetQueueCount(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 0;
    }
    return SampleQueue_GetCount(&sm->sample_queue);
}

/**
  * @brief  获取最后一个错误码
  */
ErrorCode_t SortingStateMachine_GetLastError(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return ERROR_NONE;
    }
    return sm->last_error;
}

/**
  * @brief  设置传送带速度
  */
void SortingStateMachine_SetConveyorSpeed(SortingStateMachine_t* sm, float speed) {
    if (sm == NULL) {
        return;
    }

    if (speed < MIN_CONVEYOR_SPEED || speed > MAX_CONVEYOR_SPEED) {
        return;
    }

    sm->pending_conveyor_speed_mm_s = speed;
#if DUAL_ARM_FIX_ENABLE
    /* F4-b：换速点在下一 tick 兑现，届时全局值可能已被 arm0 改写；此处先冻结本实例的旧值 */
    sm->pending_conveyor_old_speed_mm_s = Intercept_GetConveyorSpeed();
#endif
    sm->conveyor_speed_update_pending = 1;
}

/**
  * @brief  设置摄像头偏移量
  */
void SortingStateMachine_SetCameraOffset(SortingStateMachine_t* sm, float offset_mm) {
    (void)sm;
    Intercept_SetCameraOffset(offset_mm);
}

/**
  * @brief  设置Z轴下降时间
  */
void SortingStateMachine_SetZDescentTime(SortingStateMachine_t* sm, uint16_t time_ms) {
    (void)sm;
    Intercept_SetZDescentTimeMs(time_ms);
}

/**
  * @brief  获取Z轴下降时间
  */
uint16_t SortingStateMachine_GetZDescentTime(const SortingStateMachine_t* sm) {
    (void)sm;
    return Intercept_GetZDescentTimeMs();
}

/* ============================================================================
 * 跨臂准入调度（P4，2026-11-12）
 * ----------------------------------------------------------------------------
 * 定位：判的是「这一轮**能不能起步去抓**」，输出「去 / 换一颗 / 等」，
 *       **全程不产生急停或停机动作**——与「撞了就急停」的保护范式完全不同。
 * 输入：两臂在**下一状态**会占住的位置（不是当前坐标），
 *       判据是二维圆：ΔX² + ΔY² ≥ INTER_ARM_MIN_DIST_MM² 即安全。
 * 坐标系：所有比较量都在**机台系**。
 *       - 意图字段（intercept_plan / target_zone / foam_zone / sample_place）
 *         本来就是机台系，直接比较，**禁止再叠加一次 s·x+b**（会双重变换）；
 *       - IDLE 主路径由 PredictCandidateXY 给出机台系「对方最佳候选目标点」，直接比较；
 *         仅「对方无候选料」的回退分支才读 axis_position[]（账本系），过一次 ArmX/YToMachine。
 * 开关：INTER_ARM_ADMIT_ENABLE=0 时本模块整体不参与编译，行为与现状逐字节一致。
 * ========================================================================== */
#if INTER_ARM_ADMIT_ENABLE   /* P4 总闸：关闸时连类型与函数定义都不生成（见 State_Idle 调用点的 #if/#else） */

/* 模块内前向声明：ReadArmIntent 的 IDLE 分支要先算候选目标点，
 * 而 PredictCandidateXY 的定义排在其后。
 * 新签名（2026-11-13 P5-4）：gripper 坐标须机台系，arm 用于按臂取轴估时。 */
static void PredictCandidateXY(const SampleData_t* sample,
                              float gripper_x, float gripper_y, uint8_t arm,
                              float* out_x, float* out_y);

/** @brief 对方臂的「下一状态意图」：它接下来会占住哪个点 */
typedef struct {
    float   x;                 /**< 下一状态占位 X（机台系 mm） */
    float   y;                 /**< 下一状态占位 Y（机台系 mm） */
    float   best_candidate_y;  /**< 对方队列里最佳候选料的 Y（机台系 mm）；
                                *   用于「两臂都空闲时，料 Y 更大者先 ADMIT」的优先级判定。
                                *   无候选时为 -1e9（表示"没有候选"，不参与比较）。 */
    uint8_t valid;             /**< 0 = 对方无有效意图 */
    uint8_t occupies_belt;     /**< 1 = 仍占带子区域（会拦路）；0 = 已离开带子去放料区 */
    uint8_t busy;              /**< 1 = 对方手上有在处理的样品（占有者） */
    uint8_t is_idle;           /**< 1 = 对方当前处于 IDLE（两臂都空闲时的优先级判定用） */
} ArmIntent_t;

/** @brief 准入判定结果
  * @note  枚举名加 INTER_ARM_ 前缀，避免与 RTOS / 协议头里的通用词（WAIT/SKIP 等）撞名。 */
typedef enum {
    INTER_ARM_ADMIT = 0,   /**< 可以起步去抓这一颗 */
    INTER_ARM_SKIP,        /**< 本轮不抓、还有余裕：对方是占有者，或 t_remain > t_need
                            *   → 选样层继续试下一颗候选 */
    INTER_ARM_WAIT         /**< 本轮不抓、宜等下一轮：让行（两臂都 IDLE 且对方胜出）
                            *   或 t_remain ≤ t_need 仍冲突。料保持 PENDING，
                            *   下一轮 State_Idle 全量重扫时重新判据 */
} AdmitResult_t;

/**
  * @brief  取某臂队列里「最佳候选料」的快照（按 Y 降序的第一个 PENDING 候选）
  * @param  arm: 目标臂
  * @param  out: 输出候选料快照
  * @retval 1 = 取到有效候选；0 = 无候选（调用方须用返回值守卫，不得读 out）
  * @note   一次取快照供两处使用：⑤ 优先级判定取 current_y_mm；③ 圆判据在
  *         IDLE 分支用 PredictCandidateXY 把它换算成「对方下一步的目标点」。
  *         复用 SampleQueue_GetPendingByYDesc（Y 降序 ⇒ 第一个即最佳）。
  */
static uint8_t PeekArmBestCandidate(uint8_t arm, SampleData_t* out) {
    uint8_t idx_buf[1];
    uint8_t cnt;

    if (arm >= (uint8_t)ARM_COUNT || out == NULL) {
        return 0U;
    }

    cnt = SampleQueue_GetPendingByYDesc(&g_state_machine[arm].sample_queue,
                                        idx_buf, 1U);
    if (cnt == 0U) {
        return 0U;
    }
    if (SampleQueue_PeekAt(&g_state_machine[arm].sample_queue, idx_buf[0], out) != 0U) {
        return 0U;
    }
    return 1U;
}

/**
  * @brief  读取某臂的下一状态意图
  * @param  arm: 目标臂（0=臂1 1=臂2）
  * @retval 意图结构；valid=0 表示该臂当前没有可占用点
  * @note   按 work_state 推「它下一步会去哪」：
  *         IDLE        → 对方最佳候选的拦截目标点（PredictCandidateXY，机台系）；
  *                        无候选料才回退当前停靠点（GetPosition → ArmX/YToMachine）
  *         PREMEASURE/TRACK/PICKUP → 拦截点（intercept_plan，机台系）
  *         MOVE/PLACE  → 放置点（target_zone_x/y，机台系）
  *         GETFOAM     → 棉区（foam_zone_x/y，机台系）
  *         COVER       → 覆盖点（sample_place_x/y，机台系）
  */
static ArmIntent_t ReadArmIntent(uint8_t arm) {
    ArmIntent_t intent;
    const SortingStateMachine_t* other;
    SampleData_t best = {0};
    uint8_t has_best = 0U;

    intent.x = 0.0f;
    intent.y = 0.0f;
    intent.best_candidate_y = -1.0e9f;
    intent.valid = 0U;
    intent.occupies_belt = 0U;
    intent.busy = 0U;
    intent.is_idle = 0U;

    if (arm >= (uint8_t)ARM_COUNT) {
        return intent;
    }
    other = &g_state_machine[arm];
    intent.busy = other->has_current_sample;
    intent.is_idle = (other->work_state == WORK_STATE_IDLE) ? 1U : 0U;
    has_best = PeekArmBestCandidate(arm, &best);
    intent.best_candidate_y = (has_best != 0U) ? best.current_y_mm : -1.0e9f;

#if DUAL_ARM_FIX_ENABLE
    /* F3（口径 A，用户 2026-11-14 拍板）：故障/暂停臂的 work_state 被冻结在出事那一刻
     * （EnterLatchedFault 不复位 work_state，Run 在 ERROR 下提前 return）。若沿用
     * intercept_plan 的旧拦截点，就会以那个僵尸点为圆心永久压住 350mm 半径的一片区域。
     * 改为用故障臂「真实夹爪机台系位置」占位：仍占带、仍 busy（对臂本就该避让），
     * 但避让中心是真实位置，不会凭空挡错区域。
     * 本函数整体在 #if INTER_ARM_ADMIT_ENABLE 内，故这里与外层形成两层嵌套：
     * 只有 P4 与本闸都开时才生效。 */
    if (other->sys_state != SYS_STATE_RUNNING) {
        float fault_x = 0.0f;
        float fault_y = 0.0f;
        (void)Production_Motor_GetPosition(AxisOf(arm, MOTOR_AXIS_X1), &fault_x);
        (void)Production_Motor_GetPosition(AxisOf(arm, MOTOR_AXIS_Y1), &fault_y);
        intent.x = SM_GRIPPER_MACHINE_X(other, fault_x);
        intent.y = SM_GRIPPER_MACHINE_Y(other, fault_y);
        intent.best_candidate_y = -1.0e9f;
        intent.busy = 1U;
        intent.occupies_belt = 1U;
        intent.valid = 1U;
        return intent;
    }
#endif

    switch (other->work_state) {
        case WORK_STATE_PREMEASURE:
        case WORK_STATE_TRACK:
        case WORK_STATE_PICKUP:
            /* 拦截点：P2 的收口宏只在相减那一刻临时换算、不改写 sm 字段，
             * 所以这里拿到的仍是机台系，直接用。 */
            intent.x = other->intercept_plan.intercept_x;
            intent.y = other->intercept_plan.intercept_y;
            intent.occupies_belt = 1U;
            intent.valid = 1U;
            break;

        case WORK_STATE_MOVE:
        case WORK_STATE_PLACE:
            intent.x = other->target_zone_x;
            intent.y = other->target_zone_y;
            intent.valid = 1U;
            break;

        case WORK_STATE_GETFOAM:
            intent.x = other->foam_zone_x;
            intent.y = other->foam_zone_y;
            intent.valid = 1U;
            break;

        case WORK_STATE_COVER:
            intent.x = other->sample_place_x;
            intent.y = other->sample_place_y;
            intent.valid = 1U;
            break;

        case WORK_STATE_IDLE:
        default: {
            float cur_x = 0.0f;
            float cur_y = 0.0f;
            float grip_mx;
            float grip_my;
            /* 空闲臂：它下一步要去抓自己队列里最急的那颗料 ⇒ 用「候选目标点」占位。
             * 2026-11-13 用户拍板 D1=口径1 修订：原设计用当前停靠点，使 ③ 圆判据
             * 比的是「本臂候选点 ↔ 对方停靠点」而非两个目标点，料越靠近出口 ΔY
             * 越大越容易直接 ADMIT，停靠点远离带区时甚至恒 ADMIT 使 ⑤⑥ 全不执行。
             * 现改为比两个目标点；无候选料时才回退当前停靠点。
             * 2026-11-13 P5-4 落实：PredictCandidateXY 现复算 Intercept_Calculate 的
             * 预测抓取点（intercept_x/y，机台系）而非 current_y_mm；夹爪坐标须先过
             * SM_GRIPPER_MACHINE_X/Y 转机台系，与真实抓取路径（见本文件 2558/5214）
             * 同口径。③⑤ 用的 best_candidate_y 一并改为预测 Y，避免苹果橘子比较。 */
            (void)Production_Motor_GetPosition(AxisOf(arm, MOTOR_AXIS_X1), &cur_x);
            (void)Production_Motor_GetPosition(AxisOf(arm, MOTOR_AXIS_Y1), &cur_y);
            grip_mx = SM_GRIPPER_MACHINE_X(other, cur_x);
            grip_my = SM_GRIPPER_MACHINE_Y(other, cur_y);

            if (has_best != 0U) {
                PredictCandidateXY(&best, grip_mx, grip_my, arm, &intent.x, &intent.y);
                intent.best_candidate_y = intent.y;   /* ③⑤ 统一用预测抓取 Y */
            } else {
                intent.x = grip_mx;
                intent.y = grip_my;
            }
            intent.occupies_belt = 1U;
            intent.valid = 1U;
            break;
        }
    }

    return intent;
}

/* ==========================================================================
 * 同轮意图快照（2026-11-13 用户拍板 D2=口径1）
 * 两臂在 freertos.c 的同一个 10ms 任务里串行推进（arm=0 先、arm=1 后）。
 * 若各自实时读对方状态，臂1 一旦 ADMIT 就立刻置 busy / 离开 IDLE，同轮臂2
 * 会命中 ⑤「占有者优先 → SKIP」而进不了「两臂都 IDLE 比 Y 大者」的裁决，
 * 退化成隐藏的 arm_id=0 固定优先。故在每轮开始冻结两臂意图，本轮两臂判据
 * 都读同一份快照 ⇒ ⑤ 真正对称，恰好一臂 ADMIT（不会双 ADMIT、不会双 WAIT）。
 * ⚠ 依赖 freertos.c 的 for 从 arm=0 起、单任务串行；本文件不动调度层
 *   （2026-11-12 原清单第 5 节明确 freertos.c 不动）。
 * 快照在 Run() 开头取，早于 AdvanceTrackedSamples / CleanupExpiredSamples，
 * best_candidate_y 比当轮推进后旧 ≤0.25mm，可忽略。
 * ========================================================================== */
static ArmIntent_t s_arm_intent[ARM_COUNT];
static uint8_t     s_arm_intent_valid = 0U;

static void CaptureArmIntents(void) {
    for (uint8_t a = 0U; a < (uint8_t)ARM_COUNT; a++) {
        s_arm_intent[a] = ReadArmIntent(a);
    }
    s_arm_intent_valid = 1U;
}

/**
  * @brief  预测「本臂去抓这颗料」会占住的目标点（复算拦截落点）
  * @param  sample: 候选料快照
  * @param  gripper_x/y: 本臂夹爪当前位置（**机台系 mm**，调用方须先 ArmXToMachine）
  * @param  arm: 机械臂号（0=臂1 1=臂2），用于按臂取轴估时
  * @param  out_x: 输出目标 X（机台系 mm）
  * @param  out_y: 输出目标 Y（机台系 mm，= 预测抓取点 Y，非 current_y_mm）
  * @note   2026-11-13 P5-4（用户拍板 方案A）：直接复用 Intercept_Calculate 复算
  *         预测抓取点 intercept_x/y，与真实抓取路径同函数、结果天然一致。
  *         此前用 current_y_mm 近似，带速推进后误差可达 ~400mm（超过 350mm 阈值），
  *         会漏判「现在相距够远、抓取时刻却重合」的碰撞（用户指出）。
  *         写档副作用（SelectMoveSpeedPolicy）按 intercept_calculator.c:599 注释为
  *         「估完未实跑则下次实跑重新校正、无残留」，可接受。
  *         不可达/未入区时退化回原近似，保证判据恒有值。
  */
static void PredictCandidateXY(const SampleData_t* sample,
                               float gripper_x, float gripper_y, uint8_t arm,
                               float* out_x, float* out_y) {
    InterceptPlan_t plan;
    float x;

    if (sample == NULL || out_x == NULL || out_y == NULL) {
        return;
    }

    /* 主路径：复算预测抓取点。gripper 已为机台系，与 intercept_x/y 同尺。 */
    if (Intercept_Calculate(sample, osKernelGetTickCount(),
                            gripper_x, gripper_y, arm, &plan) == 0U
        && plan.reachable != 0U) {
        *out_x = (float)plan.intercept_x;
        *out_y = (float)plan.intercept_y;
        return;
    }

    /* 回退：未入区/已出区/不可达 → 原近似（X=camera_x + 按臂净补偿 后 clamp，Y=current_y_mm）。
     * 不改变「远端直接放行」的既有行为。
     * 2026-11-21：原 (−8) 与 (+58) 已合并为按臂净补偿；同日晚两臂均置 0（零基线待标定）。 */
    x = sample->camera_x + Intercept_GetXCompensationMm(arm);
    if (x > SORTING_AREA_X_MAX) {
        x = SORTING_AREA_X_MAX;
    } else if (x < SORTING_AREA_X_MIN) {
        x = SORTING_AREA_X_MIN;
    }
    *out_x = x;
    *out_y = sample->current_y_mm;
}

static void SetArm0Reservation(SortingStateMachine_t* sm) {
    float grip_x = 0.0f;
    float grip_y = 0.0f;

    if (sm == NULL || sm->arm_id != 0U || sm->has_current_sample == 0U) {
        return;
    }

    Production_Motor_GetPosition(SM_XAXIS(sm), &grip_x);
    Production_Motor_GetPosition(SM_YAXIS(sm), &grip_y);
    grip_x = SM_GRIPPER_MACHINE_X(sm, grip_x);
    grip_y = SM_GRIPPER_MACHINE_Y(sm, grip_y);

    PredictCandidateXY(&sm->current_sample,
                       grip_x,
                       grip_y,
                       0U,
                       &s_arm0_reservation_x,
                       &s_arm0_reservation_y);
    s_arm0_reservation_valid = 1U;
}

/**
  * @brief  计算本臂去抓候选料所需的准备时间 t_need
  * @note   t_need = Z 下压 + 吸附提前量 + XY 行程保守余量。
  *         XY 段用本地常量而非 EstimateAxisMoveTimeMs（static 且有写速度档副作用）。
  */
static uint32_t ComputeAdmissionNeedTimeMs(void) {
    uint32_t need = (uint32_t)Intercept_GetZDescentTimeMs()
                  + (uint32_t)PICKUP_MEASURE_DELAY_MS
                  + (uint32_t)INTER_ARM_XY_MARGIN_MS;
    return need;
}

/**
  * @brief  跨臂准入判据
  * @param  sm: 本臂状态机
  * @param  cand_x: 候选目标 X（机台系）
  * @param  cand_y: 候选目标 Y（机台系，= 候选料 current_y_mm；同时用于算剩余时间）
  * @retval ADMIT / SKIP / WAIT
  * @note   判定顺序（自上而下，命中即返回）：
  *         ① 门禁未满足（变换层关 / 标定未就绪）→ 直接 ADMIT，等价于不开闸；
  *         ② 本臂指针为空 / 对方无有效意图 → ADMIT；
  *         ③ 二维圆距 ≥ 350mm → ADMIT（ΔX 危险但 ΔY 拉开仍可并行抓取）；
  *         ④ 对方已宣布离开带子（不再拦路）→ ADMIT；
  *         ⑤ 优先级：对方是占有者 → SKIP；两臂都 IDLE 时按「料 Y 大者、
  *            Y 相同则 arm_id 小者」判胜出方 ADMIT、另一方 WAIT，
  *            保证必有一臂起步（防双双 WAIT 死锁）；
  *         ⑥ 其余真冲突：t_remain > t_need → SKIP、t_remain ≤ t_need → WAIT。
  *            ⚠ 预留分支：当前状态机结构下不可达（occupies_belt=1 的字段组合在
  *              ④⑤ 已全部收敛），ComputeAdmissionNeedTimeMs() 开闸后不会执行；
  *              保留供后续扩展，不要误以为它已在参与调度。
  *            两者都只是「本轮不抓」：料保持 SAMPLE_STATUS_PENDING，
  *            下一轮 State_Idle 全量重扫时重新判据，出区由现有
  *            CleanupExpiredSamples() 清理 + 补发通知；本函数不主动丢弃。
  *            t_need 是「起步准备时间」而非到期时刻，t_remain ≤ t_need 只表示
  *            来不及从容起步，不代表料已被丢弃。
  */
static AdmitResult_t InterArmAdmitCheck(
    const SortingStateMachine_t* sm,
    float cand_x,
    float cand_y
) {
    ArmIntent_t other;
    uint8_t peer_arm;
    float dx;
    float dy;
    float dist2;
    float t_remain_s;
    float t_need_s;

    /* ① 门禁：坐标变换层未开或标定未就绪 → 全部放行（等价于本模块不生效） */
    if (INTER_ARM_REQUIRE_CALIB_READY) {
#if ARM_COORD_ENABLE
        if (Production_Motor_ArmCoordReady() == 0U) {
            return INTER_ARM_ADMIT;
        }
#else
        return INTER_ARM_ADMIT;
#endif
    }

    if (sm == NULL) {
        return INTER_ARM_ADMIT;
    }

    peer_arm = (sm->arm_id == 0U) ? 1U : 0U;
    /* 臂1已经提交预约时，臂2优先使用臂1的实时预约点。
     * 其它情况继续使用本轮冻结快照，保留两臂同时空闲时的对称优先级。 */
    if (sm->arm_id == 1U &&
        peer_arm == 0U &&
        s_arm0_reservation_valid != 0U &&
        g_state_machine[0].has_current_sample != 0U &&
        (g_state_machine[0].work_state == WORK_STATE_PREMEASURE ||
         g_state_machine[0].work_state == WORK_STATE_TRACK ||
         g_state_machine[0].work_state == WORK_STATE_PICKUP)) {
        other.x = s_arm0_reservation_x;
        other.y = s_arm0_reservation_y;
        other.best_candidate_y = other.y;
        other.valid = 1U;
        other.occupies_belt = 1U;
        other.busy = 1U;
        other.is_idle = 0U;
    } else {
        other = ((s_arm_intent_valid != 0U) && (peer_arm < (uint8_t)ARM_COUNT))
              ? s_arm_intent[peer_arm] : ReadArmIntent(peer_arm);
    }

    /* ② 对方无有效意图 */
    if (other.valid == 0U) {
        return INTER_ARM_ADMIT;
    }

    dx = other.x - cand_x;
    dy = other.y - cand_y;
    dist2 = dx * dx + dy * dy;

    /* ③ 二维圆判据：距离够就直接并行 */
    if (dist2 >= (INTER_ARM_MIN_DIST_MM * INTER_ARM_MIN_DIST_MM)) {
        return INTER_ARM_ADMIT;
    }

    /* ④ 对方已宣布离开带子区域 → 不再拦路 */
    if (other.occupies_belt == 0U) {
        return INTER_ARM_ADMIT;
    }

    /* ⑤ 优先级规则（用户 2026-11-11 已拍板，三条）：
     *    ① 占有者优先：对方手上有在处理的样品 → 本臂让；
     *    ② 两臂都 IDLE 时，料 Y 更大者先 ADMIT（更接近出口、剩余时间更短）；
     *    ③ Y 完全相同用 arm_id 小者兜底。
     *    不做「臂1 固定优先」——那会让臂2 长期饥饿。
     *    这一步是防「两臂互相看到对方、双双 WAIT、谁都不起步」的死锁。 */
    if (other.busy != 0U) {
        /* ① 对方是占有者 → 本臂让 */
        return INTER_ARM_SKIP;
    }

    if (other.is_idle != 0U && (sm->work_state == WORK_STATE_IDLE)) {
        /* ②③ 两臂都空闲 → 比谁的料更靠近出口；胜出方本轮起步、另一方等待 */
        float peer_y = other.best_candidate_y;
        if (peer_y > -1.0e8f) {   /* 对方确实有候选料才比较 */
            if (peer_y > cand_y) {
                return INTER_ARM_WAIT;   /* 对方的料更急 → 本臂等 */
            }
            if (peer_y == cand_y && peer_arm < sm->arm_id) {
                return INTER_ARM_WAIT;   /* ③ Y 相同 → arm_id 小者先走 */
            }
        }
        /* 本臂胜出（料 Y 更大 / Y 相同且 arm_id 更小 / 对方无候选料）
         * → 本轮起步。缺这一出口会让两臂双双 WAIT、永久停在 IDLE。 */
        return INTER_ARM_ADMIT;
    }

    /* ⑥ 其余真冲突（对方已宣布离开已由 ④ 提前 ADMIT，这里只处理仍拦路的情形）。
     *    t_need 是「起步准备时间」；t_remain ≤ t_need 只表示来不及从容起步，
     *    不代表料已出区 —— 真实丢弃由 CleanupExpiredSamples 在 y>950 触发（SORTING_AREA_Y_MAX，
     *    2026-11-21 由 700 改 950，抓取窗口后延 250mm）。 */
    t_remain_s = ((float)SORTING_AREA_Y_MAX - cand_y) / Intercept_GetConveyorSpeed();
    t_need_s   = (float)ComputeAdmissionNeedTimeMs() / 1000.0f;

    if (t_remain_s > t_need_s) {
        /* 还有余裕：这颗本轮先跳过，选样层继续试下一颗候选；下轮重判 */
        return INTER_ARM_SKIP;
    }

    /* 来不及从容起步且仍冲突 → 本轮不抓。料保持 SAMPLE_STATUS_PENDING，
     * 不主动丢弃、不改状态；下一轮 State_Idle 全量重扫时重新判据，
     * 出区由现有 CleanupExpiredSamples() 清理并对 PENDING 料补发通知。 */
    return INTER_ARM_WAIT;
}

/**
  * @brief  在队列里挑一颗「这一轮能起步去抓」的料
  * @param  sm: 本臂状态机
  * @param  out_timestamp_ms: 输出选中料的时间戳（与 sequence_number 组成双键）
  * @param  out_sequence_number: 输出选中料的序列号
  * @retval 逻辑索引；0xFF = 本轮无可抓的料（此时两个输出参数不定义）
  * @note   口径：按 Y 从大到小（靠近出口、剩余时间少 → 优先）逐个过准入判据，
  *         返回第一个 ADMIT 的。全不通过 → 0xFF。
  *         上层收到 0xFF 会留在 IDLE 下一轮重判，**料保持 SAMPLE_STATUS_PENDING**，
  *         不改状态、不主动丢弃、不上报（到期由现有 CleanupExpiredSamples 清理 + 补发通知）。
  * @note   输出双键供 State_Idle 在提交前用 SampleQueue_FindByIdentifier 重定位：
  *         遍历多颗候选期间 UART_RX 任务可能 AddSample / 清理队列改 head，
  *         逻辑索引会漂移；`timestamp + sequence_number` 是项目里找回样品实体的
  *         唯一可靠组合键（见 sample_queue.c:587）。
  */
static uint8_t FindAdmissibleSample(SortingStateMachine_t* sm,
                                    uint32_t* out_timestamp_ms,
                                    uint16_t* out_sequence_number) {
    uint8_t idx_buf[SAMPLE_QUEUE_SIZE];
    uint8_t cnt;

    if (sm == NULL || out_timestamp_ms == NULL || out_sequence_number == NULL) {
        return 0xFF;
    }

    cnt = SampleQueue_GetPendingByYDesc(&sm->sample_queue, idx_buf, (uint8_t)SAMPLE_QUEUE_SIZE);
    for (uint8_t i = 0; i < cnt; i++) {
        SampleData_t snapshot;
        float cand_x = 0.0f;
        float cand_y = 0.0f;
        AdmitResult_t r;

        if (SampleQueue_PeekAt(&sm->sample_queue, idx_buf[i], &snapshot) != 0U) {
            continue;
        }

        /* 候选料复算预测抓取点：先读本臂夹爪当前位置并转机台系 */
        {
            float grip_x = 0.0f;
            float grip_y = 0.0f;
            (void)Production_Motor_GetPosition(AxisOf(sm->arm_id, MOTOR_AXIS_X1), &grip_x);
            (void)Production_Motor_GetPosition(AxisOf(sm->arm_id, MOTOR_AXIS_Y1), &grip_y);
            grip_x = SM_GRIPPER_MACHINE_X(sm, grip_x);
            grip_y = SM_GRIPPER_MACHINE_Y(sm, grip_y);
            PredictCandidateXY(&snapshot, grip_x, grip_y, sm->arm_id, &cand_x, &cand_y);
        }
        r = InterArmAdmitCheck(sm, cand_x, cand_y);

        if (r == INTER_ARM_ADMIT) {
            *out_timestamp_ms    = snapshot.timestamp_ms;
            *out_sequence_number = snapshot.sequence_number;
            return idx_buf[i];
        }
        /* SKIP 与 WAIT 在选样层同处理（2026-11-13 用户拍板 D3=口径A，保留）：
         * 都是「这颗本轮不抓」→ continue 试下一颗；全不通过返回 0xFF 留 IDLE，
         * 下一轮全量重扫时重新判据 —— 重扫本身就是回补，队列即账本。
         * 三值的差异只体现在语义上（SKIP = 还有余裕可换一颗；WAIT = 让行或
         * 来不及从容起步、宜等下一轮），分流点保留供后续差异化调度扩展。
         * 两者都不改样品状态、不主动丢弃。 */
    }

    /* 全部候选都不可抓 → 返回 0xFF，上层留在 IDLE 下一轮重判。
     * 料保持 SAMPLE_STATUS_PENDING；到期由现有 CleanupExpiredSamples 清理 + 补发通知。 */
    return 0xFF;
}

#endif /* INTER_ARM_ADMIT_ENABLE */

/*
 * ============================= 主工作状态实现 ===============================
 *
 * 下面这几段才是设备真正“干活”的部分：
 * - IDLE 负责挑样品、处理 pause 收尾、跑自动维护
 * - TRACK 负责追样、算拦截、等下抓窗口
 * - PICKUP/MOVE/PLACE/GETFOAM/COVER 负责一颗样品的完整工艺链
 *
 * 读这几段时脑子里最好一直记着：
 * - XY 基本只做平面搬运
 * - Z 的上下参考收口由 production_motor 负责
 * - 样品完成/失败收账尽量统一走 CompleteCurrentSampleAndHandlePause()/AbortCurrentSample()
 * ========================================================================
 */

/* Private functions ---------------------------------------------------------*/

/* Idle full homing may start only when both arms have no work or payload. */
static uint8_t FullHomeIdleSceneIsClear(const SortingStateMachine_t* sm) {
    if (sm == NULL || sm->sys_state != SYS_STATE_RUNNING ||
        sm->work_state != WORK_STATE_IDLE || !sm->homed ||
        sm->has_current_sample || sm->vacuum_on || sm->pause_pending || sm->reset_pending ||
        sm->xy_ref_active || sm->xy_safety_home_active || sm->z_only_homing_active ||
        sm->vertical_adjust_pending || sm->axis_adjust_pending ||
        sm->estop_resume_safe_raise_pending || sm->formal_homing_restart_required ||
        sm->rival_resume_gate_pending || SampleQueue_GetCount(&sm->sample_queue) != 0U ||
        Production_Motor_IsZReferenceActive(sm->arm_id)) {
        return 0U;
    }
    return (Axis_GetState(SM_XAXIS_ID(sm)) != MOTOR_STATE_RUNNING &&
            Axis_GetState(SM_YAXIS_ID(sm)) != MOTOR_STATE_RUNNING &&
            Axis_GetState(SM_ZAXIS_ID(sm)) != MOTOR_STATE_RUNNING) ? 1U : 0U;
}

static uint8_t TryRequestIdleFullHoming(uint32_t now_tick) {
    uint8_t arm;
    uint8_t needs_home = 0U;
    taskENTER_CRITICAL();
    if (ResetAllIsActive() || StackDiag_MotionBlocked() || !XL9555_Output_IsHealthy()) {
        taskEXIT_CRITICAL();
        return 0U;
    }
    /* Every arm must be safely idle for 180 RUNNING seconds, never pause/reset time. */
    for (arm = 0U; arm < ARM_COUNT; arm++) {
        SortingStateMachine_t* sm = &g_state_machine[arm];
        if (!FullHomeIdleSceneIsClear(sm) || sm->full_home_idle_start_tick == 0U ||
            (now_tick - sm->full_home_idle_start_tick) < FULL_AXIS_HOME_IDLE_TIMEOUT_MS) {
            taskEXIT_CRITICAL();
            return 0U;
        }
        if (!sm->auto_idle_home_done_for_empty_period) needs_home = 1U;
    }
    if (!needs_home) {
        taskEXIT_CRITICAL();
        return 0U;
    }
    s_reset_all.automatic = 1U;
    s_reset_all.cancelled = 0U;
    s_reset_all.epoch++;
    s_reset_all.requested = 1U;
    taskEXIT_CRITICAL();
    Shell_Print("[AUTO HOME] requested: both arms idle >=180s\r\n");
    return 1U;
}

/**
  * @brief  空闲状态：挑选样品、处理收尾及整机空闲回零请求
  */
static void State_Idle(SortingStateMachine_t* sm) {
    uint32_t now_tick;
    uint8_t queue_count;
    uint8_t index;

    /* ===== 兵底检查：pause_pending标志 ===== */
    if (sm->pause_pending) {
        /* 有暂停请求(可能从异常路径来)，执行回零 */

        /* ===== 第三轮修正：先停止XY运动 ===== */
        Production_Motor_EmergencyStop();

        /* ===== 第四轮修正：清除急停恢复标志 ===== */
        Production_Motor_ClearResume();

        /* 关闭真空(安全措施) */
        if (sm->vacuum_on) {
            VacuumOff(sm->arm_id);
            sm->vacuum_on = 0;
        }

        /* 确保工作状态为IDLE */
        sm->work_state = WORK_STATE_IDLE;
        ClearCurrentSampleContext(sm);

        /* 切换到STANDBY以便回零 */
        sm->sys_state = SYS_STATE_STANDBY;

        /* 启动回零 */
        SortingStateMachine_StartHoming(sm);

        /* pause_pending会在回零完成后清除 */
        return;
    }

    now_tick = osKernelGetTickCount();
    queue_count = SampleQueue_GetCount(&sm->sample_queue);

    if (sm->xy_ref_mode == XY_REF_MODE_AUTO_MAINT) {
        if (queue_count != 0U) {
            if (XYRefFormalHomeCompleted(sm)) {
                XYRefFinalizeSuccess(sm, now_tick);
            } else {
                XYRefAbortAutoMaint(sm, XY_REF_ABORT_REASON_SAMPLE);
            }
        } else if (sm->xy_ref_active) {
            if (!XYRefAdvanceFormalHomeAxis(sm, MOTOR_AXIS_X1) ||
                !XYRefAdvanceFormalHomeAxis(sm, MOTOR_AXIS_Y1)) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }

            if (XYRefFormalHomeCompleted(sm)) {
                XYRefFinalizeSuccess(sm, now_tick);
            }
            return;
        } else {
            sm->xy_ref_mode = XY_REF_MODE_NONE;
        }
    }

    if (queue_count == 0U) {
        /* 队列空：兜底复位 PF12 回默认姿态（断电）。
         * 2026-10-15 改动：COVER 结束不再复位 PF12，若上一颗是 4~6 竖板/4/5/6 横板，
         * 此时 PF12 仍为高；这里在"无下一颗样品"时复位，避免转动机构长期通电发热。 */
        RotationCtl_EnsureDefault(sm->arm_id);
        /* Keep per-arm idle duration, but request only ONE coordinated whole-machine round. */
        if (!FullHomeIdleSceneIsClear(sm)) {
            ClearFullHomeIdleTracking(sm);
        } else {
            if (sm->full_home_idle_start_tick == 0U) sm->full_home_idle_start_tick = now_tick;
            if (!sm->auto_idle_home_done_for_empty_period &&
                (now_tick - sm->full_home_idle_start_tick) >= FULL_AXIS_HOME_IDLE_TIMEOUT_MS &&
                TryRequestIdleFullHoming(now_tick)) {
                return;
            }
        }

        if (sm->xy_ref_idle_armed_tick == 0U) {
            sm->xy_ref_idle_armed_tick = now_tick;
        }

        if (((now_tick - sm->xy_ref_idle_armed_tick) >= (XY_REF_IDLE_ARM_MS)) &&
            XYRefShouldStartAutoMaint(sm, now_tick)) {
            if (!XYRefStartAutoMaint(sm)) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }

            if (XYRefFormalHomeCompleted(sm)) {
                XYRefFinalizeSuccess(sm, now_tick);
            }
            return;
        }
    } else {
        sm->full_home_idle_start_tick = 0U;
        sm->auto_idle_home_done_for_empty_period = 0U;
        sm->xy_ref_idle_armed_tick = 0U;
    }

    /* ===== 原有的IDLE逻辑 ===== */
    /* 检查队列中是否有可处理的样品
     * 2026-11-12 P4 跨臂准入调度：开关打开时改走带可行性过滤的选样——
     * 按 Y 从大到小逐个过「这一轮能不能起步去抓」的判据（去/换一颗/等），
     * 返回第一个可抓的；全不通过返回 0xFF，下面的空队分支天然生效，
     * 本臂留在 IDLE 下一轮重判，料保持 PENDING 不改状态。
     * 开关关闭时行为与落码前逐字节一致。 */
#if INTER_ARM_ADMIT_ENABLE
    uint32_t picked_timestamp_ms = 0U;
    uint16_t picked_sequence_number = 0U;
    index = FindAdmissibleSample(sm, &picked_timestamp_ms, &picked_sequence_number);
#else
    index = SampleQueue_FindNextSample(&sm->sample_queue,
                                       Intercept_GetConveyorSpeed(),
                                       now_tick);
#endif

    if (index == 0xFF) {
        /* 没有可处理的样品 */
        return;
    }

#if INTER_ARM_ADMIT_ENABLE
    /* P4：FindAdmissibleSample 遍历多颗候选期间，UART_RX 任务可能 AddSample /
     * 清理队列改 head，逻辑索引会漂移。用选中料的 timestamp + sequence_number
     * 双键重新定位（SampleQueue_FindByIdentifier 是既有接口，内部自带临界区）：
     * 既避免抓错料，队列变动后也仍能抓到原本选中的那颗（不丢一次机会）。
     * ⚠ 残余窗口：FindByIdentifier → PeekAt → UpdateStatus 之间仍非原子；
     *   彻底消除需队列层提供「定位 + 改状态」原子接口，不在本期范围。 */
    index = SampleQueue_FindByIdentifier(&sm->sample_queue,
                                         picked_timestamp_ms,
                                         picked_sequence_number);
    if (index == 0xFF) {
        /* 选中的料已被清理 → 留 IDLE，下一轮全量重扫 */
        return;
    }
#endif

    /* 获取样品数据 */
    if (SampleQueue_PeekAt(&sm->sample_queue, index, &sm->current_sample) != 0) {
        return;
    }

    /* 标记样品为处理中 */
    SampleQueue_UpdateStatus(&sm->sample_queue, index, SAMPLE_STATUS_PROCESSING);
    sm->has_current_sample = 1;
    sm->current_sample_timestamp = sm->current_sample.timestamp_ms;  /* 保存时间戳用于查找 */
    sm->current_sample_sequence = sm->current_sample.sequence_number;
    sm->current_sample_foam_required = (sm->current_sample.zone_id >= 1U && sm->current_sample.zone_id <= ZONE_SAMPLE_COUNT) ?
                                          sm->zone_foam_required[sm->current_sample.zone_id - 1U] : 1U;
#if INTER_ARM_ADMIT_ENABLE
    SetArm0Reservation(sm);
#endif

    /* 转动提前到"样品被取出、准备处理"这一刻 —— 让转动机构有整个 PREMEASURE/TRACK 的时间完成动作。
     * 🔴 2026-11-16 横竖板对调：判定由原 (flag!=0) 改为 (flag==0) ——
     *   横板(0) → 高（转 90°，抓取保持，抬起 step5 即回低）；竖板(1) → 低（全程默认姿态不转）。
     *   COVER 结束不复位 PF12，改在这里按新样品类型一次到位；同类型连续时 SetLevel 电平不变、
     *   去抖直接返回，消除多余翻转。泡沫棉区(6)横放，取棉全程不转。 */
    RotationCtl_SetLevel(sm->arm_id, (sm->current_sample.orientation_flag == 0U) ? 1U : 0U);

    /* 先锁定本次样品的摆放点。区域首次出现时走预测距，否则直接使用区域缓存。 */
    if (ZoneManager_GetZonePosition(sm->arm_id,
                                    sm->current_sample.zone_id,
                                    &sm->target_zone_x,
                                    &sm->target_zone_y) != 0U) {
        AbortCurrentSample(sm, ERROR_POSITION_INVALID, 2);
        return;
    }

    sm->target_zone_id = sm->current_sample.zone_id;
    if (IsSampleZoneHeightValid(sm->target_zone_id) &&
        sm->zone_height_valid[sm->target_zone_id - 1U] != 0U) {
        sm->place_z_descent_mm = GetSampleZoneHeight(sm, sm->target_zone_id);
        sm->sample_place_z_descent_mm = sm->place_z_descent_mm;
        sm->place_distance_valid = 1U;
        sm->place_height_refresh_pending = 1U;
        EnterState(sm, WORK_STATE_TRACK);
    } else {
        sm->place_distance_valid = 0U;
        sm->place_height_refresh_pending = 0U;
        sm->place_z_descent_mm = 0.0f;
        sm->sample_place_z_descent_mm = 0.0f;
        EnterState(sm, WORK_STATE_PREMEASURE);
    }
}

static uint8_t IsSampleZoneHeightValid(uint8_t zone_id) {
    return (zone_id >= 1U && zone_id <= ZONE_SAMPLE_COUNT) ? 1U : 0U;
}

static float GetSampleZoneHeight(const SortingStateMachine_t* sm, uint8_t zone_id) {
    if (sm == NULL || !IsSampleZoneHeightValid(zone_id)) {
        return DEFAULT_ZONE_HEIGHT_MM;
    }

    return sm->zone_height_mm[zone_id - 1U];
}

static void UpdateSampleZoneHeight(SortingStateMachine_t* sm, uint8_t zone_id, float height_mm) {
    if (sm == NULL || !IsSampleZoneHeightValid(zone_id)) {
        return;
    }

    sm->zone_height_mm[zone_id - 1U] = height_mm;
    sm->zone_height_valid[zone_id - 1U] = 1U;
}

/**
  * @brief  上报区域满框 / 解除事件（N3：事件型 ACK，不新增帧类型）
  * @note   帧：address=sm->dev_addr（自带臂号）、seq=0（与 0xF0 主动上报同口径）、
  *         cmd=CMD_EVENT_ZONE_FULL|0x80=0xFE、payload=[result_code, zone_id]。
  *         0xFE 的 payload[1] 借 ACK 的 stage 字段装 zone_id，只对这一帧特例解析。
  *         满框用 ACK_RESULT_ZONE_FULL(0x09)，解除用 ACK_RESULT_ACCEPTED(0x00)。
  *         只在 stack_zone_high 的边沿调用，60s 报警显示窗口内不重复发。
  */
static void ReportZoneFullEvent(SortingStateMachine_t* sm,
                                uint8_t zone_id,
                                uint8_t is_full) {
    uint8_t result_code;

    if (sm == NULL || !IsSampleZoneHeightValid(zone_id)) {
        return;
    }

    result_code = (is_full != 0U) ? (uint8_t)ACK_RESULT_ZONE_FULL
                                  : (uint8_t)ACK_RESULT_ACCEPTED;
    (void)Production_UART_SendACK(sm->huart,
                                  sm->dev_addr,
                                  CMD_EVENT_ZONE_FULL,
                                  0U,
                                  result_code,
                                  zone_id);
}

/**
  * @brief  发起一次本臂的区域高度复测（PREMEASURE / PLACE 共用）
  * @retval 0=请求已发出（调用方步进到轮询态），1=总线被另一臂占用或发送失败
  * @note   两臂共用一条 USART3 485 总线，StartRead 在对方 WAITING 时会拒绝。
  *         此时**不能步进到轮询态**，否则本臂会读到对方的 DONE、却取本臂
  *         旧缓存当本次读数。返回 1 时保持发起态，下一 tick 自动重试；
  *         且不刷新 place_modbus_start_tick，保证重试条件立即成立。
  */
static uint8_t StartZoneHeightRead(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 1U;
    }

    if (Modbus_Sensor_StartRead(sm->arm_id) != 0U) {
        return 1U;
    }

    sm->place_modbus_start_tick = osKernelGetTickCount();
    return 0U;
}

static ZoneHeightReadResult_t PollZoneHeightRead(SortingStateMachine_t* sm) {
    ModbusSensorState_t sensor_state;

    if (sm == NULL) {
        return ZONE_HEIGHT_READ_RETRY;
    }

    Modbus_Sensor_Poll();
    sensor_state = Modbus_Sensor_GetStateFor(sm->arm_id);
    if (sensor_state == MODBUS_SENSOR_DONE) {
        uint16_t distance_mm;

        /* 先消费终态（释放总线 + 清 DONE 残留），再取本臂缓存。
         * 不消费的话，另一臂或下一轮会再次看到这个 DONE 并重复用旧值。 */
        Modbus_Sensor_Consume(sm->arm_id);
        distance_mm = Modbus_Sensor_GetDistance(sm->arm_id);

        if (distance_mm < ZCfg_Get(sm->arm_id)->read_far_limit_mm) {
            sm->place_z_descent_mm = CalculatePlaceZDescent(sm->arm_id, distance_mm);
            sm->sample_place_z_descent_mm = sm->place_z_descent_mm;
            sm->place_distance_valid = 1U;
            sm->place_retry_count = 0U;
            UpdateSampleZoneHeight(sm, sm->target_zone_id, sm->place_z_descent_mm);

            /* ---- 料堆超高预警（新增）：只读写预警专用字段，不影响以上任何值 ---- */
            if (IsSampleZoneHeightValid(sm->target_zone_id) != 0U &&
                sm->work_state == WORK_STATE_PLACE) {
                uint8_t zone_idx = (uint8_t)(sm->target_zone_id - 1U);
                uint8_t prev_high = sm->stack_zone_high[zone_idx];
                uint8_t now_high = (sm->place_z_descent_mm <= ZCfg_Get(sm->arm_id)->stack_alarm_mm) ? 1U : 0U;

                /* "放料并复测"链路：复测换算下降距离 ≤ 阈值 → 该区域标记超高（红灯+蜂鸣）；
                 * 回升到 > 阈值（料被取走）→ 自动解除 */
                sm->stack_zone_high[zone_idx] = now_high;

                /* N3：只在标记翻转时上报一次（0→1 满框 / 1→0 解除），
                 * 不按 tick 重复发，也不受 60s 报警显示窗口影响。
                 * 两臂各自上报，上位机靠 address 区分。 */
                if (prev_high != now_high) {
                    /* 满框只报警 + 上报，不暂停、不回零、不跳棉：
                     * 保持一直在用的"满框后接着抓"语义，机器照常抓下一颗。
                     * 旧 0x77 → HandleFullEvent → Pause → 回零 链随侧链一起废弃，勿接回。 */
                    ReportZoneFullEvent(sm, sm->target_zone_id, now_high);
                }
            }

            return ZONE_HEIGHT_READ_SUCCESS;
        }
    }

    if (sensor_state == MODBUS_SENSOR_IDLE ||
        sensor_state == MODBUS_SENSOR_TIMEOUT ||
        sensor_state == MODBUS_SENSOR_CRC_ERROR ||
        sensor_state == MODBUS_SENSOR_DONE) {
        /* 失败终态也要消费，避免 TIMEOUT/CRC_ERROR 残留串到另一臂 */
        Modbus_Sensor_Consume(sm->arm_id);
        if (sm->place_retry_count < UINT8_MAX) {
            sm->place_retry_count++;
        }
        sm->place_modbus_start_tick = osKernelGetTickCount();
        return ZONE_HEIGHT_READ_RETRY;
    }

    if ((osKernelGetTickCount() - sm->place_modbus_start_tick) >= MODBUS_Z_READ_TIMEOUT_MS) {
        Modbus_Sensor_Consume(sm->arm_id);
        if (sm->place_retry_count < UINT8_MAX) {
            sm->place_retry_count++;
        }
        sm->place_modbus_start_tick = osKernelGetTickCount();
        return ZONE_HEIGHT_READ_RETRY;
    }

    return ZONE_HEIGHT_READ_WAIT;
}

static void ContinueAfterPlace(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->place_step = 0U;
    sm->place_height_refresh_pending = 0U;

    if (ShouldSkipFoamFlowForCurrentSample(sm) || ShouldSkipFoamFlowOnZoneFull(sm)) {
        CompleteCurrentSampleAndHandlePause(sm);
        return;
    }

    /* 棉区按臂取：ID 仍是本臂本地 6（2026-11-16 泡沫区由 7 改为 6），靠 arm 选表，不再硬编码全局 ZONE_ID_FOAM_A */
    uint8_t foam_zone_id = ZoneManager_GetFoamZone(sm->arm_id,
                                                    sm->current_sample.zone_id);
    if (foam_zone_id == 0U) {
        foam_zone_id = ZONE_ID_FOAM_A;   /* 防御回退到本臂棉区（当前 ID=6） */
    }
    (void)ZoneManager_GetZonePosition(sm->arm_id, foam_zone_id,
                                      &sm->foam_zone_x,
                                      &sm->foam_zone_y);
    EnterState(sm, WORK_STATE_GETFOAM);
}

/**
  * @brief  区域首次处理时移动到摆放点并完成首轮高度校准
  * @note   测距异常、超时和 CRC 错误均保留原 PLACE 的稳定等待后重试语义。
  */
static void State_Premeasure(SortingStateMachine_t* sm) {
    if (sm->premeasure_step == 0U) {
        float current_x, current_y;
        float dx, dy;
        const float x_eps = 0.5f / PULSES_PER_MM_X;
        const float y_eps = 0.5f / PULSES_PER_MM_Y;
        uint8_t need_x;
        uint8_t need_y;

        Production_Motor_GetPosition(SM_XAXIS(sm), &current_x);
        Production_Motor_GetPosition(SM_YAXIS(sm), &current_y);
        dx = SM_TARGET_ARM_X(sm, sm->target_zone_x) - current_x;
        dy = SM_TARGET_ARM_Y(sm, sm->target_zone_y) - current_y;
        need_x = (fabsf(dx) >= x_eps);
        need_y = (fabsf(dy) >= y_eps);

        if (!need_x && !need_y) {
            sm->move_settle_tick = osKernelGetTickCount();
            sm->premeasure_step = 2U;
            return;
        }

        {
            if (!TryStartXYMoveWithSafety(sm, dx, dy)) {
                return;
            }
        }

        sm->premeasure_step = 1U;
    } else if (sm->premeasure_step == 1U) {
        if (Production_Motor_WaitMultiAxis(SM_DONE_XY(sm))) {
            if (sm->cancel_pickup_pending != 0U) {
                CompleteCurrentPickupCancel(sm);
                return;
            }
            sm->move_settle_tick = osKernelGetTickCount();
            sm->premeasure_step = 2U;
        }
    } else if (sm->premeasure_step == 2U) {
        uint32_t elapsed = osKernelGetTickCount() - sm->move_settle_tick;
        if (elapsed >= MOVE_SETTLE_DELAY_MS) {
            /* 总线被另一臂占用时保持发起态，下一 tick 自动重试 */
            if (StartZoneHeightRead(sm) == 0U) {
                sm->premeasure_step = 3U;
            }
        }
    } else if (sm->premeasure_step == 3U) {
        ZoneHeightReadResult_t read_result = PollZoneHeightRead(sm);
        if (read_result == ZONE_HEIGHT_READ_SUCCESS) {
            if (sm->cancel_pickup_pending != 0U) {
                CompleteCurrentPickupCancel(sm);
                return;
            }
            sm->premeasure_step = 0U;
            EnterState(sm, WORK_STATE_TRACK);
        } else if (read_result == ZONE_HEIGHT_READ_RETRY) {
            if (sm->cancel_pickup_pending != 0U) {
                CompleteCurrentPickupCancel(sm);
                return;
            }
            sm->premeasure_step = 4U;
        }
    } else if (sm->premeasure_step == 4U) {
        uint32_t elapsed = osKernelGetTickCount() - sm->place_modbus_start_tick;
        if (elapsed >= MODBUS_SENSOR_STABLE_DELAY_MS) {
            if (StartZoneHeightRead(sm) == 0U) {
                sm->premeasure_step = 3U;
            }
        }
    }
}

/**
  * @brief  追踪状态 - 计算并移动到拦截位置
  * @note   TRACK 被刻意拆成“两段式”：
  *         先发一次拦截计划，再在等待窗口里按需要受控重规划，
  *         而不是每个周期都暴力重算 + 重发 XY。
  */
static void State_Track(SortingStateMachine_t* sm) {
    /* 获取当前位置 */
    float current_x, current_y;
    uint32_t current_time_ms;
    float sample_current_y;
    float target_y;
    uint32_t pickup_lead_time_ms;

    Production_Motor_GetPosition(SM_XAXIS(sm), &current_x);
    Production_Motor_GetPosition(SM_YAXIS(sm), &current_y);

    if (sm->track_step == TRACK_STEP_PLAN_AND_MOVE) {
        /* 只在进入TRACK时计算一次拦截点，避免运动过程中用旧坐标反复重算 */
        /* gripper_x/y 需与机台系 intercept_x/y 同尺估 ETA；
         * current_x/current_y 保持账本系，后面 4716 附近的 dx 还要用它当减数 */
        float plan_gripper_x = SM_GRIPPER_MACHINE_X(sm, current_x);
        float plan_gripper_y = SM_GRIPPER_MACHINE_Y(sm, current_y);
        uint8_t result = Intercept_Calculate(&sm->current_sample,
                                              osKernelGetTickCount(),
                                              plan_gripper_x,
                                              plan_gripper_y,
                                              sm->arm_id,
                                              &sm->intercept_plan);

        if (result != 0 || !sm->intercept_plan.reachable) {
            AbortCurrentSample(sm, ERROR_INTERCEPT_FAIL, 2);
            return;
        }

        /*
         * TRACK动态超时：
         * 使用当前候选拦截点ETA + 吸附提前量 + 额外缓冲，避免低速传送带场景下
         * 还没等到样品进入抓取窗口就被固定10秒超时提前判死。
         */
        UpdateTrackTimeout(sm, sm->intercept_plan.eta_ms);
        sm->track_last_plan_tick_ms = osKernelGetTickCount();
        sm->track_replan_pending = 0;

        /* 移动到拦截点（XY平面） */
        float dx = SM_TARGET_ARM_X(sm, (float)sm->intercept_plan.intercept_x) - current_x;
        float dy = SM_TARGET_ARM_Y(sm, (float)sm->intercept_plan.intercept_y) - current_y;
        const float x_eps = 0.5f / PULSES_PER_MM_X;
        const float y_eps = 0.5f / PULSES_PER_MM_Y;
        uint8_t need_x = (fabsf(dx) >= x_eps);
        uint8_t need_y = (fabsf(dy) >= y_eps);

        if (need_x || need_y) {
            if (!TryStartXYMoveWithSafety(sm, dx, dy)) {
                return;
            }
        }

        sm->track_step = TRACK_STEP_WAIT_SAMPLE;
    }

    /* 第一步只负责发起XY移动，后续统一走等待逻辑 */
    if (!Production_Motor_WaitMultiAxis(SM_DONE_XY(sm))) {
        return;
    }

    if (sm->cancel_pickup_pending != 0U) {
        CompleteCurrentPickupCancel(sm);
        return;
    }

    current_time_ms = osKernelGetTickCount();
    Intercept_AdvanceSampleToTime(&sm->current_sample,
                                  Intercept_GetConveyorSpeed(),
                                  current_time_ms);

    if (TryReplanTrack(sm, current_x, current_y, current_time_ms)) {
        return;
    }

    target_y = (float)sm->intercept_plan.intercept_y;
    sample_current_y = Intercept_GetSampleCurrentY(&sm->current_sample, current_time_ms);

    /* 样品已经离开分拣区域，直接放弃 */
    if (Intercept_ShouldDiscard(sample_current_y)) {
        AbortCurrentSample(sm, ERROR_SAMPLE_LOST, 2);
        return;
    }

    /* XY到位时样品已跑过拦截点，说明错过下压窗口（流向Y-→Y+：跑过 = y > target_y） */
    if (sample_current_y > target_y) {
        AbortCurrentSample(sm, ERROR_INTERCEPT_FAIL, 2);
        return;
    }

    sm->intercept_plan.eta_ms = Intercept_CalculateSampleArrivalTime(
        &sm->current_sample,
        current_time_ms,
        target_y
    );

    /* 竖板：PICKUP 一进拦截点就要**确定性地等满一次 settle**（由 EnterState 里的
     * RotationCtl_RearmSettle(sm->arm_id) 保证起算点 = 进 PICKUP 那一刻），这 1s 必须算进提前量，
     * 触发才会相应提前，否则下压会迟到约 1s（50mm/s 下 = 50mm）。
     * 横板不加（PF12 不变电平 → 无 settle 等待）。
     * ⚠️ 2026-10-01 教训：曾因"转动已提前到取料前、以为 settle 早就走完"而删掉本项，
     *    结果机器带载时样品出队偏晚 → PICKUP 处照样要等 settle → **抓取偏晚约 5cm**。 */
    pickup_lead_time_ms = (uint32_t)Intercept_GetZDescentTimeMs() +
                          PICKUP_MEASURE_DELAY_MS +
                          ((sm->current_sample.orientation_flag == 0U) ? ROTATION_Z_SETTLE_MS : 0U);

    /* XY到位后，开阀比PICKUP触发额外提前200ms；测距和Z下压仍按原提前量触发。
     * TRACK阶段尚无载荷，取消/放弃/故障/急停均可关闭这段预吸附。 */
    if (sm->vacuum_on == 0U &&
        sm->intercept_plan.eta_ms <= (pickup_lead_time_ms + PICKUP_VACUUM_EXTRA_LEAD_MS)) {
        VacuumOn(sm->arm_id);
        sm->vacuum_on = 1;
    }

    if (sm->intercept_plan.eta_ms <= pickup_lead_time_ms) {
        EnterState(sm, WORK_STATE_PICKUP);
    }
}

/**
  * @brief  吸附状态 - 到拦截区测距后Z轴下降，电磁阀吸附
  * @note   到位等待 PICKUP_MEASURE_DELAY_MS 后读取传感器；超出本臂窗口或读取失败时按重试间隔重读。
  *         有效读数先按本臂上限钳位，再减安装偏移、加抓取尾量，最后做最小下降限幅。
  */
static void State_Pickup(SortingStateMachine_t* sm) {
    if (sm->cancel_pickup_pending != 0U &&
        sm->pickup_step != 0U &&
        sm->pickup_step != 1U &&
        sm->pickup_step != 6U &&
        sm->pickup_step != 7U) {
        CompleteCurrentPickupCancel(sm);
        return;
    }

    if (sm->pickup_step == 0) {
        /* settle 闸门：竖板进 PICKUP 时起算点已被 `RotationCtl_RearmSettle(sm->arm_id)` 重设，
         * 所以这里**每次都会实打实等满 ROTATION_Z_SETTLE_MS**，与机器负载无关；
         * 该时长已计入下压提前量 L（三处 pickup_lead_time_ms 里的 +ROTATION_Z_SETTLE_MS）。
         * 🔴 2026-10-12：ROTATION_Z_SETTLE_MS 已按现场要求改为 **0** ⇒ 本闸门恒放行、不再等待。
         * 横板不产生边沿 → 闸门未 armed → 立即放行，无任何延时。
         * ⚠️ 位置仍然必须在"测距"之前，不能只挡在"下压"之前：
         *    PICKUP 的测距是"测吸盘正下方的东西"（据此算下降距离），原设计里
         *    测距完成时刻与样品到达拦截点是对齐的（靠 L 里的 PICKUP_MEASURE_DELAY_MS 配出来）。
         *    若把闸门放到测距之后，测距会提前一个 settle 时长发生，那时样品还在拦截点上游，
         *    传感器读到的是**皮带**而不是板子 → 下降距离偏大一个板厚 → 压过头。
         *    本判断全程非阻塞（XY / 通讯 / 皮带照常跑），只是本轮不往下推进。 */
        if (!RotationCtl_ZMotionAllowed(sm->arm_id)) {
            return;  /* 留在 step0，下一轮再试 */
        }
        /* 准备Z轴 */
        Motor_Status_t st = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->pickup_step = 1;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
    } else if (sm->pickup_step == 1) {
        /* 等待Z轴准备 → 先让机构在拦截区稳定，再开始测距 */
        if (Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
            sm->pickup_measure_start_tick = osKernelGetTickCount();
            sm->pickup_measure_retry_count = 0U;
            sm->pickup_step = 6U;
        }
    } else if (sm->pickup_step == 6U) {
        /* 到拦截区后延时0.5秒，避免运动振动影响读数 */
        if ((osKernelGetTickCount() - sm->pickup_measure_start_tick) >= PICKUP_MEASURE_DELAY_MS) {
            /* 注：真空阀不在这里开，已提前到 TRACK 锁定判定处（见 State_Track 注释）。
             * 总线忙时保持 step 6、不刷新 tick，下一 tick 立即重试 */
            if (Modbus_Sensor_StartRead(sm->arm_id) == 0U) {
                sm->pickup_measure_start_tick = osKernelGetTickCount();
                sm->pickup_step = 7U;
            }
        }
    } else if (sm->pickup_step == 7U) {
        /* 轮询测距；只有落在本臂窗口（臂1 52~175 / 臂2 52~158 mm）内的读数才允许下压 */
        Modbus_Sensor_Poll();
        ModbusSensorState_t sensor_state = Modbus_Sensor_GetStateFor(sm->arm_id);
        if (sensor_state == MODBUS_SENSOR_DONE) {
        uint16_t distance_mm;
        const ZMeasureCfg_t *zcfg = ZCfg_Get(sm->arm_id);
        Modbus_Sensor_Consume(sm->arm_id);   /* 消费终态，释放总线 */
        distance_mm = Modbus_Sensor_GetDistance(sm->arm_id);
        if (distance_mm >= zcfg->pickup_win_min_mm && distance_mm <= zcfg->pickup_win_max_mm) {
                /* 2026-10-01 现场要求：测距读数超过上限一律按上限计算（限制最大下压深度）。
                 * 2026-10-08 用户要求：上限 94 → **98mm**（>98 一律按 98 算）。
                 * 2026-11-21：窗口/钳位/偏移/尾量/最小下降全部按臂取 g_zcfg[]；
                 *   同日 16:45 钳位按臂改为 **臂1=171 / 臂2=148**，窗口上限 175 / 152；
                 *   2026-11-22 14:59 臂2 窗口上限 **152 → 158**（钳位仍 148）。
                 * 放在有效性判据之后 ⇒ 窗口本身不变，只有窗口内超过钳位的那段被压平：
                 *   臂1 读数 (171,175] → 按 171 算；臂2 读数 (148,158] → 按 148 算。
                 *   读数超出各臂窗口上限仍判无效并重试（保留"传感器没读到物体"的保护）。 */
                if (distance_mm > zcfg->pickup_clamp_max_mm) {
                    distance_mm = zcfg->pickup_clamp_max_mm;
                }
                /* 下降距离 = 钳位后读数 − 本臂安装偏移 + 抓取尾量：
                 *   臂1 = 读数−44+7 = 读数−37，最大 171−44+7 = **134mm**；
                 *   臂2 = 读数−57+8 = 读数−49，最大 148−57+8 = **99mm**。
                 *   2026-11-24：臂1 抓取尾量 +2→+6→+8→+10；臂2 偏移 54→57、尾量 +2→+4→+6→+9。
                 *   2026-11-25：抓取尾量臂1 +10→+7→+5→+7 / 臂2 +9→+5→+3→+6。
                 *   2026-11-26：臂2抓取尾量 +6→+8；最小下降仍为本臂 min_descent_mm（2mm）。 */
                sm->pickup_z_descent_mm = (float)distance_mm - zcfg->sensor_height_offset_mm
                                          + zcfg->pickup_extra_mm;
                if (sm->pickup_z_descent_mm < zcfg->min_descent_mm) {
                    sm->pickup_z_descent_mm = zcfg->min_descent_mm;
                }
                sm->pickup_measure_retry_count = 0U;
                sm->pickup_step = 9U;
            } else {
                sm->pickup_measure_start_tick = osKernelGetTickCount();
                sm->pickup_measure_retry_count++;
                sm->pickup_step = 8U;
            }
        } else if (sensor_state == MODBUS_SENSOR_TIMEOUT ||
                   sensor_state == MODBUS_SENSOR_CRC_ERROR ||
                   (osKernelGetTickCount() - sm->pickup_measure_start_tick) >= MODBUS_Z_READ_TIMEOUT_MS) {
            Modbus_Sensor_Consume(sm->arm_id);   /* 清失败终态，避免串到另一臂 */
            sm->pickup_measure_start_tick = osKernelGetTickCount();
            sm->pickup_measure_retry_count++;
            sm->pickup_step = 8U;
        }
    } else if (sm->pickup_step == 8U) {
        /* 失败后固定间隔0.2秒重新发起一次读取，持续重试直到有效 */
        if ((osKernelGetTickCount() - sm->pickup_measure_start_tick) >= PICKUP_MEASURE_RETRY_INTERVAL_MS) {
            if (Modbus_Sensor_StartRead(sm->arm_id) == 0U) {
                sm->pickup_measure_start_tick = osKernelGetTickCount();
                sm->pickup_step = 7U;
            }
        }
    } else if (sm->pickup_step == 9U) {
        /* 测距有效后下发Z轴下降命令（正=下降）；
         * 兜底：正常情况下 settle 闸门已在 step0 消费掉，这里是二次防线 */
        if (!RotationCtl_ZMotionAllowed(sm->arm_id)) {
            return;  /* 留在本步，下一轮再试 */
        }
        /* 吸附电磁阀已在TRACK中、比PICKUP触发额外提前200ms开启；
         * 这里保留开阀是幂等兜底（abort/故障时序若把阀关过、或极短行程直接跳步时确保已开）；
         * 同时置 vacuum_on=1（与阀物理状态一致）：abort / fault / ESTOP 清理靠它关阀。
         *    MoveRelative 返回 BUSY 时下一轮会再调一次（写引脚幂等，无副作用）。 */
        VacuumOn(sm->arm_id);
        sm->vacuum_on = 1;
        Motor_Status_t st = Production_Motor_MoveRelative(SM_ZAXIS(sm), sm->pickup_z_descent_mm);
        if (st == MOTOR_OK) {
            sm->pickup_step = 2U;
        } else if (st == MOTOR_BUSY) {
            /* 轴还在忙，等下一轮 */
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
    } else if (sm->pickup_step == 2) {
        /* 等待Z轴下降到位。真空阀已在TRACK阶段提前打开，step9再次兜底；
         * 这里只需启动"吸附稳定"计时，等待 VACUUM_SUCTION_DELAY_MS 后再回升。 */
        if (Production_Motor_WaitMultiAxis(SM_DONE_Z(sm))) {
            sm->state_enter_time = osKernelGetTickCount();
            sm->pickup_step = 3;
        }
    } else if (sm->pickup_step == 3) {
        /* 等待真空稳定 */
        uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
        if (elapsed >= VACUUM_SUCTION_DELAY_MS) {
            Motor_Status_t st = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
            if (st == MOTOR_OK || st == MOTOR_BUSY) {
                sm->pickup_step = 4;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->pickup_step == 4) {
        /* 等待Z轴准备 → 按测得距离上升回安全位（负=上升） */
        if (Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
            Motor_Status_t st = Production_Motor_MoveRelative(SM_ZAXIS(sm), -sm->pickup_z_descent_mm);
            if (st == MOTOR_OK) {
                sm->pickup_step = 5;
            } else if (st == MOTOR_BUSY) {
                /* 轴还在忙，等下一轮 */
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->pickup_step == 5) {
        /* 等待Z轴上升到位 → 进入移动状态 */
        if (Production_Motor_WaitMultiAxis(SM_DONE_Z(sm))) {
            /* 物料已取起：转动控制一律恢复默认姿态（低电平）。
             * 2026-11-16 横竖板对调后：横板在选出时转 H，这里抬起即回 L（抬起后全程默认）；
             * 竖板全程默认、本来就是 L（空操作不产生边沿）；泡沫棉横放。
             * IsDeferredSample 因两表全 0 恒返回 0 ⇒ 本分支无条件执行 EnsureDefault。 */
            if (!RotationCtl_IsDeferredSample(sm)) {
                RotationCtl_EnsureDefault(sm->arm_id);
            }
            /* 摆放点和下降距离已在拦截前锁定，直接返回摆放点。 */
            sm->pickup_step = 0;
            EnterState(sm, WORK_STATE_MOVE);
        }
    }
}

/**
  * @brief  移动状态 - 移动到目标区域
  * @note   MOVE 故意只管 XY 平面搬运，不夹带任何 Z 工艺动作。
  *         这样 PLACE/GETFOAM/COVER 都能默认“进入时 Z 已在安全上位”。
  */
static void State_Move(SortingStateMachine_t* sm) {
    if (sm->move_step == 0) {
        /* step 0: 计算并发送XY移动命令（只执行一次） */
        float current_x, current_y;
        Production_Motor_GetPosition(SM_XAXIS(sm), &current_x);
        Production_Motor_GetPosition(SM_YAXIS(sm), &current_y);

        float dx = SM_TARGET_ARM_X(sm, sm->target_zone_x) - current_x;
        float dy = SM_TARGET_ARM_Y(sm, sm->target_zone_y) - current_y;

        const float x_eps = 0.5f / PULSES_PER_MM_X;
        const float y_eps = 0.5f / PULSES_PER_MM_Y;
        uint8_t need_x = (fabsf(dx) >= x_eps);
        uint8_t need_y = (fabsf(dy) >= y_eps);

        if (!need_x && !need_y) {
            /* 已在目标位置，非测距流程无需额外等待，直接进入放置。 */
            EnterState(sm, WORK_STATE_PLACE);
            return;
        }

        if (!TryStartXYMoveWithSafety(sm, dx, dy)) {
            return;
        }

        sm->move_step = 1;
    } else if (sm->move_step == 1) {
        /* step 1: 等待XY轴到位 */
        if (Production_Motor_WaitMultiAxis(SM_DONE_XY(sm))) {
            /* 后续使用缓存高度，不需要为测距保留稳定等待。 */
            EnterState(sm, WORK_STATE_PLACE);
        }
    } else if (sm->move_step == 2) {
        /* 兼容旧步骤号：当前流程不再进入该等待步骤。 */
        EnterState(sm, WORK_STATE_PLACE);
    } else if (sm->move_step == 3) {
        /* 兼容旧步骤号：当前流程不再进入该等待步骤。 */
        EnterState(sm, WORK_STATE_PLACE);
    }
}

/**
  * @brief  根据 Modbus 测距值计算 Z 轴放置下降距离
  * @param  arm: 臂号（0=臂1，1=臂2），用于取该臂的 g_zcfg[] 参数
  * @param  sensor_distance_mm: 传感器读数 (mm)
  * @retval 计算后的 Z 轴相对下降距离 (mm)，已做安全限幅
  */
static float CalculatePlaceZDescent(uint8_t arm, uint16_t sensor_distance_mm)
{
    const ZMeasureCfg_t *cfg = ZCfg_Get(arm);

    /* 先减去传感器安装高度偏移，再应用PLACE偏移
     * 臂1 = 读数−44−40 = **读数−84**；臂2 = 读数−57−40 = **读数−97**。
     * （2026-11-01 换加长吸盘：偏移 42→54，放置随之整体上抬 12mm；
     *   本处不再额外减 12mm，避免重复扣减）
     * ⚠️ 偏移/余量按臂取值（g_zcfg[arm]），2026-11-24 臂2偏移调为57mm，11-25臂1调为44mm。
     * ⚠️ 本函数返回值同时写入区域高度缓存并驱动料堆超高报警（cfg->stack_alarm_mm），
     *    同一读数下臂2 换算值比偏移 54 时小 3mm，报警阈值仍为 230mm。 */
    float actual_distance = (float)sensor_distance_mm - cfg->sensor_height_offset_mm;
    float descent_mm = actual_distance + cfg->place_offset_mm;

    if (descent_mm < cfg->min_descent_mm) {
        descent_mm = cfg->min_descent_mm;
    }

    return descent_mm;
}

/**
  * @brief  放置状态 - Z轴下降，释放样品
  * @note   Z轴下降距离来自当前样品区域的高度表缓存。
  *         后续样品在回升稳定后再测距更新该区域缓存。
  */
static void State_Place(SortingStateMachine_t* sm) {

    if (sm->place_step == 0) {
        /* 预测距缓存失效时禁止使用上一颗样品的旧高度。 */
        if (!sm->place_distance_valid) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return;
        }

        /* 区域 4/5/6 横板：到摆放区域后再旋转（转 90° 放料，2026-10-13 起）。
         * 在 Z 下压前切高，step3 的 RotationCtl_ZMotionAllowed(sm->arm_id) 会等 settle 再下压。 */
        if (RotationCtl_IsCrossBoardRotateSample(sm)) {
            RotationCtl_SetLevel(sm->arm_id, 1U);
        }

        sm->place_z_descent_mm = sm->sample_place_z_descent_mm;
        sm->place_modbus_start_tick = 0;
        Motor_Status_t st = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->place_step = 1;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
    } else if (sm->place_step == 1) {
        /* 等待 Z 轴准备，直接使用拦截前缓存的下降距离。 */
        if (Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
            sm->place_step = 3;
        }
    } else if (sm->place_step == 3) {
        /* 根据拦截前预测距缓存下发 Z 轴相对下降运动。PF12 刚变电平时先等够 settle（ROTATION_Z_SETTLE_MS，当前 0）。 */
        if (!RotationCtl_ZMotionAllowed(sm->arm_id)) {
            return;
        }
        Production_Motor_ArmZSpeedOverride(sm->arm_id, MOTOR_RPM_Z_FAST);
        if (Production_Motor_MoveRelative(SM_ZAXIS(sm), sm->place_z_descent_mm) == MOTOR_OK) {
            sm->place_step = 4;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
    } else if (sm->place_step == 4) {
        /* 最后5mm提前关阀，但仍等Z到位才起算250ms释放等待。 */
        ReleaseVacuumNearZTarget(sm);
        if (Production_Motor_WaitMultiAxis(SM_DONE_Z(sm))) {
            /* 短行程或轮询未命中提前窗口时，到位关阀兜底。 */
            if (sm->vacuum_on != 0U) {
                VacuumOff(sm->arm_id);
                sm->vacuum_on = 0;
            }
            sm->state_enter_time = osKernelGetTickCount();
            sm->place_step = 5;
        }
    } else if (sm->place_step == 5) {
        /* 等待释放稳定 */
        uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
        if (elapsed >= VACUUM_RELEASE_DELAY_MS) {
            /* 保存样品放置位置（用于覆盖海绵膜） */
            sm->sample_place_x = sm->target_zone_x;
            sm->sample_place_y = sm->target_zone_y;
            Motor_Status_t st = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
            if (st == MOTOR_OK || st == MOTOR_BUSY) {
                sm->place_step = 6;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->place_step == 6) {
        /* 等待Z轴准备 */
        if (Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
            /* 已知距离上升：下降多少就上升多少，快速上行顶到上限位P05锚定（1.5倍速） */
            Production_Motor_ArmZSpeedOverride(sm->arm_id, MOTOR_RPM_Z_FAST);
            if (Production_Motor_MoveRelative(SM_ZAXIS(sm), -sm->place_z_descent_mm) == MOTOR_OK) {
                sm->place_step = 7;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->place_step == 7) {
        /* 等待Z轴到位 */
        if (Production_Motor_WaitMultiAxis(SM_DONE_Z(sm))) {
            /* 摆放完抬升到位：转动控制复位（仅当本样品还需覆盖珍珠棉时才复位）。
             * 2026-10-16 改动：现场并非每颗样品都加棉，故按需复位 ——
             *   - 需要加棉（current_sample_foam_required==1）：这里复位到 L，取棉 GETFOAM
             *     用默认姿态，盖棉前（GETFOAM step8 / COVER step1）再切 H；
             *   - 不加棉（==0）：保持 H 不回默认，直接回 IDLE，下一颗选中时按类型一次到位，
             *     消除"放料后掉 L、下一颗又切 H"的多余翻转（与 COVER step8 保持 H 同思路）。
             * 4~6 号竖板与区域 4/5/6 横板（抓取后转 90°）在有棉时回到默认姿态；其余情况空操作。 */
            if (sm->current_sample_foam_required != 0U) {
                RotationCtl_EnsureDefault(sm->arm_id);
            }
            /* 首次校准已经在拦截前完成；后续样品在回升稳定后刷新区域高度。 */
            sm->sample_place_z_descent_mm = sm->place_z_descent_mm;
            if (sm->place_height_refresh_pending) {
                sm->state_enter_time = osKernelGetTickCount();
                sm->place_step = 8U;
            } else {
                ContinueAfterPlace(sm);
            }
        }
    } else if (sm->place_step == 8U) {
        /* 回升完成后稳定1秒，再读取当前区域高度用于更新缓存。 */
        uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
        if (elapsed >= ZONE_HEIGHT_REFRESH_SETTLE_MS) {
            if (StartZoneHeightRead(sm) == 0U) {
                sm->place_step = 9U;
            }
        }
    } else if (sm->place_step == 9U) {
        ZoneHeightReadResult_t read_result = PollZoneHeightRead(sm);
        if (read_result == ZONE_HEIGHT_READ_SUCCESS) {
            ContinueAfterPlace(sm);
        } else if (read_result == ZONE_HEIGHT_READ_RETRY) {
            sm->place_step = 10U;
        }
    } else if (sm->place_step == 10U) {
        /* 测距失败后等待传感器稳定，再无限重试。 */
        uint32_t elapsed = osKernelGetTickCount() - sm->place_modbus_start_tick;
        if (elapsed >= MODBUS_SENSOR_STABLE_DELAY_MS) {
            if (StartZoneHeightRead(sm) == 0U) {
                sm->place_step = 9U;
            }
        }
    }
}

/**
  * @brief  取膜状态 - 移动到海绵膜区，吸附
  * @note   Z轴控制已改为 Modbus 测距传感器方案：
  *         - 下降距离 = 测距值 - 传感器安装高度偏移（52mm）
  *         - 上升同样距离回到安全位
  *         - 已移除珍珠棉区补偿命令
  *         GETFOAM 和 PICKUP 结构相似，但多了“样品区满框可直接跳过”的业务短路口。
  *         这个短路只允许发生在尚未下压取膜的前半段，避免半路放飞机构现场。
  */
static void State_GetFoam(SortingStateMachine_t* sm) {
    if (sm->getfoam_step <= 1U && ShouldSkipFoamFlowOnZoneFull(sm)) {
        /* GETFOAM 前半段尚未下压取膜，可直接停掉残余运动后走完成收尾。 */
        Production_Motor_EmergencyStop();
        Production_Motor_ClearResume();
        CompleteCurrentSampleAndHandlePause(sm);
        return;
    }

    if (sm->getfoam_step == 0) {
        /* 移动到海绵膜区 */
        float current_x, current_y;
        Production_Motor_GetPosition(SM_XAXIS(sm), &current_x);
        Production_Motor_GetPosition(SM_YAXIS(sm), &current_y);

        float dx = SM_TARGET_ARM_X(sm, sm->foam_zone_x) - current_x;
        float dy = SM_TARGET_ARM_Y(sm, sm->foam_zone_y) - current_y;
        const float x_eps = 0.5f / PULSES_PER_MM_X;
        const float y_eps = 0.5f / PULSES_PER_MM_Y;
        uint8_t need_x = (fabsf(dx) >= x_eps);
        uint8_t need_y = (fabsf(dy) >= y_eps);

        if (!need_x && !need_y) {
            sm->getfoam_step = 1;
        } else {
            if (!TryStartXYMoveWithSafety(sm, dx, dy)) {
                return;
            }

            sm->getfoam_step = 1;
        }
    } else if (sm->getfoam_step == 1) {
        /* 等待 XY 轴到位，准备 Z 轴 */
        if (Production_Motor_WaitMultiAxis(SM_DONE_XY(sm))) {
            /* 准备 Z 轴 */
            sm->getfoam_z_descent_mm = 0.0f;
            sm->getfoam_modbus_start_tick = 0;
            sm->getfoam_retry_count = 0;
            Motor_Status_t st = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
            if (st == MOTOR_OK || st == MOTOR_BUSY) {
                sm->getfoam_step = 2;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->getfoam_step == 2) {
        /* Z准备完成后进入测距稳定等待；取棉开阀恢复到step5下压到位时。 */
        if (Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
            sm->getfoam_modbus_start_tick = osKernelGetTickCount();
            sm->getfoam_step = 9;  /* 进入稳定等待步骤 */
        }
    } else if (sm->getfoam_step == 9) {
        /* 传感器稳定等待：等待传感器稳定后发起读取 */
        uint32_t elapsed = osKernelGetTickCount() - sm->getfoam_modbus_start_tick;
        if (elapsed >= MODBUS_SENSOR_STABLE_DELAY_MS) {
            /* 总线忙时保持 step 9；不刷新 tick，沿用原有"无限重试"语义 */
            if (Modbus_Sensor_StartRead(sm->arm_id) == 0U) {
                sm->getfoam_step = 3;
            }
        }
    } else if (sm->getfoam_step == 3) {
        /* 轮询 Modbus 测距结果 */
        Modbus_Sensor_Poll();
        ModbusSensorState_t sensor_state = Modbus_Sensor_GetStateFor(sm->arm_id);
        /* GETFOAM: 简单测距 - 无需基准比较保护 */
        if (sensor_state == MODBUS_SENSOR_DONE) {
            uint16_t distance_mm;
            const ZMeasureCfg_t *zcfg = ZCfg_Get(sm->arm_id);
            Modbus_Sensor_Consume(sm->arm_id);   /* 消费终态，释放总线 */
            distance_mm = Modbus_Sensor_GetDistance(sm->arm_id);

            /* 测距有效性检查：读数须 < read_far_limit_mm（按臂：臂1 490 / 臂2 475） */
            if (distance_mm < zcfg->read_far_limit_mm) {
                /* 下降距离 = 读数 − 本臂安装偏移 + 本臂取棉尾量：
                 *   臂1 = 读数−44+18 = **读数−26**；臂2 = 读数−57+16 = **读数−41**。
                 * （尾量轨迹：+5 → **+8（2026-10-01 现场要求再往下 3mm）**；
                 *   2026-11-01 换加长吸盘：偏移 42→54 已让取棉上抬 12mm，
                 *   2026-11-25 臂1取棉尾量 +8→+12→+15→+18、安装偏移54→44；11-26臂2取棉尾量 +8→+13→+16。） */
                sm->getfoam_z_descent_mm = (float)distance_mm - zcfg->sensor_height_offset_mm
                                            + zcfg->foam_extra_mm;
                if (sm->getfoam_z_descent_mm < zcfg->min_descent_mm) {
                    sm->getfoam_z_descent_mm = zcfg->min_descent_mm;
                }
                sm->getfoam_step = 4;  /* 直接使用测距值下降 */
            } else {
                /* 超限 ≥ read_far_limit_mm（臂1 490 / 臂2 475）：无限次重试，不报警（珍珠棉被取走后的正常现象） */
                sm->getfoam_modbus_start_tick = osKernelGetTickCount();
                sm->getfoam_step = 9;
            }
        } else if (sensor_state == MODBUS_SENSOR_TIMEOUT ||
                   sensor_state == MODBUS_SENSOR_CRC_ERROR) {
            /* 读取失败不报警：回稳定等待重新发起读取，直到读到值为止 */
            Modbus_Sensor_Consume(sm->arm_id);   /* 清失败终态，避免串到另一臂 */
            sm->getfoam_modbus_start_tick = osKernelGetTickCount();
            sm->getfoam_step = 9;
        } else {
            /* 仍在等待，单次读取超预算按失败处理，重读 */
            uint32_t elapsed = osKernelGetTickCount() - sm->getfoam_modbus_start_tick;
            if (elapsed >= MODBUS_Z_READ_TIMEOUT_MS) {
                sm->getfoam_modbus_start_tick = osKernelGetTickCount();
                sm->getfoam_step = 9;
            }
        }
    } else if (sm->getfoam_step == 4) {
        /* 根据测距值下降 Z 轴（正=下降）。PF12 刚变电平时先等够 settle（ROTATION_Z_SETTLE_MS，当前 0）。 */
        if (!RotationCtl_ZMotionAllowed(sm->arm_id)) {
            return;
        }
        Production_Motor_ArmZSpeedOverride(sm->arm_id, MOTOR_RPM_Z_FAST);
        if (Production_Motor_MoveRelative(SM_ZAXIS(sm), sm->getfoam_z_descent_mm) == MOTOR_OK) {
            sm->getfoam_step = 5;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
    } else if (sm->getfoam_step == 5) {
        /* 等待Z轴下压到位后开启真空，再等待200ms吸附稳定。 */
        if (Production_Motor_WaitMultiAxis(SM_DONE_Z(sm))) {
            VacuumOn(sm->arm_id);
            sm->vacuum_on = 1;
            sm->state_enter_time = osKernelGetTickCount();
            sm->getfoam_step = 6;
        }
    } else if (sm->getfoam_step == 6) {
        /* 等待真空稳定 */
        uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
        if (elapsed >= VACUUM_SUCTION_DELAY_MS) {
            Motor_Status_t st = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
            if (st == MOTOR_OK || st == MOTOR_BUSY) {
                sm->getfoam_step = 7;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->getfoam_step == 7) {
        /* 等待Z轴准备 → **回升第一段（慢速）**：
         * 先用"Z 回零速度"（GETFOAM_RISE_SLOW_RPM = Z_UPPER_REF_CREEP_RPM ≈ 124mm/s）
         * 抬起前 GETFOAM_RISE_SLOW_MM(20mm)，让吸盘/珍珠棉从棉面柔和剥离，
         * 避免高速起步把珍珠棉扯破或带偏；剩余行程在 step11 停顿后再按正常按距分档收回。
         * ⚠️ 必须用 ArmZSpeedEx/ClearZSpeedEx：Production_Motor_ArmZSpeedOverride 在
         *    Z 非参考搜索态下会被 SelectMoveSpeedPolicy 按距分档覆盖（历史死档）。 */
        if (Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
            float slow_mm = (sm->getfoam_z_descent_mm > GETFOAM_RISE_SLOW_MM)
                            ? GETFOAM_RISE_SLOW_MM : sm->getfoam_z_descent_mm;
            Motor_Status_t st;
            Production_Motor_ArmZSpeedEx(sm->arm_id, GETFOAM_RISE_SLOW_RPM);
            st = Production_Motor_MoveRelative(SM_ZAXIS(sm), -slow_mm);
            Production_Motor_ClearZSpeedEx(sm->arm_id);
            if (st == MOTOR_OK) {
                sm->getfoam_step = 10;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->getfoam_step == 10) {
        /* 慢速段到位 → 先停顿 GETFOAM_RISE_DWELL_MS，再收回剩余行程。
         * 停顿目的：让慢速剥离时被吸力连带带起的相邻/下一块珍珠棉靠自重脱落，
         * 避免"取一块带起下一块"（2026-10-15 新增）。 */
        if (Production_Motor_WaitMultiAxis(SM_DONE_Z(sm))) {
            sm->state_enter_time = osKernelGetTickCount();
            sm->getfoam_step = 11;
        }
    } else if (sm->getfoam_step == 11) {
        /* 停顿等待：GETFOAM_RISE_DWELL_MS 期间保持静止，让带起的棉脱落。 */
        uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
        if (elapsed >= GETFOAM_RISE_DWELL_MS) {
            float slow_mm = (sm->getfoam_z_descent_mm > GETFOAM_RISE_SLOW_MM)
                            ? GETFOAM_RISE_SLOW_MM : sm->getfoam_z_descent_mm;
            float remain_mm = sm->getfoam_z_descent_mm - slow_mm;

            if (remain_mm > 0.0f) {
                if (Production_Motor_MoveRelative(SM_ZAXIS(sm), -remain_mm) == MOTOR_OK) {
                    sm->getfoam_step = 8;
                } else {
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                }
            } else {
                sm->getfoam_step = 8;
            }
        }
    } else if (sm->getfoam_step == 8) {
        /* 等待Z轴到位，进入覆盖状态 */
        if (Production_Motor_WaitMultiAxis(SM_DONE_Z(sm))) {
            /* 珍珠棉已取起。4~6 号竖板且需要覆盖珍珠棉：覆盖前重新置竖板姿态，
             * 覆盖完抬升（COVER step8）再复位。其余情况保持不动。 */
            if (RotationCtl_IsDeferredSample(sm)) {
                RotationCtl_SetLevel(sm->arm_id, 1U);
            }
            /* 复位步骤，进入覆盖状态 */
            sm->getfoam_step = 0;
            EnterState(sm, WORK_STATE_COVER);
        }
    }
}

/* ----------------------------------------------------------------------------
 * COVER 蛙跳：路径约束料堆计算
 * ----------------------------------------------------------------------------
 * 从棉区(排1第二格)平移到目标样品区时，吸盘带着珍珠棉在低空横移，
 * 路径上可能掠过其它样品区。用"实测经过关系表"直接查表（比几何扫掠更可靠），
 * 取"目标区 + 路径经过物料区 + 泡沫棉区自身"中料堆最高者（下降距离最小者）作为约束，
 * 避免低空平移刮到被路过的料堆。
 * 未测量邻区(zone_height_valid=0)按空料处理(ZONE_EMPTY_DESCENT_MM=450)，不参与钳制。
 * ------------------------------------------------------------------------- */
/* 2026-11-12 按臂化：只在最前面加 arm 下标，越过关系原样复制两份。
 * 臂2 区k 里的区号指的是**臂2 自己的**区号，绝不跨臂引用；
 * 物料区高度只读本臂 sm 的 zone_height_mm / zone_height_valid；棉区使用本次取棉测距。 */
/* 2026-11-16 区域规划定稿：维度 [ARM_COUNT][ZONE_SAMPLE_COUNT=5][3]，按用户实测越过关系重写，左右一致。
 * 区1/2/4 不经过其它物料区；区3 经过区1、区4；区5 经过区2、区4。
 * 2026-11-25：所有路径加入本臂泡沫棉区(6)，表中最多3个区域，无需扩维。 */
static const uint8_t g_cover_path_pass_zones[ARM_COUNT][ZONE_SAMPLE_COUNT][3] = {
    {   /* 臂1 */
        { ZONE_ID_FOAM_A, 0, 0 },   /* 区1: 棉区 */
        { ZONE_ID_FOAM_A, 0, 0 },   /* 区2: 棉区 */
        { 1, 4, ZONE_ID_FOAM_A },   /* 区3: 区1、区4、棉区 */
        { ZONE_ID_FOAM_A, 0, 0 },   /* 区4: 棉区 */
        { 2, 4, ZONE_ID_FOAM_A },   /* 区5: 区2、区4、棉区 */
    },
    {   /* 臂2：左右一致 */
        { ZONE_ID_FOAM_A, 0, 0 },   /* 区1: 棉区 */
        { ZONE_ID_FOAM_A, 0, 0 },   /* 区2: 棉区 */
        { 1, 4, ZONE_ID_FOAM_A },   /* 区3: 区1、区4、棉区 */
        { ZONE_ID_FOAM_A, 0, 0 },   /* 区4: 棉区 */
        { 2, 4, ZONE_ID_FOAM_A },   /* 区5: 区2、区4、棉区 */
    },
};

/**
  * @brief  计算 COVER 蛙跳的路径约束下降距离
  * @param  sm: 状态机
  * @param  target_zone_id: 目标样品区ID(1~5)
  * @retval 约束下降距离(mm)：目标区、途经物料区与棉区中下降距离最小者(料堆最高者)
  *         未测量邻区按空料(450)处理，不参与钳制
  */
static float ComputeCoverPathConstraint(const SortingStateMachine_t* sm, uint8_t target_zone_id) {
    float constraint = 0.0f;
    uint8_t idx;
    uint8_t arm;

    if (sm == NULL || !IsSampleZoneHeightValid(target_zone_id)) {
        return ZONE_EMPTY_DESCENT_MM;
    }
    arm = (sm->arm_id < ARM_COUNT) ? sm->arm_id : 0U;

    /* 目标区自身：COVER 时必已测量(否则走 PREMEASURE)，直接用缓存 */
    constraint = sm->zone_height_mm[target_zone_id - 1U];

    /* 遍历该目标区的路径经过区（按臂取表，高度仍只读本臂 sm） */
    for (idx = 0; idx < 3U; idx++) {
        uint8_t pass_zone = g_cover_path_pass_zones[arm][target_zone_id - 1U][idx];
        if (pass_zone == 0U) {
            break;
        }
        if (pass_zone == ZONE_ID_FOAM_A) {
            const ZMeasureCfg_t *cfg = ZCfg_Get(arm);
            /* 取棉下降量含压入尾量，先扣除，再加PLACE偏移，统一为物料区高度口径。
             * 使用取走前的棉面测距，保守覆盖离开棉区时的高度；不访问物料区5项缓存。
             * 结果允许为负：极高棉堆由COVER的advance>=0限幅禁止提前下降。 */
            float foam_constraint = sm->getfoam_z_descent_mm - cfg->foam_extra_mm + cfg->place_offset_mm;
            if (foam_constraint < constraint) {
                constraint = foam_constraint;
            }
        } else if (IsSampleZoneHeightValid(pass_zone) && sm->zone_height_valid[pass_zone - 1U] != 0U) {
            /* 经过物料区已测量 → 参与 min 钳制；未测量 → 空料(不钳制) */
            if (sm->zone_height_mm[pass_zone - 1U] < constraint) {
                constraint = sm->zone_height_mm[pass_zone - 1U];
            }
        }
    }

    return constraint;
}

/**
  * @brief  COVER 蛙跳报警排查用：打印 Z 轴发起运动前的现场快照（临时诊断，定位后删除）
  * @param  tag:      调用点标识（"step0-adv" / "step4-rem"）
  * @param  dist_mm:  本次要发起的 Z 相对位移
  * @param  ret:      底层 MoveRelative 返回码
  * @note   走 Shell_Print 与既有 [Z REF DBG] 同通道，上位机日志可直接抓取。
  *         关键字段：Z账本 / P05上限位 / Z轴状态 / 返回码，一次复现即可定性：
  *         - 返回 BUSY(2) → GETFOAM→COVER 的 Z 忙竞态（蛙跳新增）
  *         - 返回 INVALID_PARAM(3) 且 Z账本>290 → Z账本漂移/软限位拦截
  */
static void CoverLeapfrogDiag(const SortingStateMachine_t* sm,
                              const char* tag,
                              float dist_mm,
                              int ret) {
    float z = 0.0f;
    Production_Motor_GetPosition(SM_ZAXIS(sm), &z);
    {
        char buf[128];
        snprintf(buf, sizeof(buf),
                 "[COVER DBG] %s z=%.2f p05=%u zstate=%d dist=%.2f ret=%d\r\n",
                 tag,
                 z,
                 (unsigned int)XL9555_ReadPin(SM_Z_BIT_UPPER(sm)),
                 (int)Axis_GetState(SM_ZAXIS_ID(sm)),
                 dist_mm,
                 ret);
        Shell_Print(buf);
    }
}

/**
  * @brief  覆盖状态 - 回到样品位置，覆盖海绵膜
  * @note   COVER 本质是“带着泡棉再走一遍 PLACE”。
  *         优化：直接复用 PLACE 时保存的下降距离，无需重新测距，节省 500ms 稳定等待 + Modbus 读取时间。
  */
static void State_Cover(SortingStateMachine_t* sm) {

    if (sm->cover_step == 0) {
        /* 移动到样品放置位置 */
        float current_x, current_y;
        Production_Motor_GetPosition(SM_XAXIS(sm), &current_x);
        Production_Motor_GetPosition(SM_YAXIS(sm), &current_y);

        float dx = SM_TARGET_ARM_X(sm, sm->sample_place_x) - current_x;
        float dy = SM_TARGET_ARM_Y(sm, sm->sample_place_y) - current_y;
        const float x_eps = 0.5f / PULSES_PER_MM_X;
        const float y_eps = 0.5f / PULSES_PER_MM_Y;
        uint8_t need_x = (fabsf(dx) >= x_eps);
        uint8_t need_y = (fabsf(dy) >= y_eps);

        /* 复用PLACE时保存的下降距离，无需重新测距 */
        sm->place_z_descent_mm = sm->sample_place_z_descent_mm;
        sm->cover_leapfrog_advanced_mm = 0.0f;

        if (!need_x && !need_y) {
            /* XY 已在目标点，无需蛙跳，直接进入翻转+下压。
             * 2026-10-23：区域 4/5/6 横板盖棉的 PF12 切高已从 step1 移到蛙跳路径，
             * 但此处（XY 无需移动、无蛙跳）也要切高，否则同区连续盖棉会漏转。
             * step4 的 RotationCtl_ZMotionAllowed(sm->arm_id) 会等 settle 再下压。 */
            if (RotationCtl_IsCrossBoardRotateSample(sm)) {
                RotationCtl_SetLevel(sm->arm_id, 1U);
            }
            sm->cover_step = 3;
            return;
        }

        /* 竞态修复：GETFOAM step8 只等 done 标志就进入 COVER，而 done 标志在
         * 运动完成中断里置位、Axis_GetState 回 IDLE 是另一条路径，二者不同步。
         * 若此处直接发 Z 提前降，会命中 Axis_GetState==RUNNING 被底层返回
         * MOTOR_BUSY，进而误锁 0x50 报警（蛙跳新增，旧代码 COVER 前几步不碰 Z）。
         * 修复：把"Z 空闲"作为蛙跳启动前置条件，忙则本拍不推进、留到下一轮（非阻塞）。
         * 放在发 XY 之前，避免 XY 已发出后 Z 探忙 return 导致 XY 被反复重试。 */
        if (Axis_GetState(SM_ZAXIS_ID(sm)) == MOTOR_STATE_RUNNING) {
            return;
        }

        /* 蛙跳：先发 XY，再让 Z 并行提前下降。
         * 提前量 = 路径约束下降距离 − 本臂PLACE偏移 − 包络余量 − 棉厚
         *        = 约束下降距离 + 40 − 30 − 10 = 约束下降距离
         * 使棉底面在 XY 横移中始终停在"路径最高料堆顶上方 30mm"，不刮料。
         * 取 min(约束下降距离, place_z_descent_mm) 兜底，避免降过头。 */
        if (!TryStartXYMoveWithSafety(sm, dx, dy)) {
            return;
        }

        /* 旋转与蛙跳重叠（2026-10-23）：区域 4/5/6 横板覆盖珍珠棉时，
         * 把 PF12 切高翻转从"XY+Z 都到位后的 step1"提前到"XY 刚发出、Z 提前降
         * 尚未下发"的这一刻，让转动机构在 XY 横移 + Z 提前降的整段行程里并行完成
         * 旋转，省掉原来 step1 到位后单独等旋转的节拍。
         * 安全依据：切高后的第一个 Z 运动就是紧接其后的蛙跳提前降，且横移时间
         * 足够覆盖 settle（ROTATION_Z_SETTLE_MS 当前为 0）。RotationCtl_SetLevel
         * 内部有"电平未变直接返回"保护，重复调用不产生多余边沿、不重计 settle。 */
        if (RotationCtl_IsCrossBoardRotateSample(sm)) {
            RotationCtl_SetLevel(sm->arm_id, 1U);
        }

        float constraint = ComputeCoverPathConstraint(sm, sm->target_zone_id);
        float advance = constraint - ZCfg_Get(sm->arm_id)->place_offset_mm
                        - COVER_LEAPFROG_CLEARANCE_MM - COVER_FOAM_THICKNESS_MM;
        if (advance < 0.0f) {
            advance = 0.0f;
        }
        if (advance > sm->place_z_descent_mm) {
            advance = sm->place_z_descent_mm;
        }

        sm->cover_leapfrog_advanced_mm = advance;
        sm->cover_leapfrog_active = 1U;
#if DUAL_ARM_FIX_ENABLE
        Production_Motor_SetCoverLeapfrog(sm->arm_id, 1U);
#else
        Production_Motor_SetCoverLeapfrog(1U);
#endif

        Production_Motor_ArmZSpeedOverride(sm->arm_id, MOTOR_RPM_Z_FAST);
        if (advance > 0.01f) {
            Motor_Status_t adv_st = Production_Motor_MoveRelative(SM_ZAXIS(sm), advance);
            CoverLeapfrogDiag(sm, "step0-adv", advance, (int)adv_st);
            if (adv_st != MOTOR_OK) {
                /* Z 提前下降失败：退出蛙跳，走故障 */
                sm->cover_leapfrog_active = 0U;
                sm->cover_leapfrog_advanced_mm = 0.0f;
#if DUAL_ARM_FIX_ENABLE
                Production_Motor_SetCoverLeapfrog(sm->arm_id, 0U);
#else
                Production_Motor_SetCoverLeapfrog(0U);
#endif
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }
        } else {
            /* 提前量为0（料堆比样品放样面还低/持平）：不降也不报。
             * Axis_MovePulses 对0脉冲会返回 INVALID_PARAM，必须跳过。
             * Z done 标志仍为置位态，step1 的双轴等待不受影响。 */
            CoverLeapfrogDiag(sm, "step0-adv-skip", advance, (int)MOTOR_OK);
        }
        sm->cover_step = 1;
    } else if (sm->cover_step == 1) {
        /* 等待 XY 与 Z 提前下降双轴到位 */
        if (Production_Motor_WaitMultiAxis(SM_DONE_XY(sm)) &&
            Production_Motor_WaitMultiAxis(SM_DONE_Z(sm))) {
            /* 蛙跳提前段已到位：退出蛙跳，恢复正常安全联锁。
             * 2026-10-23 改动：区域 4/5/6 横板的 PF12 切高已提前到 step0 蛙跳启动时
             * 并行完成，此处不再重复切高（RotationCtl_SetLevel 本也有电平不变直接返回的保护）。 */
            sm->cover_leapfrog_active = 0U;
#if DUAL_ARM_FIX_ENABLE
            Production_Motor_SetCoverLeapfrog(sm->arm_id, 0U);
#else
            Production_Motor_SetCoverLeapfrog(0U);
#endif
            sm->cover_step = 3;
        }
    } else if (sm->cover_step == 3) {
        /* 准备Z轴 */
        Motor_Status_t st = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->cover_step = 4;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
    } else if (sm->cover_step == 4) {
        /* 等待Z轴准备 → 补降剩余段（XY 已到位，精确定位到料面） */
        if (Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
            /* PF12 刚变电平时先等够 settle（ROTATION_Z_SETTLE_MS，当前 0；非阻塞，留在本步下一轮再试） */
            if (RotationCtl_ZMotionAllowed(sm->arm_id)) {
                /* 剩余段 = 总下降距离 − 本次实际提前下降量（未蛙跳时提前量为 0） */
                float remain = sm->place_z_descent_mm - sm->cover_leapfrog_advanced_mm;
                if (remain > 0.01f) {
                    Production_Motor_ArmZSpeedOverride(sm->arm_id, MOTOR_RPM_Z_FAST);
                    {
                        Motor_Status_t rem_st = Production_Motor_MoveRelative(SM_ZAXIS(sm), remain);
                        CoverLeapfrogDiag(sm, "step4-rem", remain, (int)rem_st);
                        if (rem_st == MOTOR_OK) {
                            sm->cover_step = 5;
                        } else {
                            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                        }
                    }
                } else {
                    /* 剩余量为0（蛙跳提前降已覆盖全部下降距离）：跳过补降直接进入释放。
                     * Axis_MovePulses 对0脉冲返回 INVALID_PARAM，直接发会误锁 0x50
                     * （报警现场 Z=提前降终点，与日志 Z=259.00 吻合）。 */
                    CoverLeapfrogDiag(sm, "step4-rem-skip", remain, (int)MOTOR_OK);
                    sm->cover_step = 5;
                }
            }
        }
    } else if (sm->cover_step == 5) {
        /* 仅XY到目标区后允许释放，蛙跳途中即使Z已降完也保持吸附。 */
        if (!Production_Motor_WaitMultiAxis(SM_DONE_XY(sm))) {
            return;
        }
        ReleaseVacuumNearZTarget(sm);
        if (Production_Motor_WaitMultiAxis(SM_DONE_Z(sm))) {
            /* 蛙跳已降完或提前窗口未命中时，到目标区后关阀兜底。 */
            if (sm->vacuum_on != 0U) {
                VacuumOff(sm->arm_id);
                sm->vacuum_on = 0;
            }
            sm->state_enter_time = osKernelGetTickCount();
            sm->cover_step = 6;
        }
    } else if (sm->cover_step == 6) {
        /* 等待释放稳定 */
        uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
        if (elapsed >= VACUUM_RELEASE_DELAY_MS) {
            Motor_Status_t st = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
            if (st == MOTOR_OK || st == MOTOR_BUSY) {
                sm->cover_step = 7;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->cover_step == 7) {
        /* 等待Z轴准备 */
        if (Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
            /* 已知距离上升：下降多少就上升多少，快速上行顶到上限位P05锚定（1.5倍速） */
            Production_Motor_ArmZSpeedOverride(sm->arm_id, MOTOR_RPM_Z_FAST);
            if (Production_Motor_MoveRelative(SM_ZAXIS(sm), -sm->place_z_descent_mm) == MOTOR_OK) {
                sm->cover_step = 8;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->cover_step == 8) {
        /* 等待Z轴到位 */
        if (Production_Motor_WaitMultiAxis(SM_DONE_Z(sm))) {
            /* 覆盖完抬升到位：**不再在此复位 PF12**（2026-10-15 改动）。
             * 原逻辑此处 RotationCtl_EnsureDefault(sm->arm_id) 会把 PF12 拉低，但 4~6 竖板 / 4/5/6 横板
             * 下一颗样品在 State_Idle 被选中时又会拉高，造成"H→L 再 L→H"的多余翻转（转动机构多抖一次、多一次 settle）。
             * 现改为：PF12 目标电平统一推迟到 State_Idle 选中下一颗样品时按类型一次到位；
             * 队列空时的复位断电由 State_Idle 的空闲分支兜底（见 RotationCtl_EnsureDefault 调用处）。
             * 异常中止（abort/fault/ESTOP）路径的复位不受影响，仍走 RotationCtl_EnsureDefault。 */
            CompleteCurrentSampleAndHandlePause(sm);
        }
    }
}

/**
  * @brief  进入新状态
  * @note   这里只做统一入口该清的共性字段，不偷偷推进任何具体动作。
  *         这样状态切换仍然保持“显式进入、显式执行”，调试时轨迹更好追。
  */
static void EnterState(SortingStateMachine_t* sm, WorkState_t new_state) {
    sm->work_state = new_state;
    sm->state_enter_time = osKernelGetTickCount();
    sm->track_timeout_ms = 0;
    sm->track_replan_pending = 0;
    sm->track_last_plan_tick_ms = 0;
    if (new_state != WORK_STATE_PLACE) {
        sm->estop_restart_place_pending = 0U;
    }
    if (new_state != WORK_STATE_GETFOAM) {
        sm->estop_restart_getfoam_pending = 0U;
    }
    if (new_state != WORK_STATE_COVER) {
        sm->estop_restart_cover_pending = 0U;
    }
    /* 离开 COVER（含急停/故障/正常收尾）时必须复位蛙跳标志，恢复正常安全联锁。 */
    if (new_state != WORK_STATE_COVER) {
        sm->cover_leapfrog_active = 0U;
#if DUAL_ARM_FIX_ENABLE
        Production_Motor_SetCoverLeapfrog(sm->arm_id, 0U);
#else
        Production_Motor_SetCoverLeapfrog(0U);
#endif
    }
    if (new_state != WORK_STATE_IDLE) {
        sm->xy_ref_idle_armed_tick = 0U;
        sm->full_home_idle_start_tick = 0U;
        sm->auto_idle_home_done_for_empty_period = 0U;
    }
    if (new_state == WORK_STATE_TRACK) {
        sm->track_step = TRACK_STEP_PLAN_AND_MOVE;
    }
    if (new_state == WORK_STATE_PREMEASURE) {
        sm->premeasure_step = 0U;
        sm->place_retry_count = 0U;
    }
    /* ⚠️ 横板 PF12 置 H 的**主路径**已提前到"样品被取出、准备处理"那一刻（见 State_Idle）。
     *    （2026-11-16 横竖板对调：转 H 对象由竖板改为横板；竖板全程默认姿态。）
     * 这里做两件事：
     *   ① SetLevel(1U) 幂等兜底 —— E-STOP / abort 会把 PF12 复位成默认姿态，
     *      若之后从 PICKUP 中途恢复（不经过 IDLE），需要重新置 H 让转动机构就位。
     *      （本来就是 H 时不会写引脚、不产生新边沿。）
     *   ② RearmSettle() —— 把 settle 起算点强制重设到"进 PICKUP 这一刻"，
     *      与静态提前量 L 里的 +ROTATION_Z_SETTLE_MS 严格对齐。
     *      （🔴 ROTATION_Z_SETTLE_MS 已为 0，此对齐退化为"零等待、时刻仍一致"。） */
    if (new_state == WORK_STATE_PICKUP) {
        /* 2026-11-16 横竖板对调：PICKUP 兜底转 H 由竖板改为横板(flag==0)，与选中判定一致。 */
        if (sm->has_current_sample && sm->current_sample.orientation_flag == 0U) {
            RotationCtl_SetLevel(sm->arm_id, 1U);
            RotationCtl_RearmSettle(sm->arm_id);
        }
    }
    if (new_state == WORK_STATE_MOVE) {
        sm->move_step = 0;
    }
}

static void ShiftPauseTimers(SortingStateMachine_t* sm, uint32_t pause_ticks) {
    uint32_t* timers[] = {
        &sm->state_enter_time, &sm->track_last_plan_tick_ms,
        &sm->homing_sensor_start_tick, &sm->place_modbus_start_tick,
        &sm->getfoam_modbus_start_tick, &sm->pickup_measure_start_tick,
        &sm->move_settle_tick,
        &sm->homing_complete_delay_start_tick, &sm->rival_resume_wait_start_tick,
        &sm->vertical_adjust_start_tick, &sm->axis_adjust_start_tick,
        &sm->xy_ref_x_soft_home_settle_start_tick,
        &sm->xy_ref_y_soft_home_settle_start_tick,
        &sm->xy_ref_last_success_tick, &sm->xy_ref_idle_armed_tick,
        &sm->full_home_idle_start_tick
    };
    size_t i;
    if (sm == NULL || pause_ticks == 0U) return;
    for (i = 0U; i < sizeof(timers) / sizeof(timers[0]); ++i) {
        if (*timers[i] != 0U) *timers[i] += pause_ticks;
    }
}

/**
  * @brief  完成 PAUSE -> RUNNING 恢复
  * @note   普通启动和侧链 READY_TO_RUN 都必须经过这里，确保暂停前剩余行程、
  *         当前样品和暂停期间入队的新样品保持连续。
  */
static uint8_t CompletePauseResume(SortingStateMachine_t* sm) {
    uint32_t now_tick;
    uint32_t pause_ticks;

    if (sm == NULL || sm->sys_state != SYS_STATE_PAUSE) {
        return 0U;
    }

    now_tick = osKernelGetTickCount();
    pause_ticks = (sm->pause_enter_tick != 0U) ?
                  (now_tick - sm->pause_enter_tick) : 0U;
    ShiftPauseTimers(sm, pause_ticks);
    sm->pause_enter_tick = 0U;

    if (Production_Motor_Resume() != 0U) {
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return 0U;
    }

    sm->rival_resume_expected_motor_id = 0U;
    ClearFullHomeIdleTracking(sm); /* also covers a delayed READY_TO_RUN resume */
    sm->sys_state = SYS_STATE_RUNNING;
    Production_UART_SendSysState(sm->huart, sm->dev_addr, (uint8_t)sm->sys_state, sm->homed, 0);
    return 1U;
}

/* ===== 料堆超高预警（2026-10-15 新增） =====
 * 任一区域料堆超高（stack_zone_high=1）时：红灯常亮 + 蜂鸣器长鸣，
 * 但报警整体只显示 STACK_ALARM_DURATION_MS(60s)——满 60s 后灯灭/声停（见 StackAlarm_ShowWindow）。
 * 仅提示，不改变任何状态/动作，机器照常工作；
 * 各区域标记只在"放料并复测"时更新（见 PollZoneHeightRead）。 */
static uint8_t StackAlarm_IsActive(const SortingStateMachine_t* sm) {
    uint8_t i;

    if (sm == NULL) {
        return 0U;
    }

    for (i = 0U; i < ZONE_SAMPLE_COUNT; ++i) {
        if (sm->stack_zone_high[i] != 0U) {
            return 1U;
        }
    }
    return 0U;
}

/* 料堆超高预警"显示窗口"：报警首次出现起的 STACK_ALARM_DURATION_MS(60s) 内返回 1（红灯+蜂鸣）；
 * 满 60s 后自动熄灭/静音（即使条件仍成立也不再显示）；报警解除后重新计时，下次触发再显示 60s。 */
static uint8_t StackAlarm_ShowWindow(SortingStateMachine_t* sm, uint32_t now_tick) {
    if (sm == NULL) {
        return 0U;
    }
    if (StackAlarm_IsActive(sm) == 0U) {
        sm->stack_alarm_start_tick = 0U;        /* 报警解除：清零，下次触发重新计时 */
        return 0U;
    }
    if (sm->stack_alarm_start_tick == 0U) {
        sm->stack_alarm_start_tick = now_tick;  /* 报警出现：开窗计时 */
    }
    return (uint8_t)((now_tick - sm->stack_alarm_start_tick) < STACK_ALARM_DURATION_MS);
}

/* ===== 红绿黄三色灯控制 =====
 * 状态 → 颜色映射（低电平点亮）：
 *   STANDBY → 黄常亮
 *   RUNNING → 绿常亮
 *   HOMING  → 黄闪
 *   PAUSE   → 黄闪
 *   ERROR   → 红常亮
 *   ESTOP   → 黄闪
 */
static GPIO_PinState TriLed_Level(uint8_t on) {
    if (TRI_LED_ACTIVE_LOW) {
        return on ? GPIO_PIN_RESET : GPIO_PIN_SET;
    }
    return on ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

static void TriLed_Show(uint8_t r, uint8_t g, uint8_t y) {
    HAL_GPIO_WritePin(TRI_LED_RED_GPIO_Port,    TRI_LED_RED_Pin,    TriLed_Level(r));
    HAL_GPIO_WritePin(TRI_LED_GREEN_GPIO_Port,  TRI_LED_GREEN_Pin,  TriLed_Level(g));
    HAL_GPIO_WritePin(TRI_LED_YELLOW_GPIO_Port, TRI_LED_YELLOW_Pin, TriLed_Level(y));
}

#if !DUAL_ARM_FIX_ENABLE
static void TriLed_Apply(SortingStateMachine_t* sm, uint32_t now_tick) {
    uint8_t yellow_on;

    if (sm == NULL) {
        return;
    }

    /* 料堆超高预警：报警后 60s 内红灯常亮；满 60s 自动熄灭，恢复状态灯色 */
    if (StackAlarm_ShowWindow(sm, now_tick) != 0U) {
        TriLed_Show(1U, 0U, 0U);
        return;
    }

    /* 黄灯闪烁：按半周期取奇偶，亮/灭交替 */
    yellow_on = (uint8_t)(((now_tick / TRI_LED_BLINK_MS) & 1U) == 0U);

    switch (sm->sys_state) {
        case SYS_STATE_RUNNING:
            TriLed_Show(0U, 1U, 0U);   /* 绿常亮 */
            break;

        case SYS_STATE_ERROR:
            TriLed_Show(1U, 0U, 0U);   /* 红常亮 */
            break;

        case SYS_STATE_STANDBY:
            TriLed_Show(0U, 0U, 1U);   /* 黄常亮 */
            break;

        case SYS_STATE_HOMING:
        case SYS_STATE_PAUSE:
        case SYS_STATE_ESTOP:
        default:
            TriLed_Show(0U, 0U, yellow_on);  /* 黄闪 */
            break;
    }
}
#endif

static void StartNewMaterialBuzzer(SortingStateMachine_t* sm) {
    /* 需求变更：运行中收到新物料不再鸣叫，本函数保留为空壳，
     * 避免调用点改动；蜂鸣器仅由故障(ERROR)长鸣控制。 */
    (void)sm;
}

static void StartAlarmSoundLight(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
    sm->new_material_buzzer_off_tick = 0U;
}

#if !DUAL_ARM_FIX_ENABLE
static void ProcessNewMaterialBuzzer(SortingStateMachine_t* sm, uint32_t now_tick) {
    if (sm == NULL) {
        return;
    }

    /* 料堆超高预警：与红灯共用同一个 60s 显示窗口；满 60s 自动静音 */
    if (StackAlarm_ShowWindow(sm, now_tick) != 0U) {
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
        return;
    }

    if (sm->sys_state == SYS_STATE_ERROR) {
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
        return;
    }

    if (sm->new_material_buzzer_off_tick != 0U &&
        (int32_t)(now_tick - sm->new_material_buzzer_off_tick) >= 0) {
        sm->new_material_buzzer_off_tick = 0U;
    }

    HAL_GPIO_WritePin(BUZZER_GPIO_Port,
                      BUZZER_Pin,
                      (sm->new_material_buzzer_off_tick != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
#endif

#if DUAL_ARM_FIX_ENABLE
/**
  * @brief  F5：三色灯聚合输出（每 10ms 只在最后一个实例的 Run 里调用一次）
  * @note   灯是全局 GPIO，原 TriLed_Apply(sm) 每实例各写一次，arm1 必然覆盖 arm0，
  *         导致 arm0 故障时红灯只亮几百微秒。这里读两臂状态取最高优先级后统一写一次：
  *         料堆超高预警 / ERROR > HOMING·PAUSE·ESTOP > RUNNING > STANDBY。
  *         StackAlarm_ShowWindow 仍按实例各调一次（保留其开窗计时副作用，次数与原逻辑相同）。
  */
static void TriLed_ApplyGlobal(uint32_t now_tick) {
    uint8_t a;
    uint8_t alarm = 0U;
    uint8_t has_error = 0U;
    uint8_t has_busy = 0U;
    uint8_t has_running = 0U;
    uint8_t yellow_on;

    for (a = 0U; a < (uint8_t)ARM_COUNT; a++) {
        SortingStateMachine_t* sm = &g_state_machine[a];

        if (StackAlarm_ShowWindow(sm, now_tick) != 0U) {
            alarm = 1U;
        }
        switch (sm->sys_state) {
            case SYS_STATE_ERROR:
                has_error = 1U;
                break;
            case SYS_STATE_RUNNING:
                has_running = 1U;
                break;
            case SYS_STATE_STANDBY:
                break;
            default:   /* HOMING / PAUSE / ESTOP */
                has_busy = 1U;
                break;
        }
    }

    if (alarm != 0U || has_error != 0U) {
        TriLed_Show(1U, 0U, 0U);   /* 红常亮 */
        return;
    }
    if (has_busy != 0U) {
        yellow_on = (uint8_t)(((now_tick / TRI_LED_BLINK_MS) & 1U) == 0U);
        TriLed_Show(0U, 0U, yellow_on);   /* 黄闪 */
        return;
    }
    if (has_running != 0U) {
        TriLed_Show(0U, 1U, 0U);   /* 绿常亮 */
        return;
    }
    TriLed_Show(0U, 0U, 1U);   /* 都 STANDBY：黄常亮 */
}

/**
  * @brief  F5：蜂鸣聚合输出（与 TriLed_ApplyGlobal 同轮调用）
  * @note   保留原 ProcessNewMaterialBuzzer 对每个实例的 new_material_buzzer_off_tick
  *         超时清理副作用；GPIO_PIN_RESET = 响，SET = 静音（沿用原口径）。
  *         StartAlarmSoundLight 在故障时立即拉响并清 off_tick，本函数随后仍会因
  *         ERROR 判为响，不会把它覆盖成静音。
  */
static void Buzzer_ApplyGlobal(uint32_t now_tick) {
    uint8_t a;
    uint8_t sound_on = 0U;

    for (a = 0U; a < (uint8_t)ARM_COUNT; a++) {
        SortingStateMachine_t* sm = &g_state_machine[a];

        if (sm->new_material_buzzer_off_tick != 0U &&
            (int32_t)(now_tick - sm->new_material_buzzer_off_tick) >= 0) {
            sm->new_material_buzzer_off_tick = 0U;
        }

        if (StackAlarm_ShowWindow(sm, now_tick) != 0U ||
            sm->sys_state == SYS_STATE_ERROR ||
            sm->new_material_buzzer_off_tick != 0U) {
            sound_on = 1U;
        }
    }

    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin,
                      (sound_on != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
#endif

/**
  * @brief  开启真空（继电器吸附）
  * @note   继电器逻辑：PF14高电平=吸附，低电平=关闭。
  */
static void VacuumOn(uint8_t arm) {
    arm = (arm < (uint8_t)ARM_COUNT) ? arm : 0U;
    HAL_GPIO_WritePin(VACUUM_RELAY_PortOf(arm), VACUUM_RELAY_PinOf(arm), GPIO_PIN_SET);
}

/**
  * @brief  关闭真空（继电器释放）
  * @note   安全默认态必须保持低电平关闭。
  */
static void VacuumOff(uint8_t arm) {
    arm = (arm < (uint8_t)ARM_COUNT) ? arm : 0U;
    HAL_GPIO_WritePin(VACUUM_RELAY_PortOf(arm), VACUUM_RELAY_PinOf(arm), GPIO_PIN_RESET);
}

/**
  * @brief  放料/盖棉最后下压段按实际剩余脉冲提前关闭真空
  * @note   仅PLACE step4、COVER step5调用；不改变Z行程或到位后的释放计时。
  *         FreezeProgress只读快照，不会停轴；暂停恢复后的新行程也按实际脉冲判断。
  */
static void ReleaseVacuumNearZTarget(SortingStateMachine_t* sm) {
    uint32_t current_pulses = 0U;
    uint32_t target_pulses = 0U;
    const float early_pulses = VACUUM_RELEASE_EARLY_MM * PULSES_PER_MM_Z_DOWN * Z_MOVE_COMP_DOWN_SCALE;

    if (sm->vacuum_on == 0U || !Production_Motor_WaitMultiAxis(SM_DONE_XY(sm))) {
        return;
    }
    if (Axis_FreezeProgress(SM_ZAXIS_ID(sm), &current_pulses, &target_pulses) == 0U ||
        target_pulses == 0U || current_pulses == 0U) {
        return;
    }
    if (current_pulses >= target_pulses || (float)(target_pulses - current_pulses) <= early_pulses) {
        VacuumOff(sm->arm_id);
        sm->vacuum_on = 0U;
    }
}

/**
  * @brief  向侧链发送一次区域补偿命令
  * @note   这里只负责下发 0x76，不改光电触发后的暂停/回零链路。
  */
static void SendZoneCompensationCommand(uint8_t zone_id, uint16_t distance_mm) {
#if ENABLE_RIVAL_LINK
    if (zone_id < 1U || zone_id > ZONE_TOTAL_COUNT || distance_mm == 0U) {
        return;
    }

    (void)RivalProtocol_SendMoveCommand(RIVAL_LINK_UART, zone_id, distance_mm);
#else
    (void)zone_id;
    (void)distance_mm;
#endif
}

/**
  * @brief  手动调整前统一拉回真空安全态
  * @note   调整类命令只用于校准，进入执行前清掉Z轴残留参考/恢复语义，避免旧账串入校准链
  *         它不是完整“复位”，只负责把最容易和手调打架的现场先收干净：
  *         真空关掉、参考搜索停掉、普通 Resume 资格清掉、速度恢复默认。
  */
static void ForceManualAdjustSafeState(SortingStateMachine_t* sm) {
    if (sm == NULL) return;
    VacuumOff(sm->arm_id);
    (void)Production_Motor_CancelXYReferenceSearch(SM_XAXIS(sm));
    (void)Production_Motor_CancelXYReferenceSearch(SM_YAXIS(sm));
    (void)Production_Motor_CancelZReferenceSearch(sm->arm_id);
    Production_Motor_ClearResume();
    XYRefRestoreDefaultSpeeds(sm->arm_id);
    if (sm != NULL) {
        sm->vacuum_on = 0;
    }
}

/**
  * @brief  检查状态超时
  * @param  sm: 状态机上下文指针
  * @retval 1=超时, 0=未超时
  */
static uint8_t CheckStateTimeout(SortingStateMachine_t* sm) {
    uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
    uint32_t timeout_ms = 0;

    /* 根据当前工作状态确定超时时间 */
    switch (sm->work_state) {
        case WORK_STATE_IDLE:
            timeout_ms = TIMEOUT_IDLE_MS;
            break;
        case WORK_STATE_PREMEASURE:
            if (sm->premeasure_step >= 2U) {
                /* 测距异常沿用原流程持续重试，不被工作状态超时截断。 */
                return 0U;
            }
            timeout_ms = TIMEOUT_PREMEASURE_MS;
            break;
        case WORK_STATE_TRACK:
            timeout_ms = (sm->track_timeout_ms > 0) ? sm->track_timeout_ms : TIMEOUT_TRACK_MS;
            break;
        case WORK_STATE_PICKUP:
            if (sm->pickup_step >= 6U) {
                /* 测距失败时按既有重试语义持续读取，不被5秒状态超时截断。 */
                return 0U;
            }
            timeout_ms = TIMEOUT_PICKUP_MS;
            break;
        case WORK_STATE_MOVE:
            timeout_ms = TIMEOUT_MOVE_MS;
            break;
        case WORK_STATE_PLACE:
            if (sm->place_step >= 8U) {
                /* 后续区域高度刷新失败时，保留原测距重试链，不被5秒状态超时截断。 */
                return 0U;
            }
            timeout_ms = TIMEOUT_PLACE_MS;
            break;
        case WORK_STATE_GETFOAM:
            timeout_ms = TIMEOUT_GETFOAM_MS;
            break;
        case WORK_STATE_COVER:
            timeout_ms = TIMEOUT_COVER_MS;
            break;
        default:
            return 0;
    }

    /* 检查是否超时 */
    if (elapsed >= timeout_ms) {
        if (sm->work_state == WORK_STATE_TRACK) {
            AbortCurrentSample(sm, ERROR_SAMPLE_LOST, 1);
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }

        return 1;
    }

    return 0;
}

/**
  * @brief  请求一次性垂直位置调整
  * @retval 0=已接受, 1=状态不允许/参数无效
  *
  * 协议语义：
  * - 正数 = Z轴向下
  * - 负数 = Z轴向上
  *
  * 当前底层电机语义：
  * - 正数 = Z轴向下
  * - 负数 = Z轴向上
  *
  * 因此此处必须保持协议值原样下传，不能再做额外翻转。
  */
static AckResultCode_t RequestVerticalAdjust(SortingStateMachine_t* sm, float protocol_delta_mm) {
    float current_z;
    float motor_delta_mm;
    float target_z;

    if (sm == NULL) {
        return ACK_RESULT_INVALID_PARAM;
    }
    if (ResetAllIsActive()) return ACK_RESULT_BUSY_TRANSITION;

    if (IsRivalResumeBusyTransition(sm)) {
        return ACK_RESULT_BUSY_TRANSITION;
    }

    if (sm->sys_state != SYS_STATE_STANDBY && sm->sys_state != SYS_STATE_PAUSE) {
        if (sm->sys_state != SYS_STATE_ERROR && sm->sys_state != SYS_STATE_ESTOP) {
            return ACK_RESULT_INVALID_STATE;
        }
        if (!IsManualAdjustSceneClear(sm)) {
            return ACK_RESULT_WORK_NOT_IDLE;
        }
    }

    if (sm->work_state != WORK_STATE_IDLE) {
        return ACK_RESULT_WORK_NOT_IDLE;
    }

    if (sm->vertical_adjust_pending) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    if (sm->axis_adjust_pending) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    if (!Production_Motor_IsReached(SM_ZAXIS(sm))) {
        return ACK_RESULT_AXIS_NOT_READY;
    }

    if (fabsf(protocol_delta_mm) < 0.01f) {
        return ACK_RESULT_INVALID_PARAM;
    }

    /* 协议语义与当前底层电机语义一致，直接透传 */
    motor_delta_mm = protocol_delta_mm;

    Production_Motor_GetPosition(SM_ZAXIS(sm), &current_z);
    target_z = current_z + motor_delta_mm;

    if (target_z < MIN_POSITION_Z_MM || target_z > MAX_POSITION_Z_MM) {
        return ACK_RESULT_OUT_OF_RANGE;
    }

    ForceManualAdjustSafeState(sm);
    sm->vertical_adjust_pending = 1;
    sm->vertical_adjust_step = 0;
    sm->vertical_adjust_motor_delta_mm = motor_delta_mm;
    sm->vertical_adjust_start_tick = osKernelGetTickCount();

    return ACK_RESULT_ACCEPTED;
}

/**
  * @brief  请求一次性X/Y单轴位置调整
  * @retval 0=已接受, 1=状态不允许/参数无效
  */
static AckResultCode_t RequestAxisAdjust(SortingStateMachine_t* sm, MotorAxis_t axis, float delta_mm) {
    float current_position;
    float target_position;
    float min_position;
    float max_position;
    MotorAxis_t gaxis;      /* 本地轴(X1/Y1) → 本实例所属臂的真实轴 */

    if (sm == NULL) {
        return ACK_RESULT_INVALID_PARAM;
    }
    if (ResetAllIsActive()) return ACK_RESULT_BUSY_TRANSITION;

    if (IsRivalResumeBusyTransition(sm)) {
        return ACK_RESULT_BUSY_TRANSITION;
    }

    if (axis != MOTOR_AXIS_X1 && axis != MOTOR_AXIS_Y1) {
        return ACK_RESULT_INVALID_PARAM;
    }

    gaxis = AxisOf(sm->arm_id, axis);

    if (sm->sys_state != SYS_STATE_STANDBY && sm->sys_state != SYS_STATE_PAUSE) {
        if (sm->sys_state != SYS_STATE_ERROR && sm->sys_state != SYS_STATE_ESTOP) {
            return ACK_RESULT_INVALID_STATE;
        }
        if (!IsManualAdjustSceneClear(sm)) {
            return ACK_RESULT_WORK_NOT_IDLE;
        }
    }

    if (sm->work_state != WORK_STATE_IDLE) {
        return ACK_RESULT_WORK_NOT_IDLE;
    }

    if (sm->vertical_adjust_pending || sm->axis_adjust_pending) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    if (!Production_Motor_IsReached(gaxis)) {
        return ACK_RESULT_AXIS_NOT_READY;
    }

    if (fabsf(delta_mm) < 0.01f) {
        return ACK_RESULT_INVALID_PARAM;
    }

    Production_Motor_GetPosition(gaxis, &current_position);
    target_position = current_position + delta_mm;

    if (axis == MOTOR_AXIS_X1) {
        min_position = MIN_POSITION_X_MM;
        max_position = MAX_POSITION_X_MM;
    } else {
        min_position = MIN_POSITION_Y_MM;
        max_position = MAX_POSITION_Y_MM;
    }

    if (target_position < min_position || target_position > max_position) {
        return ACK_RESULT_OUT_OF_RANGE;
    }

    ForceManualAdjustSafeState(sm);
    XYRefRestoreDefaultSpeeds(sm->arm_id);
    sm->axis_adjust_pending = 1;
    sm->axis_adjust_step = 0;
    sm->axis_adjust_axis = (uint8_t)axis;
    sm->axis_adjust_delta_mm = delta_mm;
    sm->axis_adjust_start_tick = osKernelGetTickCount();

    return ACK_RESULT_ACCEPTED;
}

/**
  * @brief  请求一次性区域升降手动校准
  * @retval ACK结果码
  */
static AckResultCode_t RequestZoneLiftAdjust(SortingStateMachine_t* sm,
                                             uint8_t zone_id,
                                             uint8_t direction,
                                             float distance_mm) {
    HAL_StatusTypeDef status;

    if (sm == NULL) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (IsRivalResumeBusyTransition(sm)) {
        return ACK_RESULT_BUSY_TRANSITION;
    }

    if (sm->sys_state != SYS_STATE_STANDBY && sm->sys_state != SYS_STATE_PAUSE) {
        if (sm->sys_state != SYS_STATE_ERROR && sm->sys_state != SYS_STATE_ESTOP) {
            return ACK_RESULT_INVALID_STATE;
        }
        if (!IsManualAdjustSceneClear(sm)) {
            return ACK_RESULT_WORK_NOT_IDLE;
        }
    }

    if (sm->work_state != WORK_STATE_IDLE) {
        return ACK_RESULT_WORK_NOT_IDLE;
    }

    if (sm->vertical_adjust_pending || sm->axis_adjust_pending) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    if (zone_id < 1U || zone_id > ZONE_TOTAL_COUNT) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (direction != ZONE_LIFT_DIR_UP && direction != ZONE_LIFT_DIR_DOWN) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (!(distance_mm >= 1.0f) || distance_mm > 65535.0f) {
        return ACK_RESULT_INVALID_PARAM;
    }

#if !ENABLE_RIVAL_LINK
    /*
     * 本地 Shell 模式下，UART4 不再承担中层 <-> 下层协议链路，
     * 因此区域升降调整命令必须在中层本地直接拒绝，不能假装“已受理并转发”。
     */
    return ACK_RESULT_INVALID_STATE;
#else
    status = RivalProtocol_SendManualZoneAdjust(
        RIVAL_LINK_UART,
        zone_id,
        (direction == ZONE_LIFT_DIR_UP) ? RIVAL_MANUAL_ZONE_DIR_UP : RIVAL_MANUAL_ZONE_DIR_DOWN,
        distance_mm
    );

    if (status != HAL_OK) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    ForceManualAdjustSafeState(sm);
    return ACK_RESULT_ACCEPTED;
#endif
}

/**
  * @brief  非阻塞处理一次性垂直位置调整
  * @note   这条链有两个合法收尾口：
  *         - 正常相对位移完成后直接结束（step0-2）
  *         - 途中命中下参考后，先把下参考真值收进账本，再强制回上参考安全收口（step3-5）
  *         也就是说“手调 Z”最终追求的不只是到用户请求位移，还要保证现场别停在危险低位。
  */
static void ProcessVerticalAdjust(SortingStateMachine_t* sm) {
    Motor_Status_t st;
    uint32_t elapsed_ticks;
    uint8_t z_state;

    if (sm == NULL || !sm->vertical_adjust_pending) {
        return;
    }

    elapsed_ticks = osKernelGetTickCount() - sm->vertical_adjust_start_tick;
    if (elapsed_ticks >= (MANUAL_VERTICAL_ADJUST_TIMEOUT_MS)) {
        (void)Production_Motor_CancelZReferenceSearch(sm->arm_id);
        Production_Motor_ClearResumeAxis(SM_ZAXIS(sm));
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return;
    }

    if (sm->vertical_adjust_step == 0) {
        st = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->vertical_adjust_step = 1;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return;
    }

    if (sm->vertical_adjust_step == 1) {
        /* 手动点动同样受 PF12 settle 门控（非阻塞，等够 settle 再动 Z） */
        if (Production_Motor_IsVerticalReady(SM_ZAXIS(sm)) && (RotationCtl_ZMotionAllowed(sm->arm_id) != 0U)) {
            st = Production_Motor_MoveRelative(SM_ZAXIS(sm), sm->vertical_adjust_motor_delta_mm);
            if (st == MOTOR_OK) {
                sm->vertical_adjust_step = 2;
            } else if (st != MOTOR_BUSY) {
                Production_Motor_FinishVertical(SM_ZAXIS(sm));
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
        return;
    }

    if (sm->vertical_adjust_step == 2) {
        /* 轮询兜底：点动过程不依赖 XL9555 PC8 中断，按运动方向检查对应 Z 参考。 */
        if (sm->vertical_adjust_motor_delta_mm < 0.0f) {
            if (XL9555_ReadPin(SM_Z_BIT_UPPER(sm))) {
                SortingStateMachine_HandleVerticalAdjustReferenceHit(sm, SM_Z_PIN_UPPER(sm));
                return;
            }
        } else if (XL9555_ReadPin(SM_Z_BIT_LOWER(sm))) {
            SortingStateMachine_HandleVerticalAdjustReferenceHit(sm, SM_Z_PIN_LOWER(sm));
            return;
        }

        if (Production_Motor_IsReached(SM_ZAXIS(sm))) {
            sm->vertical_adjust_pending = 0;
            sm->vertical_adjust_step = 0;
            sm->vertical_adjust_motor_delta_mm = 0.0f;
            sm->vertical_adjust_start_tick = 0U;
        }
        return;
    }

    if (sm->vertical_adjust_step == 3) {
        st = Production_Motor_PrepareVertical(SM_ZAXIS(sm));
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->vertical_adjust_step = 4;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return;
    }

    if (sm->vertical_adjust_step == 4) {
        if (Production_Motor_IsVerticalReady(SM_ZAXIS(sm))) {
            if (Production_Motor_MoveZToUpperReference(sm->arm_id) == MOTOR_OK) {
                sm->vertical_adjust_step = 5;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
        return;
    }

    if (sm->vertical_adjust_step == 5) {
        {
            ZReferenceProgress_t z_progress = Production_Motor_AdvanceZReferenceMove(sm->arm_id);
            z_state = (z_progress == Z_REF_PROGRESS_DONE) ? 2U :
                      (z_progress == Z_REF_PROGRESS_FAULT) ? 0U : 1U;
        }
        if (z_state == 0U) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return;
        }
        if (z_state == 2U) {
            sm->vertical_adjust_pending = 0;
            sm->vertical_adjust_step = 0;
            sm->vertical_adjust_motor_delta_mm = 0.0f;
            sm->vertical_adjust_start_tick = 0U;
        }
    }
}

/**
  * @brief  非阻塞处理一次性X/Y单轴位置调整
  */
static void ProcessAxisAdjust(SortingStateMachine_t* sm) {
    MotorAxis_t axis;
    MotorAxis_t gaxis;
    uint32_t elapsed_ticks;
    Motor_Status_t st;

    if (sm == NULL || !sm->axis_adjust_pending) {
        return;
    }

    elapsed_ticks = osKernelGetTickCount() - sm->axis_adjust_start_tick;
    if (elapsed_ticks >= (MANUAL_AXIS_ADJUST_TIMEOUT_MS)) {
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return;
    }

    axis = (MotorAxis_t)sm->axis_adjust_axis;
    if (axis != MOTOR_AXIS_X1 && axis != MOTOR_AXIS_Y1) {
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return;
    }
    /* 字段里存的是本地轴(X1/Y1)，真正下发/检查必须用本臂的全局轴 */
    gaxis = AxisOf(sm->arm_id, axis);

    if (sm->axis_adjust_step == 0) {
        XYRefRestoreDefaultSpeeds(sm->arm_id);
        st = Production_Motor_MoveRelative(gaxis, sm->axis_adjust_delta_mm);
        if (st == MOTOR_OK) {
            sm->axis_adjust_step = 1;
        } else if (st != MOTOR_BUSY) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return;
    }

    if (sm->axis_adjust_step == 1) {
        if (Production_Motor_IsReached(gaxis)) {
            sm->axis_adjust_pending = 0;
            sm->axis_adjust_step = 0;
            sm->axis_adjust_axis = MOTOR_AXIS_X1;
            sm->axis_adjust_delta_mm = 0.0f;
            sm->axis_adjust_start_tick = 0U;
        }
    }
}
