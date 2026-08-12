/**
  ******************************************************************************
  * @file           : valve_control.c
  * @brief          : 电磁阀控制层实现
  ******************************************************************************
  * @attention
  *
  * 【模块定位】
  * 本模块是电磁阀控制的业务逻辑层，位于状态机和HC595驱动层之间。
  * 负责：
  * 1. 电磁阀状态管理：维护Y轴和Z轴的电磁阀状态缓存
  * 2. 业务逻辑封装：提供吸附、释放、分批释放等高层接口
  * 3. 双路架构支持：管理两条生产线的独立电磁阀控制
  * 4. 硬件抽象：屏蔽HC595级联细节，提供简洁的掩码接口
  *
  * 【硬件架构】
  * 双路生产线，每路包含：
  * - Y轴：1片74HC595（8位），控制4个电磁阀（固定0x0F）
  * - Z轴：4片74HC595级联（32位），控制32个电磁阀（动态掩码）
  *
  * 【控制器映射】
  * Line1: HC595_LINE1_Y (DS1/SCK1/RCK1) + HC595_LINE1_Z (DS2/SCK2/RCK2)
  * Line2: HC595_LINE2_Y (DS3/SCK3/RCK3) + HC595_LINE2_Z (DS4/SCK4/RCK4)
  *
  * 【状态缓存设计】
  * - 全局静态变量g_valve_state[2]，分别存储两路的电磁阀状态
  * - 急停/暂停期间保持状态不变，恢复后可继续使用
  * - 只在明确的业务操作时更新（Init/Grip/Release/ReleaseBatch）
  * - 用于调试查询和分批释放的状态计算
  *
  * 【掩码格式】
  * Y轴：8位掩码，bit0-3对应4个电磁阀，通常为0x0F（全开）
  * Z轴：32位掩码，bit0-31对应32个电磁阀，1=开启，0=关闭
  * 示例：z_mask=0x0000000F表示开启序号1-4的电磁阀
  *
  * 【调用关系】
  * production_statemachine.c → valve_control.c → hc595_driver.c → GPIO
  * 状态机调用业务接口 → 业务层更新状态 → 驱动层操作硬件 → GPIO输出
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "valve_control.h"
#include "hc595_driver.h"
#include <string.h>

/* Private variables ---------------------------------------------------------*/

/**
  * @brief  电磁阀状态缓存（全局静态变量，不会被清空）
  * @note   【数据结构】
  *         - [0]=Line1, [1]=Line2（双路独立存储）
  *         - y_state: Y轴状态（1字节，8位掩码）
  *         - z_state: Z轴状态（4字节，32位掩码，小端序存储）
  * @note   【生命周期】
  *         - 上电初始化：Valve_Init()清零
  *         - 运行期间：只在业务操作时更新，急停/暂停期间保持不变
  *         - 不会被自动清空，除非显式调用Valve_Init()
  * @note   【更新时机】
  *         1. Valve_Init() - 上电初始化时清零（安全态）
  *         2. Valve_GripSamples() - 吸附时更新（Y=0x0F, Z=掩码）
  *         3. Valve_ReleaseAll() - 释放时清零（Y=0x00, Z=0x00000000）
  *         4. Valve_ReleaseBatch() - 分批释放时更新（Y=0x00, Z=部分关闭）
  * @note   【用途】
  *         - 调试查询：Valve_GetState()读取当前状态
  *         - 分批释放：Valve_ReleaseBatch()计算新状态（当前状态 & ~掩码）
  *         - 状态恢复：急停恢复后可能需要重新应用状态（未实现）
  */
static struct {
    uint8_t y_state;      /**< Y轴状态 (1字节, 8位掩码) */
    uint8_t z_state[4];   /**< Z轴状态 (4字节, 32位掩码, 小端序) */
} g_valve_state[2];  /* [0]=Line1, [1]=Line2 */

/* Private function prototypes -----------------------------------------------*/
static HC595_Controller_t Valve_GetYController(uint8_t line_id);
static HC595_Controller_t Valve_GetZController(uint8_t line_id);

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化电磁阀控制系统
  * @note   【调用时机】在Production_System_Init()中调用，系统上电初始化
  * @note   【初始化流程】
  *         1. 调用HC595_Init()初始化底层驱动（配置GPIO，写入全0）
  *         2. 清空状态缓存g_valve_state（两路Y轴和Z轴全部归零）
  * @note   【安全态】
  *         - 所有电磁阀关闭（Y轴=0x00, Z轴=0x00000000）
  *         - 确保上电时不会误触发电磁阀
  *         - 符合工业安全设计原则（默认关闭）
  * @retval 无
  */
void Valve_Init(void) {
    /* 初始化74HC595驱动层 */
    /* 内部会配置GPIO为推挽输出，使能时钟，写入全0到所有控制器 */
    HC595_Init();

    /* 清空状态缓存（两路Y轴和Z轴全部归零） */
    /* sizeof(g_valve_state) = 2 * (1 + 4) = 10字节 */
    memset(g_valve_state, 0, sizeof(g_valve_state));
}

/**
  * @brief  设置Y轴电磁阀状态（原子操作）
  * @param  line_id: 线路ID（1或2）
  * @param  y_mask: Y轴掩码（8位，通常为0x0F或0x00）
  * @note   【功能说明】
  *         - 直接设置Y轴电磁阀的开关状态
  *         - 原子操作：一次性更新硬件和缓存
  *         - 不依赖当前状态，直接覆盖
  * @note   【掩码格式】
  *         - bit0-3: 对应4个Y轴电磁阀
  *         - bit4-7: 保留（未使用）
  *         - 0x0F: 全部开启（吸附状态）
  *         - 0x00: 全部关闭（释放状态）
  * @note   【调用场景】
  *         - Valve_GripSamples(): 吸附时设置为0x0F
  *         - Valve_ReleaseAll(): 释放时设置为0x00
  *         - Valve_ReleaseBatch(): 分批释放时设置为0x00
  * @retval 无
  */
void Valve_SetYAxisMask(uint8_t line_id, uint8_t y_mask) {
    /* 参数检查：line_id必须为1或2 */
    if (line_id < 1 || line_id > 2) {
        return;
    }

    /* 转换为数组索引（0或1） */
    uint8_t line_idx = line_id - 1;

    /* 获取Y轴控制器ID（HC595_LINE1_Y或HC595_LINE2_Y） */
    HC595_Controller_t y_controller = Valve_GetYController(line_id);
    
    /* 写入硬件：调用HC595驱动层，写入1字节数据 */
    HC595_WriteChain(y_controller, &y_mask, 1);

    /* 更新状态缓存：保存当前Y轴状态，用于调试和查询 */
    g_valve_state[line_idx].y_state = y_mask;
}

/**
  * @brief  设置Z轴电磁阀状态（原子操作）
  * @param  line_id: 线路ID（1或2）
  * @param  z_mask: Z轴掩码（32位，bit0-31对应32个电磁阀）
  * @note   【功能说明】
  *         - 直接设置Z轴电磁阀的开关状态
  *         - 原子操作：一次性更新硬件和缓存
  *         - 支持32个电磁阀的独立控制
  * @note   【掩码格式】
  *         - bit0: 样品序号1的电磁阀
  *         - bit1: 样品序号2的电磁阀
  *         - ...
  *         - bit31: 样品序号32的电磁阀
  *         - 1=开启（吸附），0=关闭（释放）
  * @note   【硬件映射】
  *         - 4片74HC595级联，每片8位，共32位
  *         - 字节序映射（小端序）：
  *           data[0] = bit0-7   → 第1片595 → 样品序号1-8
  *           data[1] = bit8-15  → 第2片595 → 样品序号9-16
  *           data[2] = bit16-23 → 第3片595 → 样品序号17-24
  *           data[3] = bit24-31 → 第4片595 → 样品序号25-32
  *         - 级联发送顺序：data[3] → data[2] → data[1] → data[0]
  *           （先发送的数据会被推到最后一片）
  * @note   【重要提示】
  *         - 测试时要验证链路顺序与实际焊接一致！
  *         - 如果序号映射错误，需要调整data[]的顺序
  *         - 可以通过单独开启某个电磁阀来验证映射关系
  * @retval 无
  */
void Valve_SetZAxisMask(uint8_t line_id, uint32_t z_mask) {
    /* 参数检查：line_id必须为1或2 */
    if (line_id < 1 || line_id > 2) {
        return;
    }

    /* 转换为数组索引（0或1） */
    uint8_t line_idx = line_id - 1;

    /* 拆分32位掩码为4个字节（小端序）
     *
     * 字节序映射（LSB先入595的最后一片）：
     * data[0] = bit0-7   → 第1片595 → 样品序号1-8
     * data[1] = bit8-15  → 第2片595 → 样品序号9-16
     * data[2] = bit16-23 → 第3片595 → 样品序号17-24
     * data[3] = bit24-31 → 第4片595 → 样品序号25-32
     *
     * 级联发送顺序：data[3] → data[2] → data[1] → data[0]
     * （先发送的数据会被推到最后一片）
     *
     * 【重要】测试时要验证链路顺序跟实际焊接一致！
     * 【调试方法】可以单独开启某个电磁阀（如z_mask=0x00000001），
     *           观察实际哪个电磁阀动作，验证映射关系是否正确
     */
    uint8_t z_data[4];
    z_data[0] = (z_mask >>  0) & 0xFF;  /* bit0-7 */
    z_data[1] = (z_mask >>  8) & 0xFF;  /* bit8-15 */
    z_data[2] = (z_mask >> 16) & 0xFF;  /* bit16-23 */
    z_data[3] = (z_mask >> 24) & 0xFF;  /* bit24-31 */

    /* 获取Z轴控制器ID（HC595_LINE1_Z或HC595_LINE2_Z） */
    HC595_Controller_t z_controller = Valve_GetZController(line_id);
    
    /* 写入硬件：调用HC595驱动层，写入4字节数据（4片级联） */
    HC595_WriteChain(z_controller, z_data, 4);

    /* 更新状态缓存：保存当前Z轴状态，用于调试和分批释放计算 */
    memcpy(g_valve_state[line_idx].z_state, z_data, 4);
}

/**
  * @brief  吸附样品（组合操作）
  * @param  line_id: 线路ID（1或2）
  * @param  z_mask: Z轴掩码（由调用者提供，排除次品位置）
  * @note   【功能说明】
  *         - 组合操作：同时设置Y轴和Z轴电磁阀
  *         - Y轴固定开启（0x0F），Z轴根据掩码开启
  *         - 用于STATE_GRIP_DOWN状态，吸附有效样品
  * @note   【调用时机】
  *         - 在production_statemachine.c的State_GripDown()中调用
  *         - 双轴下降到位后，开启电磁阀吸附样品
  *         - 同时处理两路生产线（Line1和Line2）
  * @note   【掩码来源】
  *         - z_mask由Production_Count_GenerateValidMask()生成
  *         - 根据次品列表排除次品位置（次品位为0，有效样品位为1）
  *         - 示例：samples_per_board=20, defect_list=[2,3,19]
  *           → z_mask=0x0007FFF9（bit2,3,19为0，其他为1）
  * @note   【Y轴固定值】
  *         - 0x0F = 0b00001111（bit0-3全部开启）
  *         - 对应4个Y轴电磁阀全部开启
  *         - 实际硬件可能只使用部分位，根据实际连接调整
  * @retval 无
  */
void Valve_GripSamples(uint8_t line_id, uint32_t z_mask) {
    /* 参数检查：line_id必须为1或2 */
    if (line_id < 1 || line_id > 2) {
        return;
    }

    /* Y轴：固定开启4个电磁阀（0x0F = 0b00001111） */
    /* 用于固定夹爪或底盘吸盘的控制 */
    Valve_SetYAxisMask(line_id, 0x0F);

    /* Z轴：使用传入的掩码（排除次品位置） */
    /* 只开启有效样品对应的电磁阀，次品位置保持关闭 */
    Valve_SetZAxisMask(line_id, z_mask);
}

/**
  * @brief  释放所有样品（STATE_RELEASE状态调用）
  * @param  line_id: 线路ID（1或2）
  * @note   【功能说明】
  *         - 关闭Y轴和Z轴所有电磁阀
  *         - 用于正常释放流程（不满筐场景）
  *         - 一次性释放所有吸附的样品
  * @note   【调用时机】
  *         - 在production_count.c的Production_Count_Process()中调用
  *         - 条件：current_count + valid_count <= basket_capacity（不会满筐）
  *         - 释放后更新计数：current_count += valid_count
  * @note   【操作流程】
  *         1. 关闭Y轴所有电磁阀（0x00）
  *         2. 关闭Z轴所有电磁阀（0x00000000）
  *         3. 更新状态缓存（Y=0x00, Z=0x00000000）
  * @note   【物理含义】
  *         - 电磁阀关闭 = 失去吸力 = 样品释放
  *         - 样品在重力作用下落入筐中
  *         - 双轴上升后准备下一次循环
  * @retval 无
  */
void Valve_ReleaseAll(uint8_t line_id) {
    /* 参数检查：line_id必须为1或2 */
    if (line_id < 1 || line_id > 2) {
        return;
    }

    /* 转换为数组索引（0或1） */
    uint8_t line_idx = line_id - 1;

    /* ========== Y轴：关闭所有电磁阀 ========== */
    uint8_t y_data = 0x00;  /* 全部关闭 */
    HC595_Controller_t y_controller = Valve_GetYController(line_id);
    HC595_WriteChain(y_controller, &y_data, 1);

    /* 更新Y轴状态缓存 */
    g_valve_state[line_idx].y_state = y_data;

    /* ========== Z轴：关闭所有电磁阀 ========== */
    uint8_t z_data[4] = {0, 0, 0, 0};  /* 全部关闭（32位全0） */
    HC595_Controller_t z_controller = Valve_GetZController(line_id);
    HC595_WriteChain(z_controller, z_data, 4);

    /* 更新Z轴状态缓存 */
    memset(g_valve_state[line_idx].z_state, 0, 4);
}

/**
  * @brief  分批释放样品（满筐分批场景）
  * @param  line_id: 线路ID（1或2）
  * @param  z_mask: Z轴电磁阀掩码（bit0=序号1, bit1=序号2, ...）
  * @note   【功能说明】
  *         - 部分释放：只关闭z_mask对应的电磁阀
  *         - 用于满筐分批场景（当前筐满，需要分批释放）
  *         - Y轴保持关闭，Z轴根据掩码关闭对应位
  * @note   【调用时机】
  *         - 在production_count.c的Production_Count_BatchRelease()中调用
  *         - 条件：current_count + valid_count > basket_capacity（会满筐）
  *         - 分两次调用：
  *           1. 第一次：释放前N个样品填满当前筐（N = basket_capacity - current_count）
  *           2. 第二次：释放剩余样品到新筐（等待换筐完成后）
  * @note   【算法说明】
  *         - 读取当前Z轴状态（从g_valve_state缓存）
  *         - 计算新状态：new_state = current_state & ~z_mask
  *         - 使用反向掩码关闭对应位（释放=关闭电磁阀）
  *         - 示例：current_state=0xFFFFFFFF, z_mask=0x00000007
  *           → new_state=0xFFFFFFF8（bit0-2关闭，其他保持开启）
  * @note   【物理含义】
  *         - 电磁阀关闭 = 失去吸力 = 样品释放
  *         - 未关闭的电磁阀继续吸附样品，等待下次释放
  *         - 实现了"部分释放"的功能
  * @retval 无
  */
void Valve_ReleaseBatch(uint8_t line_id, uint32_t z_mask) {
    /* 参数检查：line_id必须为1或2 */
    if (line_id < 1 || line_id > 2) {
        return;
    }

    /* 转换为数组索引（0或1） */
    uint8_t line_idx = line_id - 1;

    /* ========== Y轴：保持关闭 ========== */
    /* 分批释放时Y轴不需要吸附，保持关闭状态 */
    uint8_t y_data = 0x00;
    HC595_Controller_t y_controller = Valve_GetYController(line_id);
    HC595_WriteChain(y_controller, &y_data, 1);

    /* 更新Y轴状态缓存 */
    g_valve_state[line_idx].y_state = y_data;

    /* ========== Z轴：关闭z_mask对应的电磁阀 ========== */
    /* 读取当前状态（从缓存中读取，4字节小端序） */
    uint32_t current_state = 0;
    current_state |= ((uint32_t)g_valve_state[line_idx].z_state[0] <<  0);  /* bit0-7 */
    current_state |= ((uint32_t)g_valve_state[line_idx].z_state[1] <<  8);  /* bit8-15 */
    current_state |= ((uint32_t)g_valve_state[line_idx].z_state[2] << 16);  /* bit16-23 */
    current_state |= ((uint32_t)g_valve_state[line_idx].z_state[3] << 24);  /* bit24-31 */

    /* 使用反向掩码关闭对应位（释放=关闭电磁阀） */
    /* 示例：current_state=0xFFFFFFFF, z_mask=0x00000007
     *       → new_state = 0xFFFFFFFF & ~0x00000007 = 0xFFFFFFF8
     *       → bit0-2关闭（释放），bit3-31保持开启（继续吸附）
     */
    uint32_t new_state = current_state & ~z_mask;

    /* 拆分为4个字节（小端序） */
    uint8_t z_data[4];
    z_data[0] = (new_state >>  0) & 0xFF;  /* bit0-7 */
    z_data[1] = (new_state >>  8) & 0xFF;  /* bit8-15 */
    z_data[2] = (new_state >> 16) & 0xFF;  /* bit16-23 */
    z_data[3] = (new_state >> 24) & 0xFF;  /* bit24-31 */

    /* 获取Z轴控制器ID */
    HC595_Controller_t z_controller = Valve_GetZController(line_id);
    
    /* 写入硬件：调用HC595驱动层，写入4字节数据 */
    HC595_WriteChain(z_controller, z_data, 4);

    /* 更新Z轴状态缓存 */
    memcpy(g_valve_state[line_idx].z_state, z_data, 4);
}

/**
  * @brief  获取电磁阀状态（调试用）
  * @param  line_id: 线路ID（1或2）
  * @param  axis: 轴类型（Y或Z）
  * @param  state: 状态缓冲区指针（Y轴1字节，Z轴4字节）
  * @note   【功能说明】
  *         - 读取内部状态缓存，不访问硬件
  *         - 用于调试和状态查询
  *         - 返回最后一次设置的状态值
  * @note   【使用场景】
  *         - Shell命令查询当前电磁阀状态
  *         - 调试时验证状态是否正确
  *         - 日志记录和故障诊断
  * @note   【注意事项】
  *         - 只读取缓存，不读取硬件实际状态
  *         - 如果硬件故障，缓存值可能与实际不符
  *         - 调用者需要提供足够大的缓冲区（Y轴1字节，Z轴4字节）
  * @retval 无
  */
void Valve_GetState(uint8_t line_id, ValveAxis_t axis, uint8_t* state) {
    /* 参数检查：line_id必须为1或2，state不能为NULL */
    if (line_id < 1 || line_id > 2 || state == NULL) {
        return;
    }

    /* 转换为数组索引（0或1） */
    uint8_t line_idx = line_id - 1;

    if (axis == VALVE_AXIS_Y) {
        /* Y轴：1字节 */
        state[0] = g_valve_state[line_idx].y_state;
    } else if (axis == VALVE_AXIS_Z) {
        /* Z轴：4字节（小端序） */
        memcpy(state, g_valve_state[line_idx].z_state, 4);
    }
}

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  获取Y轴控制器ID
  * @param  line_id: 线路ID（1或2）
  * @retval 控制器ID（HC595_LINE1_Y或HC595_LINE2_Y）
  * @note   【映射关系】
  *         - Line1 → HC595_LINE1_Y (DS1/SCK1/RCK1)
  *         - Line2 → HC595_LINE2_Y (DS3/SCK3/RCK3)
  * @note   【设计理念】
  *         - 封装硬件映射关系，便于维护
  *         - 如果硬件连接变化，只需修改此函数
  */
static HC595_Controller_t Valve_GetYController(uint8_t line_id) {
    return (line_id == 1) ? HC595_LINE1_Y : HC595_LINE2_Y;
}

/**
  * @brief  获取Z轴控制器ID
  * @param  line_id: 线路ID（1或2）
  * @retval 控制器ID（HC595_LINE1_Z或HC595_LINE2_Z）
  * @note   【映射关系】
  *         - Line1 → HC595_LINE1_Z (DS2/SCK2/RCK2)
  *         - Line2 → HC595_LINE2_Z (DS4/SCK4/RCK4)
  * @note   【设计理念】
  *         - 封装硬件映射关系，便于维护
  *         - 如果硬件连接变化，只需修改此函数
  */
static HC595_Controller_t Valve_GetZController(uint8_t line_id) {
    return (line_id == 1) ? HC595_LINE1_Z : HC595_LINE2_Z;
}
