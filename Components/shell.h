/**
 ******************************************************************************
 * @file    shell.h
 * @brief   极简嵌入式 Shell 命令行交互模块
 * @author  XiFeng
 * @date    2025-01-15
 ******************************************************************************
 * @attention
 * 
 * 特性：
 * - 完全硬件解耦，无 HAL 依赖
 * - 静态内存分配，无 malloc
 * - 标准 argc/argv 回调接口
 * - 支持 Backspace 删除
 * 
 ******************************************************************************
 */

#ifndef __SHELL_H__
#define __SHELL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 配置宏 ------------------------------------------------------------------*/
#define SHELL_MAX_CMD_LEN    64      /* 命令行最大长度 */
#define SHELL_MAX_ARGS       8       /* 最大参数个数 */
#define SHELL_MAX_CMDS       16      /* 最大命令注册数 */

/* 类型定义 ----------------------------------------------------------------*/

/**
 * @brief 命令回调函数类型 (main 风格)
 * @param argc 参数个数
 * @param argv 参数字符串数组
 * @return 0: 成功, 其他: 错误码
 */
typedef int (*shell_cmd_func_t)(int argc, char *argv[]);

/**
 * @brief 输出函数类型
 * @param str 要输出的字符串
 */
typedef void (*shell_write_fn_t)(const char *str);

/**
 * @brief 命令结构体
 */
typedef struct {
    const char *name;           /* 命令名称 */
    shell_cmd_func_t handler;   /* 回调函数 */
    const char *help;           /* 帮助信息 */
} shell_cmd_t;

/* API 函数 ----------------------------------------------------------------*/

/**
 * @brief 初始化 Shell
 * @param write_fn 输出函数指针
 * @return 0: 成功, -1: 失败
 */
int Shell_Init(shell_write_fn_t write_fn);

/**
 * @brief 注册命令
 * @param name 命令名称
 * @param handler 回调函数
 * @param help 帮助信息
 * @return 0: 成功, -1: 命令表已满
 */
int Shell_Register(const char *name, shell_cmd_func_t handler, const char *help);

/**
 * @brief 输入一个字符 (在串口中断或任务中调用)
 * @param byte 接收到的字符
 */
void Shell_Input(uint8_t byte);

/**
 * @brief Shell 输出函数 (供命令回调使用)
 * @param str 要输出的字符串
 */
void Shell_Print(const char *str);

#ifdef __cplusplus
}
#endif

#endif /* __SHELL_H__ */
