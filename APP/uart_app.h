/**
  ******************************************************************************
  * @file           : uart_app.h
  * @brief          : 串口应用层头文件
  *                   Shell命令注册和DMA接收处理
  ******************************************************************************
  */
/* uart_app 是纯调试入口，不参与正常生产协议。
 * 生产命令走 production_uart + SortingStateMachine_ProcessCommand；
 * Shell 口只给现场联调/人工排查时直接敲命令。 */

#ifndef __UART_APP_H__
#define __UART_APP_H__

#include "mydefine.h"

/*
 * 这两个接口在 ENABLE_LOCAL_SHELL=0 的链路模式下会退化成安全空操作：
 * - uart_app_init(): 不注册 Shell，不向 UART4 输出任何启动文本
 * - uart_app_task(): 不消费 UART4 接收缓冲
 * 这样可以确保 UART4 在承担下层协议链路时，不会被本地调试口抢读或插入文本输出。
 */
void uart_app_init(void);   /* 初始化Shell和注册命令（仅本地Shell模式有效） */
void uart_app_task(void);   /* 周期任务（仅本地Shell模式消费 UART4 输入） */

#endif
