/**
 * @file main_loop.h
 * @author Keten (2863861004@qq.com)
 * @brief
 * @version 0.1
 * @date 2026-08-06
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void appInit(void);

void appLoop(void);

// CubeMX USER CODE 中断入口
void appLeftEncoder(void);
void appRightEncoder(void);
void appControlTimer(void);
void appImuReady(void);
void appWheelDma1(void);
void appWheelDma3(void);
void appUart(void);
void appUartTxDma(void);
void appUartRxDma(void);
void appI2cTxDma(void);
void appI2cRxDma(void);
void appI2cEvent(void);
void appI2cError(void);
void appPendSV(void);

#ifdef __cplusplus
}
#endif
