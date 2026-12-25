#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 1 ms SysTick。超时用无符号差值，允许计数回绕。
uint32_t GetMilliseconds(void);
void OnSysTick(void);

#ifdef __cplusplus
}
#endif
