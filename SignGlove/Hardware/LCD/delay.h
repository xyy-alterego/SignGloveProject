#ifndef __DELAY_H
#define __DELAY_H

#include "main.h"

// 将正点原子的毫秒延时，直接映射为 HAL 库的原生延时函数
#define delay_ms HAL_Delay

// 粗略模拟微秒延时（216MHz 主频下的经验值，用于满足 LCD 初始化的短暂等待）
#define delay_us(x) do { uint32_t temp = (x) * 35; while(temp--); } while(0)

#endif
