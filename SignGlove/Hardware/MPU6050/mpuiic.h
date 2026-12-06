#ifndef __MPUIIC_H
#define __MPUIIC_H

#include "main.h" // 引入 HAL 库核心支持

// 对外提供的 IIC 接口声明
void IIC_Init(void);                // 初始化 IIC 的 IO 口
void IIC_Start(void);               // 发送 IIC 开始信号
void IIC_Stop(void);                // 发送 IIC 停止信号
void IIC_Send_Byte(uint8_t txd);    // IIC 发送一个字节
uint8_t IIC_Read_Byte(unsigned char ack); // IIC 读取一个字节
uint8_t IIC_Wait_Ack(void);         // IIC 等待 ACK 信号
void IIC_Ack(void);                 // IIC 发出 ACK 信号
void IIC_NAck(void);                // IIC 不发出 ACK 信号

// 新增的 MPU 中介函数声明
uint8_t MPU_Write_Byte(uint8_t reg, uint8_t data);
uint8_t MPU_Read_Byte(uint8_t reg);
uint8_t MPU_Write_Len(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf);
uint8_t MPU_Read_Len(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf);

#endif
