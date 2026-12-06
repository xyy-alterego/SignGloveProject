#include "mpuiic.h"
#include "delay.h"

// ==================== 底层引脚操作宏封装 ====================
#define MPU_SCL_1()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET)
#define MPU_SCL_0()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET)
#define MPU_SDA_1()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET)
#define MPU_SDA_0()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET)
#define MPU_SDA_READ() HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9)
// ==========================================================

// 初始化 IIC
void IIC_Init(void) {
    GPIO_InitTypeDef GPIO_Initure;
    
    __HAL_RCC_GPIOB_CLK_ENABLE(); 
    
    GPIO_Initure.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    GPIO_Initure.Mode = GPIO_MODE_OUTPUT_OD; 
    GPIO_Initure.Pull = GPIO_PULLUP;         
    GPIO_Initure.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_Initure);
    
    MPU_SCL_1();
    MPU_SDA_1();
}

// 产生 IIC 起始信号
void IIC_Start(void) {
    MPU_SDA_1();
    MPU_SCL_1();
    delay_us(10); // 核心降速点
    MPU_SDA_0(); 
    delay_us(10); // 核心降速点
    MPU_SCL_0(); 
}

// 产生 IIC 停止信号
void IIC_Stop(void) {
    MPU_SCL_0();
    MPU_SDA_0();
    delay_us(10); // 核心降速点
    MPU_SCL_1();
    MPU_SDA_1(); 
    delay_us(10); // 核心降速点
}

// 等待应答信号到来
uint8_t IIC_Wait_Ack(void) {
    uint8_t ucErrTime = 0;
    MPU_SDA_1(); delay_us(5);
    MPU_SCL_1(); delay_us(5);
    while(MPU_SDA_READ()) {
        ucErrTime++;
        if(ucErrTime > 250) {
            IIC_Stop();
            return 1;
        }
    }
    MPU_SCL_0(); 
    return 0;
}

// 产生 ACK 应答
void IIC_Ack(void) {
    MPU_SCL_0();
    MPU_SDA_0();
    delay_us(5);
    MPU_SCL_1();
    delay_us(10); // 核心降速点
    MPU_SCL_0();
}

// 不产生 ACK 应答
void IIC_NAck(void) {
    MPU_SCL_0();
    MPU_SDA_1();
    delay_us(5);
    MPU_SCL_1();
    delay_us(10); // 核心降速点
    MPU_SCL_0();
}

// IIC 发送一个字节
void IIC_Send_Byte(uint8_t txd) {
    uint8_t t;
    MPU_SCL_0(); 
    for(t = 0; t < 8; t++) {
        if((txd & 0x80) >> 7) MPU_SDA_1();
        else MPU_SDA_0();
        txd <<= 1;
        delay_us(10); // 核心降速点
        MPU_SCL_1();
        delay_us(10); // 核心降速点
        MPU_SCL_0();
        delay_us(10); // 核心降速点
    }
}

// IIC 读取一个字节
uint8_t IIC_Read_Byte(unsigned char ack) {
    uint8_t i, receive = 0;
    
    MPU_SDA_1(); // <---- 极其关键的修复：主设备必须先释放数据线，才能让从机把数据发过来！
    
    for(i = 0; i < 8; i++) {
        MPU_SCL_0();
        delay_us(10); 
        MPU_SCL_1();
        receive <<= 1;
        if(MPU_SDA_READ()) receive++;
        delay_us(10); 
    }
    
    if (!ack) IIC_NAck(); 
    else IIC_Ack();       
    return receive;
}

// ==================== MPU6050 寄存器读写中介函数 ====================
uint8_t MPU_Write_Byte(uint8_t reg, uint8_t data) {
    IIC_Start();
    IIC_Send_Byte((0X68<<1)|0); 
    if(IIC_Wait_Ack()) { IIC_Stop(); return 1; }
    IIC_Send_Byte(reg);         
    IIC_Wait_Ack();
    IIC_Send_Byte(data);        
    if(IIC_Wait_Ack()) { IIC_Stop(); return 1; }
    IIC_Stop();
    return 0;
}

uint8_t MPU_Read_Byte(uint8_t reg) {
    uint8_t res;
    IIC_Start();
    IIC_Send_Byte((0X68<<1)|0); 
    IIC_Wait_Ack();
    IIC_Send_Byte(reg);         
    IIC_Wait_Ack();
    IIC_Start();
    IIC_Send_Byte((0X68<<1)|1); 
    IIC_Wait_Ack();
    res=IIC_Read_Byte(0);       
    IIC_Stop();                 
    return res;
}

uint8_t MPU_Write_Len(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf) {
    uint8_t i;
    IIC_Start();
    IIC_Send_Byte((addr<<1)|0); 
    if(IIC_Wait_Ack()) { IIC_Stop(); return 1; }
    IIC_Send_Byte(reg);         
    IIC_Wait_Ack();
    for(i=0; i<len; i++) {
        IIC_Send_Byte(buf[i]);  
        if(IIC_Wait_Ack()) { IIC_Stop(); return 1; }
    }
    IIC_Stop();
    return 0;
}

uint8_t MPU_Read_Len(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf) {
    IIC_Start();
    IIC_Send_Byte((addr<<1)|0); 
    if(IIC_Wait_Ack()) { IIC_Stop(); return 1; }
    IIC_Send_Byte(reg);         
    IIC_Wait_Ack();
    IIC_Start();
    IIC_Send_Byte((addr<<1)|1); 
    if(IIC_Wait_Ack()) { IIC_Stop(); return 1; }
    while(len) {
        if(len==1) *buf=IIC_Read_Byte(0); 
        else *buf=IIC_Read_Byte(1);       
        len--;
        buf++;
    }
    IIC_Stop();
    return 0;
}
