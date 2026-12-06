/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "lcd.h"
#include "key.h"
#include "mpu6050.h" // 新增
// 有的包里 DMP 初始化函数放在单独头文件里，比如 #include "inv_mpu.h"，具体看正点原子的定义
#include "delay.h" // <--- 新增，正点原子所有外设的灵魂
#include "sdram.h" // <--- 新增，唤醒 RGB 屏显存的钥匙

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

uint16_t adc_raw_value[5];       // 存放 DMA 自动搬运的原始数据
uint16_t adc_filtered_value[5];  // 存放滤波后的平滑数据

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

void Sliding_Average_Filter(void); // 声明滤波函数

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#include <string.h>
#include <stdio.h>
#include "lcd.h"
#include "key.h"

// 引入外部获取的滤波后 ADC 数据和 MPU 数据
extern uint16_t adc_filtered_value[5]; // [0]拇指, [1]食指, [2]中指, [3]无名指, [4]小指
//extern float mpu_pitch;                // 俯仰角（向上/向前）
//float mpu_pitch = 0.0f; // 临时定义在这里，骗过链接器。等后面加上陀螺仪代码再把它接管

// ==================== 缺失的滑动滤波函数 ====================
// 定义滤波窗口大小（连续采样 10 次求平均）
#define FILTER_WINDOW 10
uint16_t filter_buffer[5][FILTER_WINDOW] = {0}; // 5 个通道的滤波缓存区
uint8_t  filter_index = 0;       // 缓存区索引

// 5 通道滑动平均滤波函数
void Sliding_Average_Filter(void) 
{
    uint32_t sum[5] = {0};
    
    // 1. 将最新的原始数据存入缓存环形队列
    for(uint8_t i = 0; i < 5; i++) {
        filter_buffer[i][filter_index] = adc_raw_value[i];
    }
    
    // 2. 索引递增，满列回零（环形效果）
    filter_index = (filter_index + 1) % FILTER_WINDOW;
    
    // 3. 计算每个通道窗口内的总和并求平均值
    for(uint8_t i = 0; i < 5; i++) {
        for(uint8_t j = 0; j < FILTER_WINDOW; j++) {
            sum[i] += filter_buffer[i][j];
        }
        adc_filtered_value[i] = sum[i] / FILTER_WINDOW;
    }
}
// ==========================================================

// ==========================================================
// 以下为 V2.0 进阶版手势识别引擎（适配反向电压输出模块）
// ==========================================================

#include <math.h> 

//// ==================== 终极四元数空间解算引擎 ====================
//typedef struct {
//    float w; float x; float y; float z;
//} Quaternion_t;

//Quaternion_t q_init = {1.0f, 0.0f, 0.0f, 0.0f}; // 初始世界系四元数

//// 姹傚洓鍏冩暟鐨勯�?(鍏辫江)
//Quaternion_t Quat_Inverse(Quaternion_t q) {
//    Quaternion_t q_inv = {q.w, -q.x, -q.y, -q.z};
//    return q_inv;
//}

//// 鍥涘厓鏁颁箻娉?
//Quaternion_t Quat_Multiply(Quaternion_t qA, Quaternion_t qB) {
//    Quaternion_t q_res;
//    q_res.w = qA.w*qB.w - qA.x*qB.x - qA.y*qB.y - qA.z*qB.z;
//    q_res.x = qA.w*qB.x + qA.x*qB.w + qA.y*qB.z - qA.z*qB.y;
//    q_res.y = qA.w*qB.y - qA.x*qB.z + qA.y*qB.w + qA.z*qB.x;
//    q_res.z = qA.w*qB.z + qA.x*qB.y - qA.y*qB.x + qA.z*qB.w;
//    return q_res;
//}

//// 外部声明读取函数
//extern uint8_t mpu_dmp_get_quat_data(float *w, float *x, float *y, float *z);

//// 核心替换函数：获取相对欧拉角（狸猫换太子，完美取代旧函数）
//void Get_Relative_Euler(float *pitch, float *roll, float *yaw) {
//    Quaternion_t q_curr;
//    // 1. 鑾峰彇褰撳墠鐗╃悊绌洪棿鐨勭粷瀵瑰洓鍏冩暟
//    if (mpu_dmp_get_quat_data(&q_curr.w, &q_curr.x, &q_curr.y, &q_curr.z) == 0) {
//        // 2. 数学降维打击：计算相对四元数 q_rel = q_init^-1 * q_curr
//        Quaternion_t q_rel = Quat_Multiply(Quat_Inverse(q_init), q_curr);

//        // 3. 瀹岀編杩樺師鍑虹浉瀵?Pitch, Roll, Yaw 
//        // （此公式与 DMP 官方底层算法完全一致，彻底杜绝坐标轴反转死锁）
//        *pitch = asin(-2 * q_rel.x * q_rel.z + 2 * q_rel.w * q_rel.y) * 57.3f;
//        *roll  = atan2(2 * q_rel.y * q_rel.z + 2 * q_rel.w * q_rel.x, -2 * q_rel.x * q_rel.x - 2 * q_rel.y * q_rel.y + 1) * 57.3f;
//        *yaw   = atan2(2 * (q_rel.x * q_rel.y + q_rel.w * q_rel.z), q_rel.w * q_rel.w + q_rel.x * q_rel.x - q_rel.y * q_rel.y - q_rel.z * q_rel.z) * 57.3f;
//    }
//}

//// 一键归零：强行将当前姿态重置为世界的绝对中心
//void Reset_MPU_Zero(void) {
//    mpu_dmp_get_quat_data(&q_init.w, &q_init.x, &q_init.y, &q_init.z);
//    printf("\r\n[系统] 世界坐标系已重置！任意安装姿态均已被吸收。\r\n");
//    LCD_Fill(10, 80, 400, 120, WHITE); 
//    LCD_ShowString(10, 80, 400, 32, 32, (uint8_t*)"Calibrated!");
//}
//// ===============================================================

// 1. 定义精准的弯曲阈值（已根据真实硬件调整）
#define FLEX_TH_STRAIGHT 1800  // 高于 1800 算作完全伸直
#define FLEX_TH_BENT     1500  // 低于 1500 算作完全弯曲

// 临时定义陀螺仪变量
float mpu_pitch = 0.0f;
float mpu_roll  = 0.0f;
float mpu_yaw   = 0.0f;
float mpu_zero_pitch = 0.0f;
float mpu_zero_roll  = 0.0f;
float mpu_zero_yaw   = 0.0f;
uint8_t mpu_zero_valid = 0;

static float Normalize_Angle_Delta(float current, float zero)
{
    float delta = current - zero;

    while (delta > 180.0f) delta -= 360.0f;
    while (delta < -180.0f) delta += 360.0f;

    return delta;
}

static uint8_t Sample_Relative_Euler(float *pitch, float *roll, float *yaw)
{
    float abs_pitch = 0.0f;
    float abs_roll = 0.0f;
    float abs_yaw = 0.0f;

    if (mpu_dmp_get_data(&abs_pitch, &abs_roll, &abs_yaw) != 0) {
        return 1;
    }

    if (mpu_zero_valid) {
        *pitch = Normalize_Angle_Delta(abs_pitch, mpu_zero_pitch);
        *roll  = Normalize_Angle_Delta(abs_roll,  mpu_zero_roll);
        *yaw   = Normalize_Angle_Delta(abs_yaw,   mpu_zero_yaw);
    } else {
        *pitch = abs_pitch;
        *roll  = abs_roll;
        *yaw   = abs_yaw;
    }

    return 0;
}

static uint8_t Calibrate_MPU_Zero(uint16_t sample_count)
{
    float pitch_sum = 0.0f;
    float roll_sum = 0.0f;
    float yaw_sum = 0.0f;
    uint16_t valid_samples = 0;

    for (uint16_t i = 0; i < sample_count; i++) {
        float abs_pitch = 0.0f;
        float abs_roll = 0.0f;
        float abs_yaw = 0.0f;

        if (mpu_dmp_get_data(&abs_pitch, &abs_roll, &abs_yaw) == 0) {
            pitch_sum += abs_pitch;
            roll_sum += abs_roll;
            yaw_sum += abs_yaw;
            valid_samples++;
        }
        HAL_Delay(10);
    }

    if (valid_samples == 0) {
        return 1;
    }

    mpu_zero_pitch = pitch_sum / valid_samples;
    mpu_zero_roll  = roll_sum / valid_samples;
    mpu_zero_yaw   = yaw_sum / valid_samples;
    mpu_zero_valid = 1;
    return 0;
}

typedef enum {
    FINGER_STRAIGHT = 0,
    FINGER_HALF_BENT,
    FINGER_FULL_BENT
} FingerState_t;

// 获取单根手指的具体状态（逻辑已反转：数值越大越直，越小越弯）
FingerState_t Get_Finger_State(uint16_t adc_val) {
    if (adc_val > FLEX_TH_STRAIGHT) return FINGER_STRAIGHT;  // 大于 1800 是伸直
    if (adc_val < FLEX_TH_BENT)     return FINGER_FULL_BENT; // 小于 1500 是弯曲
    return FINGER_HALF_BENT;                                 // 中间是半弯
}

// 2. 抽象精细化静态手势（8 大基础手势）
typedef enum {
    POSE_UNKNOWN = 0,
    POSE_FIST,        // 握拳（0）
    POSE_OPEN,        // 张开 / 5
    POSE_INDEX_UP,    // 伸食指 / 1
    POSE_TWO,         // 数字 2
    POSE_THREE,       // 数字 3
    POSE_FOUR,        // 数字 4
    POSE_THUMB_UP,    // 竖大拇指
    POSE_OK           // OK 手势
} BasicPose_t;

// 精确姿态判定函数
BasicPose_t Get_Current_Pose(void) {
    FingerState_t thumb = Get_Finger_State(adc_filtered_value[0]);
    FingerState_t index = Get_Finger_State(adc_filtered_value[1]);
    FingerState_t mid   = Get_Finger_State(adc_filtered_value[2]);
    FingerState_t ring  = Get_Finger_State(adc_filtered_value[3]);
    FingerState_t pinky = Get_Finger_State(adc_filtered_value[4]);

    // 1. 张开 / 数字 5（全伸直）
    if(thumb==FINGER_STRAIGHT && index==FINGER_STRAIGHT && mid==FINGER_STRAIGHT && ring==FINGER_STRAIGHT && pinky==FINGER_STRAIGHT) 
        return POSE_OPEN;
        
    // 2. 握拳（全弯曲）
    if(thumb==FINGER_FULL_BENT && index==FINGER_FULL_BENT && mid==FINGER_FULL_BENT && ring==FINGER_FULL_BENT && pinky==FINGER_FULL_BENT) 
        return POSE_FIST;
        
    // 3. 伸食指 / 数字 1 / 你 / 我
    if(thumb==FINGER_FULL_BENT && index==FINGER_STRAIGHT && mid==FINGER_FULL_BENT && ring==FINGER_FULL_BENT && pinky==FINGER_FULL_BENT) 
        return POSE_INDEX_UP;

    // 4. 数字 2（食指、中指伸直）
    if(thumb==FINGER_FULL_BENT && index==FINGER_STRAIGHT && mid==FINGER_STRAIGHT && ring==FINGER_FULL_BENT && pinky==FINGER_FULL_BENT) 
        return POSE_TWO;

    // 5. 数字 3（食、中、无名指伸直）
    if(thumb==FINGER_FULL_BENT && index==FINGER_STRAIGHT && mid==FINGER_STRAIGHT && ring==FINGER_STRAIGHT && pinky==FINGER_FULL_BENT) 
        return POSE_THREE;

    // 6. 数字 4（除大拇指外全伸直）
    if(thumb==FINGER_FULL_BENT && index==FINGER_STRAIGHT && mid==FINGER_STRAIGHT && ring==FINGER_STRAIGHT && pinky==FINGER_STRAIGHT) 
        return POSE_FOUR;

    // 7. 竖大拇指 / 好
    if(thumb==FINGER_STRAIGHT && index==FINGER_FULL_BENT && mid==FINGER_FULL_BENT && ring==FINGER_FULL_BENT && pinky==FINGER_FULL_BENT) 
        return POSE_THUMB_UP;

    // 8. OK 手势（拇指食指弯曲/捏合，后三指伸直）
    // 注意：捏合时可能处于 HALF_BENT 或 FULL_BENT，所以用 != FINGER_STRAIGHT 增加容错率
    if(thumb!=FINGER_STRAIGHT && index!=FINGER_STRAIGHT && mid==FINGER_STRAIGHT && ring==FINGER_STRAIGHT && pinky==FINGER_STRAIGHT) 
        return POSE_OK;

    return POSE_UNKNOWN; 
}

// 记录 5 秒窗口内的极值，用于消除安装角度影响
typedef struct {
    float max_pitch, min_pitch;
    float max_roll,  min_roll;
		float max_yaw,   min_yaw;  // <--- 新增 Yaw 轴极值记录
} MPU_Motion_Feature_t;

char final_result_zh[30] = "就绪";     // 用于串口输出纯正中文
char final_result_en[30] = "Ready";    // 用于屏幕输出英文/拼音，防乱码

// ================= 【新增】用于保存长句的全局缓存 =================
char sentence_zh[256] = ""; // 存放拼接后的中文长句
char sentence_en[256] = ""; // 存放拼接后的英文长句
// ==================================================================

// 3. 动态手语分析引擎（V4.0 国际手语进阶版：支持全中文与组合动作）
void Gesture_Recognition_Task(void) {
    BasicPose_t pose_sequence[10] = {POSE_UNKNOWN}; 
    uint8_t seq_count = 0;
    BasicPose_t last_recorded_pose = POSE_UNKNOWN;

    // 记录三个轴的极值（Max/Min），用于计算运动极差（动态幅度）
    MPU_Motion_Feature_t motion = {-1000, 1000, -1000, 1000, -1000, 1000}; 
    
    // 记录三个轴的起点和终点，用于提取绝对位移（指纹方向）
    float start_p = 0, start_r = 0, start_y = 0;
    float end_p = 0, end_r = 0, end_y = 0;

    // 【修改】把提示语移到 Y=45 的位置，不要霸占 Y=80
    LCD_Fill(10, 45, 400, 77, WHITE); 
    LCD_ShowString(10, 45, 300, 32, 32, (uint8_t*)"Recognizing(5s)...");
    printf("\r\n--- 开始 5 秒识别窗口 ---\r\n");

    // 5 秒高频采样（50ms * 100 次 = 5000ms）
    for(int i = 0; i < 100; i++) {
        Sliding_Average_Filter(); // 刷新五根手指的 ADC 平滑值
            
        // 更新相对姿态角，屏蔽安装角度带来的直流偏置
        if (Sample_Relative_Euler(&mpu_pitch, &mpu_roll, &mpu_yaw) != 0) {
            HAL_Delay(50);
            continue;
        }

        // 记录起点
        if (i == 0) { 
            start_p = mpu_pitch; start_r = mpu_roll; start_y = mpu_yaw; 
        }
        // 记录终点（第 100 次循环，索引为 99）
        if (i == 99) { 
            end_p = mpu_pitch; end_r = mpu_roll; end_y = mpu_yaw; 
        }
        
        BasicPose_t current_pose = Get_Current_Pose();
        if(current_pose != POSE_UNKNOWN && current_pose != last_recorded_pose) {
            // 只要手势发生有效变化，就记录进数组，最多记录 10 个不同手势
            if(seq_count < 10) {
                pose_sequence[seq_count++] = current_pose;
                last_recorded_pose = current_pose;
            }
        }

        // 持续更新极值
        if(mpu_pitch > motion.max_pitch) motion.max_pitch = mpu_pitch;
        if(mpu_pitch < motion.min_pitch) motion.min_pitch = mpu_pitch;
        if(mpu_roll > motion.max_roll)   motion.max_roll = mpu_roll;
        if(mpu_roll < motion.min_roll)   motion.min_roll = mpu_roll;
        if(mpu_yaw > motion.max_yaw)     motion.max_yaw = mpu_yaw;
        if(mpu_yaw < motion.min_yaw)     motion.min_yaw = mpu_yaw;
        
        HAL_Delay(50); 
    }

    // 1. 计算三轴的总运动幅度（用来判断有没有剧烈动作，如挥手、横扫）
    float dp = motion.max_pitch - motion.min_pitch;
    float dr = motion.max_roll  - motion.min_roll;
    float dy = motion.max_yaw   - motion.min_yaw;
    float max_motion = dp; 
    if(dr > max_motion) max_motion = dr;
    if(dy > max_motion) max_motion = dy;
    
    // 2. 提取 3D 运动趋势指纹（终点 - 起点）
    float trend_p = end_p - start_p; 
    float trend_r = end_r - start_r; 
    float trend_y = end_y - start_y; 

    // 打印当前动作的物理指纹（用来给你微调动作角度阈值的参考）
    printf(">> 动作极差 -> Pitch: %.1f, Roll: %.1f, Yaw: %.1f\r\n", dp, dr, dy);
    printf(">> 动作位移 -> Pitch变化: %.1f, Yaw变化: %.1f\r\n", trend_p, trend_y);

    // ==================== 复合语义逻辑树（支持无限连招） ====================
    char final_result_zh[100] = ""; // 存放这 5 秒内打出的一套连招（中文）
    char final_result_en[100] = ""; // 存放这 5 秒内打出的一套连招（英文）

    if(seq_count == 0) { 
        strcpy(final_result_zh, "未能识别");
        strcpy(final_result_en, "Unknown");
    } else {
        // 核心升级：遍历这 5 秒内记录下的【所有】不同手势，挨个翻译
        for(int j = 0; j < seq_count; j++) {
            BasicPose_t p = pose_sequence[j];
            char temp_zh[10] = "";
            char temp_en[15] = "";

            // 基础数字与静态动作
            if(p == POSE_FIST)      { strcpy(temp_zh, "0"); strcpy(temp_en, "0"); }
            else if(p == POSE_TWO)  { strcpy(temp_zh, "2"); strcpy(temp_en, "2"); }
            else if(p == POSE_THREE){ strcpy(temp_zh, "3"); strcpy(temp_en, "3"); }
            else if(p == POSE_FOUR) { strcpy(temp_zh, "4"); strcpy(temp_en, "4"); }
            else if(p == POSE_OK)   { strcpy(temp_zh, "OK"); strcpy(temp_en, "OK"); }
            else if(p == POSE_THUMB_UP) { strcpy(temp_zh, "好"); strcpy(temp_en, "Good"); }

            // 复杂动作区分：数字 5 vs 不（摆手）
            else if(p == POSE_OPEN) {
                if(dy > 30.0f) { strcpy(temp_zh, "不"); strcpy(temp_en, "No"); } 
                else { strcpy(temp_zh, "5"); strcpy(temp_en, "5"); }
            }
            
            // 复杂动作区分：数字 1 vs 你 vs 我 vs 大家
            else if(p == POSE_INDEX_UP) {
                if(dy > 40.0f) { strcpy(temp_zh, "大家"); strcpy(temp_en, "Everyone"); }
                else if(fabs(trend_p) > 30.0f) { strcpy(temp_zh, "我"); strcpy(temp_en, "Me"); }
                else if(max_motion < 15.0f) { strcpy(temp_zh, "1"); strcpy(temp_en, "1"); }
                else { strcpy(temp_zh, "你"); strcpy(temp_en, "You"); }
            }

            // 把翻译出来的单个词，拼接到这 5 秒的总连招中
            if(strlen(temp_en) > 0) {
                strcat(final_result_en, temp_en);
                strcat(final_result_en, " "); // 英文单词之间加空格
                strcat(final_result_zh, temp_zh);
            }
        }
    }

    // ==================== 屏幕与串口输出 ====================
    
    // 把这 5 秒内打出的一套完整连招，追加到屏幕的历史长句缓存中
    if(strcmp(final_result_en, "Unknown") != 0 && strcmp(final_result_zh, "未能识别") != 0) {
        
        // 防溢出保护：如果屏幕快满了，清空重来
        if(strlen(sentence_en) > 40) { 
            memset(sentence_en, 0, sizeof(sentence_en));
            memset(sentence_zh, 0, sizeof(sentence_zh));
        }
        
        strcat(sentence_en, final_result_en); 
        strcat(sentence_zh, final_result_zh);
    }

    // 在 Y=80 的位置专门用来显示长句
    LCD_Fill(10, 80, 400, 200, WHITE); 
    LCD_ShowString(10, 80, 400, 120, 32, (uint8_t*)sentence_en); 
    
    printf("本次5s连招: %s\r\n", final_result_zh);
    printf("当前总语句: %s\r\n\r\n", sentence_zh);
}

// ==================== 强制 USART1 驱动与重定向 ====================
UART_HandleTypeDef huart1_debug; 

void Force_USART1_Init(void) {
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    // 配置 PA9(TX) 和 PA10(RX) 为复用推挽
    GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    huart1_debug.Instance = USART1;
    huart1_debug.Init.BaudRate = 115200; // 波特率锁定为 115200
    huart1_debug.Init.WordLength = UART_WORDLENGTH_8B;
    huart1_debug.Init.StopBits = UART_STOPBITS_1;
    huart1_debug.Init.Parity = UART_PARITY_NONE;
    huart1_debug.Init.Mode = UART_MODE_TX_RX;
    huart1_debug.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1_debug.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart1_debug);
}

// 强制把整个工程的所有 printf 导向我们刚打通的 USART1
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart1_debug, (uint8_t *)&ch, 1, 1000);
    return ch;
}
// ================================================================

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC3_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
	
  // 1. 基础系统与延时初始化
  delay_init(216); 
  Force_USART1_Init();
  
  // 2. 核心硬件唤醒（SDRAM 与 LCD）
  SDRAM_Init();
  LCD_Init(); 
  
  // 强行点亮背光
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_Initure = {0};
  GPIO_Initure.Pin = GPIO_PIN_5;
  GPIO_Initure.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_Initure.Pull = GPIO_PULLUP;
  GPIO_Initure.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_Initure);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET); 
  
  // 刷白屏，设置红字
  LCD_Clear(WHITE);
  POINT_COLOR = RED;

  // 3. 开启按键和 ADC DMA（用于读取五根手指的弯曲传感器）
  KEY_Init();
  HAL_ADC_Start_DMA(&hadc3, (uint32_t*)adc_raw_value, 5);

  // 4. 初始化 3D 姿态引擎
  
  LCD_ShowString(10, 10, 400, 32, 32, (uint8_t*)"Init MPU6050...");
  IIC_Init(); // 核心：唤醒软件 I2C 底层引脚
  HAL_Delay(20);

  uint8_t who_am_i = MPU_Read_Byte(MPU_DEVICE_ID_REG);
  printf("MPU6050 WHO_AM_I = 0x%02X\r\n", who_am_i);

  if (MPU_Init() != 0) {
      LCD_ShowString(10, 50, 400, 32, 32, (uint8_t*)"MPU Init Failed!");
      printf("MPU_Init failed.\r\n");
  }
  
  // 唤醒 DMP
  uint8_t dmp_status = 0;
  while((dmp_status = mpu_dmp_init()) != 0) {
      LCD_Fill(10, 50, 400, 90, WHITE);
      LCD_ShowString(10, 50, 400, 32, 32, (uint8_t*)"MPU Connect Error!");
      printf("mpu_dmp_init failed, code=%d\r\n", dmp_status);
      HAL_Delay(500);
  }

  LCD_Fill(10, 50, 400, 90, WHITE);
  LCD_ShowString(10, 50, 400, 32, 32, (uint8_t*)"Calibrating...");
  printf("MPU6050 connected, calibrating zero...\r\n");
  Calibrate_MPU_Zero(80);
  printf("MPU zero -> Pitch: %.1f Roll: %.1f Yaw: %.1f\r\n",
         mpu_zero_pitch, mpu_zero_roll, mpu_zero_yaw);

  // 5. 全部就绪，展现最终交互主界面
  LCD_Clear(WHITE);
  LCD_ShowString(10, 10, 400, 32, 32, (uint8_t*)"Sign Language Glove");
  // 【修改】初始提示移到 Y=45，把 Y=80 下方全空出来留给长句
  LCD_ShowString(10, 45, 400, 32, 32, (uint8_t*)"Press KEY0 to Start");

  printf("\r\n=================================\r\n");
  printf("  手语手套 3D 识别系统 已就绪！\r\n");
  printf("  请按下开发板上的 KEY0 开始录入\r\n");
  printf("=================================\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		
    // 1. 后台滑动滤波
    Sliding_Average_Filter();
    
    // 2. 实时获取相对欧拉角数据
    Sample_Relative_Euler(&mpu_pitch, &mpu_roll, &mpu_yaw);

    // 打印数据（保持不变）
    printf("Pitch:%.1f Roll:%.1f Yaw:%.1f | ", mpu_pitch, mpu_roll, mpu_yaw);
    printf("Thumb:%d Index:%d Mid:%d Ring:%d Pinky:%d\r\n", 
           adc_filtered_value[0], adc_filtered_value[1], adc_filtered_value[2], 
           adc_filtered_value[3], adc_filtered_value[4]);
    
    // 3. 【已修改】单次调用按键检测，彻底修复不触发/吞键的 Bug
    if (KEY_Scan(0) == 1) { 
        LCD_Fill(10, 45, 400, 77, WHITE);
        LCD_ShowString(10, 45, 400, 32, 32, (uint8_t*)"Keep still...");
        Calibrate_MPU_Zero(30);
        Gesture_Recognition_Task();
        HAL_Delay(2000); 
        // 【核心修改】识别结束后，只刷新 Y=45 的提示区域，绝不碰 Y=80 的句子
        LCD_Fill(10, 45, 400, 77, WHITE); 
        LCD_ShowString(10, 45, 400, 32, 32, (uint8_t*)"Press KEY0 to Start");
    }
    
    HAL_Delay(20); 
  }
	
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 216;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

//void MPU_Config(void)
//{
//  MPU_Region_InitTypeDef MPU_InitStruct = {0};

//  /* Disables the MPU */
//  HAL_MPU_Disable();

//  /** Initializes and configures the Region and the memory to be protected
//  */
//  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
//  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
//  MPU_InitStruct.BaseAddress = 0x0;
//  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
//  MPU_InitStruct.SubRegionDisable = 0x87;
//  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
//  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
//  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
//  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
//  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
//  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

//  HAL_MPU_ConfigRegion(&MPU_InitStruct);
//  /* Enables the MPU */
//  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

//}

	void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* 禁用 MPU 进行配置 */
  HAL_MPU_Disable();

  // ================= 核心破解：彻底解封 CubeMX 的全盘封锁 =================
  // 配置 SDRAM 区域（0xC0000000 起始的 32MB）为全权限读写
  // 并且关闭 Cache（Not Cacheable），防止 LTDC 画面撕裂和更新滞后
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0xC0000000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_32MB;      // W9825G6KH 芯片容量为 32MB
  MPU_InitStruct.SubRegionDisable = 0x00;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS; // 允许 CPU 随意读写
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;    // 对新手最稳的是不开 Cache
  MPU_InitStruct.IsBufferable = MPU_ACCESS_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /* 重新启用 MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
