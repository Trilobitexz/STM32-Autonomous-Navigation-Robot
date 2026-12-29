#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"
#include "sensor.h"

// 宣告在 main.c 中初始化的 Timer
extern TIM_HandleTypeDef htim1; // 四輪 PWM
extern TIM_HandleTypeDef htim2; // 左前輪 (FL) 編碼器
extern TIM_HandleTypeDef htim3; // 右後輪 (RR) 編碼器
extern TIM_HandleTypeDef htim4; // 左後輪 (RL) 編碼器
extern TIM_HandleTypeDef htim5; // 右前輪 (FR) 編碼器

// 實測馬達轉一圈的編碼器脈衝數
#define ENCODER_PPR              585.0f
#define ENCODER_HW_IC_FILTER     0x0FU   // TIM2~TIM5 硬體輸入數位濾波 (濾除 <3.05us 雜訊毛刺)
#define ENCODER_WINDOW_STEPS     3U      // 3 步滑動視窗 M 法 (20ms * 3 = 60ms)
#define WHEEL_RPM_FILTER_TAU_S   0.030f
#define WHEEL_D_FILTER_TAU_S     0.030f  // 內環輪速 PID 微分項指數低通時間常數
#define WHEEL_PID_INTEGRAL_LIMIT 100.0f
#define WHEEL_PID_OUTPUT_LIMIT   1000.0f
#define MOTOR_BASE_PWM           200U    // 固定前饋 PWM；輸出總量仍會疊加速度 PID 修正

// 編碼器方向極性修正：若前進時某輪讀值為負，將該輪改為 -1
#define ENC_DIR_FL  -1
#define ENC_DIR_RL  -1
#define ENC_DIR_FR   1
#define ENC_DIR_RR   1

// 基礎開迴圈控制 (speed 範圍 0 ~ 1000，對應 0% ~ 100% PWM)
void Set_Motor(uint8_t motor_id, int8_t dir, uint16_t speed);
void Car_Forward(uint16_t speed);
void Car_Stop(void);
void Car_Active_Brake(uint16_t brake_pwm);
void Car_Turn_Left(uint16_t speed);
void Car_Turn_Right(uint16_t speed);
void Car_Strafe_Left(uint16_t speed);
void Car_Strafe_Right(uint16_t speed);

// 編碼器硬體濾波與四輪轉速 PID 閉迴圈介面
void Motor_Encoder_HW_Filter_Init(void);
void Motor_PID_Init(float kp, float ki, float kd);
void Motor_PID_Set_Base_Kp(float kp);
float Motor_PID_Get_Base_Kp(void);
void Motor_PID_Get_Gains(uint8_t motor_id, float *kp, float *ki, float *kd,
                         float *integral_limit, float *output_limit);
void Motor_PID_Reset(void);
void Car_Set_Target_RPM(float fl_rpm, float rl_rpm, float fr_rpm, float rr_rpm);
void Car_Set_Target_Diff_RPM(float left_rpm, float right_rpm);
void Motor_Update_Speed_PID(float dt);

// 里程讀取與歸零 (用於避障精準移動圈數)
void Motor_Reset_Odom(void);
int32_t Motor_Get_Avg_Abs_Pulses(void);
float Motor_Get_Target_RPM(uint8_t motor_id);
float Motor_Get_Wheel_RPM(uint8_t motor_id);

#endif /* MOTOR_H */
