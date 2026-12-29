#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"

// 在 main.c 中初始化的硬體 Timer
extern TIM_HandleTypeDef htim1; // 四輪 PWM (PA8~PA11)
extern TIM_HandleTypeDef htim2; // 左前輪 (FL) 編碼器 (PA15, PB3)
extern TIM_HandleTypeDef htim3; // 右後輪 (RR) 編碼器 (PA6, PA7)
extern TIM_HandleTypeDef htim4; // 左後輪 (RL) 編碼器 (PB6, PB7)
extern TIM_HandleTypeDef htim5; // 右前輪 (FR) 編碼器 (PA0, PA1)

// 實測馬達轉一圈的編碼器脈衝數 (4 倍頻)
#define ENCODER_PPR                 585.0f

// 編碼器訊號品質強化參數：
// 1. 硬體數位輸入濾波 ICxF = 0x0F (f_DTS/32, N=8 -> 濾除 < 3.05 us 高頻雜訊毛刺)
// 2. 5 步滑動視窗 M 法 (10 ms * 5 = 50 ms 視窗) + 25 ms 指數低通濾波
#define ENCODER_HW_IC_FILTER        0x0FU
#define ENCODER_WINDOW_STEPS        5U
#define WHEEL_RPM_FILTER_TAU_S      0.025f
#define WHEEL_D_FILTER_TAU_S        0.030f

// 四輪轉速內環 PID 限幅與前饋設定
#define WHEEL_PID_INTEGRAL_LIMIT    100.0f
#define WHEEL_PID_OUTPUT_LIMIT      1000.0f
#define MOTOR_BASE_PWM              200U

// 編碼器方向極性修正 (前進時四輪增量皆為正)
#define ENC_DIR_FL                 -1
#define ENC_DIR_RL                 -1
#define ENC_DIR_FR                  1
#define ENC_DIR_RR                  1

// 自包含內環速度 PID 結構體 (完全不依賴外部感測器模組)
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float integral;
    float prev_measurement;
    float derivative_filtered;
    float derivative_filter_tau_s;
    uint8_t measurement_initialized;
    float integral_limit;
    float output_limit;
} WheelSpeedPID;

// 基礎馬達驅動 (speed 範圍 0 ~ 1000，對應 0% ~ 100% PWM)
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
void Motor_PID_Set_D_Filter_Tau(float tau_s);
float Motor_PID_Get_D_Filter_Tau(void);
void Motor_PID_Get_Gains(uint8_t motor_id, float *kp, float *ki, float *kd,
                         float *integral_limit, float *output_limit);
void Motor_PID_Reset(void);
void Car_Set_Target_RPM(float fl_rpm, float rl_rpm, float fr_rpm, float rr_rpm);
void Car_Set_Target_Diff_RPM(float left_rpm, float right_rpm);

// 單次同步讀取四輪編碼器與更新滑動窗轉速 / 輸出閉迴圈 PWM (可拆開實現零延遲因果控制)
void Motor_Sample_Encoders(float dt);
void Motor_Apply_Speed_PID(float dt);
void Motor_Update_Speed_PID(float dt);

// 里程計讀取介面 (回傳最近一次 Motor_Update_Speed_PID 的單步原始脈衝增量，不重複累重視窗)
void Motor_Get_Step_Pulses(int32_t step_pulses[4]);
void Motor_Reset_Odom(void);
int32_t Motor_Get_Avg_Abs_Pulses(void);
float Motor_Get_Target_RPM(uint8_t motor_id);
float Motor_Get_Wheel_RPM(uint8_t motor_id);

#endif /* MOTOR_H */
