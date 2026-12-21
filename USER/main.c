#include "stm32f10x.h"
#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "lcd.h"
#include "stdio.h"
#include <stdlib.h> 
#include <string.h>
#include <math.h>

/* 
   代码编号：[VER_V47_TACH_FAULT_PROTECT]
   架构设计：奥卡姆剃刀精简版 (Occam's Razor Architecture)
   依据：《02_hardware_docs/yingjian.md》+ V40/V44 对比结论：
   - V40（50ms 前台, 低速开环）：测速丢失后 pid_out=0，只给前馈电压，泵稳定运行，
     FG 恢复后自愈 —— 无测速问题。
   - V44+（20ms 后台, 低速软限幅）：测速丢失后主动推高电压 → 电流大 → 干扰加剧
     → 正反馈放大，RPM 持续 0（20260817_cuiqu.log 实证：RPM=0 13s, Vcmd 爬至 3.58V）。
   
   相对 V46 的改动：
   1. 【核心】测速失效保护（恢复 V40 智慧 + 压力分流）：
      - 低速（RPM<500）时按压力区分工况：
        · 压力 > 3.0 Bar（泵实际在转/堵转，测速丢失）→ 速度环开环：
          清零并冻结积分，active_err=0，只给前馈电压 base_volt
          → 电压不高 → 打破"测速丢失→推高电压→干扰加剧"正反馈 → FG 恢复后自愈。
        · 压力 <= 3.0 Bar（真启动/脱困阶段）→ 保留软限幅 ±150（不牺牲启动能力）。
      - 测速失效持续超时：RPM<200 且 压力>3Bar 持续 10s → 判定堵死/锁存 → TRIP_HICCUP 停机。
   2. 【测试】串口 'f' 命令：强制注入测速失效（模拟 FG 丢失），用于盲碗验证：
      - f3 = 强制 RPM=0 3 秒；f5 = 5 秒；f0 = 立即恢复。
      盲碗高压下注入：若电压命令被钳在前馈值（~1.7~1.8V）而不爬向 3.5V，保护生效。
   3. 保留 V46 全部：电压 Slew（±0.15V/20ms）、热桶计分源修正（DAC 实际值）、
      保护投退命令(p/o/h/s)、配方与调参。
   注：移除 V46 的"打嗝骤降检测"（实测判据不触发），由本版测速失效保护统一覆盖
      打嗝/测速丢失/真堵转三类场景（均不推高电压）。
*/

/* ================= 1. 参数配置区 ================= */
#define LOOP_TIME_MS       20     /* 统一控制周期 20ms (50Hz) */
#define SLEW_RATE_20MS     12.0f  /* 目标转速爬升率: 600 RPM/s */

/* 输出电压爬升率限制（防阶跃，7.5 V/s）*/
#define VOLT_SLEW_RATE_20MS  0.15f

/* ★ V47: 测速失效保护参数 ★ */
#define TACH_FAULT_PRESS_BAR     3.0f   /* 压力分流阈值：>3Bar 视为泵在转(测速丢失) */
#define TACH_FAULT_RPM_LOW       200.0f /* 测速失效超时判定：RPM < 200 */
#define TACH_FAULT_TIMEOUT_TICKS 500    /* 持续 500 tick = 10s -> 判定堵死/锁存停机 */

/* --- 硬件限制与基础电压 --- */
#define DAC_MAX_VOLT       2.15f  
#define DAC_MIN_VOLT       0.50f  
#define PUMP_START_VOLT    0.50f  
#define PUMP_MIN_RPM       1000.0f
#define MAX_SAFE_RPM       2230.0f
#define MIN_SAFE_RPM       0.0f

/* --- 压力力矩前馈补偿 --- */
#define VOLT_PER_BAR       0.085f 

/* --- Layer 2: 压力限制外环 (Software OPV) --- */
#define OPV_TARGET_BAR     8.8f   
#define P_PID_KP           60.0f  
#define P_PID_KI           4.0f   

/* --- Layer 1: 转速内环 PI 参数 --- */
#define SPEED_KP           0.0040f 
#define SPEED_KI           0.0008f 
#define SPEED_INT_LIMIT    1.70f    

/* --- 安全保护参数 --- */
#define HEAT_SAFE_VOLT     1.80f   
#define HEAT_MAX_BUCKET    8000.0f 
#define MAX_SAFE_PRESSURE  9.4f    
#define HP_PROTECT_BAR     9.0f    
#define HP_PROTECT_MS      2000   
#define PRESS_BUF_SIZE     10

/* --- 保护投退编译期默认值 (1=开启) --- */
#define PROTECT_DEFAULT_HEAT  0   
#define PROTECT_DEFAULT_OVP   0  
#define PROTECT_DEFAULT_HP    0   

/* --- 压力传感器标定（与 02_hardware_docs 一致）--- */
#ifndef SENSOR_MIN_V
#define SENSOR_MIN_V       0.33f   
#endif
#ifndef SENSOR_MAX_V
#define SENSOR_MAX_V       2.97f   
#endif
#ifndef SENSOR_MAX_BAR
#define SENSOR_MAX_BAR     16.0f
#endif

/* 常用颜色宏定义 */
#define WHITE              0xFFFF
#define BLACK              0x0000
#define BLUE               0x001F
#define GREEN              0x07E0
#define RED                0xF800
#define GRAY               0x8430

/* ================= 2. 数据结构 ================= */
typedef enum { EXIT_TIME_ONLY = 0, EXIT_PRESS_GREATER } ExitType_t;
typedef enum { TRIP_NONE = 0, TRIP_HEAT_BUCKET, TRIP_OVER_PRESS, TRIP_HP_TIMEOUT, TRIP_HICCUP } TripReason_t;
typedef enum { UI_STATE_STANDBY = 0, UI_STATE_BREWING, UI_STATE_EDIT_MODE } UiState_t;

typedef struct {
    float startFlow; float endFlow; u32 durationMs;      
    ExitType_t exitType; float exitThreshold; char name[10];        
} Step_t;

typedef struct { float Pressure; float TargetRPM; } CalibrationPoint_t;

/* ================= 3. 全局变量 ================= */
#define MAX_PROFILES 3

Step_t g_Recipe[5];             
volatile u8 g_CurrentStep = 0;
volatile u8 g_TotalSteps = 0;

Step_t g_RecipeDatabase[MAX_PROFILES][5];
u8     g_DatabaseTotalSteps[MAX_PROFILES];
char   g_DatabaseProfileNames[MAX_PROFILES][20];

volatile UiState_t g_UiState = UI_STATE_STANDBY;
volatile int8_t    g_EditCursorIdx = -1; 

volatile u32 g_SystemTimeMs = 0;        
volatile u32 g_StepTimer = 0;
volatile u32 g_TotalBrewTimeMs = 0;   
volatile u32 g_HighPressTimer = 0;

volatile u8  g_IsBrewing = 0;         
u8           g_CurrentProfileIdx = 0; 
char         g_ProfileName[20];       

volatile u8  g_SafetyTripped = 0;     
volatile TripReason_t g_TripReason = TRIP_NONE; 
volatile u8  g_ClearProgressFlag = 0;   

volatile float g_HeatBucket = 0.0f;
char           g_CustomMemo[32] = "Ready."; 

/* 保护投退运行时开关（串口可改，跨萃取保持）*/
volatile u8  g_ProtectHeat = PROTECT_DEFAULT_HEAT;
volatile u8  g_ProtectOVP  = PROTECT_DEFAULT_OVP;
volatile u8  g_ProtectHP   = PROTECT_DEFAULT_HP;

/* 控制核心变量 */
volatile float g_CurrentPress = 0.0f, g_TargetFlow = 0.0f;
volatile float g_CurrentRPM = 0.0f, g_OutputVolt = 0.0f;  
volatile float g_FlowModelRPM_Ramped = 0.0f; 
volatile float g_PressureLimitRPM = 0.0f, g_FinalTargetRPM = 0.0f;      

/* 电压 Slew 实际输出（喂 DAC）*/
volatile float g_VoltActual = 0.0f;

/* ★ V47: 测速失效保护状态 ★ */
volatile u16 g_TachFaultTimer = 0;      /* 测速失效持续计时(tick) */
volatile u16 g_ForceTachTicks = 0;      /* f 命令强制注入剩余 tick（测试用）*/

/* PID 积分状态 */
float g_SpeedIntegral = 0.0f;
float g_PressIntegral = 0.0f;

/* 测速与滤波 */
volatile u16 g_Capture_Val = 0; 
volatile u16 g_LastRawCap = 0;
volatile u32 g_CapIrqCnt = 0;
volatile u8  g_Capture_Flag = 0;
float g_InstantRPM = 0.0f;
float g_PressBuffer[PRESS_BUF_SIZE];
u8    g_PressIdx = 0;

/* ================= 4. 函数声明 ================= */
void Hardware_Init(void);
void Init_Control_State(void);
float Read_Pressure(void);
void Set_DAC_Safe(float volts);
void Apply_Volt_Slew(void);
void Sequencer_Update(void);
void Parse_Serial_Command(void);

void Init_Recipe_Database(void);             
void Load_Profile_From_Database(u8 index);   
void Save_Active_Recipe_To_Database(void);   

void Draw_UI_Static(void);      
void Update_LCD_Status(void);   
void Draw_Recipe_Info(void);    
void Draw_Progress_Bars(void);  

float Lookup_RPM_From_Table(const CalibrationPoint_t *table, int count, float pressure);
void Soft_Protection_Check(void);
void Execute_Control_Core_20ms(void); 

/* ================= 5. 双模型标定数据 ================= */
#define CNT_2_0  9
const CalibrationPoint_t TABLE_2_0[9] = {
    {0.0f, 1000.0f}, {3.0f, 1300.0f}, {4.0f, 1530.0f}, 
    {5.0f, 1665.0f}, {6.0f, 1800.0f}, {7.0f, 1940.0f}, 
    {8.0f, 2100.0f}, {8.5f, 2160.0f}, {8.8f, 2180.0f}
};
#define CNT_2_5  12
const CalibrationPoint_t TABLE_2_5[12] = {
    {0.0f, 1200.0f}, {3.0f, 1450.0f}, {4.3f, 1620.0f}, {4.8f, 1680.0f}, 
    {5.85f, 1846.0f}, {6.67f, 2010.0f}, {7.3f, 2055.0f}, {7.5f, 2075.0f}, 
    {7.8f, 2100.0f},  {8.0f, 2120.0f}, {8.5f, 2210.0f}, {9.0f, 2230.0f}
};

/* ================= 6. 主函数 (前台异步非阻塞调度) ================= */
int main(void)
{
    u32 last_csv_time = 0;
    u32 last_lcd_time = 0;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    delay_init();
    uart_init(115200);
#if defined(__GNUC__)
    setvbuf(stdout, NULL, _IONBF, 0);
#endif
    LCD_Init();
    Hardware_Init(); 
    
    Init_Recipe_Database();             
    g_CurrentProfileIdx = 0;
    Load_Profile_From_Database(g_CurrentProfileIdx); 
    
    Init_Control_State();
    Draw_UI_Static();
    Draw_Recipe_Info(); 

    printf("[VER_V47_TACH_FAULT_PROTECT] Ready. DAC_CR=0x%08lX\n", (unsigned long)DAC->CR);

    while(1)
    {
        Parse_Serial_Command();

        /* --- 按键 3：编辑/确认/移动光标 (PE2) --- */
        if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_2) == 0 && g_IsBrewing == 0) {
            delay_ms(20);
            if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_2) == 0) {
                if (g_UiState == UI_STATE_STANDBY) {
                    g_UiState = UI_STATE_EDIT_MODE;
                    g_EditCursorIdx = 0;
                    Draw_Recipe_Info();
                } else if (g_UiState == UI_STATE_EDIT_MODE) {
                    g_EditCursorIdx++;
                    if (g_EditCursorIdx >= g_TotalSteps) {
                        Save_Active_Recipe_To_Database();
                        g_UiState = UI_STATE_STANDBY;
                        g_EditCursorIdx = -1;
                    }
                    Draw_Recipe_Info(); 
                }
                while(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_2) == 0);
            }
        }

        /* --- 按键 1：启动/停止 或 时间 -500ms (PE3) --- */
        if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_3) == 0) { 
            delay_ms(20);
            if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_3) == 0) {
                if (g_UiState == UI_STATE_STANDBY) {
                    Init_Control_State(); 
                    g_IsBrewing = 1;      
                    g_UiState = UI_STATE_BREWING;
                } else if (g_UiState == UI_STATE_BREWING) {
                    g_IsBrewing = 0;      
                    Set_DAC_Safe(0);
                    g_VoltActual = 0.0f;
                    g_ForceTachTicks = 0;
                    g_ClearProgressFlag = 1; 
                    g_UiState = UI_STATE_STANDBY;
                } else if (g_UiState == UI_STATE_EDIT_MODE) {
                    if (g_Recipe[g_EditCursorIdx].durationMs >= 500) {
                        g_Recipe[g_EditCursorIdx].durationMs -= 500;
                    } else {
                        g_Recipe[g_EditCursorIdx].durationMs = 0;
                    }
                    Draw_Recipe_Info(); 
                }
                while(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_3) == 0);
            }
        }

        /* --- 按键 2：切换配方 或 时间 +500ms (PE4) --- */
        if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_4) == 0) { 
            delay_ms(20);
            if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_4) == 0) {
                if (g_UiState == UI_STATE_STANDBY && g_IsBrewing == 0) {
                    g_CurrentProfileIdx = (g_CurrentProfileIdx + 1) % MAX_PROFILES;
                    Load_Profile_From_Database(g_CurrentProfileIdx);
                    Draw_Recipe_Info(); 
                } else if (g_UiState == UI_STATE_EDIT_MODE) {
                    if (g_Recipe[g_EditCursorIdx].durationMs <= 59500) {
                        g_Recipe[g_EditCursorIdx].durationMs += 500;
                    } else {
                        g_Recipe[g_EditCursorIdx].durationMs = 60000;
                    }
                    Draw_Recipe_Info(); 
                }
                while(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_4) == 0);
            }
        }

        /* 异步清屏处理 */
        if (g_ClearProgressFlag) {
            g_ClearProgressFlag = 0;
            LCD_Fill(39, 199, 441, 420, WHITE);
        }

        /* 50ms 异步打印遥测数据帧 (20Hz) */
        if (g_SystemTimeMs - last_csv_time >= 50) {
            char tx_buf[128];
            int len;
            int idx;
            u8 xor_sum = 0;

            last_csv_time = g_SystemTimeMs;
            len = sprintf(tx_buf, "D,%lu,%.2f,%.2f,%.0f,%.0f,%.2f,%d,%d,%d",
                          (unsigned long)g_TotalBrewTimeMs,
                          g_CurrentPress,
                          g_TargetFlow,
                          g_CurrentRPM,
                          g_FinalTargetRPM,
                          g_OutputVolt,
                          (int)g_IsBrewing,
                          (int)g_CurrentStep,
                          (int)g_TripReason);
            for (idx = 0; idx < len; idx++) {
                xor_sum ^= (u8)tx_buf[idx];
            }
            printf("%s*%02X\n", tx_buf, (unsigned int)xor_sum);
        }

        /* 100ms 异步刷新 LCD (10Hz) */
        if (g_SystemTimeMs - last_lcd_time >= 100) {
            last_lcd_time = g_SystemTimeMs;
            if(g_IsBrewing) Draw_Progress_Bars(); 
            Update_LCD_Status(); 
        }
    }
}

/* ================= 7. ★ 统一的 20ms 硬实时控制核心 ★ ================= */
void Execute_Control_Core_20ms(void) {
    float press_sum = 0.0f;
    float rpm_2_0, rpm_2_5, slope, raw_target_rpm, diff;
    float p_error, press_limit_output;
    float target, err, active_err, press_comp_volt, base_volt, pid_out;
    int i;

    /* --- 1. 转速自然测算 --- */
    if(g_Capture_Flag) {
        if(g_Capture_Val > 0) g_InstantRPM = (1000000.0f / (float)g_Capture_Val) * 30.0f;
        g_Capture_Flag = 0;
    } else { 
        g_InstantRPM *= 0.80f; 
    }
    if(g_InstantRPM > 5000.0f) g_InstantRPM = g_CurrentRPM;
    g_CurrentRPM = g_CurrentRPM * 0.7f + g_InstantRPM * 0.3f;

    /* ★ V47: f 命令强制注入测速失效（测试用，模拟 FG 丢失）★ */
    if(g_ForceTachTicks > 0) {
        g_ForceTachTicks--;
        g_InstantRPM = 0.0f;
        g_CurrentRPM = 0.0f;
    }

    /* --- 2. 压力采集与滑动平均 --- */
    g_PressBuffer[g_PressIdx++] = Read_Pressure();
    if(g_PressIdx >= PRESS_BUF_SIZE) g_PressIdx = 0;
    for(i=0; i<PRESS_BUF_SIZE; i++) press_sum += g_PressBuffer[i];
    g_CurrentPress = press_sum / (float)PRESS_BUF_SIZE;

    /* --- 3. 运行控制逻辑 --- */
    if(g_IsBrewing) {
        Soft_Protection_Check();

        if(g_SafetyTripped) {
            g_OutputVolt = DAC_MIN_VOLT; 
            g_VoltActual = DAC_MIN_VOLT;
            g_FinalTargetRPM = 0; 
            Set_DAC_Safe(g_OutputVolt);
            return;
        }

        /* ★ V47: 测速失效持续超时判定
           RPM<200 且 压力>3Bar（泵实际在转/堵死但测不到转速）持续 10s
           → 判定堵死/驱动板锁存 → 安全停机 */
        if(g_CurrentRPM < TACH_FAULT_RPM_LOW && g_CurrentPress > TACH_FAULT_PRESS_BAR) {
            g_TachFaultTimer++;
            if(g_TachFaultTimer >= TACH_FAULT_TIMEOUT_TICKS) {
                g_SafetyTripped = 1;
                g_TripReason = TRIP_HICCUP;
                g_OutputVolt = DAC_MIN_VOLT;
                g_VoltActual = DAC_MIN_VOLT;
                Set_DAC_Safe(g_OutputVolt);
                return;
            }
        } else {
            g_TachFaultTimer = 0;
        }

        /* 3.1 步骤推进与目标流量解算 */
        Sequencer_Update();

        /* 3.2 流量前馈查表 */
        rpm_2_0 = Lookup_RPM_From_Table(TABLE_2_0, CNT_2_0, g_CurrentPress);
        rpm_2_5 = Lookup_RPM_From_Table(TABLE_2_5, CNT_2_5, g_CurrentPress);
        slope = (rpm_2_5 - rpm_2_0) * 2.0f;
        raw_target_rpm = rpm_2_0 + (g_TargetFlow - 2.0f) * slope;

        /* 3.3 Slew Rate 平滑爬升 */
        diff = raw_target_rpm - g_FlowModelRPM_Ramped;
        if(diff > SLEW_RATE_20MS)       g_FlowModelRPM_Ramped += SLEW_RATE_20MS;  
        else if(diff < -SLEW_RATE_20MS) g_FlowModelRPM_Ramped -= SLEW_RATE_20MS;
        else                            g_FlowModelRPM_Ramped = raw_target_rpm;

        if(g_FlowModelRPM_Ramped > MAX_SAFE_RPM) g_FlowModelRPM_Ramped = MAX_SAFE_RPM;
        if(g_FlowModelRPM_Ramped < 0.0f)         g_FlowModelRPM_Ramped = 0.0f;

        /* 3.4 压力限幅 PI 计算 */
        p_error = OPV_TARGET_BAR - g_CurrentPress;
        press_limit_output = (p_error * P_PID_KP) + g_PressIntegral;
        if(press_limit_output > MAX_SAFE_RPM) press_limit_output = MAX_SAFE_RPM;
        if(press_limit_output < 0.0f)         press_limit_output = 0.0f;

        /* 3.5 双向无扰仲裁 (Min-Max) */
        if (g_FlowModelRPM_Ramped < press_limit_output) {
            g_FinalTargetRPM = g_FlowModelRPM_Ramped;
            g_PressIntegral = g_FlowModelRPM_Ramped - (p_error * P_PID_KP);
            if(g_PressIntegral > MAX_SAFE_RPM) g_PressIntegral = MAX_SAFE_RPM;
            if(g_PressIntegral < 0.0f)         g_PressIntegral = 0.0f;
        } else {
            g_FinalTargetRPM = press_limit_output;
            g_PressIntegral += p_error * P_PID_KI;
            if(g_PressIntegral > MAX_SAFE_RPM) g_PressIntegral = MAX_SAFE_RPM;
            if(g_PressIntegral < 0.0f)         g_PressIntegral = 0.0f;
            g_FlowModelRPM_Ramped = press_limit_output;
        }

        /* 3.6 ★ V47: 速度环 —— 测速失效保护（低速按压力分流）★
           压力 >3Bar 且 RPM<500：泵实际在转/堵死但测速丢失 → 开环(active_err=0,
           积分清零冻结)，只给前馈电压，不推高电压 → 打破正反馈 → FG 恢复后自愈。
           压力 <=3Bar：真启动/脱困 → 保留软限幅 ±150 脱困能力。 */
        target = g_FinalTargetRPM;
        if (target > 0.0f && target < PUMP_MIN_RPM) target = PUMP_MIN_RPM;

        err = target - g_CurrentRPM;
        press_comp_volt = g_CurrentPress * VOLT_PER_BAR;
        
        if (target >= PUMP_MIN_RPM) {
            base_volt = PUMP_START_VOLT + press_comp_volt + 
                        (target - PUMP_MIN_RPM) * 
                        ((DAC_MAX_VOLT - PUMP_START_VOLT - press_comp_volt) / (MAX_SAFE_RPM - PUMP_MIN_RPM));
        } else {
            base_volt = 0.0f;
        }

        if (g_CurrentRPM < 500.0f) {
            if (g_CurrentPress > TACH_FAULT_PRESS_BAR) {
                /* 测速失效/堵转：开环前馈，积分清零冻结 */
                g_SpeedIntegral = 0.0f;
                active_err = 0.0f;
            } else {
                /* 真启动/脱困：保留软限幅 */
                active_err = err;
                if(active_err > 150.0f)  active_err = 150.0f;
                if(active_err < -150.0f) active_err = -150.0f;
                if(g_OutputVolt < DAC_MAX_VOLT && g_OutputVolt > DAC_MIN_VOLT) {
                    g_SpeedIntegral += active_err * SPEED_KI;
                }
            }
        } else {
            active_err = err;
            if(g_OutputVolt < DAC_MAX_VOLT && g_OutputVolt > DAC_MIN_VOLT) {
                g_SpeedIntegral += active_err * SPEED_KI;
            }
        }
        if(g_SpeedIntegral > SPEED_INT_LIMIT)  g_SpeedIntegral = SPEED_INT_LIMIT;
        if(g_SpeedIntegral < -SPEED_INT_LIMIT) g_SpeedIntegral = -SPEED_INT_LIMIT;

        pid_out = (active_err * SPEED_KP) + g_SpeedIntegral;
        g_OutputVolt = base_volt + pid_out;

        /* 电压 Slew 限幅后输出（防阶跃）*/
        Apply_Volt_Slew();

    } else {
        g_FlowModelRPM_Ramped = 0.0f; 
        g_FinalTargetRPM = 0.0f; 
        g_OutputVolt = 0.0f; 
        g_VoltActual = 0.0f;
        g_TachFaultTimer = 0;
        g_ForceTachTicks = 0;
        Set_DAC_Safe(0);
    }
}

/* 输出电压爬升率限制（治本防阶跃）：每 20ms 最多 ±0.15V（7.5V/s）*/
void Apply_Volt_Slew(void) {
    if(g_VoltActual < g_OutputVolt) {
        g_VoltActual += VOLT_SLEW_RATE_20MS;
        if(g_VoltActual > g_OutputVolt) g_VoltActual = g_OutputVolt;
    } else if(g_VoltActual > g_OutputVolt) {
        g_VoltActual -= VOLT_SLEW_RATE_20MS;
        if(g_VoltActual < g_OutputVolt) g_VoltActual = g_OutputVolt;
    }
    Set_DAC_Safe(g_VoltActual);
}

/* ★ TIM4 中断服务：每 1ms 累加系统时钟，每 20ms 触发一次控制核心 ★ */
void TIM4_IRQHandler(void) {
    static u8 tick_20ms = 0;
    
    if(TIM_GetITStatus(TIM4, TIM_IT_Update) != RESET) {
        g_SystemTimeMs++;

        if(g_IsBrewing) {
            g_StepTimer++;           
            g_TotalBrewTimeMs++;     
            
            if(g_CurrentPress >= HP_PROTECT_BAR) g_HighPressTimer++;
            else g_HighPressTimer = 0;
        }

        tick_20ms++;
        if (tick_20ms >= 20) {
            tick_20ms = 0;
            Execute_Control_Core_20ms(); 
        }

        TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
    }
}

/* ================= 8. 配方数据库与底层驱动 ================= */

void Init_Control_State(void) {
    g_SafetyTripped = 0; 
    g_TripReason = TRIP_NONE; 
    g_CurrentStep = 0; 
    g_StepTimer = 0;        
    g_TotalBrewTimeMs = 0;  
    g_HighPressTimer = 0;   
    g_HeatBucket = 0; 
    g_TachFaultTimer = 0;
    g_ForceTachTicks = 0;
    g_VoltActual = 0.0f;
    g_FlowModelRPM_Ramped = PUMP_MIN_RPM; 
    g_SpeedIntegral = 0.0f; 
    g_PressIntegral = 0.0f; 
    g_OutputVolt = 0.0f;
    Set_DAC_Safe(0);
}

void Init_Recipe_Database(void) {
    /* 预设 01: Slayer */
    g_DatabaseTotalSteps[0] = 4;
    strcpy(g_DatabaseProfileNames[0], "01: SLAYER (LIGHT)");
    g_RecipeDatabase[0][0].startFlow = 4.0f; g_RecipeDatabase[0][0].endFlow = 3.0f; g_RecipeDatabase[0][0].durationMs = 4000;
    g_RecipeDatabase[0][0].exitType = EXIT_PRESS_GREATER; g_RecipeDatabase[0][0].exitThreshold = 3.0f; strcpy(g_RecipeDatabase[0][0].name, "FILL");
    g_RecipeDatabase[0][1].startFlow = 1.0f; g_RecipeDatabase[0][1].endFlow = 1.0f; g_RecipeDatabase[0][1].durationMs = 8000;
    g_RecipeDatabase[0][1].exitType = EXIT_TIME_ONLY; strcpy(g_RecipeDatabase[0][1].name, "BLOOM");
    g_RecipeDatabase[0][2].startFlow = 1.0f; g_RecipeDatabase[0][2].endFlow = 2.5f; g_RecipeDatabase[0][2].durationMs = 3000;
    g_RecipeDatabase[0][2].exitType = EXIT_TIME_ONLY; strcpy(g_RecipeDatabase[0][2].name, "RAMP");
    g_RecipeDatabase[0][3].startFlow = 2.5f; g_RecipeDatabase[0][3].endFlow = 2.0f; g_RecipeDatabase[0][3].durationMs = 25000;
    g_RecipeDatabase[0][3].exitType = EXIT_TIME_ONLY; strcpy(g_RecipeDatabase[0][3].name, "BREW");

    /* 预设 02: Traditional */
    g_DatabaseTotalSteps[1] = 3;
    strcpy(g_DatabaseProfileNames[1], "02: TRADITIONAL");
    g_RecipeDatabase[1][0].startFlow = 2.0f; g_RecipeDatabase[1][0].endFlow = 2.0f; g_RecipeDatabase[1][0].durationMs = 5000;
    g_RecipeDatabase[1][0].exitType = EXIT_PRESS_GREATER; g_RecipeDatabase[1][0].exitThreshold = 4.0f; strcpy(g_RecipeDatabase[1][0].name, "PREWET");
    g_RecipeDatabase[1][1].startFlow = 2.5f; g_RecipeDatabase[1][1].endFlow = 2.5f; g_RecipeDatabase[1][1].durationMs = 18000;
    g_RecipeDatabase[1][1].exitType = EXIT_TIME_ONLY; strcpy(g_RecipeDatabase[1][1].name, "BREW");
    g_RecipeDatabase[1][2].startFlow = 2.5f; g_RecipeDatabase[1][2].endFlow = 1.0f; g_RecipeDatabase[1][2].durationMs = 6000;
    g_RecipeDatabase[1][2].exitType = EXIT_TIME_ONLY; strcpy(g_RecipeDatabase[1][2].name, "DECLINE");

    /* 预设 03: Turbo */
    g_DatabaseTotalSteps[2] = 2;
    strcpy(g_DatabaseProfileNames[2], "03: TURBO SHOT");
    g_RecipeDatabase[2][0].startFlow = 3.5f; g_RecipeDatabase[2][0].endFlow = 3.5f; g_RecipeDatabase[2][0].durationMs = 4000;
    g_RecipeDatabase[2][0].exitType = EXIT_PRESS_GREATER; g_RecipeDatabase[2][0].exitThreshold = 6.0f; strcpy(g_RecipeDatabase[2][0].name, "FILL");
    g_RecipeDatabase[2][1].startFlow = 3.5f; g_RecipeDatabase[2][1].endFlow = 3.5f; g_RecipeDatabase[2][1].durationMs = 15000;
    g_RecipeDatabase[2][1].exitType = EXIT_TIME_ONLY; strcpy(g_RecipeDatabase[2][1].name, "FAST_EXT");
}

void Load_Profile_From_Database(u8 index) {
    int i;
    g_TotalSteps = g_DatabaseTotalSteps[index];
    strcpy(g_ProfileName, g_DatabaseProfileNames[index]);
    for(i = 0; i < g_TotalSteps; i++) {
        g_Recipe[i] = g_RecipeDatabase[index][i];
    }
}

void Save_Active_Recipe_To_Database(void) {
    int i;
    for(i = 0; i < g_TotalSteps; i++) {
        g_RecipeDatabase[g_CurrentProfileIdx][i] = g_Recipe[i];
    }
}

void Sequencer_Update(void) {
    Step_t *s = &g_Recipe[g_CurrentStep]; 
    float progress;

    if(s->durationMs == 0 || g_StepTimer >= s->durationMs || 
      (s->exitType == EXIT_PRESS_GREATER && g_CurrentPress >= s->exitThreshold)) {
        g_CurrentStep++; 
        g_StepTimer = 0;
        if(g_CurrentStep >= g_TotalSteps) { 
            g_IsBrewing = 0; 
            g_UiState = UI_STATE_STANDBY;
            g_ClearProgressFlag = 1; 
            return; 
        }
        s = &g_Recipe[g_CurrentStep];
    }

    progress = (s->durationMs == 0) ? 1.0f : ((float)g_StepTimer / (float)s->durationMs);
    if(progress > 1.0f) progress = 1.0f;
    g_TargetFlow = s->startFlow + (s->endFlow - s->startFlow) * progress;
}

/* ★ V46 继承：热桶计分源 = DAC 实际输出（≤2.15V），消除假过热 ★ */
void Soft_Protection_Check(void) {
    float dac_v;
    dac_v = g_OutputVolt;
    if(dac_v > DAC_MAX_VOLT) dac_v = DAC_MAX_VOLT;
    if(dac_v > HEAT_SAFE_VOLT) g_HeatBucket += (dac_v - HEAT_SAFE_VOLT) * LOOP_TIME_MS;
    else g_HeatBucket -= 0.05f * LOOP_TIME_MS;
    if(g_HeatBucket < 0) g_HeatBucket = 0;
    
    if(g_ProtectHeat && g_HeatBucket > HEAT_MAX_BUCKET) { 
        g_SafetyTripped = 1; 
        g_TripReason = TRIP_HEAT_BUCKET; 
    } 
    else if(g_ProtectOVP && g_CurrentPress >= MAX_SAFE_PRESSURE) { 
        g_SafetyTripped = 1; 
        g_TripReason = TRIP_OVER_PRESS; 
    }
    
    if(g_ProtectHP && g_HighPressTimer >= HP_PROTECT_MS) { 
        g_SafetyTripped = 1; 
        g_TripReason = TRIP_HP_TIMEOUT; 
    }
}

/* ★ 串口命令（V46 全部 + V47 f 测试注入）★
   m/M xxx   : 备忘录
   p1/p0     : 热保护 开/关
   o1/o0     : 过压保护 开/关
   h1/h0     : HP超时保护 开/关
   fN        : 强制注入测速失效 N 秒（f3=3s, f5=5s, f0=恢复）—— 盲碗验证用
   s/S       : 打印实时状态
   其他字符  : 停机 */
void Parse_Serial_Command(void) {
    char cmd;
    u16 secs;
    if(USART_RX_STA & 0x8000) {
        u16 len = USART_RX_STA & 0x3FFF; 
        char *ptr = (char*)USART_RX_BUF; 
        USART_RX_BUF[len] = '\0'; 
        cmd = ptr[0];
        if (cmd == 'm' || cmd == 'M') {
            strncpy(g_CustomMemo, ptr + 1, 31); 
            g_CustomMemo[31] = '\0'; 
        } else if (cmd == 'p' || cmd == 'P') {
            if(ptr[1] == '1') { g_ProtectHeat = 1; printf("HEAT PROT ON\n"); }
            else if(ptr[1] == '0') { g_ProtectHeat = 0; printf("HEAT PROT OFF (risky!)\n"); }
        } else if (cmd == 'o' || cmd == 'O') {
            if(ptr[1] == '1') { g_ProtectOVP = 1; printf("OVP PROT ON\n"); }
            else if(ptr[1] == '0') { g_ProtectOVP = 0; printf("OVP PROT OFF (risky!)\n"); }
        } else if (cmd == 'h' || cmd == 'H') {
            if(ptr[1] == '1') { g_ProtectHP = 1; printf("HP PROT ON\n"); }
            else if(ptr[1] == '0') { g_ProtectHP = 0; printf("HP PROT OFF (risky!)\n"); }
        } else if (cmd == 'f' || cmd == 'F') {
            secs = 0;
            if(ptr[1] >= '0' && ptr[1] <= '9') { secs = (u16)(ptr[1] - '0'); }
            if(ptr[2] >= '0' && ptr[2] <= '9') { secs = (u16)(secs * 10 + (ptr[2] - '0')); }
            g_ForceTachTicks = (u16)(secs * 50u);   /* 20ms/tick */
            printf("TACH FAULT INJECT %us\n", secs);
        } else if (cmd == 's' || cmd == 'S') {
            printf("ST:VER=V47 P=%.1fBar HB=%.0f/%d HEAT=%d OVP=%d HP=%d TACHF=%u INJ=%u TRIP=%d BREW=%d DAC_CR=0x%08lX CAP=%u CNT=%lu\n",
                   g_CurrentPress, g_HeatBucket, (int)HEAT_MAX_BUCKET,
                   g_ProtectHeat, g_ProtectOVP, g_ProtectHP,
                   g_TachFaultTimer, g_ForceTachTicks, g_TripReason, g_IsBrewing,
                   (unsigned long)DAC->CR, (unsigned int)g_LastRawCap, (unsigned long)g_CapIrqCnt);
        } else {
            g_IsBrewing = 0; 
            Set_DAC_Safe(0); 
            g_VoltActual = 0.0f;
            g_ForceTachTicks = 0;
            g_ClearProgressFlag = 1;
            g_UiState = UI_STATE_STANDBY;
        }
        USART_RX_STA = 0; 
    }
}

float Lookup_RPM_From_Table(const CalibrationPoint_t *table, int count, float p) {
    int i; float rp, rn, dp;
    if(p <= table[0].Pressure) return table[0].TargetRPM;
    if(p >= table[count-1].Pressure) return table[count-1].TargetRPM;
    for(i=0; i<count-1; i++) {
        if(p >= table[i].Pressure && p < table[i+1].Pressure) {
            rp = table[i+1].Pressure - table[i].Pressure; 
            rn = table[i+1].TargetRPM - table[i].TargetRPM;
            dp = p - table[i].Pressure; 
            return table[i].TargetRPM + (rn * dp / rp);
        }
    } return 1000.0f;
}

void Set_DAC_Safe(float v) {
    u16 val;
    if(v > DAC_MAX_VOLT) v = DAC_MAX_VOLT;
    if(v < 0.0f) v = 0.0f;
    else if(g_IsBrewing && v < DAC_MIN_VOLT) v = DAC_MIN_VOLT;
    
    val = (u16)(v * 4095.0f / 3.3f); 
    DAC_SetChannel1Data(DAC_Align_12b_R, val);
}

float Read_Pressure(void) {
    float v; 
    ADC_RegularChannelConfig(ADC1, ADC_Channel_1, 1, ADC_SampleTime_239Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE); 
    while(!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));
    v = (float)ADC_GetConversionValue(ADC1) * (3.3f / 4096.0f);
    if(v < SENSOR_MIN_V) v = SENSOR_MIN_V;
    return (v - SENSOR_MIN_V) * SENSOR_MAX_BAR / (SENSOR_MAX_V - SENSOR_MIN_V);
}

/* ================= 9. 大屏 UI 渲染函数族 (800x480) ================= */

void Draw_UI_Static(void) {
    LCD_Clear(WHITE); POINT_COLOR = BLACK;
    LCD_ShowString(20, 20, 440, 24, 24, (u8*)"V47_GCC_TACH_PROT");
    LCD_DrawLine(0, 60, 480, 60);       
    LCD_DrawLine(0, 430, 480, 430);     
    LCD_DrawLine(0, 680, 480, 680);     
    POINT_COLOR = RED;
    LCD_ShowString(20, 700, 440, 24, 24, "SERIAL MEMO:");
}

void Draw_Recipe_Info(void) {
    int i; char buf[40];
    LCD_Fill(0, 450, 480, 670, WHITE);
    
    if (g_UiState == UI_STATE_EDIT_MODE) {
        POINT_COLOR = RED;
        sprintf(buf, "[EDIT] %s", g_ProfileName);
    } else {
        POINT_COLOR = BLUE;
        sprintf(buf, "%s", g_ProfileName);
    }
    LCD_ShowString(20, 450, 440, 24, 24, (u8*)buf);
    
    for(i = 0; i < g_TotalSteps; i++) {
        if (g_UiState == UI_STATE_EDIT_MODE && i == g_EditCursorIdx) {
            POINT_COLOR = RED; 
            if(g_Recipe[i].exitType == EXIT_PRESS_GREATER) {
                sprintf(buf, "> [%d] %-8s: %4.1fml > %3.1fB", i+1, g_Recipe[i].name, g_Recipe[i].startFlow, g_Recipe[i].exitThreshold);
            } else {
                sprintf(buf, "> [%d] %-8s: %4.1fml | %4.1fs", i+1, g_Recipe[i].name, g_Recipe[i].startFlow, (float)g_Recipe[i].durationMs/1000.0f);
            }
        } else {
            POINT_COLOR = BLACK; 
            if(g_Recipe[i].exitType == EXIT_PRESS_GREATER) {
                sprintf(buf, "  [%d] %-8s: %4.1fml > %3.1fB", i+1, g_Recipe[i].name, g_Recipe[i].startFlow, g_Recipe[i].exitThreshold);
            } else {
                sprintf(buf, "  [%d] %-8s: %4.1fml | %4.1fs", i+1, g_Recipe[i].name, g_Recipe[i].startFlow, (float)g_Recipe[i].durationMs/1000.0f);
            }
        }
        LCD_ShowString(20, 500 + i * 40, 440, 24, 24, (u8*)buf);
    }
}

void Draw_Progress_Bars(void) {
    u16 step_w, total_w;
    float step_prog = 0.0f, total_prog = 0.0f;
    u32 total_duration = 0, elapsed_duration = 0;
    int i;
    
    if(!g_IsBrewing) return;
    
    if (g_Recipe[g_CurrentStep].durationMs > 0) {
        step_prog = (float)g_StepTimer / (float)g_Recipe[g_CurrentStep].durationMs;
    } else {
        step_prog = 1.0f;
    }
    if(step_prog > 1.0f) step_prog = 1.0f;
    step_w = (u16)(step_prog * 400.0f); 
    
    for(i=0; i<g_TotalSteps; i++) total_duration += g_Recipe[i].durationMs;
    for(i=0; i<g_CurrentStep; i++) elapsed_duration += g_Recipe[i].durationMs;
    elapsed_duration += g_StepTimer;
    
    if (total_duration > 0) {
        total_prog = (float)elapsed_duration / (float)total_duration;
    } else {
        total_prog = 1.0f;
    }
    if(total_prog > 1.0f) total_prog = 1.0f;
    total_w = (u16)(total_prog * 400.0f);
    
    LCD_Fill(40, 200, 40 + step_w, 240, GREEN);
    if(step_w < 400) LCD_Fill(40 + step_w, 200, 440, 240, GRAY); 
    LCD_DrawRectangle(39, 199, 441, 241);
    
    LCD_Fill(40, 280, 40 + total_w, 320, BLUE);
    if(total_w < 400) LCD_Fill(40 + total_w, 280, 440, 320, GRAY);
    LCD_DrawRectangle(39, 279, 441, 321);
}

void Update_LCD_Status(void) {
    char buf[40]; char memo_buf[40];
    
    if (g_SafetyTripped) {
        if (g_TripReason == TRIP_HEAT_BUCKET)      strcpy(buf, "ERR: HEAT BUCKET      ");
        else if (g_TripReason == TRIP_OVER_PRESS)  strcpy(buf, "ERR: OVER PRESS!      ");
        else if (g_TripReason == TRIP_HP_TIMEOUT)  strcpy(buf, "ERR: HP TIMEOUT!      ");
        else if (g_TripReason == TRIP_HICCUP)      strcpy(buf, "ERR: TACH FAULT!      ");
        else                                       strcpy(buf, "ERR: UNKNOWN SYS      ");
        POINT_COLOR = RED; 
    } else if (g_IsBrewing) {
        sprintf(buf, "STATE: %-14s", g_Recipe[g_CurrentStep].name);
        POINT_COLOR = BLUE; 
    } else if (g_UiState == UI_STATE_EDIT_MODE) {
        strcpy(buf, "STATE: EDIT MODE      ");
        POINT_COLOR = RED; 
    } else {
        strcpy(buf, "STATE: STANDBY        ");
        POINT_COLOR = BLACK; 
    }
    LCD_ShowString(20, 80, 440, 24, 24, (u8*)buf);
    
    POINT_COLOR = BLACK;
    sprintf(buf, "P:%5.1f Bar   F:%4.1f ml/s", g_CurrentPress, g_TargetFlow);
    LCD_ShowString(20, 140, 440, 24, 24, (u8*)buf);
    
    POINT_COLOR = RED; 
    if (g_IsBrewing) {
        sprintf(buf, "TIME: %4.1f s   ", (float)g_TotalBrewTimeMs / 1000.0f);
    } else {
        strcpy(buf, "TIME:  0.0 s   "); 
    }
    LCD_ShowString(140, 360, 200, 24, 24, (u8*)buf); 
    
    POINT_COLOR = BLACK;
    sprintf(memo_buf, "%-35s", g_CustomMemo);
    LCD_ShowString(20, 740, 440, 24, 24, (u8*)memo_buf);
}

/* ================= 10. 硬件初始化 ================= */
void Hardware_Init(void) {
    GPIO_InitTypeDef G; ADC_InitTypeDef A; DAC_InitTypeDef D; TIM_TimeBaseInitTypeDef T; TIM_ICInitTypeDef I; 
    TIM_TimeBaseInitTypeDef TIM4_TimeBase; 
    NVIC_InitTypeDef NVIC_TIM4;
    NVIC_InitTypeDef N; 

    memset(&G, 0, sizeof(G));
    memset(&A, 0, sizeof(A));
    memset(&D, 0, sizeof(D));
    memset(&T, 0, sizeof(T));
    memset(&I, 0, sizeof(I));
    memset(&TIM4_TimeBase, 0, sizeof(TIM4_TimeBase));
    memset(&NVIC_TIM4, 0, sizeof(NVIC_TIM4));
    memset(&N, 0, sizeof(N));

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA|RCC_APB2Periph_GPIOB|RCC_APB2Periph_GPIOE|RCC_APB2Periph_ADC1|RCC_APB2Periph_AFIO,ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_DAC|RCC_APB1Periph_TIM3|RCC_APB1Periph_TIM4,ENABLE);
    
    G.GPIO_Pin=GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4; G.GPIO_Mode=GPIO_Mode_IPU; GPIO_Init(GPIOE,&G);
    
    G.GPIO_Pin=GPIO_Pin_1|GPIO_Pin_4; G.GPIO_Mode=GPIO_Mode_AIN; GPIO_Init(GPIOA,&G);
    G.GPIO_Pin=GPIO_Pin_6; G.GPIO_Mode=GPIO_Mode_IPU; GPIO_Init(GPIOA,&G);
    
    RCC_ADCCLKConfig(RCC_PCLK2_Div6); ADC_DeInit(ADC1); A.ADC_Mode=ADC_Mode_Independent;
    A.ADC_ScanConvMode=DISABLE; A.ADC_ContinuousConvMode=DISABLE; A.ADC_ExternalTrigConv=ADC_ExternalTrigConv_None;
    A.ADC_DataAlign=ADC_DataAlign_Right; A.ADC_NbrOfChannel=1; ADC_Init(ADC1,&A); ADC_Cmd(ADC1,ENABLE);
    ADC_ResetCalibration(ADC1); while(ADC_GetResetCalibrationStatus(ADC1)); ADC_StartCalibration(ADC1); while(ADC_GetCalibrationStatus(ADC1));
    
    DAC_StructInit(&D);
    D.DAC_Trigger=DAC_Trigger_None; D.DAC_WaveGeneration=DAC_WaveGeneration_None; D.DAC_OutputBuffer=DAC_OutputBuffer_Enable;
    DAC_Init(DAC_Channel_1,&D); DAC_Cmd(DAC_Channel_1,ENABLE);
    DAC_SetChannel1Data(DAC_Align_12b_R, 0);
    
    T.TIM_Period=0xFFFF; T.TIM_Prescaler=71; T.TIM_ClockDivision=TIM_CKD_DIV4; T.TIM_CounterMode=TIM_CounterMode_Up; TIM_TimeBaseInit(TIM3,&T);
    I.TIM_Channel=TIM_Channel_1; I.TIM_ICPolarity=TIM_ICPolarity_Falling; I.TIM_ICSelection=TIM_ICSelection_DirectTI;
    I.TIM_ICPrescaler=TIM_ICPSC_DIV1; I.TIM_ICFilter=0x0F; TIM_ICInit(TIM3,&I);
    
    N.NVIC_IRQChannel=TIM3_IRQn; N.NVIC_IRQChannelPreemptionPriority=2; N.NVIC_IRQChannelSubPriority=0; N.NVIC_IRQChannelCmd=ENABLE; NVIC_Init(&N);
    TIM_ITConfig(TIM3,TIM_IT_CC1|TIM_IT_Update,ENABLE); TIM_Cmd(TIM3,ENABLE);

    TIM4_TimeBase.TIM_Period = 1000 - 1; 
    TIM4_TimeBase.TIM_Prescaler = 71; 
    TIM4_TimeBase.TIM_ClockDivision = 0;
    TIM4_TimeBase.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM4, &TIM4_TimeBase);

    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);
    NVIC_TIM4.NVIC_IRQChannel = TIM4_IRQn;
    NVIC_TIM4.NVIC_IRQChannelPreemptionPriority = 1; 
    NVIC_TIM4.NVIC_IRQChannelSubPriority = 2; 
    NVIC_TIM4.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_TIM4);
    
    TIM_Cmd(TIM4, ENABLE);
}

void TIM3_IRQHandler(void) {
    static u16 last_valid_ccr = 0;
    u16 ccr;
    u16 delta;

    if(TIM_GetITStatus(TIM3, TIM_IT_CC1) != RESET) {
        ccr = TIM_GetCapture1(TIM3);
        delta = (u16)(ccr - last_valid_ccr);
        g_LastRawCap = delta;
        g_CapIrqCnt++;
        if(delta > 5000) {
            g_Capture_Val = delta;
            g_Capture_Flag = 1;
            last_valid_ccr = ccr;
        }
        TIM_ClearITPendingBit(TIM3, TIM_IT_CC1);
    }
    if(TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET) { 
        g_Capture_Val = 0; 
        TIM_ClearITPendingBit(TIM3, TIM_IT_Update); 
    }
}

