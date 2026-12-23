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

/* --- 手动冲洗参数 --- */
#define FLUSH_TARGET_FLOW  2.0f   /* 手动冲洗目标流速 2.0 ml/s */
#define FLUSH_MAX_MS       20000  /* 手动冲洗最长 20s 自动停止 */
#define FAULT_CLEAR_BAR    0.50f  /* 故障复位泄压阈值 < 0.5 Bar */

/* --- 配方与事件缓冲区 --- */
#define MAX_PROFILES       10
#define MAX_RECIPE_STEPS   15
#define SOE_BUF_SIZE       16

/* --- 步骤控制模式与压力斜坡限速 --- */
#define STEP_MODE_FLOW       0
#define STEP_MODE_PRESS      1
#define PRESS_SLEW_RATE_20MS 0.10f  /* 目标压力爬升率: 5.0 Bar/s */

/* ================= 2. 数据结构 ================= */
typedef enum { EXIT_TIME_ONLY = 0, EXIT_PRESS_GREATER, EXIT_FLOW_GREATER } ExitType_t;
typedef enum { TRIP_NONE = 0, TRIP_HEAT_BUCKET, TRIP_OVER_PRESS, TRIP_HP_TIMEOUT, TRIP_HICCUP } TripReason_t;
typedef enum { UI_STATE_STANDBY = 0, UI_STATE_BREWING, UI_STATE_FLUSH, UI_STATE_FAULT_LATCHED } UiState_t;

typedef enum {
    SOE_NONE = 0,
    SOE_BOOT,
    SOE_BREW_START,
    SOE_BREW_STOP,
    SOE_FLUSH_START,
    SOE_FLUSH_STOP,
    SOE_FLUSH_TIMEOUT,
    SOE_PROF_CHG,
    SOE_TACH_PROT_ON,
    SOE_TACH_PROT_OFF,
    SOE_TRIP,
    SOE_FAULT_ACK
} SoeCode_t;

typedef struct {
    u32 seq;
    u32 sysMs;
    SoeCode_t code;
    u32 arg;
} SoeEvent_t;

typedef struct {
    u32 sysMs;
    u32 brewMs;
    TripReason_t tripReason;
    u8  step;
    float press;
    float rpm;
    float targetRpm;
    float vCmd;
    float vAct;
    u32 dacCr;
    u16 lastCap;
    u32 capCnt;
    float heatBucket;
} FaultSnapshot_t;

typedef struct {
    float startFlow; float endFlow; u32 durationMs;      
    ExitType_t exitType; float exitThreshold; char name[10];
    u8 mode; float startPress; float endPress;
} Step_t;

typedef struct { float Pressure; float TargetRPM; } CalibrationPoint_t;

/* ================= 3. 全局变量 ================= */
Step_t g_Recipe[MAX_RECIPE_STEPS];
volatile u8 g_CurrentStep = 0;
volatile u8 g_TotalSteps = 0;

Step_t g_RecipeDatabase[MAX_PROFILES][MAX_RECIPE_STEPS];
u8     g_DatabaseTotalSteps[MAX_PROFILES];
char   g_DatabaseProfileNames[MAX_PROFILES][24];

volatile UiState_t g_UiState = UI_STATE_STANDBY;
volatile u8 g_ShowSoePage = 0;
volatile u8 g_LcdModeDirty = 1;
u8 g_LastLcdFaultMode = 0xFF;

volatile u32 g_SystemTimeMs = 0;        
volatile u32 g_StepTimer = 0;
volatile u32 g_TotalBrewTimeMs = 0;   
volatile u32 g_HighPressTimer = 0;
volatile u32 g_FlushTimerMs = 0;

volatile u8  g_IsBrewing = 0;
volatile u8  g_IsFlushing = 0;
u8           g_CurrentProfileIdx = 0; 
char         g_ProfileName[24];       

volatile u8  g_SafetyTripped = 0;     
volatile TripReason_t g_TripReason = TRIP_NONE; 
volatile u8  g_FaultReportPending = 0;
volatile u8  g_HasFaultSnap = 0;
FaultSnapshot_t g_FaultSnap;

volatile u8  g_SoeHead = 0;
volatile u8  g_SoeCount = 0;
volatile u32 g_SoeSeq = 0;
SoeEvent_t   g_SoeBuf[SOE_BUF_SIZE];
volatile u8  g_TachProtActive = 0;

volatile float g_HeatBucket = 0.0f;
char           g_CustomMemo[32] = "Ready."; 

/* 保护投退运行时开关（串口可改，跨萃取保持）*/
volatile u8  g_ProtectHeat = PROTECT_DEFAULT_HEAT;
volatile u8  g_ProtectOVP  = PROTECT_DEFAULT_OVP;
volatile u8  g_ProtectHP   = PROTECT_DEFAULT_HP;

/* 控制核心变量 */
volatile float g_CurrentPress = 0.0f, g_TargetFlow = 0.0f;
volatile float g_TargetPress = OPV_TARGET_BAR, g_EstFlow = 0.0f;
volatile float g_CurrentRPM = 0.0f, g_OutputVolt = 0.0f;  
volatile float g_FlowModelRPM_Ramped = 0.0f; 
volatile float g_PressureLimitRPM = 0.0f, g_FinalTargetRPM = 0.0f;      
volatile u8 g_ArbMode = 0; /* 0=FLOW, 1=PRESS_OPV */

/* 电压 Slew 实际输出（喂 DAC）*/
volatile float g_VoltActual = 0.0f;

/* ★ V47: 测速失效保护状态 ★ */
volatile u16 g_TachFaultTimer = 0;      /* 测速失效持续计时(tick) */
volatile u16 g_ForceTachTicks = 0;      /* f 命令强制注入剩余 tick（测试用）*/

/* PID 积分状态 */
float g_SpeedIntegral = 0.0f;
float g_PressIntegral = 0.0f;

/* 测速与滤波 */
typedef struct {
    u32   brewMs;
    float press;
    float targetFlow;
    float rpm;
    float targetRpm;
    float vCmd;
    float vAct;
    u8    isBrewing;
    u8    step;
    u8    trip;
    u8    arbMode;
    float targetPress;
    float estFlow;
} TelemetrySnap_t;

volatile u16 g_Capture_Val = 0; 
volatile u16 g_LastRawCap = 0;
volatile u32 g_CapIrqCnt = 0;
volatile u8  g_Capture_Flag = 0;
static volatile TelemetrySnap_t g_TelemetrySnap;
static volatile u8 g_TelemetryPending = 0;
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
u8   Find_Next_Valid_Profile(u8 current);

void Push_SOE(SoeCode_t code, u32 arg);
const char *Trip_Name(TripReason_t reason);
void Print_With_Xor(const char *body);
void Emit_Fault_Snapshot(void);
void Emit_All_SOE(void);
void Latch_Fault(TripReason_t reason);
u8   Try_Clear_Fault(void);
void Start_Brewing(void);
void Stop_Pump_To_Standby(SoeCode_t reason);
void Start_Flush(void);
float Clamp_DAC_Volt(float v);

void Draw_UI_Static(void);      
void Update_LCD_Status(void);   

float Lookup_RPM_From_Table(const CalibrationPoint_t *table, int count, float pressure);
float Estimate_Flow_From_RPM_Press(float rpm, float press);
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
    u32 last_lcd_time = 0;
    u8  pe4_down = 0;
    u8  pe4_long_handled = 0;
    u32 pe4_press_ms = 0;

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
    Push_SOE(SOE_BOOT, (u32)DAC->CR);
    g_LcdModeDirty = 1;
    Draw_UI_Static();
    Update_LCD_Status();

    printf("[VER_V47_TACH_FAULT_PROTECT] Ready. DAC_CR=0x%08lX\n", (unsigned long)DAC->CR);

    while(1)
    {
        Parse_Serial_Command();

        /* --- 按键 PE2：手动冲洗短按启停（2.0 ml/s，最长 20s） --- */
        if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_2) == 0) {
            delay_ms(20);
            if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_2) == 0) {
                if (g_UiState == UI_STATE_STANDBY) {
                    Start_Flush();
                } else if (g_UiState == UI_STATE_FLUSH) {
                    Stop_Pump_To_Standby(SOE_FLUSH_STOP);
                }
                while(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_2) == 0) {
                    Parse_Serial_Command();
                }
            }
        }

        /* --- 按键 PE3：短按启停萃取（运行/冲洗中随时急停） --- */
        if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_3) == 0) { 
            delay_ms(20);
            if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_3) == 0) {
                if (g_UiState == UI_STATE_STANDBY) {
                    Start_Brewing();
                } else if (g_UiState == UI_STATE_BREWING) {
                    Stop_Pump_To_Standby(SOE_BREW_STOP);
                } else if (g_UiState == UI_STATE_FLUSH) {
                    Stop_Pump_To_Standby(SOE_FLUSH_STOP);
                }
                while(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_3) == 0) {
                    Parse_Serial_Command();
                }
            }
        }

        /* --- 按键 PE4：待机短按切有效预设 / 长按1s切换SOE页；故障态长按1s且泄压清故障 --- */
        if(GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_4) == 0) {
            if(!pe4_down) {
                pe4_down = 1;
                pe4_long_handled = 0;
                pe4_press_ms = g_SystemTimeMs;
            } else if(!pe4_long_handled && (g_SystemTimeMs - pe4_press_ms >= 1000)) {
                pe4_long_handled = 1;
                if(g_UiState == UI_STATE_FAULT_LATCHED) {
                    Try_Clear_Fault();
                } else if(g_UiState == UI_STATE_STANDBY) {
                    g_ShowSoePage = (u8)(g_ShowSoePage ? 0 : 1);
                    g_LcdModeDirty = 1;
                }
            }
        } else if(pe4_down) {
            u32 held_ms = g_SystemTimeMs - pe4_press_ms;
            pe4_down = 0;
            if(!pe4_long_handled && held_ms >= 20 && g_UiState == UI_STATE_STANDBY) {
                u8 next_idx = Find_Next_Valid_Profile(g_CurrentProfileIdx);
                if(next_idx != g_CurrentProfileIdx) {
                    g_CurrentProfileIdx = next_idx;
                    Load_Profile_From_Database(g_CurrentProfileIdx);
                    Push_SOE(SOE_PROF_CHG, (u32)g_CurrentProfileIdx);
                }
            }
        }

        /* 故障录波异步上报（严禁在 TIM4 ISR 内 printf） */
        if(g_FaultReportPending) {
            g_FaultReportPending = 0;
            Emit_Fault_Snapshot();
        }

        /* 锁相每 2 拍 20ms 硬控制 (40ms / 25Hz) 异步打印遥测数据帧，末尾追加实际钳位电压 v_act */
        if (g_TelemetryPending) {
            TelemetrySnap_t snap;
            char tx_buf[140];

            __disable_irq();
            snap.brewMs     = g_TelemetrySnap.brewMs;
            snap.press      = g_TelemetrySnap.press;
            snap.targetFlow = g_TelemetrySnap.targetFlow;
            snap.rpm        = g_TelemetrySnap.rpm;
            snap.targetRpm  = g_TelemetrySnap.targetRpm;
            snap.vCmd       = g_TelemetrySnap.vCmd;
            snap.vAct       = g_TelemetrySnap.vAct;
            snap.isBrewing  = g_TelemetrySnap.isBrewing;
            snap.step       = g_TelemetrySnap.step;
            snap.trip       = g_TelemetrySnap.trip;
            snap.arbMode    = g_TelemetrySnap.arbMode;
            g_TelemetryPending = 0;
            __enable_irq();

            sprintf(tx_buf, "D,%lu,%.2f,%.2f,%.0f,%.0f,%.2f,%d,%d,%d,%.2f,%d,%.2f,%.2f",
                    (unsigned long)snap.brewMs,
                    snap.press,
                    snap.targetFlow,
                    snap.rpm,
                    snap.targetRpm,
                    snap.vCmd,
                    (int)snap.isBrewing,
                    (int)snap.step,
                    (int)snap.trip,
                    snap.vAct,
                    (int)snap.arbMode,
                    snap.targetPress,
                    snap.estFlow);
            Print_With_Xor(tx_buf);
        }

        /* 40ms 异步轮询 LCD：每次最多只画 1 个脏行 (~15ms)，绝不阻塞 40ms/25Hz 遥测 */
        if (!g_TelemetryPending && (g_SystemTimeMs - last_lcd_time >= 40)) {
            last_lcd_time = g_SystemTimeMs;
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

    /* --- 3. 运行控制逻辑（萃取或手动冲洗） --- */
    if(g_IsBrewing || g_IsFlushing) {
        Soft_Protection_Check();

        if(g_SafetyTripped) {
            return;
        }

        /* ★ V47: 测速失效持续超时判定
           RPM<200 且 压力>3Bar（泵实际在转/堵死但测不到转速）持续 10s
           → 判定堵死/驱动板锁存 → 冻结录波并锁存停机 */
        if(g_CurrentRPM < TACH_FAULT_RPM_LOW && g_CurrentPress > TACH_FAULT_PRESS_BAR) {
            g_TachFaultTimer++;
            if(g_TachFaultTimer >= TACH_FAULT_TIMEOUT_TICKS) {
                Latch_Fault(TRIP_HICCUP);
                return;
            }
        } else {
            g_TachFaultTimer = 0;
        }

        /* 3.1 步骤推进与目标流量解算 */
        if(g_IsBrewing) {
            Sequencer_Update();
            if(!g_IsBrewing) {
                Set_DAC_Safe(0);
                g_VoltActual = 0.0f;
                return;
            }
        } else if(g_IsFlushing) {
            g_TargetFlow = FLUSH_TARGET_FLOW;
            g_TargetPress = OPV_TARGET_BAR;
        }

        /* 3.1.5 反算估算真实流速（供 EXIT_FLOW_GREATER 与遥测使用） */
        g_EstFlow = Estimate_Flow_From_RPM_Press(g_CurrentRPM, g_CurrentPress);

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

        /* 3.4 压力限幅 / 控压 PI 计算（FLOW 模式下 g_TargetPress == OPV_TARGET_BAR） */
        p_error = g_TargetPress - g_CurrentPress;
        press_limit_output = (p_error * P_PID_KP) + g_PressIntegral;
        if(press_limit_output > MAX_SAFE_RPM) press_limit_output = MAX_SAFE_RPM;
        if(press_limit_output < 0.0f)         press_limit_output = 0.0f;

        /* 3.5 双向无扰仲裁 (Min-Max) */
        if (g_FlowModelRPM_Ramped < press_limit_output) {
            g_ArbMode = 0; /* FLOW */
            g_FinalTargetRPM = g_FlowModelRPM_Ramped;
            g_PressIntegral = g_FlowModelRPM_Ramped - (p_error * P_PID_KP);
            if(g_PressIntegral > MAX_SAFE_RPM) g_PressIntegral = MAX_SAFE_RPM;
            if(g_PressIntegral < 0.0f)         g_PressIntegral = 0.0f;
        } else {
            g_ArbMode = 1; /* PRESS_OPV */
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
                if (!g_TachProtActive) {
                    g_TachProtActive = 1;
                    Push_SOE(SOE_TACH_PROT_ON, (u32)(g_CurrentPress * 100.0f));
                }
                g_SpeedIntegral = 0.0f;
                active_err = 0.0f;
            } else {
                if (g_TachProtActive) {
                    g_TachProtActive = 0;
                    Push_SOE(SOE_TACH_PROT_OFF, (u32)g_CurrentRPM);
                }
                /* 真启动/脱困：保留软限幅 */
                active_err = err;
                if(active_err > 150.0f)  active_err = 150.0f;
                if(active_err < -150.0f) active_err = -150.0f;
                if(g_OutputVolt < DAC_MAX_VOLT && g_OutputVolt > DAC_MIN_VOLT) {
                    g_SpeedIntegral += active_err * SPEED_KI;
                }
            }
        } else {
            if (g_TachProtActive) {
                g_TachProtActive = 0;
                Push_SOE(SOE_TACH_PROT_OFF, (u32)g_CurrentRPM);
            }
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
        g_ArbMode = 0;
        g_FlowModelRPM_Ramped = 0.0f; 
        g_FinalTargetRPM = 0.0f; 
        g_OutputVolt = 0.0f; 
        g_VoltActual = 0.0f;
        g_TachFaultTimer = 0;
        g_ForceTachTicks = 0;
        g_TachProtActive = 0;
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
    static u8 telemetry_div = 0;
    
    if(TIM_GetITStatus(TIM4, TIM_IT_Update) != RESET) {
        g_SystemTimeMs++;

        if(g_IsBrewing) {
            g_StepTimer++;           
            g_TotalBrewTimeMs++;     
            
            if(g_CurrentPress >= HP_PROTECT_BAR) g_HighPressTimer++;
            else g_HighPressTimer = 0;
        } else if(g_IsFlushing) {
            g_FlushTimerMs++;
            if(g_CurrentPress >= HP_PROTECT_BAR) g_HighPressTimer++;
            else g_HighPressTimer = 0;

            if(g_FlushTimerMs >= FLUSH_MAX_MS) {
                Stop_Pump_To_Standby(SOE_FLUSH_TIMEOUT);
            }
        }

        tick_20ms++;
        if (tick_20ms >= 20) {
            tick_20ms = 0;
            Execute_Control_Core_20ms();

            /* 严格锁相每 2 拍 (40ms / 25Hz) 抓取同一拍原子快照，严禁在 ISR 内 printf */
            telemetry_div++;
            if (telemetry_div >= 2) {
                telemetry_div = 0;
                g_TelemetrySnap.brewMs     = g_TotalBrewTimeMs;
                g_TelemetrySnap.press      = g_CurrentPress;
                g_TelemetrySnap.targetFlow = g_TargetFlow;
                g_TelemetrySnap.rpm        = g_CurrentRPM;
                g_TelemetrySnap.targetRpm  = g_FinalTargetRPM;
                g_TelemetrySnap.vCmd       = g_OutputVolt;
                g_TelemetrySnap.vAct       = Clamp_DAC_Volt(g_VoltActual);
                g_TelemetrySnap.isBrewing  = g_IsBrewing;
                g_TelemetrySnap.step       = g_CurrentStep;
                g_TelemetrySnap.trip        = (u8)g_TripReason;
                g_TelemetrySnap.arbMode     = g_ArbMode;
                g_TelemetrySnap.targetPress = g_TargetPress;
                g_TelemetrySnap.estFlow     = g_EstFlow;
                g_TelemetryPending = 1;
            }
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
    g_FlushTimerMs = 0;
    g_HeatBucket = 0; 
    g_TachFaultTimer = 0;
    g_ForceTachTicks = 0;
    g_TachProtActive = 0;
    g_VoltActual = 0.0f;
    g_TargetPress = OPV_TARGET_BAR;
    g_EstFlow = 0.0f;
    g_FlowModelRPM_Ramped = PUMP_MIN_RPM; 
    g_SpeedIntegral = 0.0f; 
    g_PressIntegral = 0.0f; 
    g_OutputVolt = 0.0f;
    Set_DAC_Safe(0);
}

float Clamp_DAC_Volt(float v) {
    if(v > DAC_MAX_VOLT) return DAC_MAX_VOLT;
    if(v < 0.0f) return 0.0f;
    return v;
}

void Push_SOE(SoeCode_t code, u32 arg) {
    u8 idx;
    g_SoeSeq++;
    idx = g_SoeHead;
    g_SoeBuf[idx].seq = g_SoeSeq;
    g_SoeBuf[idx].sysMs = g_SystemTimeMs;
    g_SoeBuf[idx].code = code;
    g_SoeBuf[idx].arg = arg;
    g_SoeHead = (u8)((idx + 1) % SOE_BUF_SIZE);
    if(g_SoeCount < SOE_BUF_SIZE) g_SoeCount++;
}

const char *Trip_Name(TripReason_t reason) {
    if(reason == TRIP_HEAT_BUCKET) return "HEAT_BUCKET";
    if(reason == TRIP_OVER_PRESS)  return "OVER_PRESS";
    if(reason == TRIP_HP_TIMEOUT)  return "HP_TIMEOUT";
    if(reason == TRIP_HICCUP)      return "TACH_FAULT";
    return "NONE";
}

void Print_With_Xor(const char *body) {
    int i;
    u8 xor_sum = 0;
    for(i = 0; body[i] != '\0'; i++) {
        xor_sum ^= (u8)body[i];
    }
    printf("%s*%02X\n", body, (unsigned int)xor_sum);
}

void Emit_Fault_Snapshot(void) {
    char buf[160];
    sprintf(buf, "E,%lu,%d,%s,%d,%.2f,%.0f,%.0f,%.2f,%.2f,0x%08lX,%u,%lu,%.0f",
            (unsigned long)g_FaultSnap.sysMs,
            (int)g_FaultSnap.tripReason,
            Trip_Name(g_FaultSnap.tripReason),
            (int)g_FaultSnap.step,
            g_FaultSnap.press,
            g_FaultSnap.rpm,
            g_FaultSnap.targetRpm,
            g_FaultSnap.vCmd,
            g_FaultSnap.vAct,
            (unsigned long)g_FaultSnap.dacCr,
            (unsigned int)g_FaultSnap.lastCap,
            (unsigned long)g_FaultSnap.capCnt,
            g_FaultSnap.heatBucket);
    Print_With_Xor(buf);
}

void Emit_All_SOE(void) {
    u8 i;
    u8 start;
    u8 pos;
    char buf[80];
    if(g_SoeCount < SOE_BUF_SIZE) start = 0;
    else start = g_SoeHead;

    for(i = 0; i < g_SoeCount; i++) {
        pos = (u8)((start + i) % SOE_BUF_SIZE);
        sprintf(buf, "SOE,%lu,%lu,%d,%lu",
                (unsigned long)g_SoeBuf[pos].seq,
                (unsigned long)g_SoeBuf[pos].sysMs,
                (int)g_SoeBuf[pos].code,
                (unsigned long)g_SoeBuf[pos].arg);
        Print_With_Xor(buf);
    }
    if(g_HasFaultSnap) {
        Emit_Fault_Snapshot();
    }
}

void Latch_Fault(TripReason_t reason) {
    /* 在清零输出之前冻结故障现场 */
    g_FaultSnap.sysMs = g_SystemTimeMs;
    g_FaultSnap.brewMs = g_TotalBrewTimeMs;
    g_FaultSnap.tripReason = reason;
    g_FaultSnap.step = g_CurrentStep;
    g_FaultSnap.press = g_CurrentPress;
    g_FaultSnap.rpm = g_CurrentRPM;
    g_FaultSnap.targetRpm = g_FinalTargetRPM;
    g_FaultSnap.vCmd = g_OutputVolt;
    g_FaultSnap.vAct = Clamp_DAC_Volt(g_VoltActual);
    g_FaultSnap.dacCr = (u32)DAC->CR;
    g_FaultSnap.lastCap = g_LastRawCap;
    g_FaultSnap.capCnt = g_CapIrqCnt;
    g_FaultSnap.heatBucket = g_HeatBucket;

    g_HasFaultSnap = 1;
    g_FaultReportPending = 1;
    g_SafetyTripped = 1;
    g_TripReason = reason;
    g_IsBrewing = 0;
    g_IsFlushing = 0;
    g_UiState = UI_STATE_FAULT_LATCHED;
    g_LcdModeDirty = 1;

    Push_SOE(SOE_TRIP, (u32)reason);

    g_FinalTargetRPM = 0.0f;
    g_OutputVolt = 0.0f;
    g_VoltActual = 0.0f;
    Set_DAC_Safe(0);
}

u8 Try_Clear_Fault(void) {
    if(g_UiState != UI_STATE_FAULT_LATCHED) return 0;
    if(g_CurrentPress >= FAULT_CLEAR_BAR) {
        printf("ERR:CLEAR_BLOCKED P=%.2f\n", g_CurrentPress);
        return 0;
    }
    g_SafetyTripped = 0;
    g_TripReason = TRIP_NONE;
    g_TachFaultTimer = 0;
    g_ForceTachTicks = 0;
    g_TachProtActive = 0;
    g_UiState = UI_STATE_STANDBY;
    g_LcdModeDirty = 1;
    Push_SOE(SOE_FAULT_ACK, (u32)(g_CurrentPress * 100.0f));
    printf("OK:FAULT_CLEARED\n");
    return 1;
}

void Start_Brewing(void) {
    if(g_UiState != UI_STATE_STANDBY) return;
    if(g_TotalSteps == 0) {
        g_CurrentProfileIdx = 0;
        Load_Profile_From_Database(0);
    }
    Init_Control_State();
    g_IsFlushing = 0;
    g_IsBrewing = 1;
    g_UiState = UI_STATE_BREWING;
    Push_SOE(SOE_BREW_START, (u32)g_CurrentProfileIdx);
}

void Start_Flush(void) {
    if(g_UiState != UI_STATE_STANDBY) return;
    Init_Control_State();
    g_IsBrewing = 0;
    g_IsFlushing = 1;
    g_FlushTimerMs = 0;
    g_TargetFlow = FLUSH_TARGET_FLOW;
    g_UiState = UI_STATE_FLUSH;
    Push_SOE(SOE_FLUSH_START, (u32)(FLUSH_TARGET_FLOW * 10.0f));
}

void Stop_Pump_To_Standby(SoeCode_t reason) {
    u32 dur;
    dur = g_IsFlushing ? g_FlushTimerMs : g_TotalBrewTimeMs;
    g_IsBrewing = 0;
    g_IsFlushing = 0;
    g_TargetFlow = 0.0f;
    g_OutputVolt = 0.0f;
    g_VoltActual = 0.0f;
    g_ForceTachTicks = 0;
    g_TachProtActive = 0;
    Set_DAC_Safe(0);
    if(g_UiState != UI_STATE_FAULT_LATCHED) {
        g_UiState = UI_STATE_STANDBY;
    }
    Push_SOE(reason, dur);
}

void Init_Recipe_Database(void) {
    int i, j;
    for(i = 0; i < MAX_PROFILES; i++) {
        g_DatabaseTotalSteps[i] = 0;
        g_DatabaseProfileNames[i][0] = '\0';
        for(j = 0; j < MAX_RECIPE_STEPS; j++) {
            g_RecipeDatabase[i][j].startFlow = 0.0f;
            g_RecipeDatabase[i][j].endFlow = 0.0f;
            g_RecipeDatabase[i][j].durationMs = 0;
            g_RecipeDatabase[i][j].exitType = EXIT_TIME_ONLY;
            g_RecipeDatabase[i][j].exitThreshold = 0.0f;
            g_RecipeDatabase[i][j].name[0] = '\0';
            g_RecipeDatabase[i][j].mode = STEP_MODE_FLOW;
            g_RecipeDatabase[i][j].startPress = OPV_TARGET_BAR;
            g_RecipeDatabase[i][j].endPress = OPV_TARGET_BAR;
        }
    }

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

    /* 预设 04: Slayer True (低流量缓升预浸泡 -> 5.5 Bar 直切高流量短暂萃取) */
    g_DatabaseTotalSteps[3] = 4;
    strcpy(g_DatabaseProfileNames[3], "04: SLAYER (TRUE)");
    g_RecipeDatabase[3][0].startFlow = 3.0f; g_RecipeDatabase[3][0].endFlow = 2.0f; g_RecipeDatabase[3][0].durationMs = 4000;
    g_RecipeDatabase[3][0].exitType = EXIT_PRESS_GREATER; g_RecipeDatabase[3][0].exitThreshold = 2.0f; strcpy(g_RecipeDatabase[3][0].name, "FILL");
    g_RecipeDatabase[3][1].startFlow = 1.1f; g_RecipeDatabase[3][1].endFlow = 2.0f; g_RecipeDatabase[3][1].durationMs = 16000;
    g_RecipeDatabase[3][1].exitType = EXIT_PRESS_GREATER; g_RecipeDatabase[3][1].exitThreshold = 5.5f; strcpy(g_RecipeDatabase[3][1].name, "SLAYER_PI");
    g_RecipeDatabase[3][2].startFlow = 2.8f; g_RecipeDatabase[3][2].endFlow = 2.5f; g_RecipeDatabase[3][2].durationMs = 12000;
    g_RecipeDatabase[3][2].exitType = EXIT_TIME_ONLY; strcpy(g_RecipeDatabase[3][2].name, "BREW");
    g_RecipeDatabase[3][3].startFlow = 2.5f; g_RecipeDatabase[3][3].endFlow = 1.5f; g_RecipeDatabase[3][3].durationMs = 3000;
    g_RecipeDatabase[3][3].exitType = EXIT_TIME_ONLY; strcpy(g_RecipeDatabase[3][3].name, "FINISH");

    /* 预设 05: Pressure Lever (控压限流示例：9->6 Bar 拉杆衰减) */
    g_DatabaseTotalSteps[4] = 3;
    strcpy(g_DatabaseProfileNames[4], "05: PRESS LEVER 9>6B");
    g_RecipeDatabase[4][0].startFlow = 3.0f; g_RecipeDatabase[4][0].endFlow = 2.5f; g_RecipeDatabase[4][0].durationMs = 5000;
    g_RecipeDatabase[4][0].exitType = EXIT_PRESS_GREATER; g_RecipeDatabase[4][0].exitThreshold = 2.5f; strcpy(g_RecipeDatabase[4][0].name, "PREFILL");
    g_RecipeDatabase[4][0].mode = STEP_MODE_FLOW; g_RecipeDatabase[4][0].startPress = OPV_TARGET_BAR; g_RecipeDatabase[4][0].endPress = OPV_TARGET_BAR;

    g_RecipeDatabase[4][1].startFlow = 4.0f; g_RecipeDatabase[4][1].endFlow = 3.5f; g_RecipeDatabase[4][1].durationMs = 6000;
    g_RecipeDatabase[4][1].exitType = EXIT_TIME_ONLY; strcpy(g_RecipeDatabase[4][1].name, "RAMP_9B");
    g_RecipeDatabase[4][1].mode = STEP_MODE_PRESS; g_RecipeDatabase[4][1].startPress = 3.0f; g_RecipeDatabase[4][1].endPress = OPV_TARGET_BAR;

    g_RecipeDatabase[4][2].startFlow = 3.5f; g_RecipeDatabase[4][2].endFlow = 2.5f; g_RecipeDatabase[4][2].durationMs = 22000;
    g_RecipeDatabase[4][2].exitType = EXIT_TIME_ONLY; strcpy(g_RecipeDatabase[4][2].name, "LEVER");
    g_RecipeDatabase[4][2].mode = STEP_MODE_PRESS; g_RecipeDatabase[4][2].startPress = OPV_TARGET_BAR; g_RecipeDatabase[4][2].endPress = 5.8f;
}

void Load_Profile_From_Database(u8 index) {
    int i;
    if(index >= MAX_PROFILES) return;
    g_TotalSteps = g_DatabaseTotalSteps[index];
    strncpy(g_ProfileName, g_DatabaseProfileNames[index], 23);
    g_ProfileName[23] = '\0';
    for(i = 0; i < g_TotalSteps && i < MAX_RECIPE_STEPS; i++) {
        g_Recipe[i] = g_RecipeDatabase[index][i];
    }
}

u8 Find_Next_Valid_Profile(u8 current) {
    u8 k;
    u8 idx;
    for(k = 1; k <= MAX_PROFILES; k++) {
        idx = (u8)((current + k) % MAX_PROFILES);
        if(g_DatabaseTotalSteps[idx] > 0) return idx;
    }
    return current;
}

void Sequencer_Update(void) {
    Step_t *s = &g_Recipe[g_CurrentStep]; 
    float progress;
    float raw_flow;
    float raw_press;
    float p_diff;

    if(s->durationMs == 0 || g_StepTimer >= s->durationMs || 
      (s->exitType == EXIT_PRESS_GREATER && g_CurrentPress >= s->exitThreshold) ||
      (s->exitType == EXIT_FLOW_GREATER && !g_TachProtActive && g_CurrentRPM >= 500.0f && g_EstFlow >= s->exitThreshold)) {
        g_CurrentStep++; 
        g_StepTimer = 0;
        if(g_CurrentStep >= g_TotalSteps) { 
            Stop_Pump_To_Standby(SOE_BREW_STOP);
            return; 
        }
        s = &g_Recipe[g_CurrentStep];
    }

    progress = (s->durationMs == 0) ? 1.0f : ((float)g_StepTimer / (float)s->durationMs);
    if(progress > 1.0f) progress = 1.0f;

    raw_flow = s->startFlow + (s->endFlow - s->startFlow) * progress;
    if(s->mode == STEP_MODE_PRESS) {
        if(raw_flow <= 0.0f) raw_flow = 5.0f; /* 限流上限若未填则回退安全值 5.0 ml/s */
        raw_press = s->startPress + (s->endPress - s->startPress) * progress;
        if(raw_press < 0.5f) raw_press = 0.5f;
        if(raw_press > OPV_TARGET_BAR) raw_press = OPV_TARGET_BAR;
    } else {
        raw_press = OPV_TARGET_BAR;
    }
    g_TargetFlow = raw_flow;

    /* 压力目标斜率限速 (±0.10 Bar / 20ms = 5 Bar/s)，防跳步超调 */
    p_diff = raw_press - g_TargetPress;
    if(p_diff > PRESS_SLEW_RATE_20MS)       g_TargetPress += PRESS_SLEW_RATE_20MS;
    else if(p_diff < -PRESS_SLEW_RATE_20MS) g_TargetPress -= PRESS_SLEW_RATE_20MS;
    else                                    g_TargetPress = raw_press;
}

/* ★ V46 继承：热桶计分源 = DAC 实际输出（≤2.15V），消除假过热 ★ */
void Soft_Protection_Check(void) {
    float dac_v;
    dac_v = Clamp_DAC_Volt(g_VoltActual);
    if(dac_v > HEAT_SAFE_VOLT) g_HeatBucket += (dac_v - HEAT_SAFE_VOLT) * LOOP_TIME_MS;
    else g_HeatBucket -= 0.05f * LOOP_TIME_MS;
    if(g_HeatBucket < 0) g_HeatBucket = 0;
    
    if(g_ProtectHeat && g_HeatBucket > HEAT_MAX_BUCKET) { 
        Latch_Fault(TRIP_HEAT_BUCKET);
        return;
    } 
    else if(g_ProtectOVP && g_CurrentPress >= MAX_SAFE_PRESSURE) { 
        Latch_Fault(TRIP_OVER_PRESS);
        return;
    }
    
    if(g_ProtectHP && g_HighPressTimer >= HP_PROTECT_MS) { 
        Latch_Fault(TRIP_HP_TIMEOUT);
        return;
    }
}

/* 辅助：按逗号拆解串口字段（严格 C89） */
static int Split_Comma(char *line, char *fields[], int max_fields) {
    int count = 0;
    char *p = line;
    if(max_fields <= 0) return 0;
    fields[count++] = p;
    while(*p != '\0' && count < max_fields) {
        if(*p == ',') {
            *p = '\0';
            fields[count++] = p + 1;
        }
        p++;
    }
    return count;
}

/* ★ 串口命令（保留全部 V47 命令 + 阶段 5 扩展）★
   m/M xxx   : 备忘录
   p1/p0     : 热保护 开/关
   o1/o0     : 过压保护 开/关
   h1/h0     : HP超时保护 开/关
   fN        : 强制注入测速失效 N 秒
   s/S       : 打印实时状态（含 DAC_CR/CAP/CNT/STATE/PROF）
   B1/B0     : 萃取启停
   W1/W0     : 手动冲洗启停（2.0 ml/s，最长 20s）
   N0..N9    : 待机态切换预设
   C         : 清除故障锁存（要求 P < 0.5 Bar）
   Q         : 查询 SOE 环缓冲与最近故障录波
   R,<prof>,<step>,<sFlow>,<eFlow>,<durMs>,<exitType>,<exitThr>,<stepName>[,<mode>,<sPress>,<ePress>]
   L,<prof>,<stepCount>,<profName>
   其他字符  : 紧急停机 */
void Parse_Serial_Command(void) {
    char cmd;
    u16 secs;
    u16 len;
    char *ptr;
    char *toks[14];
    int ntok;
    int prof, step, exit_type, step_cnt, mode;
    float sflow, eflow, ethr, spress, epress;
    u32 dur;

    if(USART_RX_STA & 0x8000) {
        len = USART_RX_STA & 0x3FFF; 
        ptr = (char*)USART_RX_BUF; 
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
            printf("ST:VER=V47 P=%.1fBar HB=%.0f/%d HEAT=%d OVP=%d HP=%d TACHF=%u INJ=%u TRIP=%d BREW=%d DAC_CR=0x%08lX CAP=%u CNT=%lu STATE=%d PROF=%d\n",
                   g_CurrentPress, g_HeatBucket, (int)HEAT_MAX_BUCKET,
                   g_ProtectHeat, g_ProtectOVP, g_ProtectHP,
                   g_TachFaultTimer, g_ForceTachTicks, g_TripReason, g_IsBrewing,
                   (unsigned long)DAC->CR, (unsigned int)g_LastRawCap, (unsigned long)g_CapIrqCnt,
                   (int)g_UiState, (int)g_CurrentProfileIdx);
        } else if (cmd == 'B' || cmd == 'b') {
            if(ptr[1] == '1') {
                if(g_UiState == UI_STATE_STANDBY) { Start_Brewing(); printf("OK:B1\n"); }
                else { printf("ERR:B1_STATE=%d\n", (int)g_UiState); }
            } else if(ptr[1] == '0') {
                if(g_IsBrewing || g_IsFlushing) Stop_Pump_To_Standby(g_IsFlushing ? SOE_FLUSH_STOP : SOE_BREW_STOP);
                printf("OK:B0\n");
            }
        } else if (cmd == 'W' || cmd == 'w') {
            if(ptr[1] == '1') {
                if(g_UiState == UI_STATE_STANDBY) { Start_Flush(); printf("OK:W1\n"); }
                else { printf("ERR:W1_STATE=%d\n", (int)g_UiState); }
            } else if(ptr[1] == '0') {
                if(g_IsFlushing) Stop_Pump_To_Standby(SOE_FLUSH_STOP);
                printf("OK:W0\n");
            }
        } else if (cmd == 'N' || cmd == 'n') {
            if(g_UiState != UI_STATE_STANDBY) {
                printf("ERR:N_STATE=%d\n", (int)g_UiState);
            } else if(ptr[1] >= '0' && ptr[1] <= '9') {
                prof = (int)(ptr[1] - '0');
                if(prof < MAX_PROFILES && g_DatabaseTotalSteps[prof] > 0) {
                    g_CurrentProfileIdx = (u8)prof;
                    Load_Profile_From_Database(g_CurrentProfileIdx);
                    Push_SOE(SOE_PROF_CHG, (u32)g_CurrentProfileIdx);
                    printf("OK:N%d\n", prof);
                } else {
                    printf("ERR:N_EMPTY\n");
                }
            }
        } else if (cmd == 'C' || cmd == 'c') {
            Try_Clear_Fault();
        } else if (cmd == 'Q' || cmd == 'q') {
            Emit_All_SOE();
        } else if ((cmd == 'R' || cmd == 'r') && ptr[1] == ',') {
            if(g_UiState != UI_STATE_STANDBY) {
                printf("ERR:R_NOT_STANDBY\n");
            } else {
                ntok = Split_Comma(ptr, toks, 14);
                if(ntok >= 8) {
                    prof = atoi(toks[1]);
                    step = atoi(toks[2]);
                    sflow = (float)atof(toks[3]);
                    eflow = (float)atof(toks[4]);
                    dur = (u32)strtoul(toks[5], NULL, 10);
                    exit_type = atoi(toks[6]);
                    ethr = (float)atof(toks[7]);
                    mode = STEP_MODE_FLOW;
                    spress = OPV_TARGET_BAR;
                    epress = OPV_TARGET_BAR;
                    if(ntok >= 12) {
                        mode = (atoi(toks[9]) == STEP_MODE_PRESS) ? STEP_MODE_PRESS : STEP_MODE_FLOW;
                        spress = (float)atof(toks[10]);
                        epress = (float)atof(toks[11]);
                    }
                    if(prof >= 0 && prof < MAX_PROFILES && step >= 0 && step < MAX_RECIPE_STEPS) {
                        if(sflow < 0.0f) sflow = 0.0f;
                        if(sflow > 6.0f) sflow = 6.0f;
                        if(eflow < 0.0f) eflow = 0.0f;
                        if(eflow > 6.0f) eflow = 6.0f;
                        if(spress < 0.5f) spress = 0.5f;
                        if(spress > OPV_TARGET_BAR) spress = OPV_TARGET_BAR;
                        if(epress < 0.5f) epress = 0.5f;
                        if(epress > OPV_TARGET_BAR) epress = OPV_TARGET_BAR;
                        if(dur > 120000) dur = 120000;
                        g_RecipeDatabase[prof][step].startFlow = sflow;
                        g_RecipeDatabase[prof][step].endFlow = eflow;
                        g_RecipeDatabase[prof][step].durationMs = dur;
                        if(exit_type == 1)      g_RecipeDatabase[prof][step].exitType = EXIT_PRESS_GREATER;
                        else if(exit_type == 2) g_RecipeDatabase[prof][step].exitType = EXIT_FLOW_GREATER;
                        else                    g_RecipeDatabase[prof][step].exitType = EXIT_TIME_ONLY;
                        g_RecipeDatabase[prof][step].exitThreshold = ethr;
                        g_RecipeDatabase[prof][step].mode = (u8)mode;
                        g_RecipeDatabase[prof][step].startPress = spress;
                        g_RecipeDatabase[prof][step].endPress = epress;
                        if(ntok >= 9 && toks[8][0] != '\0') {
                            strncpy(g_RecipeDatabase[prof][step].name, toks[8], 9);
                            g_RecipeDatabase[prof][step].name[9] = '\0';
                        } else {
                            sprintf(g_RecipeDatabase[prof][step].name, "S%d", step + 1);
                        }
                        printf("OK:R,%d,%d\n", prof, step);
                    } else {
                        printf("ERR:R_RANGE\n");
                    }
                } else {
                    printf("ERR:R_FMT\n");
                }
            }
        } else if ((cmd == 'L' || cmd == 'l') && ptr[1] == ',') {
            if(g_UiState != UI_STATE_STANDBY) {
                printf("ERR:L_NOT_STANDBY\n");
            } else {
                ntok = Split_Comma(ptr, toks, 5);
                if(ntok >= 3) {
                    prof = atoi(toks[1]);
                    step_cnt = atoi(toks[2]);
                    if(prof >= 0 && prof < MAX_PROFILES && step_cnt >= 0 && step_cnt <= MAX_RECIPE_STEPS) {
                        g_DatabaseTotalSteps[prof] = (u8)step_cnt;
                        if(ntok >= 4 && toks[3][0] != '\0') {
                            strncpy(g_DatabaseProfileNames[prof], toks[3], 23);
                            g_DatabaseProfileNames[prof][23] = '\0';
                        } else {
                            sprintf(g_DatabaseProfileNames[prof], "PROFILE %02d", prof + 1);
                        }
                        if(prof == (int)g_CurrentProfileIdx && step_cnt > 0) {
                            Load_Profile_From_Database((u8)prof);
                        }
                        printf("OK:L,%d,%d\n", prof, step_cnt);
                    } else {
                        printf("ERR:L_RANGE\n");
                    }
                } else {
                    printf("ERR:L_FMT\n");
                }
            }
        } else {
            Stop_Pump_To_Standby(g_IsFlushing ? SOE_FLUSH_STOP : SOE_BREW_STOP);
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

float Estimate_Flow_From_RPM_Press(float rpm, float press) {
    float rpm_2_0, rpm_2_5, slope, est;
    if(rpm < 500.0f) return 0.0f;
    rpm_2_0 = Lookup_RPM_From_Table(TABLE_2_0, CNT_2_0, press);
    rpm_2_5 = Lookup_RPM_From_Table(TABLE_2_5, CNT_2_5, press);
    slope = (rpm_2_5 - rpm_2_0) * 2.0f;
    if(slope < 20.0f) return 0.0f;
    est = 2.0f + (rpm - rpm_2_0) / slope;
    if(est < 0.0f) est = 0.0f;
    if(est > 6.0f) est = 6.0f;
    return est;
}

void Set_DAC_Safe(float v) {
    u16 val;
    if(v > DAC_MAX_VOLT) v = DAC_MAX_VOLT;
    if(v < 0.0f) v = 0.0f;
    else if((g_IsBrewing || g_IsFlushing) && v < DAC_MIN_VOLT) v = DAC_MIN_VOLT;
    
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

/* ================= 9. 极简兜底与 SOE/故障录波屏 (4Hz，恢复真 20Hz 遥测) ================= */

void Draw_UI_Static(void) {
    LCD_Clear(WHITE);
    POINT_COLOR = BLACK;
    BACK_COLOR = WHITE;
    LCD_ShowString(20, 16, 440, 24, 24, (u8*)"V47 SOE / FALLBACK DASH");
    LCD_DrawLine(0, 52, 480, 52);
    LCD_DrawLine(0, 340, 480, 340);
    LCD_DrawLine(0, 650, 480, 650);
    POINT_COLOR = BLUE;
    LCD_ShowString(20, 668, 440, 24, 24, (u8*)"PE2:FLUSH PE3:BREW PE4:PROF/ACK");
}

static char g_LcdPrevText[15][48];
static u16  g_LcdPrevColor[15];
static u8   g_LcdRowCursor = 0;

static void LCD_StageLine(u8 slot, u16 x, u16 y, u16 color, const char *text,
                          char rows[15][48], u16 colors[15], u16 xs[15], u16 ys[15], u8 valid[15]) {
    if(slot >= 15) return;
    strncpy(rows[slot], text, 47);
    rows[slot][47] = '\0';
    colors[slot] = color;
    xs[slot] = x;
    ys[slot] = y;
    valid[slot] = 1;
}

void Update_LCD_Status(void) {
    char buf[48];
    char rows[15][48];
    u16  colors[15];
    u16  xs[15];
    u16  ys[15];
    u8   valid[15];
    u16  state_color;
    u8   is_fault, i, k, slot, start, pos, show_n;

    memset(valid, 0, sizeof(valid));
    is_fault = (u8)(g_UiState == UI_STATE_FAULT_LATCHED ? 1 : 0);
    if(g_LcdModeDirty || g_LastLcdFaultMode != is_fault) {
        g_LcdModeDirty = 0;
        g_LastLcdFaultMode = is_fault;
        memset(g_LcdPrevText, 0, sizeof(g_LcdPrevText));
        memset(g_LcdPrevColor, 0, sizeof(g_LcdPrevColor));
        g_LcdRowCursor = 0;
        Draw_UI_Static();
    }

    if(is_fault) {
        sprintf(buf, "FAULT: %-20s", Trip_Name(g_TripReason));
        LCD_StageLine(0, 20, 72, RED, buf, rows, colors, xs, ys, valid);

        sprintf(buf, "NOW P:%5.2fB %s", g_CurrentPress,
                (g_CurrentPress < FAULT_CLEAR_BAR) ? "[OK ACK]" : "[WAIT <0.5]");
        LCD_StageLine(1, 20, 118, RED, buf, rows, colors, xs, ys, valid);

        sprintf(buf, "SNAP P:%5.2fB RPM:%4.0f/%4.0f",
                g_FaultSnap.press, g_FaultSnap.rpm, g_FaultSnap.targetRpm);
        LCD_StageLine(2, 20, 178, BLACK, buf, rows, colors, xs, ys, valid);

        sprintf(buf, "VA:%4.2fV VC:%4.2fV HB:%4.0f ",
                g_FaultSnap.vAct, g_FaultSnap.vCmd, g_FaultSnap.heatBucket);
        LCD_StageLine(3, 20, 218, BLACK, buf, rows, colors, xs, ys, valid);

        sprintf(buf, "DAC:%08lX C:%u N:%lu ",
                (unsigned long)g_FaultSnap.dacCr,
                (unsigned int)g_FaultSnap.lastCap,
                (unsigned long)g_FaultSnap.capCnt);
        LCD_StageLine(4, 20, 258, BLACK, buf, rows, colors, xs, ys, valid);

        LCD_StageLine(5, 20, 300, RED, "HOLD PE4 1s OR WEB C TO CLEAR ", rows, colors, xs, ys, valid);
    } else {
        if(g_UiState == UI_STATE_BREWING) {
            state_color = BLUE;
            sprintf(buf, "STATE: BREW S%-2d %-12s", (int)g_CurrentStep, g_Recipe[g_CurrentStep].name);
        } else if(g_UiState == UI_STATE_FLUSH) {
            state_color = GREEN;
            sprintf(buf, "STATE: FLUSH %4.1f / 20.0s   ", (float)g_FlushTimerMs / 1000.0f);
        } else {
            state_color = BLACK;
            strcpy(buf, "STATE: STANDBY               ");
        }
        LCD_StageLine(0, 20, 72, state_color, buf, rows, colors, xs, ys, valid);

        sprintf(buf, "PROF[%d]: %-20s", (int)g_CurrentProfileIdx, g_ProfileName);
        LCD_StageLine(1, 20, 118, BLUE, buf, rows, colors, xs, ys, valid);

        sprintf(buf, "P:%5.2f Bar   F:%4.1f ml/s   ", g_CurrentPress, g_TargetFlow);
        LCD_StageLine(2, 20, 178, BLACK, buf, rows, colors, xs, ys, valid);

        sprintf(buf, "RPM:%4.0f/%4.0f  VA:%4.2fV     ", g_CurrentRPM, g_FinalTargetRPM, Clamp_DAC_Volt(g_VoltActual));
        LCD_StageLine(3, 20, 218, BLACK, buf, rows, colors, xs, ys, valid);

        sprintf(buf, "T:%5.1fs  DAC:%08lX      ",
                (float)(g_IsFlushing ? g_FlushTimerMs : g_TotalBrewTimeMs) / 1000.0f,
                (unsigned long)DAC->CR);
        LCD_StageLine(4, 20, 258, BLACK, buf, rows, colors, xs, ys, valid);

        sprintf(buf, "TACHF:%3u CAP:%5u         ", (unsigned int)g_TachFaultTimer, (unsigned int)g_LastRawCap);
        LCD_StageLine(5, 20, 298, BLACK, buf, rows, colors, xs, ys, valid);
    }

    /* 下半区：SOE 简报（默认最新 3 条，长按 PE4 可看最多 7 条） */
    show_n = g_ShowSoePage ? 7 : 3;
    if(show_n > g_SoeCount) show_n = g_SoeCount;
    LCD_StageLine(6, 20, 360, BLACK,
                  g_ShowSoePage ? "SOE LOG (LAST 7):            " : "SOE LOG (LAST 3):            ",
                  rows, colors, xs, ys, valid);

    start = (u8)((g_SoeHead + SOE_BUF_SIZE - show_n) % SOE_BUF_SIZE);
    for(i = 0; i < show_n; i++) {
        pos = (u8)((start + show_n - 1 - i) % SOE_BUF_SIZE);
        sprintf(buf, "#%-3lu C:%2d A:%-6lu T:%-7lu",
                (unsigned long)g_SoeBuf[pos].seq,
                (int)g_SoeBuf[pos].code,
                (unsigned long)g_SoeBuf[pos].arg,
                (unsigned long)g_SoeBuf[pos].sysMs);
        LCD_StageLine((u8)(7 + i), 20, (u16)(396 + i * 32), BLACK, buf, rows, colors, xs, ys, valid);
    }

    sprintf(buf, "MEMO: %-26s", g_CustomMemo);
    LCD_StageLine(14, 20, 710, BLACK, buf, rows, colors, xs, ys, valid);

    /* 单次调用轮询并最多绘制 1 个脏行，保证 40ms/25Hz 遥测不丢拍 */
    for(k = 0; k < 15; k++) {
        slot = (u8)((g_LcdRowCursor + k) % 15);
        if(!valid[slot]) continue;
        if(g_LcdPrevColor[slot] == colors[slot] && strcmp(g_LcdPrevText[slot], rows[slot]) == 0) continue;
        strncpy(g_LcdPrevText[slot], rows[slot], 47);
        g_LcdPrevText[slot][47] = '\0';
        g_LcdPrevColor[slot] = colors[slot];
        POINT_COLOR = colors[slot];
        BACK_COLOR = WHITE;
        LCD_ShowString(xs[slot], ys[slot], 440, 24, 24, (u8*)rows[slot]);
        g_LcdRowCursor = (u8)((slot + 1) % 15);
        break;
    }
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

