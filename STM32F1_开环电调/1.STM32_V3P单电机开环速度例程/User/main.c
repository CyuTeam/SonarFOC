/**
 * 灯哥DengFOC V3P开环例程 → 改造为CangyuShip船用推进电调 (2026-11-14)
 * 驱动核心 Hardware/DFOC.c 的 velocityopenloop() 一字未动:
 * 恒压开环+输出钳位在voltage_limit, 该工作点驱动本电机平稳不烫。
 * 本文件只是"电调化"外壳, 新增:
 *
 *   + PA0油门PWM输入: 50Hz舵机帧, 来自船主控TIM1
 *     (1000us=满倒车, 1500us=停, 2000us=满前进)
 *   + 停止=无输出: 目标≈0时不再喂驱动(例程velocityopenloop(0)会保持
 *     固定5V矢量=停止仍通电抱死), 直接三相占空比清零, 电机彻底断电
 *   + 失控保护: 100ms无有效PWM帧 → 目标归零(PA0下拉, 断线自然触发)
 *   + DRV故障互锁: PC14 nFAULT低电平 → 目标归零并串口报文
 *   + 使能脚: PA8(V3P板)与PA2(CangyuShip改版板)同时拉高, 两种板通用
 *   + 目标斜率限制(软启动) + 1500us死区
 *   + 串口'T'+机械角速度rad/s+'\n'仍可用: PWM断开时的台架兜底
 *     (Serial.c里Target默认已改0, 上船安全)
 *   + 1Hz心跳报文: 开机横幅只发一次, 看不到属正常; 心跳证明固件活着
 * 上电对齐Check_Sensor()与AS5600初始化已跳过(无编码器, 省3.5s开机等待)。
 */

#include "stm32f10x.h"
#include <math.h>
#include <stdio.h>
#include "pwm.h"
#include "pwm_in.h"
#include "Delay.h"
#include "DFOC.h"
#include "Serial.h"

void Serial_SendFloatNumber(float FloatNumber, uint8_t Int_Length, uint8_t Float_Length);

extern float Target;                  /* 串口'T'命令目标rad/s(Serial.c定义) */
extern float Ulimit_Cmd;              /* 串口'U'命令运行时调压(Serial.c定义) */
extern float voltage_power_supply;    /* 定义在Hardware/DFOC.c */
extern float voltage_limit;           /* 定义在Hardware/DFOC.c: 例程驱动电压钳位 */
extern void  CurrSense_Init(void);    /* 定义在Hardware/Inlinecurrent.c */

/* ---------------- 电调配置区 ---------------- */
#define ESC_FULL_SPEED   12.0f        /* 满油门目标rad/s(机械), 场速约115rpm;
                                       例程验证过10温柔区, 12略上探, 按实测调 */
#define ESC_DEADBAND_US  30           /* 1500us停止死区 */
#define ESC_SLEW_RPSS    15.0f        /* 目标斜率rad/s^2(软启动) */
#define ESC_LOST_US      100000u      /* 失控判定: 100ms无有效PWM帧 */
#define ESC_TGT_MAX      30.0f        /* 目标绝对值硬顶rad/s */
#define ESC_BEAT_US      1000000u     /* 心跳报文周期1s */
#define ESC_STOP_EPS     0.05f        /* 停止阈值rad/s: |目标|小于此=无输出 */

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* 脉宽us→双向油门-1~+1, 死区内0(与主工程OpenLoop_ESC同式) */
static float ThrottleFromPulse(uint16_t pulse)
{
    int d = (int)pulse - 1500;
    if (d > ESC_DEADBAND_US)       d -= ESC_DEADBAND_US;
    else if (d < -ESC_DEADBAND_US) d += ESC_DEADBAND_US;
    else return 0.0f;
    return clampf((float)d / (500.0f - ESC_DEADBAND_US), -1.0f, 1.0f);
}

/* 附加使能脚: PA2拉高(CangyuShip板DRV EN; 例程Motor_en已拉PA8) */
static void EnPin_PA2(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Pin   = GPIO_Pin_2;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &g);
    GPIO_SetBits(GPIOA, GPIO_Pin_2);
}

/* DRV故障输入: PC14上拉(低有效), 主循环轮询 */
static void FaultPin_Init(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    g.GPIO_Mode = GPIO_Mode_IPU;
    g.GPIO_Pin  = GPIO_Pin_14;
    GPIO_Init(GPIOC, &g);
}

/* 停止输出: 三相占空比清零(PWM1模式=输出恒低=下管常通), 电机无驱动 */
static void Output_Off(void)
{
    PWM_Channel1(0);
    PWM_Channel2(0);
    PWM_Channel3(0);
}

int main(void)
{
    float    esc_tgt  = 0.0f;      /* 斜率限制后实际喂给驱动的目标 */
    float    pwm_tgt  = 0.0f;      /* 最近一次PWM帧的油门 */
    uint32_t t_last   = 0;         /* 上一圈SysTick时间戳(算dt) */
    uint32_t t_frame  = 0;         /* 最近有效PWM帧时间戳 */
    uint32_t t_beat   = 0;         /* 心跳报文计时 */
    uint8_t  drv_fault_last = 0;

    Serial_Init(115200);
    Motor_en();                    /* PA8高(V3P板) */
    EnPin_PA2();                   /* PA2高(CangyuShip板) */

    /* FOC_Init去掉Check_Sensor与AS5600: 驱动设置与原例程一致 */
    voltage_power_supply = 16;     /* 保持例程原值: 占空比=U/16(母线实际24V) */
    PWM_Init();                    /* 三相PWM: PA7=A PA6=B PA3=C */
    CurrSense_Init();              /* 电流零飘校准(不参与控制) */
    FaultPin_Init();               /* PC14 nFAULT */
    PWMIN_Init();                  /* PA0油门捕获: TIM4时基+EXTI0 */
    Systick_CountMode();           /* SysTick自由跑9MHz时基 */

    Serial_SendString((char *)"ESC init ok\r\n");

    while (1)
    {
        uint32_t now = SysTick->VAL & 0xFFFFFF;   /* 24位向下计数器@9MHz */
        float    dt  = (float)((t_last - now) & 0xFFFFFF) / 9.0f * 1e-6f;
        float    tgt;

        /* ---- 油门源: PWM帧优先, 无PWM超时则台架串口兜底 ---- */
        if (PWMIN_NewFrame)
        {
            PWMIN_NewFrame = 0;
            t_frame = now;
            pwm_tgt = ThrottleFromPulse(PWMIN_PulseUs);
        }
        if (((t_frame - now) & 0xFFFFFF) / 9u < ESC_LOST_US)
            tgt = pwm_tgt * ESC_FULL_SPEED;        /* PWM接管中 */
        else
            tgt = Target;                          /* 无PWM: 'T'命令 */

        /* ---- DRV故障互锁 ---- */
        if (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_14) == Bit_RESET)
        {
            tgt = 0.0f;
            if (!drv_fault_last)
            {
                drv_fault_last = 1;
                Serial_SendString((char *)"DRV FAULT\r\n");
            }
        }
        else if (drv_fault_last)
        {
            drv_fault_last = 0;
            Serial_SendString((char *)"DRV OK\r\n");
        }

        tgt = clampf(tgt, -ESC_TGT_MAX, ESC_TGT_MAX);

        /* ---- 运行时调压('U'+电压V, U0=回默认5V): 4~7V内有效 ----
           实际相电压=U×24/16=1.5U; 失步/堵转电流≈1.5U/0.6Ω, U7时最坏~17A,
           只允许短试并盯电源电流; 每升1V台阶测一次, 别直接拉满 */
        if (Ulimit_Cmd >= 4.0f && Ulimit_Cmd <= 7.0f)
            voltage_limit = Ulimit_Cmd;
        else
            voltage_limit = 5.0f;

        /* ---- 斜率限制(软启动), 首圈dt无效时直通 ---- */
        if (dt > 1e-6f && dt < 0.01f)
            esc_tgt += clampf(tgt - esc_tgt, -ESC_SLEW_RPSS * dt, ESC_SLEW_RPSS * dt);
        else
            esc_tgt = tgt;

        /* ---- 驱动: 目标≈0=彻底无输出; 否则喂例程原驱动 ---- */
        if (esc_tgt > -ESC_STOP_EPS && esc_tgt < ESC_STOP_EPS)
            Output_Off();
        else
            velocityopenloop(esc_tgt);   /* 例程原驱动, 未改动 */

        /* ---- 1Hz心跳: 证明固件活着+实时目标(开机横幅只发一次属正常) ---- */
        if (((t_beat - now) & 0xFFFFFF) / 9u >= ESC_BEAT_US)
        {
            t_beat = now;
            Serial_SendString((char *)"ESC alive tgt=");
            Serial_SendFloatNumber(esc_tgt, 3, 1);
        }

        t_last = now;
    }
}
