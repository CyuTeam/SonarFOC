/**
 * @file    main.c
 * @brief   M1双电流环FOC主循环
 *          TIM2峰值中断(零矢量中心)置标志 → 立即输出上周期结果(避开预装载混叠)
 *          → 本周期采集(电角度+零矢量中心电流) → 双电流环(Id→0, Iq→命令)算下周期
 */

#include "stm32f10x.h"                  // Device header
#include "DFOC.h"
#include "TIM.h"
#include "Protocol.h"
#include "Serial.h"
#include "mechzero.h"   /* 探头机械朝向零位: 上电Flash直读+主循环zp标定服务 */
#include "gainstore.h"  /* 速度环增益Flash直读: 上电覆盖main.c默认+gs/gc/gv入库服务(2026-11-27) */

#define    PI    3.14159265359f
extern uint16_t M1_count;   /* AS5600原始count(位置模式用) */

/* M1电机参数区(换电机只改这里), 电流环增益按Kp=L·ωc/Ki=R·ωc自动计算 */
int M1_PP = 7, M1_DIR = 1;        /* 极对数; 方向(12-14新套件第三次定案+1): 现接线(用户对调过相线后)
                                      实测cnt=3020/3213/3407步进+193/+194=原始电角随命令同向→D=+1,
                                      预测ests≈-31/-33/-33。沿革(双翻对消二次教训): 新套件原接线raw反向
                                      (cnt步进-191/-195, D=+1镜像)→改D=-1同期用户又对调相线→raw翻正向,
                                      乘积不变仍镜像(两轮ests逐位同值-148/-25/95即签名)。
                                      !!铁律: D/相线/磁钢一次只动一个, 动过接线必须重跑gt验指纹
                                      (±195/<10°=过; ests递增+120/步=镜像翻一号; 乱步距=查母线)。
                                      转向反用负目标命令, 勿再翻D(翻必重校零位) */
float M1_RS = 5.6f;                /* 相电阻Ω(11-16新电机MODE2闭环重放拟合5.60, 残差贴噪底; 区间5.1~6.1, 含逆变等效压降) */
float M1_LS = 0.0021f;             /* 相电感H(同轮拟合2.10mH, 区间1.7~2.6; 旧电机4mH的一半, Kp随之降) */
float M1_CUR_BW = 800.0f;          /* 电流环带宽rad/s */

/* 速度环参数(现场整定), 铁律: Ki≤Kp/(2·Tf) */
float M1_SPD_KP = 0.0f;          
float M1_SPD_KI = 0.0f; 
float M1_SPD_TF = 0.008f;           /* (退役12-15)旧测速LPF时间常数: 测速已改α-β观测器(DFOC.c
                                      SPD_OBS_BW_HZ接管噪声-滞后折中), 此值退出速度通路, 定义保留防悬空 */
float M1_SPD_FF = 0.13f;          /* 0.13=实测运行摩擦带上沿, 盖Stribeck肩部; 0.11时低速肩欠喂复冻 */
float M1_POS_KP = 0.05f;       /* 位置环P增益rpm/count(模式1: 100count误差->5rpm) */
float M1_POS_RPMLIM = 30.0f;   /* 位置环输出限幅rpm */

/* 固定零位常数(度): >0=开机跳校准直接用此值(上电不震, 零位不随校准质量波动);
   0=跑v3三点校准。定值流程(2026-11-17): 置0烧录→上电抄"# zero v3: ... zero=X.X"行
   (ests三点互差<10°=校准可信, 离散大=重上电再校)→本值填抄到的X.X→再烧即定案。
   要更准可填X.X+13(同侧逼近死区残留, MODE5 e0验: 直接填≈77, +13≈90)。
   !!重装若动过磁铁/编码器, 此值作废重标(重装后若V10飞转/堵转嗡震第一嫌疑就是它)!! */
float M1_ZERO_CONST = 0.0f;

/* ================= 测试模式选择 =================
   0 = 串口电流控制: 'B'+电流(A)+'\n' 设定目标Iq, 如 "B0.3\n" (负值 "B-0.3\n")
   1 = Iq阶梯测试(自动0.1A→IQ_LIMIT_BENCH, =验证电流环跟踪/超调/电压天花板; 50Hz遥测只看稳态)
   2 = 阶跃捕获: Iq无斜坡阶跃, 按实际控制频率记暂态入RAM后慢速吐CSV(调电流环看超调用)
   3 = 串口速度控制: 'V'+转速(rpm)+'\n' 设定目标, 如 "V500\n"; 级联速度环(470Hz)
       出Iq命令→双电流环; rpm正=机械count增方向; 丢控超时目标归零
   4 = 开环电压旋转: 固定电压矢量匀速自转, 不闭电流环/编码器只观测不进控制;
       判功率路径+定相序方向(换板诊断): count连续增=相序对, 连续减=相序反(等效A/C或DIR错) */
#define TEST_MODE  3

/* 新电机自检(11-16): 实测PP+校验零位+判DIR+闭环试转, 上电自动跑~30s */

/*1=电机输出关(测电流采样静息噪声), 测完改0恢复 */
#define NOISE_TEST_PWM_OFF  0

#if TEST_MODE == 1
/* 时序按实测控制频率~3.1kHz标定(行周期~323µs, I2C读角度是瓶颈) */
#define DWELL_CYCLES    (uint32_t)30000     /* 每级停留: 30000×267µs ≈ 8s */
#define HOLD_TOP_CYCLES (uint32_t)30000     /* 顶级停留: ≈8s */
#define TARGET_SLEW     1.33e-4f            /* 目标斜坡: A/周期, ≈0.5A/s @3.75kHz */
static const float iq_table[] = {0.1f, 0.2f, 0.4f, 0.6f, 0.8f};  /* 顶级受IQ_LIMIT_BENCH约束 */
#define IQ_STEPS  (sizeof(iq_table) / sizeof(iq_table[0]))
#endif

#if TEST_MODE == 2
/* ---- 阶跃捕获参数(改幅度需重编译烧录, 一次上电捕一轮) ---- */
#define CAP_STEP_AMPS    0.3f    /* 阶跃幅度A(直接跳变, 无斜坡——暂态就是要看这个) */
#define CAP_SAMPLES      500     /* 捕获深度500行(行周期=实际控制周期, 见ts_us列, 实测~240µs) */
#define CAP_STEP_DOWN_AT 300     /* 第300行目标跳回0: 一次捕获同时含上升+下降两个暂态 */
#define CAP_SETTLE_CYCLES (uint32_t)22500  /* 上电静置再触发(实测~4kHz时≈5.5s) */
#define CAP_DUMP_DIV     100     /* 导出分频: 100行/条(115200下一条~3.5ms, 单发送缓冲不重叠) */
#define CAP_META         1       /* 1=CSV前带'#'参数表头(串口助手存档好对比); VOFA+不吃#行则改0 */

/* 捕获缓冲: [target,Iq,Id,Uq,Vd,ts_us]×500×4B=12KB(RAM共20KB, 余量足够) */
static float cap_buf[CAP_SAMPLES][6];
static char cap_line[80];

/* 捕获状态机: 静置(目标0) → 阶跃记录(满控制频率) → 慢速导出 → 完结(闭环hold在0A) */
typedef enum { CAP_SETTLE, CAP_RUN, CAP_DUMP, CAP_DONE } CapState;
static CapState cap_state = CAP_SETTLE;
static uint16_t cap_idx = 0;      /* 记录下标 */
static uint32_t settle_cnt = 0;   /* 静置计数 */
static uint16_t dump_row = 0;     /* 已导出行(含表头2行) */
static uint16_t dump_div = 0;     /* 导出分频计数 */
static uint32_t cap_ts_prev = 0;  /* 行周期测量: 上行SysTick时间戳 */
static uint8_t  cap_ts_primed = 0;
#endif

#if TEST_MODE == 4
/* ---- 开环电压旋转参数 ---- */
#define OL_VOLTS   8.0f    /* 电压矢量幅值V(Check_Sensor校准5V已证能拖新电机) */
#define OL_VEL     5.0f    /* 矢量电角速度rad/s ≈8.2rpm机械@PP7(校准2rad/s已证可拖, 放快3倍看count) */
#endif

#if TEST_MODE == 5
/* ---- 新电机自检参数(2026-11-16): 5V对齐, 90°电角步进 ---- */
#define ID_ALIGN_MS   1200   /* 首次对齐保持ms */
#define ID_HOLD_MS    500    /* 每步保持ms */
#define ID_ROUNDS     5      /* ±360°电角往返次数(死区在往返平均中对消) */

/* 保持期内连续轮询电角度(5ms节拍): ①M1_count保持新鲜(它只在角度读取里更新)
   ②AS5600毛刺滤波按设计工况工作——稀疏读数时真实大跳变(>128count)会被误判
   毛刺冻结读数, 连续20次超限才重同步(v1的e0/e1/e2全零即此坑: 120°电角步
   =195count>128, 转子明明跟了, 表瞎了) */
static void id_hold(uint16_t ms)
{
	uint16_t t;
	for (t = 0; t < ms; t += 5) { (void)M1_electricAngle(); delay_ms(5); }
}
#endif

/* 输出流水线: 先输出上周期结果再算本周期(防混叠矢量) */
float M1_Spd_Target = 0;    /* 模式3斜坡后实际目标(遥测列, 其余模式恒0) */
static float uq_out = 0.0f;
static float vd_out = 0.0f;
static float angle_out = 0.0f;

int main(void)
{
	Serial_Init(115200);
	Sonar_Link_Init(115200);   /* 声呐RS485链路(USART3 PB10/11+PB9方向)与调试口分线 */
	MechZero_Init();           /* 机械朝向零位: 末页Flash直读(只读不擦); 无记录zero=0+提示zp */
	GainStore_Init();          /* 速度环Kp/Ki/FF: 倒数第二页直读覆盖代码默认; 须在FOC_Init
	                             (内含SpeedLoop_Init把M1_SPD_KP/KI拷进PI)之前, 否则闪存值不生效 */
	Motor_en(); //电机使能
#if TEST_MODE == 4
	M1_Skip_Cal = 1;   /* 开环旋转不闭环不用零位: 跳过开机三点对齐(免上电先震两下);
	                      代价: 零位=0, 遥测Id/Iq列投影无意义, 开环判读只看count/相电流 */
#endif
	FOC_Init(24.8f);   /* 母线电压V(2026-11-28实测22.6V, 电源已从旧低压态调高; !!万用表实测后精调!!——
	                     错标的后果: 实际输出电压=命令×(实测/填写), 填11.6实测24即增益×2.07
	                     →电流环等效带宽翻倍欠阻尼震荡+在环R虚瘦(5.0→8.3Ω教训的反向版);
	                     11-28教训: 旧值15.4实测22期间发gt, 8V校准命令实际≈11.4V→2A超量程
	                     失步ests全乱——!!电源动过必须回来同步改此值!! */
	/* 电流采样零飘基线(counts, 1000次平均): 遥测adcIA/adcIB列静息时应围绕此值 */
	{
		static char boot_line[64];   /* static: TXE中断发送跨本块返回, 栈buffer会被覆写 */
		int len = sprintf(boot_line, "# curr offset IA=%u IB=%u counts\n",
		                  (unsigned)(Current_Sensor1.offset_ia / ADC_VOLTS_PER_LSB),
		                  (unsigned)(Current_Sensor1.offset_ib / ADC_VOLTS_PER_LSB));
		Serial_SendFrameBuf((uint8_t *)boot_line, (uint16_t)len);
	}
	Systick_CountMode();  //初始化嘀嗒定时器
	FOC_TIM_Init();	//开启TIM2 15kHz标志位中断(计数器峰值=零矢量中心)

#if NOISE_TEST_PWM_OFF
	/* 噪声测试: 电机输出关。必须在PWM_Init/FOC_TIM_Init之后(TIM2要照跑供ADC触发+节拍);
	   SetPhaseVoltage照常被调只写CCR, 引脚已与定时器脱开, 三相恒零矢量无开关沿 */
	{
		GPIO_InitTypeDef gpio_noise;
		TIM_Cmd(TIM3, DISABLE);
		gpio_noise.GPIO_Mode = GPIO_Mode_Out_PP;
		gpio_noise.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_6 | GPIO_Pin_7;
		gpio_noise.GPIO_Speed = GPIO_Speed_50MHz;
		GPIO_Init(GPIOA, &gpio_noise);
		GPIO_ResetBits(GPIOA, GPIO_Pin_3 | GPIO_Pin_6 | GPIO_Pin_7);
	}
#endif

#if TEST_MODE == 1
	/* ------- Iq阶梯测试: 目标带斜坡限速, 级间快速攀升 -------
	   观察CSV: Iq_raw应紧跟各级目标(0.1→0.8A), Uq为电流环输出电压;
	   空载下电机会加速到电压天花板(反电动势顶满), 属电流模式正常现象 */
	uint32_t cycle_cnt = 0;
	uint8_t step = 0;
	float target_now = 0;   /* 斜坡限速后的实际目标(A) */

	while(1)
	{
		if (TIM2_Flag)
		{
			TIM2_Flag = 0;

			/* 1. 立即输出上周期结果(Vd/Uq均来自电流环) */
			SetPhaseVoltage(vd_out, uq_out, angle_out);

			/* 2. 本级目标(全部跑完后目标为0), 顶级钳到台架限流 */
			float target_step = (step < IQ_STEPS) ? iq_table[step] : 0.0f;
			if (target_step > IQ_LIMIT_BENCH) target_step = IQ_LIMIT_BENCH;

			/* 目标斜坡: 限速逼近, 防阶跃电流冲击 */
			if (target_now < target_step)
				target_now = (target_now + TARGET_SLEW > target_step) ? target_step : target_now + TARGET_SLEW;
			else
				target_now = (target_now - TARGET_SLEW < target_step) ? target_step : target_now - TARGET_SLEW;

			/* 3. 采集+计算下周期: 电角度(1次I2C) → 电流(零矢量中心) → Id/Iq
			   → 双电流环: Id环(目标0)出Vd压交叉耦合, Iq环(目标命令)出Uq */
			angle_out = M1_electricAngle();
			GetPhaseCurrent(&Current_Sensor1);
			cal_IdIq(Current_Sensor1.I_a, Current_Sensor1.I_b, angle_out, &M1_Id_raw, &M1_Iq_raw);
			vd_out = M1_IdLoop();
			uq_out = M1_IqLoop(target_now);
			M1_Uq = uq_out;                     /* 遥测: Iq环输出电压 */
			M1_Vd = vd_out;

			/* 4. 到达本级目标后才开始计停留: 斜坡时间不挤占停留时间 */
			if (step < IQ_STEPS)
			{
				if (target_now == target_step)
				{
					cycle_cnt++;
					if (cycle_cnt >= ((step == IQ_STEPS - 1) ? HOLD_TOP_CYCLES : DWELL_CYCLES))
					{
						cycle_cnt = 0;
						step++;
					}
				}
			}

			SendDataPacket();
		}
	}
#elif TEST_MODE == 2
	/* ------- 阶跃捕获: 静置 → Iq阶跃 → 满控制频率记录入RAM → 慢速吐CSV -------
	   判读: Iq应在~3τ(τ=1/ωc)内爬到目标且无超调; 时间轴用ts_us列;
	   导出期间勿发串口指令(单发送缓冲会被回显冲掉) */
	while(1)
	{
		if (TIM2_Flag)
		{
			TIM2_Flag = 0;

			/* 1. 立即输出上周期结果 */
			SetPhaseVoltage(vd_out, uq_out, angle_out);

			/* 2. 本周期目标: 仅记录窗口的前半段=阶跃值(无斜坡), 其余一律0 */
			float iq_ref = 0.0f;
			if (cap_state == CAP_RUN && cap_idx < CAP_STEP_DOWN_AT)
				iq_ref = constrain(CAP_STEP_AMPS, -IQ_LIMIT_BENCH, IQ_LIMIT_BENCH);

			/* 3. 采集+计算下周期(与模式0/1完全同路径, 不因记录而改变时序) */
			angle_out = M1_electricAngle();
			GetPhaseCurrent(&Current_Sensor1);
			cal_IdIq(Current_Sensor1.I_a, Current_Sensor1.I_b, angle_out, &M1_Id_raw, &M1_Iq_raw);
			vd_out = M1_IdLoop();
			uq_out = M1_IqLoop(iq_ref);

			/* 4. 状态机推进(放在环计算之后: 保证记录的是本周期参与闭环的同一组数据) */
			switch (cap_state)
			{
			case CAP_SETTLE:
				if (++settle_cnt >= CAP_SETTLE_CYCLES)
				{
					cap_state = CAP_RUN;
					cap_idx = 0;
				}
				break;

			case CAP_RUN:
			{
				/* 行周期实测(SysTick 9MHz倒数, 与PI_Update同法): 时间轴的ground truth */
				uint32_t ts_now = SysTick->VAL;
				float ts_us = 0.0f;
				if (cap_ts_primed)
					ts_us = (float)((cap_ts_prev - ts_now) & 0xFFFFFF) / 9.0f;
				cap_ts_prev = ts_now;
				cap_ts_primed = 1;

				cap_buf[cap_idx][0] = iq_ref;        /* 目标(阶跃形状自证) */
				cap_buf[cap_idx][1] = M1_Iq_raw;     /* Iq响应(主角) */
				cap_buf[cap_idx][2] = M1_Id_raw;     /* Id应贴0; 若∝Iq→编码器零位偏 */
				cap_buf[cap_idx][3] = uq_out;        /* Iq环输出(看饱和/噪声) */
				cap_buf[cap_idx][4] = vd_out;        /* Id环输出 */
				cap_buf[cap_idx][5] = ts_us;         /* 本行实际耗时µs */
				if (++cap_idx >= CAP_SAMPLES)
				{
					cap_state = CAP_DUMP;
					dump_row = 0;
					dump_div = 0;
				}
				break;
			}

			case CAP_DUMP:   /* 每CAP_DUMP_DIV周期发一行, 速率匹配115200非阻塞单缓冲 */
				if (++dump_div >= CAP_DUMP_DIV)
				{
					dump_div = 0;
					int len = 0;
					if (dump_row == 0)
					{
						len = sprintf(cap_line, "# target_a,iq_a,id_a,uq_v,vd_v,ts_us\n");
					}
					else if (dump_row == 1)
					{
						len = sprintf(cap_line, "# step=%.2fA Kp=%.1f Ki=%.0f tau=%.2fms\n",
						              (double)CAP_STEP_AMPS, (double)M1_IQ_PI.Kp,
						              (double)M1_IQ_PI.Ki, (double)(1000.0f / M1_CUR_BW));
					}
					else
					{
						float *row = cap_buf[dump_row - 2];
						len = sprintf(cap_line, "%.3f,%.3f,%.3f,%.2f,%.2f,%.0f\n",
						              (double)row[0], (double)row[1], (double)row[2],
						              (double)row[3], (double)row[4], (double)row[5]);
					}
#if CAP_META
					if (dump_row < 2)
						Serial_SendFrameBuf((uint8_t *)cap_line, (uint16_t)len);  /* 前两行#meta=调试帧(A5/5A) */
					else
						Serial_SendBuf((uint8_t *)cap_line, len);   /* 数据行=裸CSV(VOFA直读) */
#else
					if (dump_row >= 2) Serial_SendBuf((uint8_t *)cap_line, len);  /* 纯数字流, VOFA+直读 */
#endif
					if (++dump_row >= CAP_SAMPLES + 2)
					{
						cap_state = CAP_DONE;   /* 导出完毕 */
					}
				}
				break;

			case CAP_DONE:   /* 保持0A闭环hold, 等断电/重新上电再来一轮 */
			default:
				break;
			}
		}
	}
#elif TEST_MODE == 3
	/* ------- 串口速度控制: 'V±转速(rpm)\n' → 级联速度环 → 双电流环 ------- */
#define SPD_SLEW  5.33e-4f          /* 目标斜坡rpm/控制周期, ≈2rpm/ms */
/* 丢控超时tick(0=禁用, 台架单发命令目标保持; !!上水前必须改回300=80ms!!) */
#define SPD_TIMEOUT_TICKS  (uint16_t)0
/* 声呐链路看门狗: ~500ms无有效帧则停转并放行文本调机命令(3.1kHz tick) */
#define SONAR_LINK_TIMEOUT_TICKS  (uint16_t)0
/* 0速撤PWM(2026-11-11): 1=速度命令为0时三相CCR恒0(零矢量,无开关沿,短路制动)直接停转,
   同时清斜坡/各级积分器; 命令非0自动恢复闭环。0=恢复原行为(闭环0速, 三相共模50%开关)。
   判定在命令层(文本M1_Spd_Cmd/声呐SpdCmd), 位置模式不触发——到位时目标转速≈0是闭环状态, 撤了就没保持力矩 */
#define STOP0_PWM_OFF  1
#define SONAR_OL_VOLTS 8.0f    /* 速度值21=开环转: 电压矢量V(=MODE4 OL_VOLTS, 台架已证可拖新电机) */
#define SONAR_OL_VEL   5.0f    /* 速度值21=开环转: 矢量电角速度rad/s ≈8.2rpm@PP7(=MODE4 OL_VEL) */
	uint8_t pwm_coast = 1;    /* 1=0速撤输出中(初值1: 上电目标0即静止); 恢复沿从此标志判 */
	float spd_now = 0;        /* 斜坡限速后的实际目标(rpm) */
	float spd_cmd_last = -9999.0f;   /* 上一拍命令目标(档位切换检测, 见下方停机协议) */
	uint8_t gear_stop = 0;    /* 1=档位切换停机期: 强制无输出滑停, 转速<1rpm放行重爬 */
	float sonar_ol_ang = 0.0f;  /* 声呐速度值21=开环转(12-14): 矢量电角rad, MODE4同款积分 */
	uint32_t sonar_ol_ts = 0;   /* 上拍SysTick(OL角积分dt用) */
	uint8_t  sonar_ol_pr = 0;   /* SysTick已prime */
	uint8_t  sonar_ol_on = 0;   /* OL态沿: 入场角=转子当前电角(防励磁突跳, fi同姿势) */

	while(1)
	{
		MechZero_Service();   /* zp标定请求: 停输出+静止校验+写Flash(阻塞~1s, 期间TIM2_Flag重复置位无碍) */
		M1_Fric_ID_Service();   /* fi请求: 开环摩擦自辨识(阻塞~15s, 期间控制环由其内部接管, 结束制动清积分) */
		GainStore_Service();   /* gs/gc/gv请求: 增益入库/清除/查看(阻塞~0.4s, 写前短路制动, 结束清积分) */
		GainTune_Service();    /* gt请求: 自动整定Kp/Ki+入库(阻塞~3-8min, 期间控制环由其内部接管) */
		if (TIM2_Flag)
		{
			TIM2_Flag = 0;

			/* 12-14: 开环转统一本拍标志——485速度值21(Sonar_Mode=3)与串口V21(M1_OL_Cmd)
			   同语义; 声呐活时听声呐, 断链时听文本(与速度目标优先级同构) */
			uint8_t ol_mode = Sonar_Link_Alive ? (uint8_t)(Sonar_Mode == 3) : M1_OL_Cmd;

			/* 1. 立即输出上周期结果(Vd/Uq均来自电流环);
			   0速撤输出中: 三相CCR恒0=零矢量(与DRV互锁同款), 绕过SVPWM不产生开关沿 */
			if (pwm_coast) { M1_PWM_A(0); M1_PWM_B(0); M1_PWM_C(0); }
			else if (!ol_mode)   /* OL模式采集段已直出矢量, 不得回写闭环旧值(12-14) */
				SetPhaseVoltage(vd_out, uq_out, angle_out);

			/* 2. 丢控保护: 递增超时计数器(饱和), 串口ISR归零; SPD_TIMEOUT_TICKS=0时整体禁用 */
			if (SPD_TIMEOUT_TICKS && Serial_Timeout_Cnt <= SPD_TIMEOUT_TICKS)
				Serial_Timeout_Cnt++;

			float spd_target = (SPD_TIMEOUT_TICKS && Serial_Timeout_Cnt > SPD_TIMEOUT_TICKS)
			                   ? 0.0f                       /* 超时: 目标归零, 电机自由停转 */
			                   : M1_Spd_Cmd;

			/* 声呐链路命令优先于文本命令; 断链超时自动停车 */
			if (Sonar_Link_Alive)
			{
				if (SONAR_LINK_TIMEOUT_TICKS && ++Sonar_Link_Tick > SONAR_LINK_TIMEOUT_TICKS)
				{
					Sonar_Link_Alive = 0;
					Sonar_Mode = 0;
					Sonar_SpdCmd = 0;
				}
				else if (Sonar_Mode == 1)
				{
					int16_t perr = (int16_t)Sonar_TargetCnt - (int16_t)M1_count;
					if (perr > 2048)       perr -= 4096;
					else if (perr < -2048) perr += 4096;
					spd_target = constrain(perr * M1_POS_KP, -M1_POS_RPMLIM, M1_POS_RPMLIM);
				}
				else if (Sonar_Mode == 2) spd_target = (float)Sonar_SpdCmd;
				else                      spd_target = 0.0f;
			}

			/* 档位切换停机协议(11-24定案, 用户方案"先PWM无输出再换档"): 命令变更
			   ≥1rpm且在转→gear_stop置位: 强制无输出短路滑停(spd_ref=0期kick不武装,
			   干净停), 停稳<1rpm才放行→从0爬坡(kick破摩)。闭环制动在黏滑区仍会抽,
			   无输出滑停最干净(同实测平滑的10→0→5路径);
			   代价: 每次切档~4s(制动~1s+爬坡3.2s@1.58rpm/s), 遥测target列可见0→5爬坡 */
			if (!ol_mode && !(Sonar_Link_Alive && Sonar_Mode == 1)
			    && (spd_target - spd_cmd_last > 1.0f || spd_cmd_last - spd_target > 1.0f)
			    && fabsf(M1_Spd_rpm) > 1.0f)
				gear_stop = 1;
			spd_cmd_last = spd_target;
			if (gear_stop)
			{
				spd_now = 0.0f;                                /* 停机期不爬坡, kick保持不武装 */
				if (fabsf(M1_Spd_rpm) < 1.0f) gear_stop = 0;   /* 停稳放行 */
			}

			/* 命令档自动辨识("即装即用", 2026-11-24): 首次收到某档速度命令且
			   该档表空→先开环拖~2s测摩擦再热交接回闭环(不停机); 位置模式的
			   逐拍变速目标不触发 */
			if (!ol_mode && !(Sonar_Link_Alive && Sonar_Mode == 1)
			    && M1_Fric_AutoID_Hook(spd_target))
				spd_now = spd_target;   /* 跳过斜坡: 免0.6s爬坡期拖出反向误差 */

			/* 0速撤PWM判定(命令层): 声呐速度命令0/停转模式, 或文本命令0;
			   位置模式(Sonar_Mode==1)永不撤——到位靠闭环保力矩;
			   STOP0_PWM_OFF=0时coast_new恒0, 整体退化为原闭环0速行为 */
			{
				uint8_t coast_new = 0;
#if STOP0_PWM_OFF
				if (Sonar_Link_Alive)
					coast_new = (Sonar_Mode == 2) ? (uint8_t)(Sonar_SpdCmd == 0)
					                              : (uint8_t)(Sonar_Mode == 0);
				else
					coast_new = (uint8_t)(M1_Spd_Cmd == 0.0f);
#endif
				if (gear_stop) coast_new = 1;   /* 停机期强制无输出(短路滑停, 同0速撤路径) */
				if (coast_new && !pwm_coast)
				{
					/* 断沿: 清斜坡与各级积分器+输出缓存, 免恢复时电压突跳 */
					spd_now = 0.0f;
					M1_SPD_PI.integ = 0.0f;  M1_Spd_IqCmd = 0.0f;
					M1_IQ_PI.integ = 0.0f;   M1_ID_PI.integ = 0.0f;
					uq_out = 0.0f;           vd_out = 0.0f;
				}
				pwm_coast = coast_new;
			}

			/* 目标斜坡: 限速逼近 */
			if (Sonar_Link_Alive && Sonar_Mode == 1) spd_now = spd_target;   /* 位置模式直通,免斜坡拖慢 */
			else if (spd_now < spd_target)
				spd_now = (spd_now + SPD_SLEW > spd_target) ? spd_target : spd_now + SPD_SLEW;
			else
				spd_now = (spd_now - SPD_SLEW < spd_target) ? spd_target : spd_now - SPD_SLEW;
			M1_Spd_Target = spd_now;   /* 遥测: 目标实际值(诊断串口命令是否真进环路) */

			/* 3. 采集+计算下周期: 电角度(1次I2C, 顺带刷新M1_count供速度环测速)
			   → 电流(零矢量中心) → Id/Iq → 双电流环: Id环(目标0)出Vd,
			   Iq环(目标=速度环输出的Iq命令)出Uq */
			if (ol_mode)
			{   /* 12-14速度值21=开环转(用户定案, 485/V命令同语义): 旁路速度/电流
			       双环, MODE4同款矢量角积分直出(8V台架已证可拖/5rad/s电角≈8.2rpm@PP7);
			       入场角=转子当前电角防励磁突跳, 负值(dir=1/V-21)取负=开环反转;
			       编码器/电流照读只作遥测观测, M1_Uq标注开环电压; 退出(值0/断链)→
			       0速撤PWM/换档滑停路径自然接管 */
				uint32_t ts_now = SysTick->VAL;
				if (sonar_ol_pr)
				{
					float dt = (float)((sonar_ol_ts - ts_now) & 0xFFFFFF) / 9.0f * 1e-6f;
					if (dt > 1e-5f && dt < 1e-2f)
						sonar_ol_ang += (((Sonar_Link_Alive ? (float)Sonar_SpdCmd : M1_Spd_Cmd) < 0.0f)
						                 ? -SONAR_OL_VEL : SONAR_OL_VEL) * dt;
				}
				sonar_ol_ts = ts_now;
				sonar_ol_pr = 1;
				if (!sonar_ol_on) { sonar_ol_ang = M1_electricAngle(); sonar_ol_on = 1; }
				SetPhaseVoltage(0.0f, SONAR_OL_VOLTS, sonar_ol_ang);
				angle_out = M1_electricAngle();
				GetPhaseCurrent(&Current_Sensor1);
				cal_IdIq(Current_Sensor1.I_a, Current_Sensor1.I_b, angle_out, &M1_Id_raw, &M1_Iq_raw);
				M1_Uq = SONAR_OL_VOLTS;     /* 遥测标注: 本拍=开环电压 */
				M1_Vd = 0.0f;
			}
			else
			{
				sonar_ol_pr = 0;
				sonar_ol_on = 0;
				angle_out = M1_electricAngle();
				GetPhaseCurrent(&Current_Sensor1);
				cal_IdIq(Current_Sensor1.I_a, Current_Sensor1.I_b, angle_out, &M1_Id_raw, &M1_Iq_raw);
				vd_out = M1_IdLoop();
				uq_out = M1_IqLoop(M1_SpdLoop(spd_now));
				M1_Uq = uq_out;                 /* 遥测: Iq环输出电压 */
				M1_Vd = vd_out;
			}

#if SONAR_TX_TEST
			/* USART3 TX自证(2026-11-06十): 纯阻塞连续发——逐字节轮询TXE+等TC, 完全绕开TXE中断链;
			   判读: 连续好帧=TXE中断链此前有bug(阻塞版已绕开); #tx-timeout=USART3外设死实锤
			   (TXE永不置位→读RCC->APB1ENR/USART3->CR1); 好帧但电脑收不到=电脑接线/共地.
			   帧间隙≈1控制tick(每tick发一帧2.8ms, 控制环停摆属测试形态, 电机命令0安全). 测完置0 */
			{
				static uint8_t tx_fno = 0;
				static uint8_t tx_err_shown = 0;
				static uint8_t tf[32];
				uint8_t i;
				uint32_t guard;
				for (i = 0; i < 32; i++) tf[i] = 0;
				tf[0] = 0xA5; tf[1] = 0x02; tf[2] = 0x01; tf[3] = 0x01;
				tf[4] = tx_fno++;                     /* 帧号递增=连续发送活着的直接证据 */
				tf[8] = (uint8_t)(M1_count & 0xFF);
				tf[9] = (uint8_t)(M1_count >> 8);
				tf[31] = 0x5A;
				GPIO_SetBits(GPIOB, GPIO_Pin_9);
				for (i = 0; i < 32; i++)
				{
					USART_SendData(USART3, tf[i]);
					guard = 10000;                    /* 超时护栏≈1ms: 外设死也不卡死主循环(CSV继续) */
					while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET && --guard);
					if (guard == 0)
					{
						if (!tx_err_shown)
						{
							tx_err_shown = 1;
							Serial_SendString("#tx-timeout(TXE never set: USART3 dead?)\n");
						}
						break;
					}
				}
				if (guard)
				{
					guard = 10000;
					while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET && --guard);
				}
				GPIO_ResetBits(GPIOB, GPIO_Pin_9);
			}
#endif

			SendDataPacket();
		}
	}
#elif TEST_MODE == 4
	/* ------- 开环电压旋转: 固定电压矢量匀速自转, 反馈链全旁路 -------
	   判读: ①连续旋转=功率路径(PWM映射/桥臂/相线)无罪→嫌疑全压采样映射;
	   ②count增=固件相序对, 减=实际相序反(A/C映射错或电机线序变, 方向直接定案);
	   ③Id/Iq列仍按编码器电角度计算: 稳转下Id贴0=测量帧与拖动帧一致,
	     Id大幅非零=帧错位佐证; Ia/Ib/Ic=真实拖动电流(空载应<0.15A干净对称) */
	float ol_angle = 0.0f;
	uint32_t ol_ts = SysTick->VAL;
	uint8_t  ol_primed = 0;
	(void)uq_out; (void)vd_out;   /* 开环直出, 无输出流水线(消未引用警告) */
	while(1)
	{
		MechZero_Service();   /* zp标定请求: 停输出+静止校验+写Flash(阻塞~1s, 期间TIM2_Flag重复置位无碍) */
		if (TIM2_Flag)
		{
			TIM2_Flag = 0;

			/* 矢量角积分: SysTick实测dt, 不依赖循环速率假设 */
			uint32_t ts_now = SysTick->VAL;
			if (ol_primed)
			{
				float dt = (float)((ol_ts - ts_now) & 0xFFFFFF) / 9.0f * 1e-6f;
				if (dt > 1e-5f && dt < 0.01f) ol_angle += OL_VEL * dt;
			}
			ol_ts = ts_now;
			ol_primed = 1;

			SetPhaseVoltage(0.0f, OL_VOLTS, ol_angle);

			/* 编码器/电流照读只作遥测观测, 不进控制路径 */
			angle_out = M1_electricAngle();
			GetPhaseCurrent(&Current_Sensor1);
			cal_IdIq(Current_Sensor1.I_a, Current_Sensor1.I_b, angle_out, &M1_Id_raw, &M1_Iq_raw);
			M1_Uq = OL_VOLTS;   /* 遥测标注: 本行=开环电压 */
			M1_Vd = 0.0f;

			SendDataPacket();
		}
	}
#elif TEST_MODE == 5
	/* ------- 新电机自检(2026-11-16): ①PP步进实测+DIR判向 ②零位三点校验 ③闭环试转 -------
	   全实测不推断: 上电FOC_Init已跑过Check_Sensor v2(snap步进对零), 本模式验证其结果
	   并直接闭环试转。跑完打印'#'结论行, 电机断激励闲置。~30s。
	   ①矢量角4×90°步进=一圈电角, 转子净走1/PP机械圈: PP=4096/|Δcount|, 5次±360°往返
	     取均值(死区/静摩擦在往返平均中对消); +360°时count走向↔DIR: 减=DIR=-1约定对
	   ②对齐矢量角0°/120°/240°各读一次电角度: e0≈90°±死区=零偏对; 偏离量=零偏误差直读
	   ③0.6A闭环拉3s: Δcount数百=换向链全通(旋转方向符号与①互证), ≈0=仍锁 */
	{
		extern float M1_zero_elc_Angle;
		char bline[96];
		int32_t sum_f = 0, sum_b = 0;
		int i, j, d, len;
		uint16_t c0;
		float e0, e1, e2;
		(void)uq_out; (void)vd_out; (void)angle_out;   /* 自检直出, 无输出流水线(消未引用警告) */

		delay_ms(500);   /* 上电缓冲(Check_Sensor刚拖完转子) */

		/* ---- ① PP + DIR: 0°对齐, ID_ROUNDS次(+360°→-360°)往返 ---- */
		SetPhaseVoltage(0, 5.0f, 0.0f);
		id_hold(ID_ALIGN_MS);
		for (i = 0; i < ID_ROUNDS; i++)
		{
			c0 = M1_count;
			for (j = 1; j <= 4; j++) { SetPhaseVoltage(0, 5.0f, j * (PI / 2)); id_hold(ID_HOLD_MS); }
			d = (int)M1_count - (int)c0;
			if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;
			sum_f += d;
			c0 = M1_count;
			for (j = 3; j >= 0; j--) { SetPhaseVoltage(0, 5.0f, j * (PI / 2)); id_hold(ID_HOLD_MS); }
			d = (int)M1_count - (int)c0;
			if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;
			sum_b += d;
		}
		len = sprintf(bline, "# PP: fwd=%d bwd=%d -> PP=%.2f (fwd<0 => DIR-1, fwd>0 => DIR+1)\n",
		              (int)sum_f, (int)sum_b,
		              (double)(4096.0f * ID_ROUNDS / (((fabsf((float)sum_f) + fabsf((float)sum_b)) / 2.0f))));
		Serial_SendFrameBuf((uint8_t *)bline, (uint16_t)len);
		delay_ms(30);

		/* ---- ② 零位三点: 0°已对齐(上轮末回0°), 读e0→120°→240° ---- */
		e0 = M1_electricAngle() * (180.0f / PI);
		SetPhaseVoltage(0, 5.0f, 2 * PI / 3);  id_hold(ID_ALIGN_MS);
		e1 = M1_electricAngle() * (180.0f / PI);
		SetPhaseVoltage(0, 5.0f, 4 * PI / 3);  id_hold(ID_ALIGN_MS);
		e2 = M1_electricAngle() * (180.0f / PI);
		{
			float r1 = e1 - e0, r2 = e2 - e0;   /* 两两差: 应≈120/240±死区 */
			while (r1 > 180.0f) r1 -= 360.0f;  while (r1 < -180.0f) r1 += 360.0f;
			while (r2 > 180.0f) r2 -= 360.0f;  while (r2 < -180.0f) r2 += 360.0f;
			len = sprintf(bline, "# zero: e0=%.0f d120=%.0f d240=%.0f deg (expect ~120/240, scattered=cal fail)\n",
			              (double)e0, (double)r1, (double)r2);
			Serial_SendFrameBuf((uint8_t *)bline, (uint16_t)len);
			delay_ms(30);
			len = sprintf(bline, "# cfg: PP=%d DIR=%d zero=%.1fdeg fault=%u\n",
			              M1_PP, M1_DIR, (double)(M1_zero_elc_Angle * 180.0f / PI), M1_DRV_Fault);
			Serial_SendFrameBuf((uint8_t *)bline, (uint16_t)len);
		}

		/* ---- ③ 闭环试转: 生产电流环Iq=0.6A拉起~3s, Δcount=旋转直接证据 ----
		   判读: |Δcount|数百以上=换向链全通(负号=DIR-1约定下的旋转方向, 与①互证);
		   ≈0=仍锁死(若e0已≈90°则查力矩是否够破静摩擦, 可加大电流重验) */
		{
			uint16_t c_s;
			uint32_t spin_ticks = 0;
			float ang_s = 0.0f, uq_s = 0.0f, vd_s = 0.0f;
			c_s = M1_count;
			while (spin_ticks < 9000)   /* ~3s@337µs/控制周期 */
			{
				if (TIM2_Flag)
				{
					TIM2_Flag = 0;
					spin_ticks++;
					SetPhaseVoltage(vd_s, uq_s, ang_s);
					ang_s = M1_electricAngle();
					GetPhaseCurrent(&Current_Sensor1);
					cal_IdIq(Current_Sensor1.I_a, Current_Sensor1.I_b, ang_s, &M1_Id_raw, &M1_Iq_raw);
					vd_s = M1_IdLoop();
					uq_s = M1_IqLoop(0.6f);
				}
			}
			d = (int)M1_count - (int)c_s;
			if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;
			len = sprintf(bline, "# spin: dcount=%d (|d|>200=rotating)\n", d);
			Serial_SendFrameBuf((uint8_t *)bline, (uint16_t)len);
		}

		/* 自检完毕: 断激励闲置 */
		while (1)
		{
			if (TIM2_Flag) { TIM2_Flag = 0; SetPhaseVoltage(0, 0.0f, 0.0f); }
		}
	}
#else
	/* ------- 串口电流控制模式: 'B±电流(A)\n' → 目标Iq, 丢控超时保护 ------- */
	while(1)
	{
		if (TIM2_Flag)
		{
			TIM2_Flag = 0;

			/* 1. 立即输出上周期结果(Vd/Uq均来自电流环) */
			SetPhaseVoltage(vd_out, uq_out, angle_out);

			/* 2. 丢控保护: 递增超时计数器(饱和), 串口ISR归零 */
			if (Serial_Timeout_Cnt <= SERIAL_TIMEOUT_TICKS)
				Serial_Timeout_Cnt++;

			float iq_ref = (Serial_Timeout_Cnt > SERIAL_TIMEOUT_TICKS)
			               ? 0.0f                              /* 超时: 目标归零, 电机自由停转 */
			               : constrain(M1_Uq_Cmd, -IQ_LIMIT_BENCH, IQ_LIMIT_BENCH);

			/* 3. 采集+计算下周期: 电角度(1次I2C) → 电流(零矢量中心) → Id/Iq
			   → 双电流环: Id环(目标0)出Vd压交叉耦合, Iq环(目标命令)出Uq */
			angle_out = M1_electricAngle();
			GetPhaseCurrent(&Current_Sensor1);
			cal_IdIq(Current_Sensor1.I_a, Current_Sensor1.I_b, angle_out, &M1_Id_raw, &M1_Iq_raw);
			vd_out = M1_IdLoop();
			uq_out = M1_IqLoop(iq_ref);
			M1_Uq = uq_out;                     /* 遥测: Iq环输出电压 */
			M1_Vd = vd_out;

			SendDataPacket();
		}
	}
#endif
}
