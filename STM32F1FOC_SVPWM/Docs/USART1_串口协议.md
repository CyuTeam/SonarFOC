# SonarFOC 探头固件 USART1 串口协议（2026-11-30 版）

> 适用固件：STM32F1FOC_SVPWM（TEST_MODE=3 交付形态）
> 物理口：USART1 = PA9(TX)/PA10(RX)，**115200-8-N-1**
> 声呐 RS485 链路走 USART3（PB10/PB11），不在本文范围

---

## 1. 上行数据两种形态

USART1 上行流是**两类数据混流**，上位机按首字节区分：

| 形态 | 首字节 | 格式 | 内容 |
|---|---|---|---|
| **调试帧** | `0xA5` | `A5` + ASCII 文本整行(含结尾`\n`) + `5A` | 所有 `#` 开头的调试/状态打印、命令 ack、DRV 故障事件 |
| **CSV 遥测行** | 数字/`-`/`.` | 裸 ASCII，逗号分隔，`\n` 结尾，**无帧头帧尾** | 25Hz 周期遥测数据（VOFA+ 直读；2026-12-15 由 12.5Hz 上调，一行 40ms） |

### 1.1 调试帧格式

```
0xA5 | <ASCII文本，UTF-8/可打印字符，含结尾\n> | 0x5A
```

- 帧内全部为 ASCII（≤0x7F），**帧内不会出现 0xA5/0x5A 字节，无需转义**
- 一帧 = 一条完整打印行，帧长可变（无长度字段，靠 0x5A 收尾）
- 文本行本身仍以 `\n` 结尾（剥掉 A5/5A 后可直接当日志行显示）

### 1.2 解析建议（状态机）

```
逐字节:
  b == 0xA5        → 进入帧收集态
  帧收集态:
      b == 0x5A    → 帧完成，剥 A5/5A 得文本行，退出收集态
      否则          → 追加到帧缓冲
  非收集态:
      b == '\n'    → 当前累积为 CSV 行（列数/数值域校验，非法整行丢弃）
      否则          → 追加到 CSV 累积
```

**已知行为**：命令 ack 帧由串口中断即时发出，若此刻正有一行 CSV 异步发送中，ack 帧字节会**插进 CSV 行中间**（CSV 行被劈坏，ack 帧本身完整）。上位机对 CSV 行做合法性校验（8 列、数值域），劈坏的行直接丢弃——这是固件既定行为，不是传输出错。

---

## 2. 下行命令（文本，`\n` 或 `\r` 结尾，首字母大小写不敏感）

| 命令 | 功能 | 说明 |
|---|---|---|
| `B<电流>\n` | 设定目标 Iq 电流(A)，如 `B0.3` / `B-0.3` | 电流模式 |
| `V<转速>\n` | 设定目标转速(rpm)，如 `V10` / `V-10` | 速度模式；正=机械 count 增方向。**12-14 值语义与 485 速度值一致**：0=停转，1~20=对应 rpm，**21=开环转**（旁路速度/电流双环，8V 矢量 5rad/s 电角≈8.2rpm，`V-21`=反向），\|>21\|钳回 ±20 保号 |
| `F1\n` / `F0\n` | 摩擦包开/关 | F1=学习+查表+kick；F0=回退常数FF无kick（对照测试） |
| `W1\n` / `W0\n` | 角度纹波前馈开/关 | W1=按角度128bin表自学习前馈+应用（**opt-in**）；W0=学习冻结+应用旁路=纯PI+FF（**默认**，12-16两版台架未过关：反应型学习在黏滑边缘放大抽动，待gt重整定后按残余纹波数据再定改型或删除） |
| `zp\n` | 机械朝向零位标定+入库 | 整程阻塞~1s，期间手扶探头静止 |
| `fi\n` | 开环摩擦自辨识（已停用，留作底板） | 阻塞~15s |
| `gs\n` | 当前 RAM 增益(Kp/Ki/FF)+电零位入库 Flash | 阻塞~0.4s，电机制动 |
| `gc\n` | 清除 Flash 增益记录 | 下次开机回代码默认 |
| `gv\n` | RAM ↔ Flash 增益对照查看（只读） | |
| `gt\n` | **重装一条龙自动整定** | 零位校准+Kp/Ki整定+阶跃体检，阻塞~3-9min，勿中途断电 |

---

## 3. CSV 遥测行（25Hz，一行 40ms，裸文本；2026-12-15 由 12.5Hz 上调——圆盘上位机逐样本印记角分辨率翻倍）

```
Uq,Iq_raw,count,spd,iqcmd,Ia,Ib,Ic
```

| 列 | 单位 | 含义 |
|---|---|---|
| 1 | V | Uq：Iq 电流环输出电压 |
| 2 | A | Iq_raw：Iq 轴电流采样 |
| 3 | – | count：AS5600 编码器原始值 0~4095（单圈） |
| 4 | rpm | spd：测速（滑窗差分+LPF） |
| 5 | A | iqcmd：速度环输出 Iq 命令 |
| 6 | A | Ia 相电流（零矢量中心实测） |
| 7 | A | Ib 相电流（零矢量中心实测） |
| 8 | A | Ic 相电流（= −(Ia+Ib) 计算值） |

判读：转动时相电流列呈带状点云（25Hz 对电频率欠采样，看包络不看形状）；静息时应贴 0，偏离=零飘。

---

## 4. 上行调试打印全集（全部为 A5/5A 帧）

### 4.1 开机序列（上电后按序出现）

| 打印行 | 含义/判读 |
|---|---|
| `# mechzero: zero=<n> (flash ok, cal#<n>, spread=<n>)` | 机械零位 Flash 直读成功；zero=count零位，cal#=累计标定次数，spread=标定时静止度(count) |
| `# mechzero: NO RECORD -> zero=0 (send 'zp' to calibrate)` | 无记录/损坏，声呐角度上报退化为裸 count，需发 `zp` 标定 |
| `# gain: FLASH Kp=<k> Ki=<k> FF=<k> zero=<k>deg (cal#<n>) -- code defaults masked` | 增益+电零位 Flash 直读成功，代码默认被掩盖 |
| `# gain: NO RECORD -> code defaults (tune then send 'gt' or 'gs')` | 无记录，用代码默认增益，需整定 |
| `# zero v3: ests=<a>/<b>/<c> zero=<z> deg @<u>V` | 电零位三点校准结果（仅 M1_ZERO_CONST=0 且 Flash 无记录时出现）。判读：ests 三点互差>10°=校准不可信，重上电再校 |
| `# curr offset IA=<n> IB=<n> counts` | 电流采样零飘基线，静息时 IA/IB 列应围绕此值 |

### 4.2 命令 ack（收到命令后立即回）

| 打印行 | 触发 |
|---|---|
| `# zp: queued, hold probe still` | zp 已受理，保持探头静止 |
| `# fi: queued, ~15s sweep 5/10/15/20rpm both ways` | fi 已受理 |
| `# gs: queued, save live Kp/Ki/FF (~0.4s, motor brakes)` | gs 已受理，电机制动后写 Flash |
| `# gc: queued, erase record (code defaults on next boot)` | gc 已受理 |
| `# gt: queued, Kp(5turns)+Ki(10 turns)+step-verify, ~4-20min` | gt 已受理 |
| `<收到的命令原文>` | B/V 命令回显 |
| `# fric=1 learn+kick ON` / `# fric=0 ROLLBACK const-FF no-kick` | F1/F0 切换结果 |
| `Input format error` | 无法解析的命令 |

### 4.3 zp 标定结果

| 打印行 | 含义/判读 |
|---|---|
| `# zp: OK zero=<n> spread=<n>` | 标定成功已入库；spread=64样本圆极差(count)，越小越静止 |
| `# zp: REJECT moving (spread=<n>) -- wait stop, resend` | 静止校验不过（还在转/手抖），等停稳重发 |
| `# zp: FLASH FAIL (zero=<n> in RAM only, retry)` | RAM 零位已生效但持久化失败，重发 zp |

### 4.4 gs / gc / gv 结果

| 打印行 | 含义 |
|---|---|
| `# gain: RAM Kp=<k> Ki=<k> FF=<k> zero=<z> \| FLASH Kp=<k> Ki=<k> FF=<k> zero=<z> (cal#<n>)` | gv 对照（两栏不等=Flash 待更新） |
| `# gain: RAM Kp=... \| FLASH none` | gv：Flash 无记录 |
| `# gs: saved Kp=<k> Ki=<k> FF=<k> zero=<z>deg` | gs 入库成功 |
| `# gs: REJECT implausible Kp=<k> Ki=<k> FF=<k> -- tune first` | gs 拒存：Kp=0/NaN/出护栏（未整定） |
| `# gs: FLASH FAIL (values live in RAM only, retry)` | gs 写失败，重试 |
| `# gc: cleared (code defaults on next boot, RAM unchanged)` | gc 清除成功 |
| `# gc: FLASH FAIL (retry)` | gc 擦除失败 |
| `# gs/gc: ABORT drv-fault` | 驱动故障互锁，先排故 |

### 4.5 fi（已停用，保留打印）

| 打印行 | 含义 |
|---|---|
| `# fi: ABORT drv-fault` | 驱动故障中止 |
| `# fi: <±><rpm>rpm I=<i> F=<f>A d=<deg>deg ok/FAIL` | 单点拖测：方向/档速/试探电流/测得摩擦电流/转子位移角 |
| `# fi: done fail=<n> pos=<..> neg=<..>` | 汇总：失败点数 + 正反向4档摩擦电流表 |

### 4.6 gt 自动整定全流程（重装后唯一要做的事：发 `gt`）

**阶段0 电零位校准**

| 打印行 | 含义 |
|---|---|
| `# gt: start tgt=10rpm FF=0.130 dir=+1 : zero-cal 5V, Kp 0.003-1.00 (Iq cap 1.5A), Ki=Kp*3.0+silky` | 总起跑行（含本次整定的关键配置；dir=运行时 M1_DIR 真值自报，烧没烧对一眼可辨） |
| `# gt: zero calibrating 5V, motor steps (~4s)` | 三点对齐校准中，电机会步进 |
| `# zero v3: ests=<a>/<b>/<c> zero=<z> deg @5V (spread <n>deg)` | 校准结果+三点环形互差（同 4.1） |
| `# gt: ABORT zero-cal not credible (ests spread>10deg, rotor did not follow) -- check bus voltage/friction, nothing saved` | **12-12 起设门**：互差>10°=转子没跟上命令（拖不动/失步），zero 是废值直接中止不入库（此前"照跑靠 Kp 全 STALL 拦截"假设已被 12-12 飞转证伪）；查母线电压/机构摩擦 |

**阶段1 Kp 扫描（每档一行，Kp 从 0.003 起 ×1.35 递增至 1.0 封顶）**

| 打印行 | 含义/判读 |
|---|---|
| `# gt: Kp=<k> -> <n> turns PASS` | 该档匀速转满圈数无停滞 → 进入阶段2 |
| `# gt: Kp=<k> -> <n> turns STALL` | 停滞（\|rpm\|<1 持续 200ms），制动后试下一档 |
| `# gt: Kp=<k> -> <n> turns TIMEOUT` | 120s 未满圈数（爬得慢） |
| `# gt: Kp=<k> -> <n> turns SLOW` | **够快门（12-14 七修）**：圈数转满但耗时 >85s（平均 <7rpm）＝无 P 阻尼的蠕爬档，不算过，制动后升档重试（12-14 教训：Kp=0.003 蠕爬过 10 圈 → 后续 Ki 能转/不摆窗口为空，p2p 17rpm） |
| `# gt: Kp=<k> -> <n> turns RUNAWAY` + `# gt: ABORT runaway -- zero/DIR wrong (see ests line), nothing saved` | **飞转/倒转门（12-12 新增）**：\|转速\|>60rpm 或净倒走半圈=零位/方向级错误，整段中止不升 Kp 重试 |
| `# gt: FAIL no Kp passed 5 turns -- check zero/DIR/mechanics (top steps already at ~1.4A Iq ceiling)` | 全档失败：查零位/方向/机械/母线电压，不入库 |

**阶段2 Ki（现行=12-14 直算+丝滑门递升）**

```
# gt: Ki calc Kp*3.0 = <k> (skip sweep, silky raise next)
# gt: silky<n> Ki=<k> in=<ok>/<n> mE=<e> [<mn>..<mx>] <TAG>
```

- 12-12 直算（"先试效果"）：Kp 定案后 **Ki = Kp×3.0 直接活设**；12-14 六修追加**丝滑门递升**：10rpm 恒转每轮=WASH 3s 冲刷+测量窗 10s（≈10Hz 采样），**丝滑判据 = 窗内 |rpm−10|≤2rpm 的采样占比 ≥90%**（"转速基本都在目标转速左右"的程序化；占比门同时抓欠速出带与摆动出带）
- 不丝滑且**欠速主导**（mE<0，dwell/黏滑欠喂指纹）→ **Ki×2 活设重测**（顶格 0.5 收手）；**过速/摆动型**（mE≥0）不振——升 Ki 只会更糟，保持现值交阶段3 精调（×0.7 降 Ki 路径）处置；轮上限 4（实际 Ki 先顶格）
- `in=<ok>/<n>`=带内采样数/总数，`mE`=窗内误差均值 rpm（定升降向），`[<mn>..<mx>]`=窗内转速极值（人眼判摆幅）；`TAG`：`PASS`=丝滑收工；`RAISE -> <k2>`=欠速升档重测；`STOP(over/wobble) -> p3`=过速/摆型交阶段3；`CAPPED(under) -> p3`=顶格仍欠速（FF/摩擦失配嫌疑）；`RUNAWAY -- revert <k2>`=该档失稳回退最近稳值；`FAULT/FRIC -- keep`；`(stall)`=窗口因停滞提前断
- 比值依据：PI 并行式（`integ+=Ki·Ts·err`）下 Ki 单位=Kp/s，比值=1/Ti；史实定案对 Ki/Kp≈2.7~3.3（Ti≈0.33s，与阶跃响应同量级）
- 比值依据：PI 并行式（`integ+=Ki·Ts·err`）下 Ki 单位=Kp/s，比值=1/Ti；史实定案对 Ki/Kp≈2.7~3.3（Ti≈0.33s，与阶跃响应同量级）
- **回退模式**（`GT_KI_CALC=0` 重编译）：恢复双门连续活调扫描，每档一行：

```
# gt: Ki=<k> t=<s>s rev=<n> <TAG> | <洗牌后每圈平均转速rpm> [ | cnt=<c>/10: <瞬时样本rpm>] [ (stall)]
```

- 回退判据（12-11 圈基定案 + 12-12 双门）：**双门 AND**——洗牌圈（前 5 圈，integ 重建不计）走完后先过 **cnt 窗**（旧判据回归：0.08s 间隔独立计时采 10 个瞬时转速、0.8s 窗，其中 ≥10rpm 的个数 cnt 须∈[4,6]），再过**圈平均门**（连转 15 圈，第 6 圈起每圈平均转速都须落在 10±0.5rpm）；任一门败当场剪断该档
- 双门缘由（12-12 台架教训）：圈平均≈6s 低通会把秒级 dwell（时走时停慢走）抹平成带内平均——Ki=0.005 首档圈圈带内 PASS 而电机肉眼欠速；cnt 窗拿瞬时样本中位数定位中心速度，对此敏感，补圈平均盲区
- `TAG`：`PASS15`=15 圈全过+cnt 带内；`FAILcnt-lo`/`FAILcnt-hi`=cnt 窗内 <4 / >6 个样本≥目标；`FAILlo@<n>`/`FAILhi@<n>`=第 n 圈圈平均低于/高于带（首败圈号）；`LOCK`=锁死早断（停滞连续≥2s）；`TMO`=总超时圈不满
- `rev`=该档已完成圈数，`|` 后为逐圈平均转速序列（人眼判收敛/摆）；`cnt=<c>/10` 后为 0.8s 窗瞬时样本序列（采满 10 个才显示）
- `(stall)` = 该档期间发生过 ≥0.2s 停滞但已恢复（短暂粘滞已被圈平均吸收，只记录）
- 扫描模式 Ki 从 0.005 ×2 递增，几何二分收敛，升降向=首败门符号（cnt<4/FAILlo/LOCK=升，cnt>6/FAILhi=降）；扫描全程 FAIL 时：

| 打印行 | 判读 |
|---|---|
| `# gt: FAIL Ki -- Kp=<k> found, last Ki=<k>; always FAILlo/LOCK = FF short of friction, always FAILhi = check mechanics` | 恒 FAILlo/LOCK=FF欠摩擦（加FF）；恒 FAILhi=查机械 |

**阶段3 阶跃体检+精调（10→15→10rpm 阶跃，每周期一行 vfy）**

```
# gt: p3 step=+/-5rpm gates mE<=2.0 OSu<=3.0 OSd<=3.0 tick=<n>us (11s/cyc)
```
头部行：阶跃幅度、三道门限、**实测控制节拍 tick**（量化定论用）、周期时长。

```
# gt: vfy<n> Ki=<k> mE=<e> OSu=<o> OSd=<o> rt=<s> st=<s> p2p=<p> w=<f>Hz <TAG>
```

| 字段 | 含义 |
|---|---|
| `vfy<n>` | 体检周期序号（Ki 精调/试探各占一号） |
| `Ki=` | 本周期实测的 Ki |
| `mE` | 稳态误差均值 rpm（2s 窗 ~6000 样本均值；**\|mE\|>2 = Ki 欠/过**） |
| `OSu` | 上阶跃(10→15)峰值超调 rpm（>3 = Kp/Ki 过强） |
| `OSd` | 下阶跃(15→10)下冲 rpm（>3 = 积分退绕过深；**恒 4~6 属结构性，可放宽门**） |
| `rt` / `st` | 上升时间/最后离带时刻 s（参考） |
| `p2p` | 稳态窗峰峰 rpm（摆动幅度，只提示不进门） |
| `w` | 摆动频率 Hz（过零计数估计；≥1.5Hz 且 p2p≥4 = 测速滞后摆；任意频 p2p≥6 = 黏滑） |
| TAG | 见下表 |

| TAG | 含义 |
|---|---|
| `PASS` | 三门全过 |
| `FAIL(mE)` / `FAIL(OS)` / `FAIL(mE+OS)` | 哪道门超了（自动触发 Ki 精调） |
| `STALL` | 体检期间停滞 → 中止精调回退好值（仍入库） |
| `NORAISE` | 上阶跃没被执行（从未进入 15±2rpm 带）→ 查机械/零位，仍入库 |
| `TMO` / `FAULT` | 阶段3总超时 / 中途 DRV故障或摩擦包被开 |

精调过程行：

| 打印行 | 含义 |
|---|---|
| `# gt: tune r=<n> mE=<e> -> Ki <旧>-><新> (up/dn, J=<j>)` | 第 n 轮精调：按 mE 符号/超调类型升(up)或降(dn) Ki；J=归一化品质(≤1即PASS) |
| `# gt: worse J=<j>><j>+0.3 -> keep Ki=<k>` | 新 Ki 变差，回退上一轮 |
| `# gt: keep-best Ki=<k> J=<j>` | 收口装历史最优 Ki |
| `# gt: tune stop: Ki=<k> at UPPER/LOWER limit` | Ki 触护栏(0.5/0.0001)停 |

Kp 边际试探（仅精调 PASS 后）：

| 打印行 | 含义 |
|---|---|
| `# gt: probe Kp=<k> p2p=<p>(+<d>) ADOPT` | Kp×1.35 体检 PASS 且摆动没变差(+≤2) → 采纳（摩擦裕量） |
| `# gt: probe Kp=<k> p2p=<p>(+<d>) REJECT (keep <k>)` | 试探否决，回退原 Kp（多为测速滞后摆锤，属预期） |
| `# gt: probe skip (refine not passed)` | 精调没 PASS，跳过试探 |
| `# gt: probe skip (Kp cap 1.00)` | Kp 已到上限 |

收尾：

| 打印行 | 含义 |
|---|---|
| `# gt: p3 done Kp=<k> Ki=<k> (<n> cyc, <s>s)` | 阶段3汇总 |
| `# gt: SAVED Kp=<k> Ki=<k> FF=<k> zero=<z>deg (boot reads this)` | **全部入库成功**，下次开机直读 |
| `# gt: FLASH FAIL (Kp=<k> Ki=<k> live in RAM) -- retry 'gs'` | 入库失败，RAM 值仍在，补发 `gs` |
| `# gt: ABORT drv-fault` | 驱动故障，未整定 |
| `# gt: ABORT send 'F0' first (kick breaks stalls, masks the Kp test)` | 摩擦包开着，先发 `F0` |

**gt 期间同时发裸 CSV**（25Hz；gt 判据全链独立计时，不数 CSV 行）——阶跃跟随波形直接在 VOFA+ 里看。

### 4.7 运行期事件

| 打印行 | 含义 |
|---|---|
| `DRV FAULT` | 驱动 nFAULT 沿（声呐链路占用时静默不发） |
| `DRV OK` | 故障恢复沿 |

---

## 5. 典型时序示例（重装后完整 gt 一轮）

```
A5 "# gt: queued, Kp(10turns)+Ki calc+silky-raise+step-verify, ~2-7min\n" 5A
A5 "# gt: start tgt=10rpm FF=0.130 dir=+1 : zero-cal 5V, Kp 0.003-1.00 (Iq cap 1.5A), Ki=Kp*3.0+silky\n" 5A
A5 "# gt: zero calibrating 5V, motor steps (~4s)\n" 5A
A5 "# zero pt0: cnt=1234->1236 est=-3->-3\n" 5A
A5 "# zero pt1: cnt=1429->1431 est=-5->-4\n" 5A
A5 "# zero pt2: cnt=1626->1624 est=3->3\n" 5A
A5 "# zero v3: ests=-3/-5/3 zero=131.0 deg @5V (spread 2deg)\n" 5A
A5 "# gt: Kp=0.0030 -> 0.0 turns STALL\n" 5A
A5 "# gt: Kp=0.0041 -> 0.0 turns STALL\n" 5A
A5 "# gt: Kp=0.0055 -> 10.0 turns PASS\n" 5A
A5 "# gt: Ki calc Kp*3.0 = 0.0165 (skip sweep, silky raise next)\n" 5A
A5 "# gt: silky1 Ki=0.0165 in=71/100 mE=-1.20 [7.1..11.0] RAISE -> 0.0330\n" 5A
A5 "# gt: silky2 Ki=0.0330 in=95/100 mE=-0.10 [9.0..11.2] PASS\n" 5A
A5 "# gt: p3 step=+/-5rpm gates mE<=2.0 OSu<=3.0 OSd<=3.0 tick=338us (11s/cyc)\n" 5A
A5 "# gt: vfy1 Ki=0.0330 mE=-0.6 OSu=1.2 OSd=0.8 rt=0.4 st=0.9 p2p=2.1 w=1.5Hz PASS\n" 5A
A5 "# gt: probe Kp=0.0074 p2p=2.4(+0.3) ADOPT\n" 5A
A5 "# gt: p3 done Kp=0.0074 Ki=0.0330 (2 cyc, 22s)\n" 5A
A5 "# gt: margin Kp*1.35 Ki*1.20 -> Kp=0.0100 Ki=0.0396\n" 5A
A5 "# gt: SAVED Kp=0.0100 Ki=0.0396 FF=0.130 zero=131.0deg (boot reads this)\n" 5A
```

（期间穿插裸 CSV 行：`3.12,0.31,2048,9.8,0.14,0.30,-0.15,-0.15` 样式）
