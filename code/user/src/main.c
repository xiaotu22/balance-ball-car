/*********************************************************************************************************************
* 循迹 PID 联调固件（2026-07-28，卡A04，A06 后恢复版）
* 架构：七路灰度 pos（-3~+3，左负右正）→ 循迹外环 PD → 差速修正 → 速度内环 PI（双轮）→ motor_set
* 编码器：状态机四倍频软解码（A02 补充卡方案，抗耦合毛刺），左 A=B10 B=B9，右 A=B11 B=B7
*         每圈 1560 脉冲；ENC_x_SIGN 定案双 +1（A06 实测改案：R 通道前进即为正，不取负）
* 定时器：PIT_G0 10ms 编码器采样；PIT_G7 10ms 控制环（自检完成后才启动）
* 调参：UART0 收 `x=123\n`（p=SPD_KP i=SPD_KI d=LINE_KP e=LINE_KD b=BASE_RPM），立即生效并回显
* LOST 策略（A04 补充，方形道必需）：丢线保持——LOST 时按丢线瞬间 pos 分档：弯道(|pos|>=1.5)冻结 duty/积分续行 ≤LOST_HOLD_MS(450)，开出赛道/拎走立即停车，
*           超时仍丢线才停车清积分；打印 LOST 带已保持毫秒数
* 双参数档（A04 补充2，方/弧双赛道）：增益两套（0=方形 1=弧线），串口 m 切档、p/i/d/e 改当前档；
*           弯道自动减速 target = BASE - SLOW_KP*|pos|（下限 BASE 的 40%），SLOW_KP 串口 s
* pos EMA（A04 补充3，治台阶舞）：pos_f = pos_f*6/10 + pos*4/10（POS_EMA_NEW 可调），
*           控制环 P/D/SLOW_KP/打印全用 pos_f；LOST 判定走原始 Σv 不滤波
* 非线性转向（A04 补充5，直道软弯道狠）：diff = KP*pos/100 + KQ*pos*|pos|/10000 + KD*dpos/100，
*           KQ 串口 q（双档），diff 满舵限幅 ±DIFF_MAX(80)rpm
* 堵转保护（A04 补充6）：|duty|≥3000 且 |rpm|≤5 持续 1000ms → 该侧断电刹车清积分，每秒打印一次；
*           LOST 后找回线或 b=0 人工复位自动解除
* 目标速度斜坡（A04 补充7，治一卡一卡）：公共基准 base 按 ±RAMP_STEP(rpm/10ms，串口 r) 爬/滑，
*           转向 diff 不平滑保持即时；上电从 0 柔启动；LOST 停车期间 base_smooth 同步滑到 0
* A14 钉低电平：该脚与蜂鸣器同脚，禁止翻转心跳（全程保持低）
* 传感器源（卡A09）：LINE_SRC_6CH=1 幻尔六路 I2C 模块（0x5C，SCL=B8 SDA=B26，权重 ±5 均值 ×30
*           → ±150，与现环门槛 80/弯丢线判 150 同量纲）；=0 原七路 ADC（留档不删）
*           卡A10 B案：LINE_6CH_INTERP=1 亚灯插值（黑响应 max(0,analog-学习阈值) 加权，pos 连续
*           治台阶脉冲感；阈值开机读模块 0x18，未学习/读取失败自动回退数字加权版）
* 开机流程：白底校准 3s（带病 offset 直接 CAL FAIL 停机）→ 3s 准备 → 电机极性自检（各 +3000 转 1s
*           打印编码器符号）→ 进控制环。增益全 0 = 安全态（duty 恒 0，刹车）
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "motor.h"
#include "servo.h"
#include "sensor_6ch.h"
#include "comm.h"                               // K230 视觉下行帧
#include "qmm01.h"                              // QMM01/CY-Z 串口陀螺仪

// 视觉 PID 纯净测试模式：=1 只跑 servo+视觉，不初始化电机/编码器/循迹；=0 完整整车
#define VISION_TEST_MODE    ( 0 )

#define LED_PIN         ( A14 )                 // 与蜂鸣器同脚：只初始化钉低，禁止翻转

// ====== 调参区（起步参数已给，串口 p/i/d/e/b/m/s 现场改；双参数档：0=方形档 1=弧线档）======
#define GAIN_SET_NUM    ( 2 )
static volatile int32 SPD_KP[GAIN_SET_NUM]  = {20, 12};   // 速度内环 P（台架定案；串口 p，改当前档）：m1_v1 定案 12（低速稳球档）
static volatile int32 SPD_KI[GAIN_SET_NUM]  = {1, 1};     // 速度内环 I（串口 i；已加条件积分+限幅100，台架验证零振荡）
static volatile int32 SPD_KD[GAIN_SET_NUM]  = {25, 25};    // 速度内环 D（串口 v，measurement 微分）：m=0=25 压高速超调（m0_v3 定案）/ m1_v1=25 抑低速过弯抖动
static volatile int32 LINE_KP[GAIN_SET_NUM] = {15, 10};   // 循迹外环 P（串口 d）：m0_v6.1 定案 15（v6=10，带重救弯 authority 不够）
static volatile int32 LINE_KD[GAIN_SET_NUM] = {20, 12};    // 循迹外环 D（串口 e，改当前档）：m=0=20 压入弯尖峰 / m1_v3=12 进一步压出弯回中震荡
static volatile int32 LINE_KQ[GAIN_SET_NUM] = {6, 0};     // 循迹外环二次项（串口 q，改当前档）：m=0=6 中段早转 / m=1=0 恒速纯P
#define DIFF_MAX        ( 120 )                 // 满舵限幅 rpm（10s 冲刺：b>150 高速转向差速需求大，80 不够）
static volatile int32 BASE_RPM[GAIN_SET_NUM] = {220, 120};  // 基准速度（串口 b，改当前档）：m0_vFinal=220 / m1_v4重车版=120 直弯同速
static volatile int32 SLOW_KP[GAIN_SET_NUM]  = {0, 0};   // 弯道比例预减速（串口 s，改当前档）：双档均 0=恒速流不预减速（m0_v2 起）
static volatile int32 RAMP_STEP = 6;                     // 目标速度斜坡步长 rpm/10ms（串口 r）：m0_vFinal=6（600rpm/s）暴力起步
static volatile int32 FF_RAMP_PERIOD = 2;                // 弯道前馈缓坡周期（串口 h，单位 10ms/步）：m0_vFinal=2（200ms/步）
static volatile uint8 gain_set = 0;                     // 当前参数档（串口 m=0/1）：默认 m0 速度档
static volatile int32 CORNER_RPM[GAIN_SET_NUM] = {220, 120};  // 弯道安全速（串口 c，改当前档）：m0_vFinal=220 / m1_v4重车版=120 与直道同速
static volatile uint8 in_corner = 0;                    // 弯道标志：1=弯中（目标 CORNER_RPM），0=直线
static volatile uint16 corner_ms = 0, exit_ms = 0;      // 进/出弯确认计时（迟滞）
#define LOST_HOLD_MS    ( 450 )                 // 弯道丢线保持时长：LOST 后冻结 duty/积分续行，超时仍丢线才停车
#define LOST_CORNER_POS ( 150 )                 // 弯道判定阈值(|pos|x100)：丢线瞬间 pos 超此值按弯道保持，否则立即停
#define SLOW_MIN_PCT    ( 40 )                  // （已弃用，比例减速被弯道识别替代）
#define CORNER_POS_TH   ( 80 )                 // 进弯阈值 |pos|x100>=1.0
#define EXIT_POS_TH     ( 60 )                  // 出弯阈值 |pos|x100<=0.6
#define CORNER_MS       ( 30 )                  // 进弯确认时长 ms
#define EXIT_MS         ( 100 )                 // 出弯确认时长 ms
// ============================================================================

// ---------- 视觉→舵机闭环（卡 B07：静止调球位）----------
#define VISION_AGE_MAX      ( 300 )             // 视觉帧超 300ms 不用，防掉线乱摆
static volatile int32 SERVO_KP = -1400;         // 视觉 PID P 增益（2026-08-01 新杆定案：-1600 震荡/-1200 偏慢，-1400 最快稳定档），串口 a 调
static volatile int32 SERVO_KI = -20;           // 条件慢积分（|err|<60px 才积，上限3000→±40us 磨死区；负号同 KP 方向），串口 j 调
static volatile int32 SERVO_KD = -18000;        // 视觉 PID D 增益（新杆定案：一摆到位钉 ±4px；D 噪声换收尾速度的甜点），串口 k 调
static volatile int32 SERVO_MID_VISION = 1726;  // 视觉闭环舵机中位（落地精标：钉±1px；换场地/掰杆后须串口 o 重标），串口 o 标定
static volatile int32 VISION_TARGET_ERR = 0;    // 目标误差（像素或 cm），串口 l 调；默认 0=目标就是视觉中点
static volatile int32 STICTION_KICK = 0;        // 静摩擦破粘脉冲（定案 0=退役：条件慢积分已取代，kick 致抖），串口 Z 调
static volatile int32 DELTA_LIMIT   = 250;      // 视觉 PID 输出限幅（us，远目标段；新杆定案 250 远端拉球 authority），串口 G 调
static volatile int32 DELTA_NEAR    = 180;      // 视觉 PID 近目标限幅（us，|err|<60 段，稳停防过冲），串口 H 调
static volatile int32 DITHER_PX     = 0;        // 抗静摩擦颤振幅度（px，中点锚定时目标方波，0=关闭），串口 D 调
static volatile int32 DITHER_MS     = 500;      // 颤振半周期 ms（目标 ±DITHER_PX 切换间隔），串口 U 调
static volatile int32 KP_NEAR       = -1400;    // 近段 KP（定案=远段同值，纯净单增益；旧 -400 弱近段会粘 ±2cm），串口 N 调
static volatile int32 KP_NEG_SCALE  = 100;      // 负方向 KP 放大倍数 %（定案 100=对称），串口 E 调
// ---------- 题3（2026-08-01 重写版：五次多项式轨迹 + PD 跟踪，按题纸原文从零设计）----------
// 题意：小车静止，球从中心 O -> +5cm（到达后折返）-> -5cm 稳定；总时长 ≤5s，±5cm 处误差 ≤1cm
// 物理：凹槽球 ≈ 双积分器 x¨ = β·θ（θ=摆杆倾角，舵机脉宽→倾角近似线性）
// 方法：rest-to-rest 五次多项式参考轨迹 s(τ)=10τ³-15τ⁴+6τ⁵（两端速度/加速度=0，到位末速≈0，
//       天然满足"到达后折返"与"稳定"），PD 跟踪（D 项追参考速度）+ 参考加速度前馈（默认 0）
// 标定：球放 O 发 3=7 记零点 ERR_O；球放 +5cm 发 3=8 记比例 PX_CM → 两侧目标像素自动算出
static volatile int32 T3_KP        = 1200;   // 跟踪 P（毫 us/px：delta_us = (KP·e + KD·ev)/1000），串口 L 调
static volatile int32 T3_KD        = 24000;  // 跟踪 D（毫 us per px/frame；定案 24000：过中线即重刹，段2 摆回阻尼），串口 R 调
static volatile int32 T3_KFF       = 300;    // 参考加速度前馈（定案 300≈峰值 100µs；400/800/1200 均饱和甩球），串口 Y 调
static volatile int32 T3_KI        = 20;     // 条件积分（毫 us per px·拍，|e|<T3_KI_BAND 才积；磨过静摩擦到位），串口 I 调
static volatile int32 T3_VEL_NEW   = 5;      // 球速 LPF 新值权重 ×0.1（1~10，越大越灵），串口 M 调
static volatile int32 T3_T1_MS     = 1000;   // [已退役] 段1闭环版轨迹时长（段1 已改开环 bang-bang），串口 P 已改派 T3_VMAX
static volatile int32 T3_T2_MS     = 1800;   // 段2 +5->-5cm 轨迹时长 ms（定案 1800：1600 到达过冲 -201 锁太慢），串口 Q 调
static volatile int32 T3_DELTA_MAX = 450;    // 输出限幅 us（绕中位 ±；定案 450，齿条物理限位 1300/2500 内），串口 W 调
static volatile int32 T3_ERR_O     = 0;      // O 点视觉 err px（硬定 0：屏中心 320）
static volatile int32 T3_PX_CM     = 26;     // 像素比例 px/cm（硬定 26：+5cm 在 x=450，(450-320)/5=26）
static volatile int32 T3_TGT_P5    = 130;    // +5cm 目标 err px（硬定：屏 x=450，450-320=+130）
static volatile int32 T3_TGT_N5    = -130;   // -5cm 目标 err px（硬定：屏 x=190，190-320=-130）
// 段1开环 bang-bang（小土定案 2026-08-01：固定倾角固定时长，重复性优先于闭环跟踪；段2 仍闭环）
static volatile int32 T3_OL_ACC    = -260;   // 段1加速倾角增量 us（硬定 -260：当前杆冲程比原 -250 略大一点），串口 O 调
static volatile int32 T3_OL_BRK    = 250;    // 段1刹车倾角增量 us（正=反向制动），串口 B 调
static volatile int32 T3_OL_TA_MS  = 400;    // 加速时长 ms，串口 S 调
static volatile int32 T3_OL_TB_MS  = 300;    // 刹车时长 ms，串口 T 调
static volatile int32 T3_VMAX      = 10;     // 段2限速 px/frame（超速即满刹：过中线必刹，治 -5 刹不住），串口 P 调
// ---------- 题4：匀速行驶球稳（起步1.5s拉到60rpm，锚定PID全程在线）----------
static volatile uint8  t4_run = 0;           // 0=空闲 1=题4运行中
static volatile uint32 t4_t0 = 0;            // 题4起跑时刻（1.5s匀加速用）
static volatile int32  t4_target_rpm = 60;   // 目标匀速 rpm（写死60）
static volatile uint8  t3_run = 0;           // 0=空闲（锚定 PID 接管舵机）1=题3运行中（本模块独占舵机）
static volatile uint8  t3_state = 0;         // 1=O->+5  2=+5->-5  3=-5保持
static volatile uint32 t3_t0 = 0;            // 本次起跑时刻（comm 1ms 时基）
static volatile uint32 t3_seg0 = 0;          // 当前段起始时刻
static volatile int32  t3_ref0 = 0;          // 当前段参考起点 px（=切段瞬间实测位，轨迹连续）
static volatile int32  t3_ref = 0;           // 当前参考位置 px（打印用）
static volatile int32  t3_x = 0;             // 最新球位 err px（打印用）
static volatile int32  t3_vel = 0;           // 球速估计 px/frame（打印用）
static volatile uint32 t3_inband0 = 0;       // 进到位带起始时刻，0=不在带内
static volatile int32  t3_extreme = 0;       // 段1 极端位置 err px（评审判 +5cm 到达误差用）
static volatile uint32 t3_reach_ms = 0;      // 首次进 +5 带时刻（相对 t0）
#define T3_BAND_X100    ( 60 )               // 到位带 ±0.60cm（×100 cm，随 PX_CM 折算 px）
#define T3_INBAND1_MS   ( 200 )              // +5 侧：带内持续 200ms 认定"到达"（题意"到达后折返"）
#define T3_INBAND2_MS   ( 300 )              // -5 侧：带内持续 300ms 认定"稳定"
#define T3_VEL_STILL    ( 3 )                // 到位低速门限 px/frame（≈静止）
#define T3_SEG1_TIMEOUT ( 800 )              // 段1 轨迹走完后到位宽限 ms（超时强制折返）
#define T3_SEG2_TIMEOUT ( 1000 )             // 段2 轨迹走完后到位宽限 ms（超时进保持）
#define T3_LOST_ABORT   ( 1500 )             // 视觉连丢此时长 ms： abort 回中位
#define T3_KI_BAND      ( 60 )               // 条件积分：|e|<60px 才积（远段不积，防冲刺段积分饱和）
#define T3_KI_MAX       ( 3000 )             // 积分限幅 px·拍（满幅贡献 KI·3000/1000=60us@KI20，够破粘不致极限环）
#define T3_VEL_CLAMP    ( 80 )               // 球速估计钳位 px/frame（≈2m/s 物理上限，防视觉跳帧污染 KD）
#define SERVO_KI_MAX        ( 3000 )            // 条件慢积分限幅（锚定：j=20 满幅 60us 磨死区；题3 复用同逻辑）
#define SERVO_KI_MIN        ( -3000 )
// ---------- 编码器 ----------
#define ENC_L_A         ( B10 )
#define ENC_L_B         ( B9  )
#define ENC_R_A         ( B11 )
#define ENC_R_B         ( B7  )
#define ENC_PPR         ( 1560 )                // 每圈脉冲：13 x 30 x 4 倍频
#define ENC_L_SIGN      ( +1 )                  // 定案（A06 实测）：前进计正
#define ENC_R_SIGN      ( +1 )                  // 定案（A06 实测改案）：前进计正，不取负

// ---------- 循迹传感器源 ----------
#define LINE_SRC_6CH    ( 1 )                   // 1=幻尔六路 I2C 模块（B8/B26），0=原七路 ADC（留档不删）
#define SENSOR_6CH_POS_SIGN ( +1 )              // 六路 pos 方向：线在右应为正，反了改 -1
#define SENSOR_6CH_SCALE    ( 30 )              // 数字权重均值(-5..+5)×30 → ±150（门槛 80 / 弯丢线判 150 同量纲）
#define LINE_6CH_INTERP   ( 1 )                 // 卡A10 B案：1=模拟量亚灯插值（pos 连续，治台阶脉冲感），0=数字状态加权
#define S6_DSUM_MIN       ( 400 )               // 插值版黑响应总量下限（线性 d 量纲）：低于此值按丢线帧
#define S6_D_DEADZONE     ( 300 )               // 黑响应死区：analog-thr 再扣 300，压白底串扰（ch2 白底残留 ~300）
#define LINE_POS_BIAS     ( 50 )                // 顺时针写死（H题规则）：跟踪零点左偏 0.5，直道线压 ch2/ch3，
                                              // 右弯余量从 ±1.5 扩到净 +2.0；左弯余量收窄（顺时针用不到）
#define S6_TAPE6_RUN      ( 3 )                 // ch6+≥3路 连续触发帧数：≥3 帧(30ms) 判终点胶带/冲出，高速压胶带更易触发

// ---------- 七路灰度（LINE_SRC_6CH=0 时启用）----------
#define IR_CH_NUM       ( 7 )
#define IR_CAL_MS       ( 3000 )
#define IR_CAL_STEP_MS  ( 50 )
#define IR_CAL_MAX      ( 1000 )                // 白底 offset 上限，超限 = 校准时压线，带病不上岗
#define IR_FILTER_CNT   ( 5 )
#define IR_LOST_SUM     ( 300 )                 // Σv 低于此值判丢线
#define LOST_DEBOUNCE_CNT ( 10 )                // 丢线防抖：连续 10 帧都丢才认（单帧 glitch 无视，≈10~30ms）
#define IR_POS_SIGN     ( +1 )                  // pos 物理左负右正；装法反了改 -1
static volatile int32 POS_EMA_NEW[GAIN_SET_NUM] = {7, 7};  // pos EMA 新值权重 ×0.1（串口 f，改当前档）：m=0=7 快反应压入弯尖峰 / m1_v5=7 保留响应不拖泥
static volatile int32 DIFF_LPF_NUM[GAIN_SET_NUM] = {9, 8}; // 转向 diff 低通新值权重 ×0.1（串口 g，改当前档）：m=0=9 近乎即时 / m1_v5=8 比最大滞后稍灵，过弯更跟手
static volatile int32 FF_CORNER_DIFF[GAIN_SET_NUM] = {25, 10};  // 弯道前馈差速 rpm（串口 n，改当前档）：m0_v6 定案 25 / m1_v1=10 小前馈+柔和位置环，抑摆动保过弯

// ---------- 控制环 ----------
#define PIT_ENC_TIMER   ( PIT_TIM_G0 )
#define PIT_CTRL_TIMER  ( PIT_TIM_G7 )
#define PIT_STOP_TIMER  ( PIT_TIM_G6 )          // 外挂定时停车中断：独立计时，不占用控制环
#define PIT_PERIOD_MS   ( 10 )

#define DUTY_RUN_MAX    ( 8000 )                // 运行 duty 限幅（10s 冲刺：6000 卡在 rpm150，抬到 8000 探 rpm200；满速 350 物理顶）
#define DUTY_SLEW       ( 200 )                 // 每 10ms duty 最大变化量（防猛冲）
#define INTEG_MAX       ( 100 )                 // 积分限幅（台架定案：500 等效摆幅过大打出极限环，100 翻不了船）
#define INTEG_ERR_GATE  ( 15 )                  // 条件积分门限：|err|>15rpm 时积分冻结不增（防大误差段疯长）

#define STALL_MS        ( 1000 )                // 堵转判定时长：条件持续这么久才锁定
#define STALL_DUTY      ( 3000 )                // 堵转条件：|duty| ≥ 此值
#define STALL_RPM       ( 5 )                   //           且 |rpm| ≤ 此值（给了劲却不转 = 卡死）

#define SELFCHK_DUTY    ( 3000 )

#if !LINE_SRC_6CH                               // 七路 ADC 版留档：六路启用时不编，防 unused 警告
static const adc_pin_enum ir_adc[IR_CH_NUM] = {
    ADC1_CH5_B18, ADC1_CH4_B17, ADC1_CH2_A17, ADC1_CH1_A16,
    ADC0_CH6_B20, ADC0_CH4_B25, ADC0_CH3_A24,
};
static const int8 ir_w[IR_CH_NUM] = {-3, -2, -1, 0, 1, 2, 3};
static uint16 ir_offset[IR_CH_NUM] = {0};
#endif

// delta[旧状态][新状态]，合法正交步进 ±1，非法跳变 = 0 丢弃；状态 = (A<<1)|B
static const int8 enc_delta[4][4] = {
    {  0,  +1,  -1,  0 },
    { -1,   0,   0, +1 },
    { +1,   0,   0, -1 },
    {  0,  -1,  +1,  0 },
};
static volatile uint8 enc_l_state = 0;
static volatile uint8 enc_r_state = 0;

volatile int32 enc_l_raw  = 0;
volatile int32 enc_r_raw  = 0;
volatile int32 enc_l_10ms = 0;
volatile int32 enc_r_10ms = 0;
volatile int32 enc_l_total = 0;
volatile int32 enc_r_total = 0;

static volatile int32 line_pos_x100 = 0;        // 加权位置 ×100（-300~+300）
static volatile uint8 line_lost = 1;
static volatile int32 lost_hold_ms = 0;         // LOST 已保持毫秒数，打印用
static volatile int32 lost_hold_limit = 0;      // 本次 LOST 的保持上限：弯道=LOST_HOLD_MS，开出赛道/拎走=0（立即停）
static volatile uint8  lost_cnt = 0;            // 连续丢线帧计数（防抖用）
static volatile uint8  line_hold = 0;           // 全黑通过帧标志（压启停胶带/黑块）：期间限速 HOLD_CRUISE_RPM，防盲加速冲线

#define HOLD_CRUISE_RPM ( 80 )                  // 全黑通过帧限速：发车压胶带低速摸过去，出带再恢复加速

#if LINE_SRC_6CH
static volatile uint16 s6_analog_dbg[6] = {0};  // 六路模拟量缓存，500ms 打印排查用
static volatile uint8  s6_state_dbg = 0;        // 六路数字状态缓存
static volatile uint8  s6_n_dbg = 0;            // 触发通道数（丢线判据），排障打印用
static uint16 s6_thr[6] = {0};                  // 六路学习阈值（开机读模块，插值归一化基准）
static uint8  s6_thr_valid = 0;                 // 阈值有效标志：0=未读到/未学习 → 回退数字加权版
#endif

static volatile int32 ctrl_duty_l = 0;          // 控制环当前输出，打印用
static volatile int32 ctrl_duty_r = 0;
static volatile uint8 stall_l_flag = 0;         // 堵转锁定（主循环读，每秒提示；ISR 里不清屏打印）
static volatile uint8 stall_r_flag = 0;

// 串口启动状态机：x=1 触发后进入等待胶带模式，检测到胶带后 2s 倒计时起跑
#define RUN_STATE_IDLE      ( 0 )
#define RUN_STATE_WAIT_TAPE ( 1 )               // 等待起始胶带，最多 10s
#define RUN_STATE_COUNTDOWN ( 2 )               // 已检测到胶带，2s 倒计时
#define RUN_STATE_RUNNING   ( 3 )               // 电机启动，正常跑
static volatile uint8  g_run_state = RUN_STATE_IDLE;
static volatile int32  g_run_timer_ms = 0;
static volatile uint32 g_run_stop_ms = 8000;    // m0_vFinal 定案 PIT 停车时间 8.00s
#define RUN_WAIT_TAPE_MS    ( 10000 )           // 等待胶带超时 10s
#define RUN_COUNTDOWN_MS    ( 2000 )            // 检测到胶带后倒计时 2s

#if LINE_SRC_6CH
//-------------------------------------------------------------------------------------------------------------------
// 启动位置检查：只有在起始黑胶带上（连续 >=3 路黑 持续多帧）才允许起跑
// 普通赛道黑线宽 1.8cm，通常最多连续 2 路黑；5cm 起始胶带可覆盖连续 3~6 路
// 要求连续 5 帧（50ms）都满足，防止左右平移时的过渡毛刺误判
//-------------------------------------------------------------------------------------------------------------------
#define START_TAPE_MIN_CONSEC   ( 3 )           // 最少连续黑通道数
#define START_TAPE_MIN_FRAMES   ( 5 )           // 连续满足帧数（10ms/帧）

static uint8 is_on_start_tape (void)
{
    static uint8 ok_cnt = 0;
    uint8 st, cnt, max_cnt, i;
    if(line_lost) { ok_cnt = 0; return 0; }     // 丢线时清零
    st = s6_state_dbg;
    cnt = 0;
    max_cnt = 0;
    for(i = 0; i < 6; i++)
    {
        if(st & (1 << i))
        {
            cnt++;
            if(cnt > max_cnt) max_cnt = cnt;
        }
        else
        {
            cnt = 0;
        }
    }
    if(START_TAPE_MIN_CONSEC <= max_cnt)
    {
        if(START_TAPE_MIN_FRAMES <= ++ok_cnt) return 1;
    }
    else
    {
        ok_cnt = 0;
    }
    return 0;
}
#endif

static volatile char  cmd_buf[16];              // 串口调参行缓冲
static volatile uint8 cmd_len = 0;
static volatile uint8 cmd_ready = 0;

//-------------------------------------------------------------------------------------------------------------------
// 编码器：任一脚边沿触发后重读 (A,B) 合成新状态，查表累加；毛刺跳变查表得 0 被丢弃
//-------------------------------------------------------------------------------------------------------------------
static void enc_l_update (void)
{
    uint8 new_state = (uint8)((gpio_get_level(ENC_L_A) << 1) | gpio_get_level(ENC_L_B));
    enc_l_raw  += enc_delta[enc_l_state][new_state];
    enc_l_state = new_state;
}

static void enc_r_update (void)
{
    uint8 new_state = (uint8)((gpio_get_level(ENC_R_A) << 1) | gpio_get_level(ENC_R_B));
    enc_r_raw  += enc_delta[enc_r_state][new_state];
    enc_r_state = new_state;
}

void enc_l_a_callback (uint32 event, void *ptr) { enc_l_update(); }
void enc_l_b_callback (uint32 event, void *ptr) { enc_l_update(); }
void enc_r_a_callback (uint32 event, void *ptr) { enc_r_update(); }
void enc_r_b_callback (uint32 event, void *ptr) { enc_r_update(); }

//-------------------------------------------------------------------------------------------------------------------
// PIT_G0 10ms：编码器采样（PRIMASK 临界区取 raw 清零，符号统一到前进为正）
// 无 LED 心跳：A14 与蜂鸣器同脚，翻转会响
//-------------------------------------------------------------------------------------------------------------------
void pit_enc_callback (uint32 event, void *ptr)
{
    uint32 primask = __get_PRIMASK();
    __disable_irq();
    int32 l = enc_l_raw;
    enc_l_raw = 0;
    int32 r = enc_r_raw;
    enc_r_raw = 0;
    __set_PRIMASK(primask);

    l *= ENC_L_SIGN;
    r *= ENC_R_SIGN;

    enc_l_10ms  = l;
    enc_l_total += l;
    enc_r_10ms  = r;
    enc_r_total += r;
}

//-------------------------------------------------------------------------------------------------------------------
// PIT_G7 10ms：双层控制环
// 外环 PD：diff = (LINE_KP*pos + LINE_KD*dpos)/100（pos 是 ×100 定点）
// 内环增量 PI：duty += SPD_KP*err + SPD_KI*∫err，err = target - 实测 rpm
// duty 钳 0~DUTY_RUN_MAX（循迹不允许反转，也避免 ISR 里触发 motor_set 的换向延时）
//-------------------------------------------------------------------------------------------------------------------
static int32 base_smooth = 0;                   // 目标速度斜坡状态：上电从 0 爬升，天然柔启动（文件作用域，便于待机清零）

void pit_ctrl_callback (uint32 event, void *ptr)
{
    static int32 pos_prev = 0;
    static int32 integ_l = 0, integ_r = 0;
    static int32 stall_cnt_l = 0, stall_cnt_r = 0;
    static int32 run_ms = 0;                    // 起步后已运行时间
    int32 pos = line_pos_x100;
    int32 diff = 0, target_l = 0, target_r = 0;
    int32 err_l = 0, err_r = 0, new_l = 0, new_r = 0;
    int32 rpm_l = 0, rpm_r = 0;

    // 串口启动状态机处理
    if(RUN_STATE_IDLE == g_run_state)           // 待机：强制停车
    {
        ctrl_duty_l = 0;
        ctrl_duty_r = 0;
        integ_l = 0;
        integ_r = 0;
        stall_cnt_l = 0;
        stall_cnt_r = 0;
        stall_l_flag = 0;
        stall_r_flag = 0;
        base_smooth = 0;                        // 待机时斜坡状态归零，防止下一圈启动前冲
        motor_set(MOTOR_CH_L, 0);
        motor_set(MOTOR_CH_R, 0);
        pos_prev = pos;
        run_ms = 0;
        return;
    }
    if(RUN_STATE_WAIT_TAPE == g_run_state)      // 等待起始胶带模式
    {
        motor_set(MOTOR_CH_L, 0);
        motor_set(MOTOR_CH_R, 0);
        stall_l_flag = 0;                       // 进入等待/倒计时即解除历史堵转锁定，防止 x=1 后再起跑被旧 stall 钳住
        stall_r_flag = 0;
        g_run_timer_ms += PIT_PERIOD_MS;
        if(is_on_start_tape())
        {
            g_run_state = RUN_STATE_COUNTDOWN;
            g_run_timer_ms = 0;
            printf("tape detected, countdown %d ms...\r\n", RUN_COUNTDOWN_MS);
        }
        else if(RUN_WAIT_TAPE_MS <= g_run_timer_ms)
        {
            g_run_state = RUN_STATE_IDLE;
            g_run_timer_ms = 0;
            printf("start TIMEOUT: no tape in %d ms\r\n", RUN_WAIT_TAPE_MS);
        }
        pos_prev = pos;
        run_ms = 0;
        return;
    }
    if(RUN_STATE_COUNTDOWN == g_run_state)      // 2s 倒计时
    {
        motor_set(MOTOR_CH_L, 0);
        motor_set(MOTOR_CH_R, 0);
        stall_l_flag = 0;
        stall_r_flag = 0;
        g_run_timer_ms += PIT_PERIOD_MS;
        if(RUN_COUNTDOWN_MS <= g_run_timer_ms)
        {
            g_run_state = RUN_STATE_RUNNING;
            g_run_timer_ms = 0;
            printf("run=1 (GO)\r\n");
        }
        pos_prev = pos;
        run_ms = 0;
        return;
    }

    if(line_lost)                               // 丢线保持：LOST_HOLD_MS 内冻结 duty/积分续行（过断线/直角），超时停车清积分
    {
        stall_l_flag = 0;                       // LOST = 冲出赛道/被捡车：堵转锁定同步解除，放回线上即恢复
        stall_r_flag = 0;
        stall_cnt_l  = 0;
        stall_cnt_r  = 0;
        lost_hold_ms += PIT_PERIOD_MS;
        if(lost_hold_limit < lost_hold_ms)
        {
            ctrl_duty_l = 0;
            ctrl_duty_r = 0;
            integ_l = 0;
            integ_r = 0;
            if(0 < base_smooth)                 // 停车期间 base_smooth 同步滑到 0，防找回线时目标猛冲
            {
                base_smooth -= (RAMP_STEP < base_smooth) ? RAMP_STEP : base_smooth;
            }
            motor_set(MOTOR_CH_L, 0);
            motor_set(MOTOR_CH_R, 0);
        }
        pos_prev = pos;
        return;
    }
    lost_hold_ms = 0;
    run_ms += PIT_PERIOD_MS;                    // 起步计时：前 300ms 限制 diff 抑冲

    // 题4：匀速直行（跳过循迹，锚定 PID 在下方主循环仍在线）
    if(t4_run)
    {
        if(0 == t4_t0) { t4_t0 = comm_get_ms(); }
        uint32 ela = comm_get_ms() - t4_t0;
        if(ela < 1500)                          // 1.5s 匀加速到 60rpm
        {
            base_smooth = 60 * (int32)ela / 1500;
        }
        else
        {
            base_smooth = 60;
        }
        target_l = base_smooth;
        target_r = base_smooth;

        rpm_l = enc_l_10ms * 100 * 60 / ENC_PPR;
        rpm_r = enc_r_10ms * 100 * 60 / ENC_PPR;
        err_l = target_l - rpm_l;
        err_r = target_r - rpm_r;
        if((INTEG_ERR_GATE > err_l) && (-INTEG_ERR_GATE < err_l)) { integ_l += err_l; } else { integ_l = 0; }
        if((INTEG_ERR_GATE > err_r) && (-INTEG_ERR_GATE < err_r)) { integ_r += err_r; } else { integ_r = 0; }
        if(INTEG_MAX < integ_l) { integ_l = INTEG_MAX; }
        if(-INTEG_MAX > integ_l) { integ_l = -INTEG_MAX; }
        if(INTEG_MAX < integ_r) { integ_r = INTEG_MAX; }
        if(-INTEG_MAX > integ_r) { integ_r = -INTEG_MAX; }
        new_l = SPD_KP[gain_set] * err_l + SPD_KI[gain_set] * integ_l;
        new_r = SPD_KP[gain_set] * err_r + SPD_KI[gain_set] * integ_r;
        if(DUTY_SLEW < (new_l - ctrl_duty_l)) { new_l = ctrl_duty_l + DUTY_SLEW; }
        if(-DUTY_SLEW > (new_l - ctrl_duty_l)) { new_l = ctrl_duty_l - DUTY_SLEW; }
        if(DUTY_SLEW < (new_r - ctrl_duty_r)) { new_r = ctrl_duty_r + DUTY_SLEW; }
        if(-DUTY_SLEW > (new_r - ctrl_duty_r)) { new_r = ctrl_duty_r - DUTY_SLEW; }
        if(DUTY_RUN_MAX < new_l) { new_l = DUTY_RUN_MAX; }
        if(-DUTY_RUN_MAX > new_l) { new_l = -DUTY_RUN_MAX; }
        if(DUTY_RUN_MAX < new_r) { new_r = DUTY_RUN_MAX; }
        if(-DUTY_RUN_MAX > new_r) { new_r = -DUTY_RUN_MAX; }
        ctrl_duty_l = new_l;
        ctrl_duty_r = new_r;
        motor_set(MOTOR_CH_L, ctrl_duty_l);
        motor_set(MOTOR_CH_R, ctrl_duty_r);
        return;
    }

    {
        uint8  gs = gain_set;                   // 本拍固定用同一档，防切档瞬间半新半旧
        int32  spd_kp = SPD_KP[gs], spd_ki = SPD_KI[gs];
        int32  line_kp = LINE_KP[gs], line_kd = LINE_KD[gs], line_kq = LINE_KQ[gs];
        int32  base_eff = 0, pos_abs = (0 > pos) ? -pos : pos;

        // 非线性转向：diff = KP*pos/100 + KQ*pos*|pos|/10000 + KD*dpos/100（rpm）
        // KQ=5、pos=300 时二次项 45rpm——直道（小 pos）软、弯道（大 pos）狠
        // （弯道伺服定目标案已否决：环路靠 pos→0 自平衡找转弯半径，强加 setpoint 会把平衡点推出窗外）
        diff = line_kp * pos / 100 + line_kq * pos * pos_abs / 10000 + line_kd * (pos - pos_prev) / 100;
        pos_prev = pos;
        if(DIFF_MAX < diff) diff = DIFF_MAX;
        if(-DIFF_MAX > diff) diff = -DIFF_MAX;
        {                                       // 钢球丝滑化（A10）：diff 低通（新值 DIFF_LPF_NUM/10，串口 g 1~10 越大越灵，默认 7≈滞后5ms）
            static int32 diff_f = 0;
            diff_f = (diff_f * (10 - DIFF_LPF_NUM[gs]) + diff * DIFF_LPF_NUM[gs]) / 10;
            diff = diff_f;
        }
        {                                           // 弯道前馈缓坡（m1_v3）：消除进弯阶跃，300ms 内从 0 爬到 n
            static int32 ff_corner_ramp = 0;
            static uint8 ff_ramp_cnt = 0;
            int32 ff_target = (in_corner && (0 < pos)) ? FF_CORNER_DIFF[gs] : 0;
            if(++ff_ramp_cnt >= FF_RAMP_PERIOD)     // h*10ms 更新一次 ramp，默认 3=300ms 爬到 n=10
            {
                ff_ramp_cnt = 0;
                if(ff_corner_ramp < ff_target)
                {
                    ff_corner_ramp += 1;
                    if(ff_corner_ramp > ff_target) ff_corner_ramp = ff_target;
                }
                else if(ff_corner_ramp > ff_target)
                {
                    ff_corner_ramp -= 1;
                    if(ff_corner_ramp < ff_target) ff_corner_ramp = ff_target;
                }
            }
            diff += ff_corner_ramp;
            if(DIFF_MAX < diff) diff = DIFF_MAX;
            if(-DIFF_MAX > diff) diff = -DIFF_MAX;
        }

        base_eff = in_corner ? CORNER_RPM[gs] : BASE_RPM[gs];   // 弯道识别：进弯降安全速，出弯顶满速

        // 起步线性加速：前 350ms 目标速度从 0 线性爬到 base_eff，防起步前冲
        if(run_ms < 350)
        {
            base_eff = base_eff * run_ms / 350;
            diff = diff * run_ms / 350;                         // 同步柔化转向 diff，避免起步瞬间大 pos 导致猛拧
        }
        if(line_hold && (HOLD_CRUISE_RPM < base_eff))       // 全黑通过帧（压启停胶带）：限速防盲加速冲线
        {
            base_eff = HOLD_CRUISE_RPM;
        }
        base_eff -= SLOW_KP[gs] * ((0 < pos) ? pos : 0) / 100;  // 比例预减速（顺时针写死：只右弯 pos>0 生效，直道左晃不误收油）
        if((BASE_RPM[gs] * 2 / 5) > base_eff)               // 下限 BASE 的 40%
        {
            base_eff = BASE_RPM[gs] * 2 / 5;
        }

        // 弯道判定（迟滞防抖动）：|pos|>=1.0 持续50ms 进弯；<=0.6 持续100ms 出弯；中间带保持
        if(CORNER_POS_TH <= pos_abs)
        {
            if(CORNER_MS <= ++corner_ms) in_corner = 1;
        }
        else if(EXIT_POS_TH >= pos_abs)
        {
            if(EXIT_MS <= ++exit_ms) in_corner = 0;
        }

        // 目标速度斜坡：公共基准一律按 ±RAMP_STEP(rpm/10ms) 爬升/下滑，变速滑行治一卡一卡
        // 转向 diff 不平滑，保持即时响应
        {
            int32 delta = base_eff - base_smooth;
            if(RAMP_STEP < delta) delta = RAMP_STEP;
            if(-RAMP_STEP > delta) delta = -RAMP_STEP;
            base_smooth += delta;
        }

        target_l = base_smooth + diff;          // pos 负 = 线在左 → 左轮减速右轮加速，差速左拐
        target_r = base_smooth - diff;
        if(0 > target_l) target_l = 0;
        if(0 > target_r) target_r = 0;

        rpm_l = enc_l_10ms * 6000 / ENC_PPR;
        rpm_r = enc_r_10ms * 6000 / ENC_PPR;
        err_l = target_l - rpm_l;
        err_r = target_r - rpm_r;

        if(INTEG_ERR_GATE >= ((0 > err_l) ? -err_l : err_l))    // 条件积分：小误差才累积，大误差段冻结
        {
            integ_l += err_l;
        }
        if(INTEG_ERR_GATE >= ((0 > err_r) ? -err_r : err_r))
        {
            integ_r += err_r;
        }
        if(INTEG_MAX < integ_l) integ_l = INTEG_MAX;
        if(-INTEG_MAX > integ_l) integ_l = -INTEG_MAX;
        if(INTEG_MAX < integ_r) integ_r = INTEG_MAX;
        if(-INTEG_MAX > integ_r) integ_r = -INTEG_MAX;

        new_l = ctrl_duty_l + spd_kp * err_l + spd_ki * integ_l;
        new_r = ctrl_duty_r + spd_kp * err_r + spd_ki * integ_r;
        {                                       // 速度环 D（measurement 微分，串口 v）：rpm 上窜即收 duty，压转速振荡（小土点单）
            static int32 rpm_l_prev = 0, rpm_r_prev = 0;
            new_l -= SPD_KD[gs] * (rpm_l - rpm_l_prev);
            new_r -= SPD_KD[gs] * (rpm_r - rpm_r_prev);
            rpm_l_prev = rpm_l;
            rpm_r_prev = rpm_r;
        }
    }

    if(DUTY_RUN_MAX < new_l) new_l = DUTY_RUN_MAX;
    if(0 > new_l) new_l = 0;
    if(DUTY_RUN_MAX < new_r) new_r = DUTY_RUN_MAX;
    if(0 > new_r) new_r = 0;

    if(DUTY_SLEW < (new_l - ctrl_duty_l)) new_l = ctrl_duty_l + DUTY_SLEW;
    if(DUTY_SLEW < (ctrl_duty_l - new_l)) new_l = ctrl_duty_l - DUTY_SLEW;
    if(DUTY_SLEW < (new_r - ctrl_duty_r)) new_r = ctrl_duty_r + DUTY_SLEW;
    if(DUTY_SLEW < (ctrl_duty_r - new_r)) new_r = ctrl_duty_r - DUTY_SLEW;

    // 堵转保护（双轮独立）：|duty|≥STALL_DUTY 且 |rpm|≤STALL_RPM 持续 STALL_MS → 该侧断电刹车清积分
    // 恢复：LOST 后找回线（捡车放回，LOST 分支已清标志）或 b=0 人工复位
    if(0 == BASE_RPM[gain_set])
    {
        stall_l_flag = 0;
        stall_r_flag = 0;
        stall_cnt_l  = 0;
        stall_cnt_r  = 0;
    }
    if((STALL_DUTY <= new_l) && (STALL_RPM >= ((0 > rpm_l) ? -rpm_l : rpm_l)))
    {
        stall_cnt_l += PIT_PERIOD_MS;
    }
    else
    {
        stall_cnt_l = 0;
    }
    if((STALL_DUTY <= new_r) && (STALL_RPM >= ((0 > rpm_r) ? -rpm_r : rpm_r)))
    {
        stall_cnt_r += PIT_PERIOD_MS;
    }
    else
    {
        stall_cnt_r = 0;
    }
    if(STALL_MS <= stall_cnt_l)
    {
        stall_l_flag = 1;
    }
    if(STALL_MS <= stall_cnt_r)
    {
        stall_r_flag = 1;
    }
    if(stall_l_flag)
    {
        new_l = 0;
        integ_l = 0;
    }
    if(stall_r_flag)
    {
        new_r = 0;
        integ_r = 0;
    }

    ctrl_duty_l = new_l;
    ctrl_duty_r = new_r;
    motor_set(MOTOR_CH_L, (int16)new_l);
    motor_set(MOTOR_CH_R, (int16)new_r);
}

//-------------------------------------------------------------------------------------------------------------------
// PIT_G1 外挂定时停车中断：与控制环完全独立，只计时和关电机，不影响主循环
//-------------------------------------------------------------------------------------------------------------------
void pit_stop_callback(uint32 event, void *ptr)
{
    static uint32 stop_ms = 0;
    (void)event;
    (void)ptr;

    if(RUN_STATE_RUNNING == g_run_state)
    {
        stop_ms += PIT_PERIOD_MS;
        if((0 < g_run_stop_ms) && (g_run_stop_ms <= stop_ms))
        {
            printf("PIT stop: %u ms\r\n", (unsigned int)stop_ms);
            g_run_state = RUN_STATE_IDLE;
            g_run_timer_ms = 0;
            motor_enable(0);            // 硬件关断电机，双保险
            stop_ms = 0;
        }
    }
    else
    {
        stop_ms = 0;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// UART0 RX 回调：攒一行置标志，主循环解析（ISR 里不解析）
// 注意：本回调先于逐飞助手接收处理执行，读走的字节助手协议看不到（A04 不用助手，无影响）
//-------------------------------------------------------------------------------------------------------------------
void tuning_rx_callback (uint32 event, void *ptr)
{
    uint8 b = 0;
    if(UART_INTERRUPT_STATE_RX != event)
    {
        return;
    }
    if(cmd_ready)
    {
        return;                                 // 上行没取走就丢（助手 handler 会兜底读走 FIFO）
    }
    if(!uart_query_byte(UART_0, &b))
    {
        return;
    }
    if(('\r' == b) || ('\n' == b))
    {
        if(0 != cmd_len)
        {
            cmd_buf[cmd_len] = '\0';
            cmd_ready = 1;
        }
    }
    else if(15 > cmd_len)
    {
        cmd_buf[cmd_len++] = (char)b;
    }
    else
    {
        cmd_len = 0;                            // 超长作废，防越界
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 主循环解析 `x=123`：p/i/d/e/b 对应五个调参量，改完回显
//-------------------------------------------------------------------------------------------------------------------
static void tuning_parse (void)
{
    char buf[16];
    uint8 i = 0;
    int32 val = 0;
    uint32 primask = 0;

    if(!cmd_ready)
    {
        return;
    }
    primask = __get_PRIMASK();                  // 拷贝期间屏蔽，防 ISR 改缓冲
    __disable_irq();
    for(i = 0; i < 16; i++)
    {
        buf[i] = cmd_buf[i];
    }
    cmd_len = 0;
    cmd_ready = 0;
    __set_PRIMASK(primask);

    if('w' == buf[0])                           // 舵机步进：w+ / w-（±10µs），标定边调边看机械
    {
        if('+' == buf[1])
        {
            servo_set_us(servo_get_us() + 10);
        }
        else if('-' == buf[1])
        {
            servo_set_us(servo_get_us() - 10);
        }
        else
        {
            printf("bad cmd (want w+ / w-)\r\n");
            return;
        }
        printf("servo us=%d\r\n", servo_get_us());
        return;
    }
    if('K' == buf[0])                           // I2C 总线扫描（六路模块排障用）
    {
        sensor_6ch_i2c_scan();
        return;
    }
    if('z' == buf[0])                           // QMM01 角度清零（静止时用）
    {
        qmm01_zero();
        printf("qmm01 zero sent (keep still)\r\n");
        return;
    }
    if('y' == buf[0])                           // QMM01 零偏校准（静止，约 2s）
    {
        qmm01_calib();
        printf("qmm01 calib sent (keep still for 2s)\r\n");
        return;
    }
    if('=' != buf[1])
    {
        printf("bad cmd (want x=123)\r\n");
        return;
    }
    {
        int32 sign = 1;
        i = 2;
        if('-' == buf[i])
        {
            sign = -1;
            i++;
        }
        for(; ('0' <= buf[i]) && ('9' >= buf[i]); i++)
        {
            val = val * 10 + (buf[i] - '0');
        }
        val = val * sign;
    }
    switch(buf[0])
    {
        case 'p':   SPD_KP[gain_set]  = val; break;
        case 'i':   SPD_KI[gain_set]  = val; break;
        case 'v':   SPD_KD[gain_set]  = val; break;   // 速度环 D（measurement 微分）
        case 'n':   FF_CORNER_DIFF[gain_set] = val; break;   // 弯道前馈差速（先看轮子后看循迹）
        case 'd':   LINE_KP[gain_set] = val; break;
        case 'e':   LINE_KD[gain_set] = val; break;
        case 'q':   LINE_KQ[gain_set] = val; break;
        case 'b':   BASE_RPM[gain_set] = val; break;
        case 's':   SLOW_KP[gain_set]  = val; break;
        case 'c':   CORNER_RPM[gain_set] = val; break;
        case 'r':   RAMP_STEP = val; break;
        case 'h':                                   // 弯道前馈缓坡周期（单位 10ms/步）
            if(1 > val) { val = 1; }
            if(100 < val) { val = 100; }
            FF_RAMP_PERIOD = val;
            break;
        case 'f':                                   // pos 滤波 ×0.1（1~10，越大越灵）
            if(1 > val) { val = 1; }
            if(10 < val) { val = 10; }
            POS_EMA_NEW[gain_set] = val;
            break;
        case 'g':                                   // 转向 diff 滤波 ×0.1（1~10，越大越灵）
            if(1 > val) { val = 1; }
            if(10 < val) { val = 10; }
            DIFF_LPF_NUM[gain_set] = val;
            break;
        case 'a':                                   // 视觉 PID P 增益（us/像素或 us/cm），a=0 关闭视觉伺服
            SERVO_KP = val;
            printf("SERVO_KP = %d\r\n", SERVO_KP);
            return;
        case 'j':                                   // 视觉 PID I 增益
            SERVO_KI = val;
            printf("SERVO_KI = %d\r\n", SERVO_KI);
            return;
        case 'k':                                   // 视觉 PID D 增益
            SERVO_KD = val;
            printf("SERVO_KD = %d\r\n", SERVO_KD);
            return;
        case 'Z':                                   // 静摩擦破粘脉冲幅度（us），大写 Z 避免与 qmm01 的 z 冲突
            STICTION_KICK = val;
            printf("STICTION_KICK = %d\r\n", STICTION_KICK);
            return;
        case 'G':                                   // 视觉 PID 输出限幅 us（远目标段）
            DELTA_LIMIT = val;
            printf("DELTA_LIMIT = %d\r\n", DELTA_LIMIT);
            return;
        case 'H':                                   // 视觉 PID 近目标限幅 us（|err|<60 段）
            DELTA_NEAR = val;
            printf("DELTA_NEAR = %d\r\n", DELTA_NEAR);
            return;
        case 'D':                                   // 抗静摩擦颤振幅度 px（0=关闭）
            DITHER_PX = val;
            printf("DITHER_PX = %d\r\n", DITHER_PX);
            return;
        case 'U':                                   // 颤振半周期 ms
            DITHER_MS = val;
            printf("DITHER_MS = %d\r\n", DITHER_MS);
            return;
        case 'N':                                   // 近段 KP（|err|<60）
            KP_NEAR = val;
            printf("KP_NEAR = %d\r\n", KP_NEAR);
            return;
        case 'E':                                   // 负方向 KP 放大倍数 %（100=对称）
            KP_NEG_SCALE = val;
            printf("KP_NEG_SCALE = %d\r\n", KP_NEG_SCALE);
            return;
        case 'L':                                   // 题3：跟踪 P（毫 us/px）
            T3_KP = val;
            printf("T3_KP = %d\r\n", T3_KP);
            return;
        case 'I':                                   // 题3：条件积分（毫 us per px·拍，|e|<60 才积）
            T3_KI = val;
            printf("T3_KI = %d\r\n", T3_KI);
            return;
        case 'O':                                   // 题3[开环段1]：加速倾角增量 us（负=往+err加速）
            T3_OL_ACC = val;
            printf("T3_OL_ACC = %d\r\n", T3_OL_ACC);
            return;
        case 'B':                                   // 题3[开环段1]：刹车倾角增量 us（正=反向制动）
            T3_OL_BRK = val;
            printf("T3_OL_BRK = %d\r\n", T3_OL_BRK);
            return;
        case 'S':                                   // 题3[开环段1]：加速时长 ms
            T3_OL_TA_MS = val;
            printf("T3_OL_TA_MS = %d\r\n", T3_OL_TA_MS);
            return;
        case 'T':                                   // 题3[开环段1]：刹车时长 ms
            T3_OL_TB_MS = val;
            printf("T3_OL_TB_MS = %d\r\n", T3_OL_TB_MS);
            return;
        case 'R':                                   // 题3：跟踪 D（毫 us per px/frame）
            T3_KD = val;
            printf("T3_KD = %d\r\n", T3_KD);
            return;
        case 'Y':                                   // 题3：参考加速度前馈（毫 us per px/ms^2）
            T3_KFF = val;
            printf("T3_KFF = %d\r\n", T3_KFF);
            return;
        case 'M':                                   // 题3：球速 LPF ×0.1（1~10 越大越灵）
            if(1 > val) { val = 1; }
            if(10 < val) { val = 10; }
            T3_VEL_NEW = val;
            printf("T3_VEL_NEW = %d\r\n", T3_VEL_NEW);
            return;
        case 'P':                                   // 题3[段2限速器]：速度上限 px/frame（超速满刹）
            T3_VMAX = val;
            printf("T3_VMAX = %d\r\n", T3_VMAX);
            return;
        case 'Q':                                   // 题3：段2 +5->-5cm 轨迹时长 ms
            T3_T2_MS = val;
            printf("T3_T2_MS = %d\r\n", T3_T2_MS);
            return;
        case 'W':                                   // 题3：输出限幅 us（绕中位 ±）
            T3_DELTA_MAX = val;
            printf("T3_DELTA_MAX = %d\r\n", T3_DELTA_MAX);
            return;
        case 'X':                                   // 题3：+5cm 目标 err px（直设覆盖标定值；方向反了用负值）
            T3_TGT_P5 = val;
            printf("T3_TGT_P5 = %d\r\n", T3_TGT_P5);
            return;
        case 'F':                                   // 题3：-5cm 目标 err px
            T3_TGT_N5 = val;
            printf("T3_TGT_N5 = %d\r\n", T3_TGT_N5);
            return;
        case 'V':                                   // 题3：像素比例 px/cm（直设覆盖标定值）
            if(1 > val) { val = 1; }
            T3_PX_CM = val;
            T3_TGT_P5 = T3_ERR_O + 5 * T3_PX_CM;
            T3_TGT_N5 = T3_ERR_O - 5 * T3_PX_CM;
            printf("T3_PX_CM = %d -> tgt %+d/%+d\r\n", T3_PX_CM, T3_TGT_P5, T3_TGT_N5);
            return;
        case '3':                                   // 题3：3=1 启动 / 3=0 收工 / 3=7 标O点 / 3=8 标+5cm / 3=9 查标定
            if(1 == val)
            {
                int16 v_err0 = 0; uint8 v_st0 = 0; uint32 v_ag0 = 0;
                if(!(comm_get_vision(&v_err0, &v_st0, &v_ag0) && (2 == v_st0) && (v_ag0 < VISION_AGE_MAX)))
                {
                    printf("T3 REFUSED: no valid vision frame (check K230/UART)\r\n");
                    return;
                }
                t3_run = 1;
                t3_state = 1;
                t3_t0 = comm_get_ms();
                t3_seg0 = t3_t0;
                t3_ref0 = v_err0;                       // 轨迹起点=当前实测位（球不一定正好在 O）
                t3_ref = t3_ref0;
                t3_x = v_err0;
                t3_vel = 0;
                t3_inband0 = 0;
                t3_extreme = v_err0;
                t3_reach_ms = 0;
                printf("T3 start: x0=%+d -> tgt %+d -> %+d (T1=%d T2=%d)\r\n",
                       t3_ref0, T3_TGT_P5, T3_TGT_N5, T3_T1_MS, T3_T2_MS);
            }
            else if(0 == val)
            {
                t3_run = 0;
                t3_state = 0;
                t3_inband0 = 0;
                servo_set_us((uint16)SERVO_MID_VISION);     // 收工回水平中位
                printf("T3 stop (mid %d)\r\n", SERVO_MID_VISION);
            }
            else if(7 == val)                           // 标定 O 点：球放中心 O，记录当前 err
            {
                int16 v_err0 = 0; uint8 v_st0 = 0; uint32 v_ag0 = 0;
                if(comm_get_vision(&v_err0, &v_st0, &v_ag0) && (2 == v_st0) && (v_ag0 < VISION_AGE_MAX))
                {
                    T3_ERR_O = v_err0;
                    T3_TGT_P5 = T3_ERR_O + 5 * T3_PX_CM;
                    T3_TGT_N5 = T3_ERR_O - 5 * T3_PX_CM;
                    printf("T3 calib O: err=%+d -> tgt %+d/%+d\r\n", T3_ERR_O, T3_TGT_P5, T3_TGT_N5);
                }
                else { printf("T3 calib O FAIL: no valid frame\r\n"); }
            }
            else if(8 == val)                           // 标定 +5cm：球放杆身 +5 刻度，自动算比例和方向（含相机装反情形）
            {
                int16 v_err0 = 0; uint8 v_st0 = 0; uint32 v_ag0 = 0;
                if(comm_get_vision(&v_err0, &v_st0, &v_ag0) && (2 == v_st0) && (v_ag0 < VISION_AGE_MAX))
                {
                    int32 ds = (int32)v_err0 - T3_ERR_O;        // 带符号：+5 刻度相对 O 的像素偏移
                    int32 d  = (0 > ds) ? -ds : ds;
                    if(10 > d) { printf("T3 calib +5 FAIL: d=%d px too small (do 3=7 first, then +5cm)\r\n", d); }
                    else
                    {
                        T3_PX_CM  = d / 5;
                        T3_TGT_P5 = v_err0;                     // +5 目标=实测点（方向自动）
                        T3_TGT_N5 = T3_ERR_O - ds;              // -5 目标=镜像点
                        printf("T3 calib +5: err=%+d -> PX_CM=%d tgt %+d/%+d\r\n", v_err0, T3_PX_CM, T3_TGT_P5, T3_TGT_N5);
                    }
                }
                else { printf("T3 calib +5 FAIL: no valid frame\r\n"); }
            }
            else if(9 == val)
            {
                printf("T3 calib: O=%+d PX_CM=%d tgt %+d/%+d | OL acc=%d brk=%d ta=%d tb=%d | KP=%d KD=%d KFF=%d KI=%d VEL_NEW=%d T2=%d W=%d mid=%d\r\n",
                       T3_ERR_O, T3_PX_CM, T3_TGT_P5, T3_TGT_N5, T3_OL_ACC, T3_OL_BRK, T3_OL_TA_MS, T3_OL_TB_MS,
                       T3_KP, T3_KD, T3_KFF, T3_KI, T3_VEL_NEW, T3_T2_MS, T3_DELTA_MAX, SERVO_MID_VISION);
            }
            return;
        case 'l':                                   // 视觉目标误差（像素或 cm），默认 0
            VISION_TARGET_ERR = val;
            printf("VISION_TARGET_ERR = %d\r\n", VISION_TARGET_ERR);
            return;
        case 'C':                                   // 调试：向 K230 发上行模式帧 $C（交叉验证 B15->IO4 链路；C=1 切循迹 C=2 切找球）
            comm_send_mode((uint8)val, 0, 0);
            printf("C frame sent mode=%d\r\n", val);
            return;
        case 'o':                                   // 视觉闭环舵机中位（标定摆杆水平；题3同样用此中位）
            if(SERVO_ABS_MAX_US < val) { val = SERVO_ABS_MAX_US; }
            if(SERVO_ABS_MIN_US > val) { val = SERVO_ABS_MIN_US; }
            SERVO_MID_VISION = val;
            printf("SERVO_MID = %d us\r\n", SERVO_MID_VISION);
            return;
        case 'u':
            servo_set_us((uint16)val);          // 舵机直设脉宽（标定用），超界由 servo.c 钳位
            printf("servo us=%d\r\n", servo_get_us());
            return;
        case '4':                                   // 题4：4=1 启动匀速直行 / 4=0 停车
            if(1 == val)
            {
                int16 v_err0 = 0; uint8 v_st0 = 0; uint32 v_ag0 = 0;
                if(!(comm_get_vision(&v_err0, &v_st0, &v_ag0) && (2 == v_st0) && (v_ag0 < VISION_AGE_MAX)))
                {
                    printf("T4 REFUSED: no vision\r\n");
                    return;
                }
                t4_run = 1;
                t4_t0 = 0;                              // 重置1.5s匀加速计时
                g_run_state = RUN_STATE_RUNNING;
                g_run_timer_ms = 0;
                motor_enable(1);
                pit_enable(PIT_CTRL_TIMER);
                pit_enable(PIT_STOP_TIMER);
                printf("T4 start: target=60 rpm, ramp 1.5s\r\n");
            }
            else
            {
                t4_run = 0;
                g_run_state = RUN_STATE_IDLE;
                g_run_timer_ms = 0;
                motor_enable(0);
                printf("T4 stop\r\n");
            }
            return;
        case 'x':                                   // 串口启动/停车：x=1 进入等待胶带模式，x=0 强制停车
            if(0 == val)
            {
                g_run_state = RUN_STATE_IDLE;
                g_run_timer_ms = 0;
                motor_enable(0);                    // 最高优先级：硬件层强制刹车
                pit_disable(PIT_CTRL_TIMER);        // 终极保险：直接关闭 10ms 控制环中断
                pit_disable(PIT_STOP_TIMER);        // 同时关闭外挂停车中断
                printf("run=0 (idle, PIT OFF)\r\n");
            }
            else
            {
                motor_enable(1);                    // 允许电机响应
                g_run_state = RUN_STATE_WAIT_TAPE;
                g_run_timer_ms = 0;
                pit_enable(PIT_CTRL_TIMER);         // 重新打开控制环中断
                pit_enable(PIT_STOP_TIMER);         // 重新打开外挂停车中断
                printf("start WAIT: place on tape within %d ms\r\n", RUN_WAIT_TAPE_MS);
            }
            return;
        case 'm':
            if(GAIN_SET_NUM <= val)
            {
                printf("bad set (want m=0 or m=1)\r\n");
                return;
            }
            gain_set = (uint8)val;
            break;
        case 't':                                   // 外挂定时停车时间（ms）：x=1启动后跑够t毫秒即停，t=0禁用
            g_run_stop_ms = (uint32)val;
            printf("PIT stop time = %u ms (0=disable)\r\n", (unsigned int)g_run_stop_ms);
            return;
        default:    printf("unknown param '%c'\r\n", buf[0]); return;
    }
    printf("set=%d | p=%d i=%d v=%d d=%d e=%d q=%d | b=%d s=%d r=%d c=%d f=%d g=%d n=%d h=%d\r\n",
           gain_set, SPD_KP[gain_set], SPD_KI[gain_set], SPD_KD[gain_set], LINE_KP[gain_set], LINE_KD[gain_set],
           LINE_KQ[gain_set], BASE_RPM[gain_set], SLOW_KP[gain_set], RAMP_STEP, CORNER_RPM[gain_set], POS_EMA_NEW[gain_set], DIFF_LPF_NUM[gain_set], FF_CORNER_DIFF[gain_set], FF_RAMP_PERIOD);
}

#if !LINE_SRC_6CH                               // 七路 ADC 版留档：六路启用时不编，防 unused 警告
//-------------------------------------------------------------------------------------------------------------------
// 白底校准：3 秒均值；任一路 offset 超限 = 校准时压线，停机提示重新上电（带病不上岗）
//-------------------------------------------------------------------------------------------------------------------
static void ir_calibrate (void)
{
    uint32 sum[IR_CH_NUM] = {0};
    uint8  i = 0;
    uint16 n = 0;
    uint16 rounds = IR_CAL_MS / IR_CAL_STEP_MS;

    printf("calibrating white base %d ms, keep sensors OFF the line!\r\n", IR_CAL_MS);
    for(n = 0; n < rounds; n++)
    {
        for(i = 0; i < IR_CH_NUM; i++)
        {
            sum[i] += adc_mean_filter_convert(ir_adc[i], IR_FILTER_CNT);
        }
        system_delay_ms(IR_CAL_STEP_MS);
    }
    for(i = 0; i < IR_CH_NUM; i++)
    {
        ir_offset[i] = (uint16)(sum[i] / rounds);
    }
    printf("offset:");
    for(i = 0; i < IR_CH_NUM; i++)
    {
        printf(" %4d", ir_offset[i]);
    }
    printf("\r\n");

    // 赛道上启动允许压线：白底参考取"白通道"均值，压线通道借用白底参考值
    // 只有白通道 <3 路（≥5 路全黑，学不到白底）才真正停机
    uint8  white_cnt = 0;
    uint32 white_sum = 0;

    for(i = 0; i < IR_CH_NUM; i++)
    {
        if(IR_CAL_MAX > ir_offset[i])
        {
            white_cnt++;
            white_sum += ir_offset[i];
        }
    }
    if(3 > white_cnt)
    {
        printf("CAL FAIL: only %d white ch, cannot learn base. cover? power cycle.\r\n", white_cnt);
        while(true)
        {
        }
    }
    uint16 white_ref = (uint16)(white_sum / white_cnt);
    for(i = 0; i < IR_CH_NUM; i++)
    {
        if(IR_CAL_MAX <= ir_offset[i])
        {
            printf("ch%d started ON line (offset=%d), use white_ref=%d\r\n", i + 1, ir_offset[i], white_ref);
            ir_offset[i] = white_ref;                   // 压线通道借用白底参考，正常上岗
        }
    }
}
#endif // !LINE_SRC_6CH

//-------------------------------------------------------------------------------------------------------------------
// 主循环循迹传感任务（10ms 节奏）：读传感器 → 加权位置 ×100 → EMA 平滑 → line_pos_x100
// LINE_SRC_6CH=1：幻尔六路 I2C；LINE_6CH_INTERP=1 亚灯插值（阈值归一化），=0 数字状态加权
// 丢线帧 = 全白/全黑/I2C 失败/黑响应总量过低；两版共用同一套丢线防抖/EMA/保持逻辑
//-------------------------------------------------------------------------------------------------------------------
static void ir_update (void)
{
    static int32 pos_f = 0;                     // EMA 状态（×100 定点）
    uint8  i = 0;

#if LINE_SRC_6CH
    uint8  state = 0;
    uint16 analog[6] = {0};
    uint8  n = 0;
    uint8  lost_frame = 0;
    uint8  hold_frame = 0;                      // 全黑保持帧：pos 冻结不更新，也不算丢线
    int32  pos_raw = 0;
    static const int8 w6[6] = {-5, -3, -1, 1, 3, 5};    // 左负右正（通道1~6，物理序待实测核对）

    if(!sensor_6ch_read(&state, analog))
    {
        lost_frame = 1;                         // I2C 失败：按丢线帧处理，pos 保持最后有效值
    }
    else
    {
        for(i = 0; i < 6; i++)
        {
            s6_analog_dbg[i] = analog[i];
            if(state & (1 << i))
            {
                n++;
            }
        }
        s6_state_dbg = state;
        s6_n_dbg = n;
        {                                       // 终点胶带检测：n≥4路同黑 或 ch1+ch6 同黑（5cm 胶带特征，弯道贴边 n≤2 零误判）；m0 以 PIT 8.00s 为主停车，TAPE6 做双保险
            static uint8 tape6_run = 0, tape6_armed = 0;
            static uint8 lap_timing = 0;        // 圈速自报：离带起表，TAPE6 停车报时（A11 串口版）
            static uint32 lap_ms = 0;
            if(lap_timing) { lap_ms += 10; }    // ir_update 10ms 一拍

            // 只有真正在跑圈时才允许 TAPE6 触发；x=0/待机/倒计时期间绝不误触发或自动再起跑
            if(RUN_STATE_RUNNING != g_run_state)
            {
                tape6_run = 0;
                tape6_armed = 0;                // 每圈重新起跑前必须解除武装，避免上一圈残留的 armed 导致起点误停
            }
            else if((4 <= n) || (0x21 == (state & 0x21)))
            {
                if(tape6_armed && (S6_TAPE6_RUN <= ++tape6_run))
                {
                    if(S6_TAPE6_RUN == tape6_run)   // 只报一次（停胶带上期间每帧都触发，防刷屏）
                    {
                        printf("LAP %u ms | TAPE6 stop: n=%d st=0x%02X\r\n", (unsigned int)lap_ms, n, state);
                    }
                    lap_timing = 0;
                    tape6_armed = 0;                // 触发后立刻解除武装，防止原地循环触发
                    lost_hold_limit = 0;        // 立即停车
                    line_lost = 1;
                    g_run_state = RUN_STATE_IDLE;   // 强制回待机：防止停车后 line_lost 被清除又自动起跑
                    g_run_timer_ms = 0;
                    motor_enable(0);                // 硬件层同时关断，双保险
                }
            }
            else
            {
                tape6_run = 0;
                tape6_armed = 1;                // 离开发车胶带（ch6 干净过）才武装，防起点原地自锁
                if(!lap_timing)                 // 离带瞬间起表
                {
                    lap_timing = 1;
                    lap_ms = 0;
                }
            }
        }
        if(0 == n)                              // 全白 = 脱线丢
        {
            lost_frame = 1;
        }
        else if(6 == n)                         // 全黑 = 压启停线/黑块：保持 pos 直接通过（巡环不停车；A 点停车检测后续单做）
        {
            hold_frame = 1;
        }
        else
        {
#if LINE_6CH_INTERP
            if(s6_thr_valid)                    // 亚灯插值（线性版）：d=max(0, analog-thr-死区)，边界按比例分摊不跳崖
            {
                int32 dsum = 0, wsum = 0;

                for(i = 0; i < 6; i++)
                {
                    int32 d = (int32)analog[i] - (int32)s6_thr[i] - S6_D_DEADZONE;
                    if(0 > d)
                    {
                        d = 0;                  // 白底/弱响应进死区归零，只留黑线方向的有效分量
                    }
                    dsum += d;
                    wsum += w6[i] * d;
                }
                if(S6_DSUM_MIN > dsum)
                {
                    lost_frame = 1;             // 黑响应总量过低：线在窗口边缘外，按丢线帧
                }
                else
                {
                    pos_raw = SENSOR_6CH_POS_SIGN * wsum * SENSOR_6CH_SCALE / dsum;   // 连续 ±150，线性滑动（int32 够，d≤4095）
                }
            }
            else                                // 阈值未读到：数字状态加权兜底（台阶版，仅应急）
#endif
            {
                int32 wv_sum = 0;
                for(i = 0; i < 6; i++)
                {
                    if(state & (1 << i))
                    {
                        wv_sum += w6[i];
                    }
                }
                pos_raw = SENSOR_6CH_POS_SIGN * wv_sum * SENSOR_6CH_SCALE / n;    // 均值(-5..+5)×30 → ±150
            }
        }
    }

    if(lost_frame)
    {
        line_hold = 0;
        lost_cnt++;                             // 丢线防抖：连续 LOST_DEBOUNCE_CNT 帧都丢才认，单帧 glitch 无视
        if((LOST_DEBOUNCE_CNT <= lost_cnt) && !line_lost)
        {
            int32 pa = (0 > pos_f) ? -pos_f : pos_f;
            lost_hold_limit = (LOST_CORNER_POS <= pa) ? LOST_HOLD_MS : 0;
            line_lost = 1;
        }
    }
    else if(!hold_frame)
    {
        line_hold = 0;
        lost_cnt = 0;
        line_lost = 0;
        pos_f = pos_f * (10 - POS_EMA_NEW[gain_set]) / 10 + pos_raw * POS_EMA_NEW[gain_set] / 10;
        line_pos_x100 = pos_f + LINE_POS_BIAS;  // 零点左偏：环路线 pos→0 时物理线在 ch2/ch3（顺时针借灯）
    }
    else                                        // 全黑通过帧：清防抖计数，pos 冻结保持（启停线/黑块不扰环）
    {
        line_hold = 1;                          // 控制环据此限速 HOLD_CRUISE_RPM，防胶带上盲加速
        line_lost = 0;                          // 全黑是强信号，不是丢线；否则长黑胶带训练时 line_lost 永远清不掉，无法起跑
        lost_cnt = 0;
    }
#else
    uint16 raw = 0;
    int32  v = 0, v_sum = 0, wv_sum = 0;

    for(i = 0; i < IR_CH_NUM; i++)
    {
        raw = adc_mean_filter_convert(ir_adc[i], IR_FILTER_CNT);
        v = (int32)ir_offset[i] - (int32)raw;
        if(0 > v)
        {
            v = -v;                             // 黑线响应量取绝对值，模块极性自适应
        }
        v_sum  += v;
        wv_sum += IR_POS_SIGN * ir_w[i] * v;
    }
    if(IR_LOST_SUM > v_sum)
    {
        lost_cnt++;                             // 丢线防抖：连续 LOST_DEBOUNCE_CNT 帧都丢才认，单帧 glitch 无视
        if((LOST_DEBOUNCE_CNT <= lost_cnt) && !line_lost)
        {
            int32 pa = (0 > pos_f) ? -pos_f : pos_f;
            lost_hold_limit = (LOST_CORNER_POS <= pa) ? LOST_HOLD_MS : 0;
            line_lost = 1;
        }
    }
    else
    {
        int32 pos_raw = wv_sum * 100 / v_sum;
        lost_cnt = 0;
        line_lost = 0;
        pos_f = pos_f * (10 - POS_EMA_NEW[gain_set]) / 10 + pos_raw * POS_EMA_NEW[gain_set] / 10;
        line_pos_x100 = pos_f;
    }
#endif
}

//-------------------------------------------------------------------------------------------------------------------
// 开机电机极性自检：左右各 +3000 转 1s，打印两路编码器增量符号
// 判读：被驱动轮的通道应有明显增量；符号应为正（定案 ENC_x_SIGN 双 +1，前进 = 双正）
//-------------------------------------------------------------------------------------------------------------------
static void self_check (void)
{
    int32 l0 = 0, r0 = 0;

    printf("!!! self-check: wheels WILL spin, hold the car !!!\r\n");
    system_delay_ms(1000);

    printf("L motor +%d 1s...\r\n", SELFCHK_DUTY);
    l0 = enc_l_total;
    r0 = enc_r_total;
    motor_set(MOTOR_CH_L, SELFCHK_DUTY);
    system_delay_ms(1000);
    motor_brake(MOTOR_CH_L);
    printf("  dTotal: L=%+d R=%+d\r\n", enc_l_total - l0, enc_r_total - r0);
    system_delay_ms(500);

    printf("R motor +%d 1s...\r\n", SELFCHK_DUTY);
    l0 = enc_l_total;
    r0 = enc_r_total;
    motor_set(MOTOR_CH_R, SELFCHK_DUTY);
    system_delay_ms(1000);
    motor_brake(MOTOR_CH_R);
    printf("  dTotal: L=%+d R=%+d\r\n", enc_l_total - l0, enc_r_total - r0);
    printf("self-check done. expect: driven ch counts POSITIVE.\r\n\r\n");
}

int main (void)
{
    uint8  i = 0;
    uint16 loop_cnt = 0;

    clock_init(SYSTEM_CLOCK_80M);               // 时钟配置及系统初始化<务必保留>
    debug_init();                               // 调试串口初始化（UART0: TX=A10 RX=A11, 115200）

    gpio_init(LED_PIN, GPO, 0, GPO_PUSH_PULL);  // A14 钉低：与蜂鸣器同脚，禁翻转
    servo_init();                               // 先电机后舵机：上电输出中位脉宽，防猛冲
    comm_init();                                // K230 视觉下行帧接收（UART2 B15/B16, 115200）
    qmm01_init();                               // QMM01/CY-Z 陀螺仪（UART1 A8/A9, 115200）

#if !VISION_TEST_MODE
    motor_init();                               // 上电即刹车态

#if LINE_SRC_6CH
    sensor_6ch_init();                          // 六路 I2C 循迹模块（校准走板载 KEY，小土按）
#if LINE_6CH_INTERP
    {                                           // 读学习阈值：合法性校验（100~4000），垃圾值/失败重读 5 次
        uint8 retry = 0, sane = 0;              // （7/30 实案：总线撞车读出 65535/33315，四路被掐零直道全废）
        for(retry = 0; retry < 5; retry++)
        {
            system_delay_ms(100);
            s6_thr_valid = sensor_6ch_read_thr(s6_thr);
            if(s6_thr_valid)
            {
                sane = 1;
                for(i = 0; i < 6; i++)
                {
                    if((0 != s6_thr[i]) && ((100 > s6_thr[i]) || (4000 < s6_thr[i])))
                    {
                        sane = 0;               // 非 0 但越界 = 垃圾值，重读
                        break;
                    }
                }
                if(sane) { break; }
            }
        }
        if(!sane)
        {
            s6_thr_valid = 0;                   // 5 次都读坏：回退数字加权版（仍能跑，台阶版应急）
            printf("6ch thr: READ FAIL x5, fallback to digital mode!\r\n");
        }
    }
    if(s6_thr_valid)                            // 模块学习只存部分通道阈值（短按瞬采，没扫到的路存 0）
    {                                           // → 0 值路用有效路均值顶替，防白底响应被当成黑
        uint8 zcnt = 0, vcnt = 0;
        uint16 vsum = 0;
        for(i = 0; i < 6; i++)
        {
            if(0 == s6_thr[i]) { zcnt++; }
            else               { vcnt++; vsum += s6_thr[i]; }
        }
        if((0 != zcnt) && (0 != vcnt))
        {
            uint16 vmean = vsum / vcnt;
            printf("6ch thr: %d ch zero, fill with mean %d\r\n", zcnt, vmean);
            for(i = 0; i < 6; i++)
            {
                if(0 == s6_thr[i]) { s6_thr[i] = vmean; }
            }
        }
    }
#endif
#else
    for(i = 0; i < IR_CH_NUM; i++)
    {
        adc_init(ir_adc[i], ADC_12BIT);
    }
#endif

    printf("\r\n=== A04 line-follow PID (restored, final signs) ===\r\n");
    printf("enc: 4x state-machine, L=B10/B9 R=B11/B7, 1560/rev, fwd=+\r\n");
#if LINE_SRC_6CH
    printf("line sensor: 6ch I2C 0x5C (SCL=B8 SDA=B26), press module KEY to learn\r\n");
#if LINE_6CH_INTERP
    printf("6ch interp: thr_valid=%d thr=%d %d %d %d %d %d\r\n",
           s6_thr_valid, s6_thr[0], s6_thr[1], s6_thr[2], s6_thr[3], s6_thr[4], s6_thr[5]);
#endif
#endif
    printf("tune: x=123 t=ms (p i d e q=当前档增益 b=BASE s=SLOW_KP r=RAMP c=CORNER f=pos滤波 g=转向滤波 n=前馈 h=前馈缓坡周期 m=0/1 切档)\r\n");
    printf("servo: u=1500 直设脉宽, w+ / w- 步进 ±10us (视觉闭环调试中暂不启用)\r\n");
    printf("T3(段1开环bang-bang+段2五次PD): 3=1启动 3=0收工 3=7标O 3=8标+5 3=9查参 | O=加速us B=刹车us S=加速ms T=刹车ms | L=KP R=KD Y=KFF I=KI M=滤波 Q=T2 W=限幅 X/F=目标 V=px/cm\r\n\r\n");

#if !LINE_SRC_6CH
    ir_calibrate();                             // 带病 offset 直接 CAL FAIL 停机（六路版用板载 KEY 学习）
#endif

    exti_init(ENC_L_A, EXTI_TRIGGER_BOTH, enc_l_a_callback, NULL);
    exti_init(ENC_L_B, EXTI_TRIGGER_BOTH, enc_l_b_callback, NULL);
    exti_init(ENC_R_A, EXTI_TRIGGER_BOTH, enc_r_a_callback, NULL);
    exti_init(ENC_R_B, EXTI_TRIGGER_BOTH, enc_r_b_callback, NULL);
    enc_l_state = (uint8)((gpio_get_level(ENC_L_A) << 1) | gpio_get_level(ENC_L_B));
    enc_r_state = (uint8)((gpio_get_level(ENC_R_A) << 1) | gpio_get_level(ENC_R_B));
#endif

    uart_set_callback(UART_0, tuning_rx_callback, NULL);

    printf("ready in 3s, keep car still...\r\n\r\n");
    system_delay_ms(3000);

#if !VISION_TEST_MODE
    pit_ms_init(PIT_ENC_TIMER, PIT_PERIOD_MS, pit_enc_callback, NULL);
    // self_check();                            // 极性已定案，开机不再转轮自检（留函数备查）

    pit_ms_init(PIT_CTRL_TIMER, PIT_PERIOD_MS, pit_ctrl_callback, NULL);
    pit_ms_init(PIT_STOP_TIMER, PIT_PERIOD_MS, pit_stop_callback, NULL);    // 外挂定时停车中断
    printf("control loop ON (gains all 0 = safe, braked)\r\n\r\n");
#else
    printf("VISION TEST MODE ON: servo + vision PID only, motors/line/encoders disabled\r\n");
    printf("qmm01: UART1 A8/A9 115200, cmd z=zero y=calib\r\n\r\n");
#endif

    while(true)
    {
#if !VISION_TEST_MODE
        ir_update();
#endif
        tuning_parse();
        comm_poll();                                // 取 K230 视觉帧
        qmm01_poll();                               // 取 QMM01 陀螺仪帧

        // ---------- 题3（2026-08-01 重写版：五次多项式轨迹 + PD 跟踪）+ 中点锚定视觉 PID ----------
        // 舵机所有权二选一：t3_run=1 → 题3轨迹控制器独占；t3_run=0 → 锚定 PID（题4/5/6 用）
        {
            int16  v_err = 0;
            uint8  v_status = 0;
            uint32 v_age = 0;
            static int32 v_err_last = 0;
            static int32 v_err_integral = 0;
            static int32 stuck_cnt = 0;
            static int32 kick_hold = 0;
            static int32 err_diff_hold = 0;                 // 帧级差分保持值（新帧才刷新）
            static uint32 frame_ms_last = 0;                // 上次差分时的帧时刻
            static int32  t3_x_last = 0;                    // [题3] 上一帧球位（速度差分）
            static uint32 t3_fms_last = 0;                  // [题3] 上一帧时刻
            static int32  t3_fdt = 23;                      // [题3] 实测帧周期 ms（默认≈43fps）
            static uint32 t3_lost0 = 0;                     // [题3] 视觉丢失起始时刻
            uint8  v_valid = comm_get_vision(&v_err, &v_status, &v_age)
                             && (2 == v_status) && (v_age < VISION_AGE_MAX);

            if(t3_run)
            {
                // ==================== 题3 轨迹跟踪控制器 ====================
                uint32 now_ms = comm_get_ms();              // 真实毫秒时基（comm 1ms PIT）

                if(!v_valid)
                {
                    // 视觉丢失：冻结舵机（保持上一输出），连丢超时收工回中位
                    if(0 == t3_lost0) { t3_lost0 = now_ms; }
                    if(T3_LOST_ABORT <= (int32)(now_ms - t3_lost0))
                    {
                        t3_run = 0;
                        t3_state = 0;
                        servo_set_us((uint16)SERVO_MID_VISION);
                        printf("T3 ABORT: vision lost >%d ms, back to mid\r\n", T3_LOST_ABORT);
                    }
                }
                else
                {
                    int32 seg_T, ref1, refv = 0, refa = 0, ela;
                    t3_lost0 = 0;
                    t3_x = v_err;

                    // 球速估计：新帧到达才差分 + LPF（px/frame）
                    {
                        uint32 fms = comm_get_frame_ms();
                        if(fms != t3_fms_last)
                        {
                            if(0 != t3_fms_last)
                            {
                                int32 fdt = (int32)(fms - t3_fms_last);
                                if((1 <= fdt) && (200 >= fdt)) { t3_fdt = fdt; }
                                {
                                    int32 vraw = (int32)v_err - t3_x_last;
                                    if(T3_VEL_CLAMP < vraw)  { vraw = T3_VEL_CLAMP; }
                                    if(-T3_VEL_CLAMP > vraw) { vraw = -T3_VEL_CLAMP; }
                                    t3_vel = (t3_vel * (10 - T3_VEL_NEW) + vraw * T3_VEL_NEW) / 10;
                                }
                            }
                            t3_fms_last = fms;
                            t3_x_last = v_err;
                        }
                    }

                    if((1 == t3_state) || (4 == t3_state))
                    {
                        // ======== 段1开环 bang-bang（小土定案：固定倾角固定时长，重复性优先）========
                        // state1=加速段（T3_OL_ACC×T3_OL_TA_MS）→ state4=刹车段（T3_OL_BRK×T3_OL_TB_MS）→ 段2闭环
                        int32 d    = (1 == t3_state) ? T3_OL_ACC : T3_OL_BRK;
                        int32 tlim = (1 == t3_state) ? T3_OL_TA_MS : T3_OL_TB_MS;
                        int32 us   = (int32)SERVO_MID_VISION + d;
                        ela = (int32)(now_ms - t3_seg0);
                        if(SERVO_ABS_MAX_US < us) { us = SERVO_ABS_MAX_US; }
                        if(SERVO_ABS_MIN_US > us) { us = SERVO_ABS_MIN_US; }
                        servo_set_us((uint16)us);
                        t3_ref = (1 == t3_state) ? us : t3_ref;     // 打印占位（复用 ref 栏显示直写 us）

                        // 极端位置记录（加速+刹车两段，评审判 +5 到达误差；方向随标定自适应）
                        if(((T3_TGT_P5 >= T3_ERR_O) && (v_err > t3_extreme)) ||
                           ((T3_TGT_P5 <  T3_ERR_O) && (v_err < t3_extreme)))
                        {
                            t3_extreme = v_err;
                        }

                        if(ela >= tlim)
                        {
                            if(1 == t3_state)
                            {
                                t3_state = 4;                       // 加速完进刹车段
                                t3_seg0 = now_ms;
                            }
                            else
                            {
                                t3_state = 2;                       // 刹车完进段2闭环
                                t3_seg0 = now_ms;
                                t3_ref0 = v_err;                    // 段2轨迹起点=刹车末实测位（连续不跳变）
                                t3_reach_ms = now_ms - t3_t0;       // 折返时刻=段1加速+刹车总时长
                                printf("T3 rev @%ums x=%+d\r\n", (unsigned int)t3_reach_ms, v_err);
                            }
                        }
                    }
                    else
                    {
                    // ---- 参考轨迹：五次多项式 s(τ)=10τ³-15τ⁴+6τ⁵（两端速度/加速度=0，到位末速≈0）----
                    seg_T = (1 == t3_state) ? T3_T1_MS : T3_T2_MS;
                    ref1  = (1 == t3_state) ? T3_TGT_P5 : T3_TGT_N5;
                    ela   = (int32)(now_ms - t3_seg0);
                    if(3 == t3_state)
                    {
                        t3_ref = T3_TGT_N5;
                    }
                    else
                    {
                        int64 tm = (int64)ela * 1000 / seg_T;           // τ×1000
                        int64 t2, t3, t4, t5;
                        int32 s_milli, sv_milli, sa_milli, dref;
                        if(1000 < tm) { tm = 1000; }
                        t2 = tm * tm;                                   // ≤1e6
                        t3 = t2 * tm;                                   // ≤1e9
                        t4 = t3 * tm;                                   // ≤1e12
                        t5 = t4 * tm;                                   // ≤1e15
                        s_milli  = (int32)(10*t3/1000000 - 15*t4/1000000000 + 6*t5/1000000000000);
                        sv_milli = (int32)(30*t2/1000 - 60*t3/1000000 + 30*t4/1000000000);   // s'(τ)×1000
                        sa_milli = (int32)(60*tm - 180*t2/1000 + 120*t3/1000000);            // s''(τ)×1000
                        dref   = ref1 - t3_ref0;
                        t3_ref = t3_ref0 + (int32)((int64)dref * s_milli / 1000);
                        refv   = (int32)((int64)dref * sv_milli * t3_fdt / ((int64)seg_T * 1000));
                        refa   = (int32)((int64)dref * sa_milli * 1000 / ((int64)seg_T * seg_T));
                    }

                    // ---- PD 跟踪 + 加速度前馈 + 条件积分（符号实测：us 低于中位 → 球往 err 正方向走）----
                    {
                        static int32 t3_eint = 0;                   // 条件积分累加（px·拍）
                        int32 e  = t3_ref - (int32)v_err;
                        int32 ev = refv - t3_vel;
                        int32 delta, us;
                        // 条件积分：只在近目标(|e|<60)积累，远段清零防饱和；切段时由状态机清零
                        if((T3_KI_BAND > e) && (-T3_KI_BAND < e))
                        {
                            t3_eint += e;
                            if(T3_KI_MAX < t3_eint)  { t3_eint = T3_KI_MAX; }
                            if(-T3_KI_MAX > t3_eint) { t3_eint = -T3_KI_MAX; }
                        }
                        else
                        {
                            t3_eint = 0;
                        }
                        delta = (int32)(-((int64)T3_KP * e + (int64)T3_KD * ev + (int64)T3_KI * t3_eint + (int64)T3_KFF * refa) / 1000);
                        // 段2限速器（小土定案）：球速朝 -err 超 T3_VMAX 即满刹——过中线必刹，治 -5 刹不住
                        if((2 == t3_state) && (t3_vel < -T3_VMAX))
                        {
                            delta = -T3_DELTA_MAX;
                        }
                        if(delta > T3_DELTA_MAX)  { delta = T3_DELTA_MAX; }
                        if(delta < -T3_DELTA_MAX) { delta = -T3_DELTA_MAX; }
                        us = (int32)SERVO_MID_VISION + delta;
                        if(SERVO_ABS_MAX_US < us) { us = SERVO_ABS_MAX_US; }
                        if(SERVO_ABS_MIN_US > us) { us = SERVO_ABS_MIN_US; }
                        servo_set_us((uint16)us);
                    }

                    // ---- 到位判据（仅段2）：轨迹走完 + 进带(±0.6cm) + 低速持续认定；超时兜底进保持 ----
                    if(2 == t3_state)
                    {
                        int32 band = T3_PX_CM * T3_BAND_X100 / 100;
                        int32 dtgt = (int32)v_err - ref1;
                        if(8 > band) { band = 8; }
                        if(0 > dtgt) { dtgt = -dtgt; }
                        if((band >= dtgt) && (T3_VEL_STILL >= t3_vel) && (-T3_VEL_STILL <= t3_vel) && (ela >= seg_T))
                        {
                            if(0 == t3_inband0) { t3_inband0 = now_ms; }
                        }
                        else
                        {
                            t3_inband0 = 0;
                        }

                        if(((0 != t3_inband0) && (T3_INBAND2_MS <= (int32)(now_ms - t3_inband0)))
                           || ((T3_T2_MS + T3_SEG2_TIMEOUT) <= ela))
                        {
                            // 进入 -5 保持段，出评分报告（cm×100 定标打印）
                            int32 ex_cm, fx_cm, ex_a, fx_a;
                            uint32 total;
                            t3_state = 3;
                            total = now_ms - t3_t0;
                            ex_cm = (t3_extreme - T3_ERR_O) * 100 / T3_PX_CM;
                            fx_cm = ((int32)v_err - T3_ERR_O) * 100 / T3_PX_CM;
                            ex_a = (0 > ex_cm) ? -ex_cm : ex_cm;
                            fx_a = (0 > fx_cm) ? -fx_cm : fx_cm;
                            printf("T3 REPORT: +5 reach=%ums extreme=%s%d.%02dcm | -5 settled x=%s%d.%02dcm | total=%ums %s\r\n",
                                   (unsigned int)t3_reach_ms,
                                   (0 > ex_cm) ? "-" : "+", (int)(ex_a / 100), (int)(ex_a % 100),
                                   (0 > fx_cm) ? "-" : "+", (int)(fx_a / 100), (int)(fx_a % 100),
                                   (unsigned int)total,
                                   (5000 >= total) ? "TIME-OK(<=5s)" : "TIME-OVER(>5s)");
                        }
                    }
                    }   // end 段2/保持（闭环）分支
                }
            }

            // ---------- 视觉→舵机 PID 闭环（中点锚定，题4/5/6 用；题3运行时让位） ----------
            if(!t3_run)
            {
                if(v_valid && ((0 != SERVO_KP) || (0 != SERVO_KI) || (0 != SERVO_KD)))
                {
                    // 抗静摩擦颤振：仅中点锚定（target=0 且非题3）时目标叠加方波，
                    // 球在 ±DITHER_PX 间不停滚动，静摩擦失效，平均位置≈中点
                    int32 tgt = VISION_TARGET_ERR;
                    if((!t3_run) && (0 == VISION_TARGET_ERR) && (0 < DITHER_PX))
                    {
                        tgt = (0 != ((comm_get_ms() / DITHER_MS) & 1)) ? DITHER_PX : -DITHER_PX;
                    }
                    int32 err = (int32)v_err - tgt;     // 相对目标点的误差

                    // 条件慢积分（2026-08-01 定案）：|err|<60px 才积累，远段清零防饱和；
                    // 上限 3000（j=20 时满幅 60us），0.3~0.6s 缓建压"磨"出静摩擦死区——
                    // 旧版 0.1s 冲顶 500 是 bang-bang 震荡源（j≥150 甩尾实案）
                    if((60 > err) && (-60 < err))
                    {
                        v_err_integral += err;
                        if(v_err_integral > SERVO_KI_MAX) { v_err_integral = SERVO_KI_MAX; }
                        if(v_err_integral < SERVO_KI_MIN) { v_err_integral = SERVO_KI_MIN; }
                    }
                    else
                    {
                        v_err_integral = 0;
                    }

                    // 微分（帧级：新视觉帧到达才刷新差分并保持到下一帧；
                    // 主循环 ~230Hz 远快于 43Hz 帧率，循环级差分 5/6 是 0，KD 能量全散成单循环脉冲）
                    {
                        uint32 fms = comm_get_frame_ms();
                        if(fms != frame_ms_last)
                        {
                            frame_ms_last = fms;
                            err_diff_hold = err - v_err_last;
                            v_err_last = err;
                        }
                    }
                    int32 err_diff = err_diff_hold;

                    // 静摩擦破粘：误差大且长时间几乎不变时，给一段持续反向脉冲
                    // 静摩擦破粘：仅中点坑区（25<|err|<150）触发，端头不踢（端头是挡片不是静摩擦，踢了来回振荡）
                    #define STICTION_ERR_GATE   ( 6 )       // 触发门限 6px：±5px 以外都推（锁 ±5 内的要求）
                    #define STICTION_ERR_HI     ( 150 )
                    #define STICTION_HOLD       ( 12 )
                    #define STICTION_KICK_HOLD  ( 3 )
                    int32 kick = 0;
                    if(kick_hold > 0)
                    {
                        kick = (err > 0) ? STICTION_KICK : -STICTION_KICK;  /* 与 P 同向（与 err 同号）：破粘要把球推向目标，原反向会抵消 P */
                        kick_hold--;
                    }
                    else if((((err > STICTION_ERR_GATE) && (err < STICTION_ERR_HI))
                             || ((err < -STICTION_ERR_GATE) && (err > -STICTION_ERR_HI)))
                            && (err_diff > -5) && (err_diff < 5))
                    {
                        if(++stuck_cnt >= STICTION_HOLD)
                        {
                            kick = (err > 0) ? STICTION_KICK : -STICTION_KICK;  /* 与 P 同向（与 err 同号）：破粘要把球推向目标，原反向会抵消 P */
                            kick_hold = STICTION_KICK_HOLD - 1;
                            stuck_cnt = 0;
                        }
                    }
                    else
                    {
                        stuck_cnt = 0;
                    }

                    // PID 输出（符号：err>0 球偏右 → 需要舵机往左打，delta 符号由 SERVO_KP 正负决定）
                    // 负方向（err>0，往 -x 打）KP 按 KP_NEG_SCALE 放大：实测杆两侧死区不对称，负方向欠推
                    // KP 分级：远段 SERVO_KP 快推（>60px，出坑要快），近段 KP_NEAR 稳停（防近目标振荡）
                    int32 kp_eff = ((-100 < err) && (err < 100)) ? KP_NEAR : SERVO_KP;
                    if(err > 0) { kp_eff = kp_eff * KP_NEG_SCALE / 100; }
                    int32 delta = -((int32)kp_eff * err
                                  + (int32)SERVO_KI * v_err_integral      // 量纲修复：不再二次除1000（原 KI 满幅仅 10us 推不动死区）
                                  + (int32)SERVO_KD * err_diff) / 1000;
                    delta += kick;
                    // 分级限幅：远目标大限幅快走，近目标小限幅稳停（kick 退役后由 KI 消静差）
                    {
                        int32 g = ((-100 < err) && (err < 100)) ? DELTA_NEAR : DELTA_LIMIT;
                        if(delta > g)  { delta = g;  }
                        if(delta < -g) { delta = -g; }
                    }

                    int32 us = (int32)SERVO_MID_VISION + delta;
                    if(SERVO_ABS_MAX_US < us) { us = SERVO_ABS_MAX_US; }
                    if(SERVO_ABS_MIN_US > us) { us = SERVO_ABS_MIN_US; }
                    servo_set_us((uint16)us);
                }
                else if((!v_valid) || ((0 == SERVO_KP) && (0 == SERVO_KI) && (0 == SERVO_KD)))
                {
                    // 无有效球或视觉伺服关闭时清零积分，避免再次见到球时积分饱和冲舵
                    v_err_integral = 0;
                    v_err_last = 0;
                    err_diff_hold = 0;
                    stuck_cnt = 0;
                    kick_hold = 0;
                }
            }
        }

        if(10 <= ++loop_cnt)                        // 调参期 10 循环一打印（~10Hz），定案后可回 50
        {
            loop_cnt = 0;
#if !VISION_TEST_MODE
            int32 rpm_l = enc_l_10ms * 6000 / ENC_PPR;
            int32 rpm_r = enc_r_10ms * 6000 / ENC_PPR;
            if(line_lost)
            {
                printf("pos=LOST(%dms)", lost_hold_ms);
            }
            else
            {
                int32 p = line_pos_x100;
                printf("pos=%s%d.%02d",
                       (0 > p) ? "-" : "+",
                       (int)((0 > p) ? -p : p) / 100, (int)((0 > p) ? -p : p) % 100);
            }
            printf("%s | rpm L=%4d R=%4d | duty L=%5d R=%5d | set%d p=%d i=%d d=%d e=%d q=%d b=%d s=%d r=%d c=%d\r\n",
                   in_corner ? "C" : "S",
                   rpm_l, rpm_r, ctrl_duty_l, ctrl_duty_r,
                   gain_set, SPD_KP[gain_set], SPD_KI[gain_set], LINE_KP[gain_set], LINE_KD[gain_set],
                   LINE_KQ[gain_set], BASE_RPM[gain_set], SLOW_KP[gain_set], RAMP_STEP, CORNER_RPM[gain_set]);
#if LINE_SRC_6CH
            printf("S6: st=0x%02X n=%d ll=%d a=%4d %4d %4d %4d %4d %4d fail=%d\r\n",
                   s6_state_dbg, s6_n_dbg, line_lost,
                   s6_analog_dbg[0], s6_analog_dbg[1], s6_analog_dbg[2],
                   s6_analog_dbg[3], s6_analog_dbg[4], s6_analog_dbg[5],
                   sensor_6ch_get_fail_cnt());
#endif
#endif
            {
                int16  v_err = 0;
                uint8  v_status = 0;
                uint32 v_age = 0;
                if(comm_get_vision(&v_err, &v_status, &v_age))
                {
                    if(t3_run)
                    {
                        printf("T3: st=%d ref=%+4d x=%+4d vel=%+3d us=%d ela=%ums | tgt%+d/%+d KP=%d KD=%d\r\n",
                               t3_state, t3_ref, t3_x, t3_vel, servo_get_us(),
                               (unsigned int)(comm_get_ms() - t3_seg0),
                               T3_TGT_P5, T3_TGT_N5, T3_KP, T3_KD);
                    }
                    else
                    {
                        printf("VISION: err=%+4d status=%d age=%3d ms | servo us=%d | kp=%d ki=%d kd=%d target=%d mid=%d\r\n",
                               v_err, v_status, v_age, servo_get_us(), SERVO_KP, SERVO_KI, SERVO_KD, VISION_TARGET_ERR, SERVO_MID_VISION);
                    }
                }
                else
                {
                    printf("VISION: no valid frame yet (err_cnt=%u)\r\n", (unsigned int)comm_get_err_count());
                }
            }
            {
                qmm01_data_t qd;
                uint32 q_age = 0;
                if(qmm01_get(&qd, &q_age))
                {
                    int32 a_i = (int32)(qd.angle_deg * 100.0f);
                    int32 g_i = (int32)(qd.gyro_dps * 100.0f);
                    printf("QMM01: angle=%s%d.%02d gyro=%s%d.%02d seq=%u age=%u ms\r\n",
                           (a_i < 0) ? "-" : "+", (a_i < 0) ? (-a_i / 100) : (a_i / 100), (a_i < 0) ? ((-a_i) % 100) : (a_i % 100),
                           (g_i < 0) ? "-" : "+", (g_i < 0) ? (-g_i / 100) : (g_i / 100), (g_i < 0) ? ((-g_i) % 100) : (g_i % 100),
                           (unsigned int)qd.seq, (unsigned int)q_age);
                }
                else
                {
                    printf("QMM01: no data yet\r\n");
                }
            }
#if !VISION_TEST_MODE
            if(stall_l_flag || stall_r_flag)    // 堵转提示每秒一次（500ms 块隔次），不刷屏
            {
                static uint8 stall_msg_div = 0;
                stall_msg_div ^= 1;
                if(0 == stall_msg_div)
                {
                    if(stall_l_flag)
                    {
                        printf("STALL L! duty=0\r\n");
                    }
                    if(stall_r_flag)
                    {
                        printf("STALL R! duty=0\r\n");
                    }
                }
            }
#endif
        }
        system_delay_ms(10);
    }
}
