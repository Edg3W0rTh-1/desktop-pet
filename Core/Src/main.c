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
#include "i2c.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"   /* OLED_* 原型；oled.h 内部已包含 oledfont.h（BMP1~4 在此声明） */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* ---- 动作表 ----
   一个动作 = 若干"段"；每段 = {耗时ms, 四个舵机的目标角度(绝对角度，-1=不参与)} */
typedef struct
{
  uint16_t ms;
  int16_t  target[4];
} ServoSeg;

typedef struct
{
  uint8_t         seg_num;
  const ServoSeg *segs;
} ServoAction;

/* ---- 动作序列的一步 ----
   img   : 该步显示的图片下标；-1 = 保持上一动作的画面
   score : 1 = 这步算"完成了一个动作"（心情 +20 / 体力 -10）*/
typedef struct
{
  const ServoAction *act;
  int8_t             img;
  uint8_t            score;
} SeqStep;

/* ---- 通用按键状态 ---- */
typedef struct
{
  GPIO_TypeDef *port;
  uint16_t      pin;
  uint8_t       last_raw;
  uint8_t       cnt;
  uint8_t       stable;
} KeyState;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* ---- 6 张整屏图片 ---- */
static unsigned char *const bmp_list[6] = { BMP1, BMP2, BMP3, BMP4, BMP5, BMP6 };
static uint8_t bmp_idx = 0;

/* ---- 界面状态 ----
   UI_TIRED：疲累，2s 内拒绝所有动作，之后体力回满并回待机
   伤心不用独立状态（只在待机态可能归零），用一个时间戳限制 walk / 动作序列 */
#define UI_IDLE    0U
#define UI_SELECT  1U
#define UI_RUN     2U
#define UI_SEQ     3U
#define UI_TIRED   4U
static uint8_t ui_state = UI_IDLE;

/* ==================== 心情值 / 体力值 ====================
   0~100，最小分度 10
   显示：爱心(x4..12,y45..51)右 -> 心情值；鱼(x2..13,y55..63)右 -> 体力值
   坐标按"页"对齐：心情 页5(行40..47)，体力 页7(行56..63)；x=15..33 六张图都是空白
   ======================================================== */
#define STAT_X            15U
#define STAT_MOOD_PAGE     5U        /* 原来的页(行40..47)，保留备用 */
#define STAT_STAM_PAGE     7U
#define STAT_IDLE_MS    10000U      /* 待机 10 秒一次 */

#define STAT_100           100U     /* 上电初始值 */
#define BMP_TIRED            5U     /* ★ 下标！bmp_list[5] = BMP6（力竭）*/
#define BMP_SAD              4U     /* ★ 下标！bmp_list[4] = BMP5（哭哭）*/

#define TIRED_MS          2000U     /* 疲累持续 2s */
#define SAD_MS            2000U     /* 伤心限制 2s */

static uint8_t  stat_mood  = STAT_100;
static uint8_t  stat_stam  = STAT_100;
static uint32_t stat_tick  = 0;             /* 待机计时起点 */
static uint32_t tired_t0   = 0;             /* 疲累状态起始时刻 */
static uint32_t sad_until  = 0;             /* 在此之前禁止 walk 与动作序列 */
static uint8_t  latch_tired = 0U;           /* 体力归零已触发（回到 >0 才解锁）*/
static uint8_t  latch_sad   = 0U;

/* ---- 三个按键 ---- */
#define KEY_SAMPLE_MS   3
#define KEY_STABLE_N    3

static KeyState keys[3] =
{
  { GPIOA, GPIO_PIN_1, 1U, 0U, 1U },   /* key_1  PA1 */
  { GPIOA, GPIO_PIN_3, 1U, 0U, 1U },   /* key_2  PA3 */
  { GPIOA, GPIO_PIN_5, 1U, 0U, 1U }    /* key_3  PA5 */
};
static uint32_t key_tick = 0;

/* ==================== 四路舵机 SG90 ====================
     servo_1 : PA9  = TIM1_CH2      servo_2 : PA11 = TIM1_CH4
     servo_3 : PB0  = TIM3_CH3      servo_4 : PB11 = TIM2_CH4
   ⚠ 四路都必须是 50Hz；TIM1 还要 __HAL_TIM_MOE_ENABLE()
   ==================================================== */
#define SERVO_NUM     4
#define SERVO_MIN_US  500U
#define SERVO_MAX_US  2500U

/* ---- 各舵机的初始（复位）角度：上电与每次复位都回到这里 ---- */
#define HOME_S1  90      /* servo_1  PA9  */
#define HOME_S2  60      /* servo_2  PA11 */
#define HOME_S3  90      /* servo_3  PB0  */
#define HOME_S4  45      /* servo_4  PB11 */

static TIM_HandleTypeDef *const servo_tim[SERVO_NUM] = { &htim1, &htim1, &htim3, &htim2 };
static const uint32_t          servo_ch [SERVO_NUM] = { TIM_CHANNEL_2, TIM_CHANNEL_4,
                                                        TIM_CHANNEL_3, TIM_CHANNEL_4 };
static uint16_t servo_deg[SERVO_NUM] = { HOME_S1, HOME_S2, HOME_S3, HOME_S4 };

/* ---- 动作执行器 ---- */
static const ServoSeg *act_segs  = 0;
static uint8_t         act_num   = 0;
static uint8_t         act_seg   = 0;
static uint32_t        act_t0    = 0;
static uint32_t        act_last  = 0;
static int16_t         act_from[SERVO_NUM];
static uint8_t         walk_loop = 0;
static uint8_t         walk_next = 0;        /* 前进：下一轮跑 stepa 还是 stepb */

/* ---- 表演序列 ---- */
static const SeqStep *seq_steps = 0;
static uint8_t        seq_num   = 0;
static uint8_t        seq_idx   = 0;
static uint8_t        seq_show  = 0;

static uint8_t run_kind = 0;        /* 1=greeting 2=walk 3=relax */

/* ---- 板载 LED ---- */
#define LED_PORT              GPIOC
#define LED_PIN               GPIO_PIN_13
#define LED_ON()              HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET)
#define LED_OFF()             HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET)
#define LED_BOOT_PERIOD_MS    300U
#define LED_BOOT_TIMES        3U
#define LED_RUN_PERIOD_MS     200U

static uint32_t led_tick = 0;
static uint8_t  led_on   = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ================= 舵机底层 ================= */

static uint16_t Servo_AngleToUs(uint16_t deg)
{
  if (deg > 180U) { deg = 180U; }
  return (uint16_t)(SERVO_MIN_US + ((uint32_t)deg * (SERVO_MAX_US - SERVO_MIN_US)) / 180U);
}

static void Servo_Write(uint8_t i, int16_t deg)
{
  if (i >= SERVO_NUM) { return; }
  if (deg < 0)   { deg = 0; }
  if (deg > 180) { deg = 180; }
  servo_deg[i] = (uint16_t)deg;
  __HAL_TIM_SET_COMPARE(servo_tim[i], servo_ch[i], Servo_AngleToUs((uint16_t)deg));
}

/* 上电两两复位的间隔：第一对待到位后，再启动第二对 */
#define SERVO_HOME_PAIR_MS   1200U

/* 启动四路 PWM（两两分批复位）：
   先让 servo_1(PA9)/servo_3(PB0) 归零，等它们到位后，
   再让 servo_2(PA11)/servo_4(PB11) 归零。
   任何时刻最多只有两个舵机在动，峰值电流只有"四个同时"的一半，
   可避免上电瞬间把电源拉塌导致单片机复位。 */
static void Servo_Init(void)
{
  /* ---- 第一对：servo_1 + servo_3，复位到各自的初始角度 ---- */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);     /* servo_1  PA9  */
  __HAL_TIM_MOE_ENABLE(&htim1);              
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);     /* servo_3  PB0  */
  Servo_Write(0, HOME_S1);                      /* servo_1 -> 90 度 */
  Servo_Write(2, HOME_S3);                      /* servo_3 -> 90 度 */
  HAL_Delay(SERVO_HOME_PAIR_MS);                /* 等这一对转到位 */

  /* ---- 第二对：servo_2 + servo_4 ---- */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);     /* servo_2  PA11 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);     /* servo_4  PB11 */
  Servo_Write(1, HOME_S2);                      /* servo_2 -> 90 度 */
  Servo_Write(3, HOME_S4);                      /* servo_4 -> 90 度 */
  HAL_Delay(SERVO_HOME_PAIR_MS);                /* 等这一对转到位 */
}

/* ================= 心情 / 体力 显示 ================= */

/* 补零的 3 位数（OLED_ShowNum 是空格补齐，不能用）size=12 -> 6x8 */
static void Stat_Show3(uint8_t x, uint8_t page, uint8_t val)
{
  if (val > 100U) { val = 100U; }

  OLED_ShowChar(x,                    page, (uint8_t)('0' + (val / 100U) % 10U), 12U, 0U);
  OLED_ShowChar((uint8_t)(x + 6U),    page, (uint8_t)('0' + (val / 10U)  % 10U), 12U, 0U);
  OLED_ShowChar((uint8_t)(x + 12U),   page, (uint8_t)('0' +  val         % 10U), 12U, 0U);
}

static void Stat_Draw(void)
{
  Stat_Show3(STAT_X, STAT_MOOD_PAGE, stat_mood);   /* 爱心后面 */
  Stat_Show3(STAT_X, STAT_STAM_PAGE, stat_stam);   /* 鱼后面   */
}

/* 画一张图 + 补画两个数值（整屏刷新会盖掉数字）*/
static void UI_Show(uint8_t idx)
{
  bmp_idx = idx;
  OLED_DrawBMP(0, 0, 128, 8, bmp_list[bmp_idx], 0);
  Stat_Draw();
}

/* ================= 动作表 ================= */

/* 打招呼：servo_1 与 servo_3 同时向外转 50 度，然后缓慢复位
   （servo_2 / servo_4 始终不动）
   注意 servo_3 是镜像安装的，同样的物理方向要取相反的角度变化 */
#define GREET_DEG       50      /* 转动角度 */
#define GREET_S1    (HOME_S1 + GREET_DEG)      /* servo_1：90 + 50 = 140 */
#define GREET_S3    (HOME_S3 - GREET_DEG)      /* servo_3：90 - 50 =  40（镜像）*/
#define GREET_OUT_MS   800U     /* 转出去的时间 */
#define GREET_BACK_MS 1800U     /* 缓慢复位的时间 */

static const ServoSeg seg_greeting[] =
{
  { GREET_OUT_MS,  { GREET_S1,  -1, GREET_S3,  -1 } },
  { GREET_BACK_MS, { HOME_S1,   -1, HOME_S3,  -1 } }
};
#define STEP_MOVE_MS  500U     /* 一对舵机转动耗时 */
#define STEP_GAP_MS   120U     /* 一对转完停这么久，另一对再动 */

/* ---- 前进步态参数（步态角度围绕各自初始角度生成）---- */
#define WALK_SWING     30      /* 每条腿前后摆动幅度（度）：越大步幅越大 */
#define WALK_DIR_1      1      /* 每条腿的摆动方向：+1 / -1（哪条腿方向反了就翻转它）*/
#define WALK_DIR_2      1
#define WALK_DIR_3      1
#define WALK_DIR_4      1

/* 猫式四拍步态的角度
   布局：1=左前 2=左后 3=右后 4=右前；左侧腿角度增大=往前，右侧腿(3、4)镜像
   每腿在"前摆位"和"后摆位"之间来回，跨度约 100 度（一头抬脚、一头蹬地）*/
#define S1_FWD    40      /* 左前 前摆 */
#define S1_BACK  140      /* 左前 后摆 */
#define S2_FWD    10      /* 左后 前摆 */
#define S2_BACK  110      /* 左后 后摆 */
#define S3_FWD    40      /* 右后 前摆（镜像）*/
#define S3_BACK  140      /* 右后 后摆（镜像）*/
#define S4_FWD    10      /* 右前 前摆（镜像）*/
#define S4_BACK  100      /* 右前 后摆（镜像）*/


/* 猫式四拍步态：每段只动一条腿，其余三条撑地（同时最多 1 个舵机在动）
   顺序：左后前摆 -> 右后蹬地 -> 左前前摆 -> 右前蹬地
         右后前摆 -> 左后蹬地 -> 右前前摆 -> 左前蹬地   （循环）*/
#define WALK_MS    300U
#define WALK_GAP   70U

static const ServoSeg seg_stepa[] =
{
  { WALK_MS,  {     -1, S2_FWD,      -1,      -1 } },   /* 左后 前摆 */
  { WALK_GAP, {     -1,     -1, S3_BACK,      -1 } },   /* 右后 蹬地 */
  { WALK_MS,  { S1_FWD,     -1,      -1,      -1 } },   /* 左前 前摆 */
  { WALK_GAP, {     -1,     -1,      -1, S4_BACK } },   /* 右前 蹬地 */
  { WALK_MS,  {     -1,     -1,  S3_FWD,      -1 } },   /* 右后 前摆 */
  { WALK_GAP, {     -1, S2_BACK,     -1,      -1 } },   /* 左后 蹬地 */
  { WALK_MS,  {     -1,     -1,      -1,  S4_FWD } },   /* 右前 前摆 */
  { WALK_GAP, { S1_BACK,    -1,      -1,      -1 } }    /* 左前 蹬地 */
};

/* stepb 用同一套循环（walk_loop 会交替调用两者，等于连续重复这个循环）*/
static const ServoSeg seg_stepb[] =
{
  { WALK_MS,  {     -1, S2_FWD,      -1,      -1 } },
  { WALK_GAP, {     -1,     -1, S3_BACK,      -1 } },
  { WALK_MS,  { S1_FWD,     -1,      -1,      -1 } },
  { WALK_GAP, {     -1,     -1,      -1, S4_BACK } },
  { WALK_MS,  {     -1,     -1,  S3_FWD,      -1 } },
  { WALK_GAP, {     -1, S2_BACK,     -1,      -1 } },
  { WALK_MS,  {     -1,     -1,      -1,  S4_FWD } },
  { WALK_GAP, { S1_BACK,    -1,      -1,      -1 } }
};
/* 伸懒腰：servo_1 正向转、servo_4 反向转；1.5 秒转出去，1.5 秒复位
   servo_2 / servo_3 不参与（-1 = 保持不动）
   幅度可以分别设置：servo_4 初始 45 度，反转超过 45 度会到负值被夹到 0 度 */
#define RELAX_DEG_S1    80      /* servo_1 转动幅度 */
#define RELAX_DEG_S4    45      /* servo_4 转动幅度 */
#define RELAX_DIR_S4    (-1)    /* servo_4 方向：+1 正向 / -1 反向 */
#define RELAX_S1    (HOME_S1 + RELAX_DEG_S1)                       /* 90 + 80 = 170 */
#define RELAX_S4    (HOME_S4 + RELAX_DIR_S4 * RELAX_DEG_S4)        /* 45 - 80 = -35 -> 0 */
#define RELAX_OUT_MS   1500U    /* 转出去 1.5 秒 */
#define RELAX_BACK_MS  1500U    /* 1.5 秒内复位 */

static const ServoSeg seg_relax[] =
{
  { RELAX_OUT_MS,  { RELAX_S1,  -1, -1, RELAX_S4 } },
  { RELAX_BACK_MS, { HOME_S1,   -1, -1, HOME_S4 } }
};
/* 归位：分两对先后回 0 度（避免四个舵机同时启动把电源拉塌导致单片机复位）*/

#define HOME_MOVE_MS   1200U     /* 归位时每对舵机的耗时（慢一点，峰值电流更小）*/

/* 复位：分两对先后回到【各自的初始角度】（与上电复位完全一致）*/
static const ServoSeg seg_home[] =
{
  { HOME_MOVE_MS, { HOME_S1,  -1, HOME_S3,  -1 } },
  { STEP_GAP_MS,  {  -1,  -1,  -1,  -1 } },
  { HOME_MOVE_MS, {  -1, HOME_S2,  -1, HOME_S4 } },
  { STEP_GAP_MS,  {  -1,  -1,  -1,  -1 } }
};
static const ServoSeg seg_hold500[] = { {  500U, {  -1,  -1,  -1,  -1 } } };

static const ServoAction ACTION_greeting = { 2U, seg_greeting };
static const ServoAction ACTION_stepa    = { 8U, seg_stepa    };
static const ServoAction ACTION_stepb    = { 8U, seg_stepb    };
static const ServoAction ACTION_relax    = { 2U, seg_relax    };
static const ServoAction ACTION_home     = { 4U, seg_home     };
static const ServoAction ACTION_hold500  = { 1U, seg_hold500  };

/* ================= 动作执行器 ================= */

static void Action_Start(const ServoAction *a)
{
  uint8_t i;

  act_segs = a->segs;
  act_num  = a->seg_num;
  act_seg  = 0;
  act_t0   = HAL_GetTick();
  act_last = act_t0;
  for (i = 0; i < SERVO_NUM; i++) { act_from[i] = (int16_t)servo_deg[i]; }
}

static uint8_t Action_Busy(void)
{
  return (act_num != 0U) ? 1U : 0U;
}

static void Action_StopToHome(void)
{
  walk_loop = 0U;
  Action_Start(&ACTION_home);
}

/* 立即硬停（不给归位动作，用于进入疲累/伤心）*/
static void Action_Halt(void)
{
  act_num   = 0U;
  walk_loop = 0U;
  run_kind  = 0U;
}

static void Action_Task(void)
{
  const ServoSeg *sg;
  uint32_t now, elapsed;
  uint8_t  i;
  int32_t  deg;

  if (act_num == 0U) { return; }

  now = HAL_GetTick();
  if ((now - act_last) < 20U) { return; }
  act_last = now;

  sg = &act_segs[act_seg];
  elapsed = now - act_t0;
  if (elapsed > sg->ms) { elapsed = sg->ms; }

  for (i = 0; i < SERVO_NUM; i++)
  {
    if (sg->target[i] == -1) { continue; }
    deg = (int32_t)act_from[i]
        + ((int32_t)(sg->target[i] - act_from[i]) * (int32_t)elapsed) / (int32_t)sg->ms;
    Servo_Write(i, (int16_t)deg);
  }

  if (elapsed >= sg->ms)
  {
    act_seg++;
    if (act_seg >= act_num)
    {
      act_num = 0U;
      if (walk_loop != 0U)                     /* 前进：stepa / stepb 交替循环 */
      {
        walk_next = (uint8_t)(walk_next ^ 1U);
        Action_Start((walk_next != 0U) ? &ACTION_stepb : &ACTION_stepa);
      }
    }
    else
    {
      for (i = 0; i < SERVO_NUM; i++) { act_from[i] = (int16_t)servo_deg[i]; }
      act_t0   = now;
      act_last = now;
    }
  }
}

/* ================= 表演序列 ================= */

static const SeqStep seq_demo[] =
{
  { &ACTION_greeting,  1, 1U },
  { &ACTION_hold500,  -1, 0U },
  { &ACTION_stepa,     2, 1U },   /* 前进 8 步：合计只算【一次】动作 */
  { &ACTION_stepb,     2, 0U },
  { &ACTION_stepa,     2, 0U },
  { &ACTION_stepb,     2, 0U },
  { &ACTION_stepa,     2, 0U },
  { &ACTION_stepb,     2, 0U },
  { &ACTION_stepa,     2, 0U },
  { &ACTION_stepb,     2, 0U },
  { &ACTION_home,     -1, 0U },
  { &ACTION_hold500,  -1, 0U },
  { &ACTION_relax,     3, 1U },
  { &ACTION_hold500,  -1, 0U },
  { &ACTION_greeting,  1, 1U }
};

#define SEQ_DEMO_NUM  ((uint8_t)(sizeof(seq_demo) / sizeof(seq_demo[0])))

static void Seq_Start(void)
{
  seq_steps = seq_demo;
  seq_num   = SEQ_DEMO_NUM;
  seq_idx   = 0U;
  seq_show  = 0U;
}

static void Seq_Stop(void) { seq_num = 0U; }

static uint8_t Seq_Busy(void) { return (seq_num != 0U) ? 1U : 0U; }

static void Seq_Task(void);
static void Stat_Change(int16_t dm, int16_t ds);
static void Stat_CheckCond(void);

static void Seq_Task(void)
{
  if (seq_num == 0U)       { return; }
  if (Action_Busy() != 0U) { return; }

  if (seq_idx > 0U)
  {
    if (seq_steps[seq_idx - 1U].score != 0U)
    {
      Stat_Change(20, -10);
      if (ui_state != UI_SEQ) { return; }      /* 计分可能触发了疲累/伤心 -> 立刻让出 */
    }
  }

  if (seq_idx >= seq_num) { seq_num = 0U; return; }

  if (seq_steps[seq_idx].img >= 0)
  {
    seq_show = (uint8_t)seq_steps[seq_idx].img;
    UI_Show(seq_show);
  }

  Action_Start(seq_steps[seq_idx].act);
  seq_idx++;
}

/* ================= 疲累 / 伤心 ================= */

/* 疲累：屏幕 bmp6，2s 内拒绝所有动作，之后体力回满并回待机 */
static void UI_EnterTired(void)
{
  Seq_Stop();
  Action_Halt();
  UI_Show(BMP_TIRED);
  ui_state = UI_TIRED;
  tired_t0 = HAL_GetTick();
}

/* 伤心：屏幕 bmp5，2s 内拒绝 walk 与动作序列，之后恢复正常但屏幕不变 */
static void UI_EnterSad(void)
{
  Seq_Stop();
  Action_Halt();
  UI_Show(BMP_SAD);
  ui_state  = UI_IDLE;                       /* 仍是待机态，key_1 可用 */
  sad_until = HAL_GetTick() + SAD_MS;
}

/* 伤心限制窗口内 -> 1 */
static uint8_t SadBlocked(void)
{
  return ((int32_t)(HAL_GetTick() - sad_until) < 0) ? 1U : 0U;
}

/* 边沿触发检查：体力归零优先于心情归零 */
static void Stat_CheckCond(void)
{
  if (stat_stam > 0U) { latch_tired = 0U; }
  if (stat_mood > 0U) { latch_sad   = 0U; }

  if (ui_state == UI_TIRED)
  {
    return;                          /* 疲累中不再做二次判定 */
  }

  if ((stat_stam == 0U) && (latch_tired == 0U))
  {
    latch_tired = 1U;
    UI_EnterTired();                         /* 体力归零 -> 疲累（优先）*/
  }
  else if ((stat_mood == 0U) && (latch_sad == 0U))
  {
    latch_sad = 1U;
    UI_EnterSad();                           /* 心情归零 -> 伤心 */
  }
}

/* 改数值：clamp 0~100，变了就实时刷新，然后检查是否进入特殊状态 */
static void Stat_Change(int16_t dm, int16_t ds)
{
  int16_t m = (int16_t)stat_mood + dm;
  int16_t s = (int16_t)stat_stam + ds;

  if (m < 0)   { m = 0; }
  if (m > 100) { m = 100; }
  if (s < 0)   { s = 0; }
  if (s > 100) { s = 100; }

  if (((uint8_t)m != stat_mood) || ((uint8_t)s != stat_stam))
  {
    stat_mood = (uint8_t)m;
    stat_stam = (uint8_t)s;
    Stat_Draw();
    Stat_CheckCond();
  }
}

/* 待机计时：每满 10 秒 心情 -10、体力 +10；不满 10 秒不计入 */
static void Stat_IdleTask(void)
{
  if (ui_state != UI_IDLE)
  {
    stat_tick = HAL_GetTick();
    return;
  }

  if ((HAL_GetTick() - stat_tick) >= STAT_IDLE_MS)
  {
    stat_tick = HAL_GetTick();
    Stat_Change(-10, 10);
  }
}


/* ================= 板载 LED ================= */

static void Led_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  gpio.Pin   = LED_PIN;
  gpio.Mode  = GPIO_MODE_OUTPUT_PP;
  gpio.Pull  = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_PORT, &gpio);
  LED_OFF();
}

static void Led_BootFlash(void)
{
  uint8_t i;

  for (i = 0; i < LED_BOOT_TIMES; i++)
  {
    LED_ON();
    HAL_Delay(LED_BOOT_PERIOD_MS / 2U);
    LED_OFF();
    HAL_Delay(LED_BOOT_PERIOD_MS / 2U);
  }
}

static void Led_Task(void)
{
  uint32_t now  = HAL_GetTick();
  uint8_t  busy = (uint8_t)((Action_Busy() != 0U) || (Seq_Busy() != 0U));

  if (busy != 0U)
  {
    if ((now - led_tick) >= (LED_RUN_PERIOD_MS / 2U))
    {
      led_tick = now;
      led_on   = (uint8_t)(led_on ^ 1U);
      if (led_on != 0U) { LED_ON(); }
      else              { LED_OFF(); }
    }
  }
  else if (led_on != 0U)
  {
    led_on   = 0U;
    led_tick = now;
    LED_OFF();
  }
}

/* ================= 通用按键 ================= */

static uint8_t Key_Scan(KeyState *k)
{
  uint8_t raw = (HAL_GPIO_ReadPin(k->port, k->pin) == GPIO_PIN_SET) ? 1U : 0U;

  if (raw == k->last_raw)
  {
    if (k->cnt < KEY_STABLE_N) { k->cnt++; }
  }
  else
  {
    k->last_raw = raw;
    k->cnt = 1U;
  }

  if ((k->cnt >= KEY_STABLE_N) && (k->stable != raw))
  {
    k->stable = raw;
    if (k->stable == 0U) { return 1U; }
  }
  return 0U;
}

static void Key_Sync(void)
{
  uint8_t i;

  for (i = 0; i < 3U; i++)
  {
    uint8_t raw = (HAL_GPIO_ReadPin(keys[i].port, keys[i].pin) == GPIO_PIN_SET) ? 1U : 0U;
    keys[i].last_raw = raw;
    keys[i].stable   = raw;
    keys[i].cnt      = KEY_STABLE_N;
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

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
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  Led_Init();                                         /* 板载 LED，先熄灭 */

  OLED_Init();

  Servo_Init();                                       /* 四路 PWM，全部停在 0 度 */
  act_num    = 0U;
  walk_loop  = 0U;
  seq_num    = 0U;
  run_kind   = 0U;
  latch_tired = 0U;
  latch_sad   = 0U;
  sad_until   = 0U;

  stat_mood = STAT_100;                                /* 上电心情值 = 100 */
  stat_stam = STAT_100;                                /* 上电体力值 = 100 */
  stat_tick = HAL_GetTick();

  ui_state = UI_IDLE;
  UI_Show(0U);                                        /* bmp1 + 两个状态值 */

  Led_BootFlash();                                    /* 0.3s 闪 3 次，期间不响应按键 */

  /* 再刷一次待机画面：第一次若因 I2C 丢字节而缺像素，这一遍会补齐 */
  UI_Show(0U);

  Key_Sync();
  key_tick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* ---- 非阻塞任务 ---- */
    Action_Task();
    Seq_Task();
    Led_Task();
    Stat_IdleTask();                  /* 待机每 10 秒：心情 -10 / 体力 +10 */

    /* ---- 疲累状态计时：满 2s -> 体力回满 + 进入待机 ---- */
    if ((ui_state == UI_TIRED) && ((HAL_GetTick() - tired_t0) >= TIRED_MS))
    {
      stat_stam = STAT_100;           /* 体力回满 */
      Stat_Draw();
      latch_tired = 0U;               /* 已回满，重新武装 */
      ui_state = UI_IDLE;
      UI_Show(0U);                    /* 进入待机 -> bmp1 */
      Stat_CheckCond();               /* 心情若仍为 0 -> 接着进入伤心 */
    }

    /* ==================== 三键状态机 ==================== */
    if (HAL_GetTick() - key_tick >= KEY_SAMPLE_MS)
    {
      uint8_t k1, k2, k3;

      key_tick = HAL_GetTick();
      k1 = Key_Scan(&keys[0]);                      /* key_1  PA1 */
      k2 = Key_Scan(&keys[1]);                      /* key_2  PA3 */
      k3 = Key_Scan(&keys[2]);                      /* key_3  PA5 */

      switch (ui_state)
      {
        /* ---------- 待机 ---------- */
        case UI_IDLE:
          if (k1 != 0U)
          {
            ui_state = UI_SELECT;
            UI_Show(1U);
          }
          else if (k3 != 0U)
          {
            if (SadBlocked() == 0U)                 /* 伤心 2s 内拒绝动作序列 */
            {
              Seq_Start();
              ui_state = UI_SEQ;
            }
          }
          break;

        /* ---------- 选择 ---------- */
        case UI_SELECT:
          if (k1 != 0U)
          {
            uint8_t n = (uint8_t)(bmp_idx + 1U);
            if (n > 3U) { n = 1U; }
            UI_Show(n);
          }
          else if (k3 != 0U)
          {
            ui_state = UI_IDLE;
            UI_Show(0U);
          }
          else if (k2 != 0U)
          {
            if ((bmp_idx == 2U) && (SadBlocked() != 0U))
            {
              /* 伤心 2s 内拒绝 walk：不响应 */
            }
            else
            {
              ui_state = UI_RUN;
              if (bmp_idx == 1U)                    /* ciallo  */
              {
                run_kind  = 1U;
                walk_loop = 0U;
                Action_Start(&ACTION_greeting);
              }
              else if (bmp_idx == 2U)               /* 前进    */
              {
                run_kind  = 2U;
                walk_loop = 1U;
                walk_next = 0U;
                Action_Start(&ACTION_stepa);
              }
              else                                  /* 伸懒腰  */
              {
                run_kind  = 3U;
                walk_loop = 0U;
                Action_Start(&ACTION_relax);
              }
            }
          }
          break;

        /* ---------- 单动作执行中：屏蔽 key_1 / key_3 ---------- */
        case UI_RUN:
          if (k2 != 0U)
          {
            if (run_kind == 2U)                     /* 前进：以 key_2 为止结束 -> 计一次动作 */
            {
              Stat_Change(20, -10);
              if (ui_state != UI_RUN) { break; }    /* 计分触发了疲累/伤心 -> 让出 */
            }
            Action_StopToHome();
            run_kind  = 0U;
            walk_loop = 0U;
            ui_state  = UI_IDLE;
            UI_Show(0U);
          }
          else if (Action_Busy() == 0U)
          {
            if (run_kind != 2U)                     /* greeting / relax 完成 -> 计一次动作 */
            {
              Stat_Change(20, -10);
              if (ui_state != UI_RUN) { break; }
            }
            run_kind  = 0U;
            walk_loop = 0U;
            ui_state  = UI_IDLE;
            UI_Show(0U);
          }
          break;

        /* ---------- 表演序列中：屏蔽 key_1 / key_3 ---------- */
        case UI_SEQ:
          if (k2 != 0U)
          {
            Seq_Stop();
            Action_StopToHome();
            ui_state = UI_IDLE;
            UI_Show(0U);
          }
          else if (Seq_Busy() == 0U)
          {
            ui_state = UI_IDLE;
            UI_Show(0U);
          }
          break;

        /* ---------- 疲累：2s 内拒绝所有按键 ---------- */
        case UI_TIRED:
          break;

        default:
          ui_state = UI_IDLE;
          break;
      }
    }
  }                          /* while(1) 的闭合括号 —— 它在本区间内，必须保留！ */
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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

#ifdef  USE_FULL_ASSERT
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
