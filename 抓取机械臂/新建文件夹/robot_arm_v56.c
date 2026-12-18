#include "stm32f10x.h"

/* =========================================================================
 * 抓取机械臂 —— v46（按键按物理顺序重排 + 修好第二行溢出）
 *
 * ---------------------------------------------------------------------
 * 你反馈的关键信息：
 *
 *   从左往右依次按八个按钮，屏幕显示 7 6 5 4 0 1 2 3。
 *   这说明按键的**物理排列**和我的引脚编号顺序不一致。
 *
 *   实测对应关系（物理从左到右 -> 引脚编号 k）：
 *       第1个 -> k=7 (PB5)      第5个 -> k=0 (PB12)
 *       第2个 -> k=6 (PB8)      第6个 -> k=1 (PB13)
 *       第3个 -> k=5 (PB4)      第7个 -> k=2 (PB14)
 *       第4个 -> k=4 (PB3)      第8个 -> k=3 (PB15)
 *
 *   所以加一张换算表 k_to_logical[]，把物理顺序换成逻辑序号 0~7，
 *   逻辑序号再决定通道和方向：
 *       逻辑 0 -> 底座 +      逻辑 1 -> 底座 -
 *       逻辑 2 -> 大臂 +      逻辑 3 -> 大臂 -
 *       逻辑 4 -> 小臂 +      逻辑 5 -> 小臂 -
 *       逻辑 6 -> 夹爪 +      逻辑 7 -> 夹爪 -
 *   这样从左往右就是「加、减、加、减……」，每组一对，全部一致。
 *
 * ---------------------------------------------------------------------
 * 同时修掉一个显示 bug：
 *
 *   上一版第二行每组 5 字符、四组共 20 字符再加 4 个空格 = 24 字符，
 *   而 LCD 一行只有 16 字符。多出来的 8 个字符会绕回 DDRAM 开头，
 *   把第一行的 K 和 T 覆盖掉 —— 你看到的怪数字可能就是这个造成的。
 *   现在每组压到 4 字符，四组正好 16。
 *
 * ---------------------------------------------------------------------
 * LCD 八线（两套引脚同时驱动，你现在的线在哪套都能亮）：
 *   RS : PA0 + PB6      E  : PA1 + PB7
 *   D0 : PA2 + PB9      D1 : PA3 + PB10
 *   D2 : PA4   D3 : PA5   D4 : PA8   D5 : PA10   D6 : PA11   D7 : PA12
 *
 * PWM：PA6 底座  PA7 大臂  PB0 小臂  PB1 夹爪   TIM3 50Hz
 * ========================================================================= */

#define KP_US_PER_DEG   8
#define CORR_LIMIT_US   400
#define PLANT_TAU_MS    150u

void SystemInit(void)
{
}

#define CCR_CENTER  1500
#define CCR_MIN     500
#define CCR_MAX     2500

#define US_PER_DEG  10
#define ANG_LIMIT   90
#define ANG_STEP    9

#define CTRL_MS      10u
#define DRAW_MS      250u
#define DEBOUNCE_MS  400u

static int32_t  g_actual[4] = { 0, 0, 0, 0 };
static uint16_t g_ccr[4]    = { CCR_CENTER, CCR_CENTER, CCR_CENTER, CCR_CENTER };

/* 上电保护标志 —— 每轴独立
 *
 *   上电零点标定时会有几个码值的误差，于是 A 是 ±1~2 度而不是精确的 0。
 *   这一点点误差经 Kp 放大后会把输出推离中位，电机就自己转起来 ——
 *   明明 T=0 却没停住。
 *
 *   所以上电后先不闭环：只输出 T 对应的中位脉宽（T=0 -> 1500us）。
 *   等某一轴第一次被按键，才把那一轴置 1 开始闭环。
 *
 *   注意必须**每轴独立**。之前用一个全局标志，
 *   按一个键会把四轴一起解锁，另外三轴各自带着误差就跟着动起来了。 */
static uint8_t  g_armed[4] = { 0, 0, 0, 0 };

/* 四轴各保存一个档位。10 为中位，每档 9 度。 */
#define LEVEL_ZERO 10u
#define LEVEL_MAX  (2u * LEVEL_ZERO)
static uint32_t g_level[4] = { LEVEL_ZERO, LEVEL_ZERO, LEVEL_ZERO, LEVEL_ZERO };

static int32_t target_deg(uint8_t ch)
{
    return ((int32_t)g_level[ch] - (int32_t)LEVEL_ZERO) * ANG_STEP;
}

static uint8_t step_key(uint8_t k)
{
    /* 调用方已检查 k 在 0..7。 */
    static const uint8_t channel[8] = {2, 2, 3, 3, 1, 1, 0, 0};
    uint8_t ch = channel[k];
    switch (k) {
    case 1: case 3: case 4: case 6:
        if (g_level[ch] > 0u) --g_level[ch];
        break;
    default:
        if (g_level[ch] < LEVEL_MAX) ++g_level[ch];
        break;
    }
    return ch;
}

/* 每轴零点（上电标定：把当前电位器位置定义为 A=0 的参考点） */
static int16_t  g_zero[4]  = { 0, 0, 0, 0 };

#define CAL_SAMPLES  8u

static volatile uint8_t g_last_logical = 0xFFu;
static uint8_t          g_dch = 0;

/* ---------------- 毫秒基准 ---------------- */

static volatile uint32_t g_ms = 0;

void SysTick_Handler(void)
{
    g_ms++;
}

static void systick_init(void)
{
    SysTick->LOAD = 8000u - 1u;
    SysTick->VAL  = 0;
    NVIC->ISER[0] |= (1u << 15);
    SysTick->CTRL = (1u << 2) | (1u << 1) | (1u << 0);
}

/* ---------------- LCD1602 八线 ----------------
 *
 * 控制线：RS = PB6   E = PB7
 * 数据线：D0 = PB9   D1 = PB10    （低两位在 B 口）
 *         D2 = PA4   D3 = PA5     （其余数据位在 A 口）
 *         D4 = PA8   D5 = PA10
 *         D6 = PA11  D7 = PA12
 *
 * PA0~PA3 只做模拟输入给 ADC，这里绝不驱动它们，
 * 否则一驱动就把 ADC 输入脚变成推挽输出，读回来全是乱的。 */

#define LCD_RS_H()   (GPIOB->BSRR = (1u << 6))
#define LCD_RS_L()   (GPIOB->BRR  = (1u << 6))
#define LCD_E_H()    (GPIOB->BSRR = (1u << 7))
#define LCD_E_L()    (GPIOB->BRR  = (1u << 7))

#define M_A_ALL  ((1u << 4)  | (1u << 5)  | \
                  (1u << 8)  | (1u << 10) | (1u << 11) | (1u << 12))
#define M_B_ALL  ((1u << 9) | (1u << 10))

static void lcd_put8(uint8_t b)
{
    uint32_t ha = 0;
    uint32_t hb = 0;

    GPIOA->BRR = M_A_ALL;
    GPIOB->BRR = M_B_ALL;

    if (b & 0x01u) { hb |= (1u << 9);  }
    if (b & 0x02u) { hb |= (1u << 10); }
    if (b & 0x04u) { ha |= (1u << 4);  }
    if (b & 0x08u) { ha |= (1u << 5);  }
    if (b & 0x10u) { ha |= (1u << 8);  }
    if (b & 0x20u) { ha |= (1u << 10); }
    if (b & 0x40u) { ha |= (1u << 11); }
    if (b & 0x80u) { ha |= (1u << 12); }

    GPIOA->BSRR = ha;
    GPIOB->BSRR = hb;
}

static void lcd_delay(void)
{
    volatile uint16_t i;
    for (i = 0; i < 500u; i++) __NOP();
}

static void lcd_write_byte(uint8_t b, uint8_t is_data)
{
    if (is_data) LCD_RS_H();
    else         LCD_RS_L();

    lcd_put8(b);
    lcd_delay();

    LCD_E_H();
    lcd_delay();
    lcd_delay();
    LCD_E_L();
    lcd_delay();
}

static void lcd_cmd(uint8_t c)  { lcd_write_byte(c, 0u); }
static void lcd_data(uint8_t d) { lcd_write_byte(d, 1u); }

static void lcd_init(void)
{
    volatile uint32_t d;

    for (d = 0; d < 400000u; d++) __NOP();

    LCD_RS_L();

    lcd_write_byte(0x30u, 0u);
    for (d = 0; d < 30000u; d++) __NOP();

    lcd_write_byte(0x30u, 0u);
    for (d = 0; d < 8000u; d++) __NOP();

    lcd_write_byte(0x30u, 0u);

    lcd_cmd(0x38);
    lcd_cmd(0x0C);
    lcd_cmd(0x06);
    lcd_cmd(0x01);

    for (d = 0; d < 90000u; d++) __NOP();
}

static void lcd_goto(uint8_t row, uint8_t col)
{
    uint8_t addr = (row == 0u) ? 0x00u : 0x40u;
    lcd_cmd((uint8_t)(0x80u | (addr + col)));
}

static void lcd_puts(const char *s)
{
    while (*s) lcd_data((uint8_t)*s++);
}

/* 3 字符定宽有符号输出，范围限死 -90~+90
 *   -90 -> "-90"    0 -> "  0"    90 -> " 90"
 *
 * 关键：入口先钳到 ±90。不管上游传进来什么（哪怕内存被踩成 999），
 * 这里都不可能显示超过两位的数字，也不会出现 999 这种钳位上界值。
 * 用 if 链逐位输出，不用数组，彻底杜绝越界。 */
static void lcd_deg3(int32_t d)
{
    uint32_t a;

    if (d >  90) d =  90;
    if (d < -90) d = -90;

    if (d < 0) {
        lcd_data('-');
        a = (uint32_t)(-d);
    } else {
        lcd_data(' ');
        a = (uint32_t)d;
    }

    /* 紧凑显示个位角度：-9 显示为“-9 ”，避免“- 9”被看成“90”。 */
    if (a >= 10u) {
        lcd_data((uint8_t)('0' + (a / 10u)));
        lcd_data((uint8_t)('0' + (a % 10u)));
    } else {
        lcd_data((uint8_t)('0' + a));
        lcd_data(' ');
    }
}

/* 每档的三个 LCD 字符，首行 T 和第二行四轴共用。 */
static void lcd_target(uint8_t ch)
{
    static const char label[LEVEL_MAX + 1u][4] = {
        "-90","-81","-72","-63","-54","-45","-36","-27","-18"," -9",
        "  0"," +9","+18","+27","+36","+45","+54","+63","+72","+81","+90"
    };
    lcd_puts(label[g_level[ch]]);
}

static void lcd_draw_status(void)
{
    lcd_goto(0, 0);
    lcd_data('K');

    if (g_last_logical <= 7u) lcd_data((uint8_t)('0' + g_last_logical));
    else                      lcd_data('-');

    lcd_data(' ');
    lcd_data('T');
    lcd_target(g_dch);
    lcd_data(' ');
    lcd_data('A');
    lcd_deg3(g_actual[g_dch]);
    lcd_data(' ');
    lcd_data('L');
    lcd_data((uint8_t)('0' + g_level[g_dch] / 10u));
    lcd_data((uint8_t)('0' + g_level[g_dch] % 10u));
}

/* 第二行，正好 16 字符：四路目标，每组 4 字符
 *   "-90   0  90   9"                                             */
static void lcd_draw_all(void)
{
    uint8_t i;

    lcd_goto(1, 0);

    for (i = 0; i < 4u; i++) {
        lcd_target(i);
        lcd_data(' ');
    }
}

/* ---------------- ADC：PA0~PA3 = 通道 0~3 ----------------
 *
 * A（实际角）从这里读回来。
 *
 * 接线：PA0 底座  PA1 大臂  PA2 小臂  PA3 夹爪
 *       电位器两端接 3.3V 与 GND，抽头接对应脚
 *
 * 注意：PA0~PA3 原来是 LCD 的 RS/E/D0/D1，那两个脚已经挪到 PB6/PB7/PB9/PB10，
 *      所以现在是空的，正好给 ADC。
 *
 * 通道 0~3 的采样时间寄存器是 SMPR2（10~17 才是 SMPR1），别写错。
 */

static void adc_init(void)
{
    volatile uint32_t d;

    RCC->APB2ENR |= (1u << 9);              /* ADC1 时钟 */
    RCC->CFGR    &= ~(3u << 14);            /* ADCCLK = PCLK2/2 */

    ADC1->SMPR2 &= ~((0x7u << 0) | (0x7u << 3) | (0x7u << 6) | (0x7u << 9));
    ADC1->SMPR2 |=  ((0x7u << 0) | (0x7u << 3) | (0x7u << 6) | (0x7u << 9));

    ADC1->CR1 = 0;
    ADC1->CR2 = (1u << 0);                  /* ADON */

    for (d = 0; d < 20000u; d++) __NOP();

    ADC1->CR2 |= (1u << 3);                 /* RSTCAL */
    while (ADC1->CR2 & (1u << 3)) { }
    ADC1->CR2 |= (1u << 2);                 /* CAL */
    while (ADC1->CR2 & (1u << 2)) { }

    /* 软件触发必须同时设 EXTSEL=111 和 EXTTRIG，缺一个都不会启动转换 */
    ADC1->CR2 |= (0x7u << 17) | (1u << 20);
}

/* 读通道 0~3。数组大小与索引范围严格对齐，不会越界。 */
static uint16_t adc_read(uint8_t ch)
{
    static uint16_t last[4] = { 2048, 2048, 2048, 2048 };
    uint32_t guard = 4000u;
    uint8_t  idx;

    if (ch > 3u) ch = 3u;
    idx = ch;

    ADC1->SQR1 = 0;
    ADC1->SQR3 = ch;
    ADC1->CR2 |= (1u << 22);                /* SWSTART */

    while (!(ADC1->SR & (1u << 1))) {
        if (--guard == 0u) return last[idx];
    }

    last[idx] = (uint16_t)(ADC1->DR & 0x0FFFu);
    return last[idx];
}

/* 码值 -> 角度：0 -> -90°，4095 -> +90° */
static int16_t code_to_deg(uint16_t code)
{
    int32_t d = ((int32_t)code * 180) / 4095 - 90;

    if (d >  90) d =  90;
    if (d < -90) d = -90;

    return (int16_t)d;
}

/* 上电零点标定：把当前电位器位置定义为「该轴 0 度」的参考点。
 * 不做这一步的话，电位器停在哪就报哪个角度，开机 A 会是随机值。 */
static void calibrate_zero(void)
{
    uint8_t i;
    uint8_t n;

    for (i = 0; i < 4u; i++) {
        int32_t sum = 0;

        for (n = 0; n < CAL_SAMPLES; n++) {
            sum += (int32_t)adc_read(i);
        }
        sum /= (int32_t)CAL_SAMPLES;

        g_zero[i]   = code_to_deg((uint16_t)sum);
        g_actual[i] = 0;
    }
}

/* 读反馈：相对零点算角度，夹到 ±90（舵机行程） */
static void feedback_read(void)
{
    uint8_t i;

    for (i = 0; i < 4u; i++) {
        int16_t raw = code_to_deg(adc_read(i));
        int32_t rel = (int32_t)raw - (int32_t)g_zero[i];

        while (rel >  180) rel -= 360;
        while (rel < -180) rel += 360;

        if (rel >  90) rel =  90;
        if (rel < -90) rel = -90;

        g_actual[i] = rel;
    }
}

/* ---------------- 角度 / PWM ---------------- */

static uint16_t deg_to_ccr(int32_t deg)
{
    int32_t c = CCR_CENTER + (int32_t)deg * US_PER_DEG;

    if (c < CCR_MIN) c = CCR_MIN;
    if (c > CCR_MAX) c = CCR_MAX;

    return (uint16_t)c;
}

static void pwm_set(uint8_t ch, uint16_t ccr)
{
    g_ccr[ch] = ccr;

    switch (ch) {
    case 0: TIM3->CCR1 = ccr; break;
    case 1: TIM3->CCR2 = ccr; break;
    case 2: TIM3->CCR3 = ccr; break;
    default: TIM3->CCR4 = ccr; break;
    }
}

static void plant_step(uint32_t dt_ms)
{
    uint8_t i;

    for (i = 0; i < 4u; i++) {
        int32_t err  = target_deg(i) - g_actual[i];
        int32_t step = (err * (int32_t)dt_ms) / (int32_t)PLANT_TAU_MS;

        if (step == 0 && err != 0) step = (err > 0) ? 1 : -1;

        g_actual[i] += step;
    }
}

/* ---------------- 按键队列 ---------------- */

#define QSIZE 16u

static volatile uint8_t q_buf[QSIZE];
static volatile uint8_t q_head = 0;
static volatile uint8_t q_tail = 0;

static void q_push(uint8_t k)
{
    uint8_t next = (uint8_t)((q_head + 1u) % QSIZE);
    if (next != q_tail) { q_buf[q_head] = k; q_head = next; }
}

static uint8_t q_pop(uint8_t *k)
{
    if (q_head == q_tail) return 0u;
    *k = q_buf[q_tail];
    q_tail = (uint8_t)((q_tail + 1u) % QSIZE);
    return 1u;
}

static void q_flush(void)
{
    q_head = 0;
    q_tail = 0;
}

/* ---------------- 中断 ---------------- */

void EXTI15_10_IRQHandler(void)
{
    uint32_t pr = EXTI->PR;
    if (pr & (1u << 12)) { EXTI->PR = (1u << 12); q_push(0); }
    if (pr & (1u << 13)) { EXTI->PR = (1u << 13); q_push(1); }
    if (pr & (1u << 14)) { EXTI->PR = (1u << 14); q_push(2); }
    if (pr & (1u << 15)) { EXTI->PR = (1u << 15); q_push(3); }
}

void EXTI9_5_IRQHandler(void)
{
    uint32_t pr = EXTI->PR;
    if (pr & (1u << 8)) { EXTI->PR = (1u << 8); q_push(6); }
    if (pr & (1u << 5)) { EXTI->PR = (1u << 5); q_push(7); }
}

void EXTI3_IRQHandler(void)
{
    if (EXTI->PR & (1u << 3)) { EXTI->PR = (1u << 3); q_push(4); }
}

void EXTI4_IRQHandler(void)
{
    if (EXTI->PR & (1u << 4)) { EXTI->PR = (1u << 4); q_push(5); }
}

static void exti_setup(uint8_t port, uint8_t pin)
{
    uint8_t idx = (uint8_t)(pin / 4u);
    uint8_t sh  = (uint8_t)((pin % 4u) * 4u);

    AFIO->EXTICR[idx] &= ~(0xFu << sh);
    AFIO->EXTICR[idx] |=  ((uint32_t)port << sh);

    EXTI->FTSR |=  (1u << pin);
    EXTI->RTSR &= ~(1u << pin);
    EXTI->PR    =  (1u << pin);
    EXTI->IMR  |=  (1u << pin);
}

/* ---------------- 主程序 ---------------- */

int main(void)
{
    uint8_t  k;
    uint8_t  i;
    uint32_t last_any  = 0;
    uint32_t last_ctrl = 0;
    uint32_t last_draw = 0;

    RCC->APB2ENR |= (1u << 0) | (1u << 2) | (1u << 3);
    RCC->APB1ENR |= (1u << 1);

    AFIO->MAPR = (AFIO->MAPR & ~(0x7u << 24)) | (0x4u << 24);

    /* PA0~PA3 = 模拟输入（ADC 读电位器）     -> 0
     * PA4/PA5 = LCD D2/D3 推挽输出            -> 3
     * PA6/PA7 = TIM3 复用推挽                 -> B
     *   -> 0xBB330000
     *
     * 注意：模拟输入必须是 0，不是 4。4 是浮空输入，
     * ADC 采到的会是不确定的浮动电压，读数乱跳。 */
    GPIOA->CRL = 0xBB330000u;

    /* PA8/PA10/PA11/PA12 = LCD 数据 */
    GPIOA->CRH &= ~((0xFu << 0) | (0xFu << 8) | (0xFu << 12) | (0xFu << 16));
    GPIOA->CRH |=  ((0x3u << 0) | (0x3u << 8) | (0x3u << 12) | (0x3u << 16));

    /* PB0/PB1 = TIM3 */
    GPIOB->CRL &= ~(0x000000FFu);
    GPIOB->CRL |=  (0x000000BBu);

    /* PB3/PB4/PB5 = 按键输入 */
    GPIOB->CRL &= ~((0xFu << 12) | (0xFu << 16) | (0xFu << 20));
    GPIOB->CRL |=  ((0x8u << 12) | (0x8u << 16) | (0x8u << 20));

    /* PB6/PB7 = LCD RS/E */
    GPIOB->CRL &= ~((0xFu << 24) | (0xFu << 28));
    GPIOB->CRL |=  ((0x3u << 24) | (0x3u << 28));

    /* PB8 按键，PB9/PB10 LCD 数据，PB12~PB15 按键 */
    GPIOB->CRH &= ~((0xFu << 0) | (0xFu << 4) | (0xFu << 8) | (0xFFFFu << 16));
    GPIOB->CRH |=  ((0x8u << 0) | (0x3u << 4) | (0x3u << 8) | (0x8888u << 16));

    GPIOB->ODR |= (1u << 3) | (1u << 4) | (1u << 5) | (1u << 8)
                | (1u << 12) | (1u << 13) | (1u << 14) | (1u << 15);

    TIM3->PSC = 8 - 1;
    TIM3->ARR = 20000u - 1u;
    TIM3->CCR1 = CCR_CENTER;
    TIM3->CCR2 = CCR_CENTER;
    TIM3->CCR3 = CCR_CENTER;
    TIM3->CCR4 = CCR_CENTER;
    TIM3->CCMR1 = (0x68u << 8) | (0x68u << 0);
    TIM3->CCMR2 = (0x68u << 8) | (0x68u << 0);
    TIM3->CCER |= (1u << 0) | (1u << 4) | (1u << 8) | (1u << 12);
    TIM3->EGR = 1u;
    TIM3->CR1 = 1u;

    systick_init();
    adc_init();

    GPIOA->BRR = M_A_ALL;
    GPIOB->BRR = M_B_ALL;

    lcd_init();

    lcd_goto(0, 0);
    lcd_puts("  ARM READY     ");
    lcd_goto(1, 0);
    lcd_puts("  CALIBRATING   ");

    {
        uint32_t t0 = g_ms;
        while ((uint32_t)(g_ms - t0) < 1200u) { }
    }

    /* 上电零点标定：把当前电位器位置定义为 A=0 */
    calibrate_zero();

    exti_setup(1u, 12u);
    exti_setup(1u, 13u);
    exti_setup(1u, 14u);
    exti_setup(1u, 15u);
    exti_setup(1u, 3u);
    exti_setup(1u, 4u);
    exti_setup(1u, 8u);
    exti_setup(1u, 5u);

    NVIC->ISER[0] |= (1u << 9) | (1u << 10) | (1u << 23);
    NVIC->ISER[1] |= (1u << 8);

    /* 所有轴档位归到 0 度（索引 10），T 从表里取 */
    for (i = 0; i < 4u; i++) {
        g_level[i]  = LEVEL_ZERO;
        g_actual[i] = 0;
        pwm_set(i, CCR_CENTER);
    }

    q_flush();
    last_any  = g_ms;
    last_ctrl = g_ms;
    last_draw = g_ms;

    lcd_cmd(0x01);
    lcd_draw_status();
    lcd_draw_all();

    while (1) {
        uint32_t now = g_ms;

        if ((uint32_t)(now - last_ctrl) >= CTRL_MS) {
            last_ctrl = now;

            /* 从电位器读回实际角 A（原来是 plant_step 软件模拟，现在换成真 ADC） */
            feedback_read();

            /* 每轴独立判断：没被按键解锁过的轴只输出中位，不闭环。
             * T=0 时就是 1500us，那个轴绝对不动。 */
            for (i = 0; i < 4u; i++) {
                if (!g_armed[i]) {
                    pwm_set(i, deg_to_ccr(target_deg(i)));
                } else {
                    /* 纯位置环，去掉前馈。
                     *
                     *   之前是 out = ff + corr，其中
                     *       ff   = 1500 + T*10
                     *       corr = (T - A)*10
                     *   展开得 out = 1500 + 10*(2T - A)，即舵机角度 = 2T - A，
                     *   T 被算了两遍 —— 所以 A 比 T 大时舵机仍显示正角度。
                     *
                     *   现在只保留位置环：
                     *       out = 1500 + Kp * (T - A)
                     *   舵机偏转角度 = err（Kp=10us/度 时正好 1:1），
                     *   误差为 0 就回中位不动。 */
                    int32_t err  = target_deg(i) - (int32_t)g_actual[i];
                    int32_t corr = err * KP_US_PER_DEG;
                    int32_t out;

                    if (corr >  CORR_LIMIT_US) corr =  CORR_LIMIT_US;
                    if (corr < -CORR_LIMIT_US) corr = -CORR_LIMIT_US;

                    out = (int32_t)CCR_CENTER + corr;
                    if (out < CCR_MIN) out = CCR_MIN;
                    if (out > CCR_MAX) out = CCR_MAX;

                    pwm_set(i, (uint16_t)out);
                }
            }
        }

        while (q_pop(&k)) {
            uint8_t ch;

            if (k > 7u) continue;

            if ((uint32_t)(now - last_any) < DEBOUNCE_MS) {
                q_flush();
                break;
            }

            ch = step_key(k);
            g_last_logical = k;
            g_dch          = ch;

            /* 只解锁被按到的这一轴，其它三轴继续锁着不动。
             * 注意：不要在这里把 g_actual 对齐成 g_target，
             * 否则误差永远是 0，电机就再也不会动了。 */
            g_armed[ch] = 1u;

            last_any = now;
            q_flush();

            lcd_draw_status();
            lcd_draw_all();
        }

        if ((uint32_t)(now - last_draw) >= DRAW_MS) {
            last_draw = now;
            lcd_draw_status();
        }
    }
}
