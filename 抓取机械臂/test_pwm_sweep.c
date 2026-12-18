#include "stm32f10x.h"

/* =========================================================================
 * 纯 PWM 测试 —— 只验证「PWM 能不能送到舵机」，别的什么都不管
 *
 * 完全不读 ADC、不做控制，四个通道同步输出同一个比较值，
 * 每 1.5 秒换一档，在 500 / 1500 / 2500 之间来回跳。
 *
 * 屏幕第一行显示当前写进 TIM3 的 CCR：
 *      "CCR 2500"
 *
 * 判断：
 *   舵机跟着动  -> PWM 和接线都正常，问题在控制逻辑
 *   舵机不动    -> 信号线没接到 PA6/PA7/PB0/PB1，或舵机模型/电源有问题
 *
 * 四路引脚：PA6(CCR1) PA7(CCR2) PB0(CCR3) PB1(CCR4)
 * ========================================================================= */

void SystemInit(void)
{
}

#define CCR_CENTER  1500
#define CCR_MIN     500
#define CCR_MAX     2500

#define STEP_MS     1500u

/* --- LCD1602 四线 --- */

#define LCD_RS_H()   (GPIOA->BSRR = (1u << 0))
#define LCD_RS_L()   (GPIOA->BRR  = (1u << 0))
#define LCD_E_H()    (GPIOA->BSRR = (1u << 1))
#define LCD_E_L()    (GPIOA->BRR  = (1u << 1))

#define M_D4  (1u << 8)
#define M_D5  (1u << 10)
#define M_D6  (1u << 11)
#define M_D7  (1u << 12)
#define M_HI  (M_D4 | M_D5 | M_D6 | M_D7)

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

static void lcd_delay(void)
{
    volatile uint16_t i;
    for (i = 0; i < 400u; i++) __NOP();
}

static void lcd_put4(uint8_t n)
{
    uint32_t hi = 0;

    GPIOA->BRR = M_HI;

    if (n & 0x1u) hi |= M_D4;
    if (n & 0x2u) hi |= M_D5;
    if (n & 0x4u) hi |= M_D6;
    if (n & 0x8u) hi |= M_D7;

    GPIOA->BSRR = hi;
    lcd_delay();

    LCD_E_H();
    lcd_delay();
    lcd_delay();
    LCD_E_L();
    lcd_delay();
}

static void lcd_write_byte(uint8_t b, uint8_t is_data)
{
    if (is_data) LCD_RS_H();
    else         LCD_RS_L();

    lcd_put4((uint8_t)(b >> 4));
    lcd_put4((uint8_t)(b & 0x0Fu));
}

static void lcd_cmd(uint8_t c)  { lcd_write_byte(c, 0u); }
static void lcd_data(uint8_t d) { lcd_write_byte(d, 1u); }

static void lcd_init(void)
{
    volatile uint32_t d;

    for (d = 0; d < 300000u; d++) __NOP();

    LCD_RS_L();

    lcd_put4(0x3u);
    for (d = 0; d < 20000u; d++) __NOP();
    lcd_put4(0x3u);
    for (d = 0; d < 5000u; d++) __NOP();
    lcd_put4(0x3u);
    lcd_put4(0x2u);

    lcd_cmd(0x28);
    lcd_cmd(0x0C);
    lcd_cmd(0x06);
    lcd_cmd(0x01);

    for (d = 0; d < 80000u; d++) __NOP();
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

static void lcd_u4(uint16_t v)
{
    if (v > 9999u) v = 9999u;
    if (v < 1000u) lcd_data(' ');
    if (v < 100u)  lcd_data(' ');
    if (v < 10u)   lcd_data(' ');
    lcd_data((uint8_t)('0' + (v / 1000u)));
    lcd_data((uint8_t)('0' + ((v / 100u) % 10u)));
    lcd_data((uint8_t)('0' + ((v / 10u) % 10u)));
    lcd_data((uint8_t)('0' + (v % 10u)));
}

int main(void)
{
    static const uint16_t seq[3] = { CCR_MIN, CCR_CENTER, CCR_MAX };
    uint8_t  idx = 0;
    uint32_t last_step = 0;

    RCC->APB2ENR |= (1u << 0) | (1u << 2) | (1u << 3);
    RCC->APB1ENR |= (1u << 1);

    /* PA0/PA1 = LCD 控制，PA2~PA5 不管，PA6/PA7 = TIM3 复用推挽 */
    GPIOA->CRL = 0xBB000033u;

    /* PA8/PA10/PA11/PA12 = LCD 高四位数据 */
    GPIOA->CRH &= ~((0xFu << 0) | (0xFu << 8) | (0xFu << 12) | (0xFu << 16));
    GPIOA->CRH |=  ((0x3u << 0) | (0x3u << 8) | (0x3u << 12) | (0x3u << 16));

    /* PB0/PB1 = TIM3 复用推挽 */
    GPIOB->CRL &= ~(0x000000FFu);
    GPIOB->CRL |=  (0x000000BBu);

    /* TIM3 50Hz，四通道全开 */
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
    lcd_init();

    lcd_goto(0, 0);
    lcd_puts("CCR ");
    lcd_u4(seq[idx]);
    lcd_puts("    ");

    lcd_goto(1, 0);
    lcd_puts("PWM SWEEP TEST ");

    last_step = g_ms;

    while (1) {
        uint32_t now = g_ms;

        if ((uint32_t)(now - last_step) >= STEP_MS) {
            uint16_t v;

            last_step = now;
            idx = (uint8_t)((idx + 1u) % 3u);
            v = seq[idx];

            TIM3->CCR1 = v;
            TIM3->CCR2 = v;
            TIM3->CCR3 = v;
            TIM3->CCR4 = v;

            lcd_goto(0, 0);
            lcd_puts("CCR ");
            lcd_u4(v);
            lcd_puts("    ");
        }
    }
}
