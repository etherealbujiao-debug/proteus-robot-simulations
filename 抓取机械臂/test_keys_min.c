#include "stm32f10x.h"

/* =========================================================================
 * 最小验证固件 —— 只测两件事，不碰 ADC、不碰电机
 *
 * 第一行：负号 / 正号能不能显示
 *      "-9 -1 +9 +1    "
 *   如果 '-' 或 '+' 显示成空白，说明 LCD 模型渲染有问题，
 *   之前所有「负号消失」都是这个原因。
 *
 * 第二行：最后按下的键编号 + 按了几次
 *      "K1 N003        "
 *   按一下减键，看 K 后面是几。
 *
 * 按键编号：
 *   K0 PB12   K1 PB13   K2 PB14   K3 PB15
 *   K4 PB3    K5 PB4    K6 PB8    K7 PB5
 * ========================================================================= */

void SystemInit(void)
{
}

/* ---------------- LCD1602 四线 ---------------- */

#define LCD_RS_H()   (GPIOA->BSRR = (1u << 0))
#define LCD_RS_L()   (GPIOA->BRR  = (1u << 0))
#define LCD_E_H()    (GPIOA->BSRR = (1u << 1))
#define LCD_E_L()    (GPIOA->BRR  = (1u << 1))

#define M_D4  (1u << 8)
#define M_D5  (1u << 10)
#define M_D6  (1u << 11)
#define M_D7  (1u << 12)
#define M_HI  (M_D4 | M_D5 | M_D6 | M_D7)

static void lcd_delay(void)
{
    volatile uint16_t i;
    for (i = 0; i < 500u; i++) __NOP();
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

    for (d = 0; d < 400000u; d++) __NOP();

    LCD_RS_L();

    lcd_put4(0x3u);
    for (d = 0; d < 30000u; d++) __NOP();
    lcd_put4(0x3u);
    for (d = 0; d < 8000u; d++) __NOP();
    lcd_put4(0x3u);
    lcd_put4(0x2u);

    lcd_cmd(0x28);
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

/* ---------------- 按键 ---------------- */

static volatile uint8_t  g_k     = 0xFFu;   /* 最后按下的编号 */
static volatile uint16_t g_count = 0;       /* 按下次数 */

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
    uint32_t last = 0;

    RCC->APB2ENR |= (1u << 0) | (1u << 2);
    RCC->APB1ENR |= 0;

    AFIO->MAPR = (AFIO->MAPR & ~(0x7u << 24)) | (0x4u << 24);

    /* PA0/PA1 = LCD 控制，PA8/PA10/PA11/PA12 = LCD 数据 */
    GPIOA->CRL = 0x00000033u;

    GPIOA->CRH &= ~((0xFu << 0) | (0xFu << 8) | (0xFu << 12) | (0xFu << 16));
    GPIOA->CRH |=  ((0x3u << 0) | (0x3u << 8) | (0x3u << 12) | (0x3u << 16));

    /* 按键上拉输入：PB3 PB4 PB5 */
    GPIOB->CRL &= ~((0xFu << 12) | (0xFu << 16) | (0xFu << 20));
    GPIOB->CRL |=  ((0x8u << 12) | (0x8u << 16) | (0x8u << 20));

    /* PB8 PB12 PB13 PB14 PB15 */
    GPIOB->CRH &= ~((0xFu << 0) | (0xFFFFu << 16));
    GPIOB->CRH |=  ((0x8u << 0) | (0x8888u << 16));

    GPIOB->ODR |= (1u << 3) | (1u << 4) | (1u << 5) | (1u << 8)
                | (1u << 12) | (1u << 13) | (1u << 14) | (1u << 15);

    SysTick->LOAD = 8000u - 1u;
    SysTick->VAL  = 0;
    NVIC->ISER[0] |= (1u << 15);
    SysTick->CTRL = (1u << 2) | (1u << 1) | (1u << 0);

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

    lcd_init();

    /* 第一行：测负号和正号能不能显示 */
    lcd_goto(0, 0);
    lcd_puts("-9 -1 +9 +1    ");

    /* 第二行：按键信息 */
    lcd_goto(1, 0);
    lcd_puts("K- N000        ");

    while (1) {
        while (q_pop(&k)) {
            g_k = k;
            if (g_count < 999u) g_count++;

            lcd_goto(1, 0);
            lcd_data('K');
            lcd_data((uint8_t)('0' + (g_k & 0x7u)));
            lcd_puts(" N");
            lcd_data((uint8_t)('0' + (g_count / 100u) % 10u));
            lcd_data((uint8_t)('0' + (g_count / 10u) % 10u));
            lcd_data((uint8_t)('0' + (g_count % 10u)));
            lcd_puts("        ");
        }

        (void)last;
    }
}
