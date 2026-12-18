#include "stm32f10x.h"

/* =========================================================================
 * LCD1602 最小测试 —— 只显示固定文字，不碰按键/PWM
 *
 * 8 线接线：
 *   RS = PA0    E  = PA1
 *   D0 = PA2    D1 = PA3    D2 = PA4    D3 = PA5
 *   D4 = PA8    D5 = PA10   D6 = PA11   D7 = PA12
 *   RW = GND    VSS = GND   VDD = +5V   VEE = GND
 *
 * 应该显示：
 *   第一行：HELLO WORLD
 *   第二行：1234567890123456
 *
 * 第二行是 16 个字符，用来验证整行宽度是否正常。
 * ========================================================================= */

void SystemInit(void)
{
}

#define LCD_RS_H()   (GPIOA->BSRR = (1u << 0))
#define LCD_RS_L()   (GPIOA->BRR  = (1u << 0))
#define LCD_E_H()    (GPIOA->BSRR = (1u << 1))
#define LCD_E_L()    (GPIOA->BRR  = (1u << 1))

#define M_LO  0x003Cu

#define M_D4  (1u << 8)
#define M_D5  (1u << 10)
#define M_D6  (1u << 11)
#define M_D7  (1u << 12)

static void lcd_put8(uint8_t b)
{
    uint32_t hi = 0;

    GPIOA->BRR  = M_LO;
    GPIOA->BSRR = ((uint32_t)(b & 0x0Fu) << 2);

    GPIOA->BRR = M_D4 | M_D5 | M_D6 | M_D7;

    if (b & 0x10u) hi |= M_D4;
    if (b & 0x20u) hi |= M_D5;
    if (b & 0x40u) hi |= M_D6;
    if (b & 0x80u) hi |= M_D7;

    GPIOA->BSRR = hi;
}

static void lcd_delay(void)
{
    volatile uint16_t i;
    for (i = 0; i < 400u; i++) __NOP();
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

    for (d = 0; d < 300000u; d++) __NOP();

    LCD_RS_L();

    lcd_write_byte(0x30u, 0u);
    for (d = 0; d < 20000u; d++) __NOP();

    lcd_write_byte(0x30u, 0u);
    for (d = 0; d < 5000u; d++) __NOP();

    lcd_write_byte(0x30u, 0u);

    lcd_cmd(0x38);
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

int main(void)
{
    volatile uint32_t d;

    RCC->APB2ENR |= (1u << 2);

    /* PA0~PA5 推挽输出 */
    GPIOA->CRL &= ~(0x00FFFFFFu);
    GPIOA->CRL |=  (0x00333333u);

    /* PA8/PA10/PA11/PA12 推挽输出 */
    GPIOA->CRH &= ~((0xFu << 0) | (0xFu << 8) | (0xFu << 12) | (0xFu << 16));
    GPIOA->CRH |=  ((0x3u << 0) | (0x3u << 8) | (0x3u << 12) | (0x3u << 16));

    lcd_init();

    lcd_goto(0, 0);
    lcd_puts("HELLO WORLD");

    lcd_goto(1, 0);
    lcd_puts("1234567890123456");

    while (1) {
        /* 静态显示，不做任何事 */
        for (d = 0; d < 100000u; d++) __NOP();
    }
}
