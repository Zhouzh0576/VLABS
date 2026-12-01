/**
 * @file    uart.c
 * @brief   USART1 115200 轮询收发实现（含溢出错误处理）
 */
#include "uart.h"

void uart1_init(uint32_t baud)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;

    /* PA9 = 复用推挽输出 50MHz；PA10 = 浮空输入 */
    GPIOA->CRH &= ~((0xFU << 4) | (0xFU << 8));
    GPIOA->CRH |=  (0xBU << 4) | (0x4U << 8);

    USART1->BRR = (SystemCoreClock + baud / 2U) / baud;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void uart1_send_char(char c)
{
    while ((USART1->SR & USART_SR_TXE) == 0) {
        /* 等发送寄存器空 */
    }
    USART1->DR = (uint8_t)c;
}

void uart1_send_str(const char *s)
{
    while (*s) {
        uart1_send_char(*s++);
    }
}

int uart1_read_line(char *buf, int maxlen)
{
    static int idx = 0;
    static int overflow = 0;

    for (;;) {
        uint32_t sr = USART1->SR;

        /* 溢出错误：必须先读 SR 再读 DR 才能清除，否则再也收不到数据 */
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
            (void)USART1->DR;
            overflow = 1;
            idx = 0;
            continue;
        }

        if ((sr & USART_SR_RXNE) == 0) {
            break;                      /* 当前没有新字节 */
        }

        char c = (char)(USART1->DR & 0xFF);

        if (c == '\n' || c == '\r') {
            if (overflow) {
                idx = 0;
                overflow = 0;
                buf[0] = '\0';
                return 0;               /* 丢弃被污染的行 */
            }
            if (idx == 0) {
                continue;               /* 空行忽略 */
            }
            buf[idx] = '\0';
            idx = 0;
            return 1;
        }

        if (idx < maxlen - 1) {
            buf[idx++] = c;
        } else {
            idx = 0;
            overflow = 1;               /* 超长行，丢弃到行尾 */
        }
    }
    return 0;
}
