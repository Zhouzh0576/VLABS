/**
 * @file    uart.h
 * @brief   USART1 串口驱动（PA9=TX, PA10=RX, 115200-8-N-1）
 *
 * 接线：
 *   CH340 TXD → PA10（板子 RX）
 *   CH340 RXD → PA9 （板子 TX）
 *   CH340 GND → GND
 *   CH340 VCC → 不接（板子自己供电）
 */
#ifndef __UART_H
#define __UART_H

#include "stm32f10x.h"

void uart1_init(uint32_t baud);
void uart1_send_char(char c);
void uart1_send_str(const char *s);

/**
 * @brief 轮询收一行（以 '\n' 或 '\r' 结尾），不阻塞
 * @param buf     存放接收内容的缓冲区
 * @param maxlen  缓冲区长度（含结尾 0）
 * @return 1=收到完整一行，0=还没收完
 */
int uart1_read_line(char *buf, int maxlen);

#endif
