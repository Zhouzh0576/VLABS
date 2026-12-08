/**
 * @file    main_uart_gimbal.c
 * @brief   串口控制云台：PC 下发 "Y<角度> P<角度>"，范围 ±50°
 *
 * 关键点（v2）：
 *   主循环**不调用 delay_ms**，持续轮询串口。
 *   115200 下每毫秒来 11 个字节，而 USART 只有 1 字节接收缓冲，
 *   如果每毫秒才读一次，其余字节会因溢出丢失，指令被截断成乱码。
 *
 * 协议（ASCII，\n 或 \r\n 结尾，大小写不敏感）：
 *   "Y10.0 P-5.0\n"     偏航 +10°，俯仰 -5°
 *   "y-30 p20\n"        也接受
 *
 * 回复：
 *   "OK Y10.0 P-5.0\r\n"   回显实际生效角度（已限幅）
 *   "ERR\r\n"              解析失败
 *
 * 坐标系：0° = 舵机 90° = 1.5ms = 机械中点；限幅 ±50°。
 *
 * 接线：CH340/FT232 的 TXD→PA10、RXD→PA9、GND→GND
 */
#include "stm32f10x.h"
#include "delay.h"
#include "servo.h"
#include "gimbal.h"
#include "uart.h"

static const char *skip_sp(const char *p)
{
    while (*p == ' ' || *p == '\t') p++;
    return p;
}

static int parse_num(const char **pp, float *out)
{
    const char *p = skip_sp(*pp);
    int sign = 1, digits = 0;
    float val = 0.0f, scale = 1.0f;

    if (*p == '+' || *p == '-') {
        if (*p == '-') sign = -1;
        p++;
    }
    while (*p >= '0' && *p <= '9') { val = val * 10.0f + (float)(*p - '0'); p++; digits++; }
    if (*p == '.') {
        p++;
        while (*p >= '0' && *p <= '9') {
            scale *= 0.1f;
            val += scale * (float)(*p - '0');
            p++;
            digits++;
        }
    }
    if (digits == 0) return 0;

    *out = (sign < 0) ? -val : val;
    *pp = p;
    return 1;
}

static char *fmt1(char *buf, float v)
{
    char tmp[12];
    int n = 0, i = 0;
    int neg = (v < 0.0f);
    int ip, fp;

    if (neg) v = -v;
    ip = (int)v;
    fp = (int)((v - (float)ip) * 10.0f + 0.5f);
    if (fp > 9) { fp = 0; ip++; }

    do { tmp[n++] = (char)('0' + ip % 10); ip /= 10; } while (ip > 0);
    if (neg) buf[i++] = '-';
    while (n > 0) buf[i++] = tmp[--n];
    buf[i++] = '.';
    buf[i++] = (char)('0' + fp);
    buf[i] = '\0';
    return buf;
}

int main(void)
{
    char line[64];
    char b1[12], b2[12];
    uint32_t last_blink = 0;

    /* GPIOC 时钟 + PC13 推挽输出 */
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    GPIOC->CRH &= ~(0xFU << 20);
    GPIOC->CRH |=  (0x2U << 20);
    GPIOC->BSRR = GPIO_BSRR_BS13;

    delay_init();
    gimbal_init();
    uart1_init(115200);

    uart1_send_str("READY Y0.0 P0.0\r\n");

    while (1) {
        /* 心跳灯：每 500ms 翻转（用 millis 判断，不阻塞） */
        if ((millis() - last_blink) >= 500U) {
            last_blink = millis();
            GPIOC->ODR ^= (1U << 13);
        }

        /* 持续轮询，避免接收溢出丢字节 */
        if (uart1_read_line(line, sizeof(line))) {
            const char *p = line;
            float yaw = 0.0f, pitch = 0.0f;
            int ok_y = 0, ok_p = 0;

            while (*p) {
                p = skip_sp(p);
                if (*p == 'Y' || *p == 'y') {
                    p++;
                    ok_y = parse_num(&p, &yaw);
                } else if (*p == 'P' || *p == 'p') {
                    p++;
                    ok_p = parse_num(&p, &pitch);
                } else if (*p == '\0') {
                    break;
                } else {
                    p++;
                }
            }

            if (ok_y || ok_p) {
                gimbal_set(yaw, pitch);         /* 内部限幅 ±50° */
                uart1_send_str("OK Y");
                uart1_send_str(fmt1(b1, gimbal_get_yaw()));
                uart1_send_str(" P");
                uart1_send_str(fmt1(b2, gimbal_get_pitch()));
                uart1_send_str("\r\n");
            } else {
                uart1_send_str("ERR\r\n");
            }
        }
    }
}
