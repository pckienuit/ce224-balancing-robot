#include "console.h"
#include "encoders.h"
#include "imu.h"
#include "motors.h"
#include "main.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define RX_RING  256u
#define LINE_MAX 64u

UART_HandleTypeDef huart3;

static volatile uint8_t  s_ring[RX_RING];
static volatile uint16_t s_head, s_tail;
static uint8_t s_byte;
static char    s_line[LINE_MAX];
static uint8_t s_len;

void console_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();

    g.Pin       = GPIO_PIN_8 | GPIO_PIN_9;      /* PD8 TX, PD9 RX */
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOD, &g);

    huart3.Instance          = USART3;
    huart3.Init.BaudRate     = 115200;
    huart3.Init.WordLength   = UART_WORDLENGTH_8B;
    huart3.Init.StopBits     = UART_STOPBITS_1;
    huart3.Init.Parity       = UART_PARITY_NONE;
    huart3.Init.Mode         = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart3) != HAL_OK) Error_Handler();

    HAL_NVIC_SetPriority(USART3_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    HAL_UART_Receive_IT(&huart3, &s_byte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    (void)huart;
    uint16_t next = (uint16_t)((s_head + 1u) % RX_RING);
    if (next != s_tail) {
        s_ring[s_head] = s_byte;
        s_head = next;
    }
    HAL_UART_Receive_IT(&huart3, &s_byte, 1);
}

void console_printf(const char *fmt, ...)
{
    char out[224];
    va_list ap;
    int n;

    va_start(ap, fmt);
    n = vsnprintf(out, sizeof out, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n > (int)sizeof out - 1) n = (int)sizeof out - 1;
    HAL_UART_Transmit(&huart3, (uint8_t *)out, (uint16_t)n, 50);
}

/* Format float as fixed-point text (avoids printf float bloat). dec: 1|2|4. */
static void fmt_fixed(char *buf, size_t sz, float v, int dec)
{
    int32_t scale = (dec == 4) ? 10000 : (dec == 2) ? 100 : 10;
    int32_t iv = (int32_t)(v * (float)scale + (v >= 0.0f ? 0.5f : -0.5f));
    const char *neg = (iv < 0) ? "-" : "";
    int32_t mag = (iv < 0) ? -iv : iv;

    if (dec == 4) {
        snprintf(buf, sz, "%s%ld.%04ld", neg, (long)(mag / 10000), (long)(mag % 10000));
    } else if (dec == 2) {
        snprintf(buf, sz, "%s%ld.%02ld", neg, (long)(mag / 100), (long)(mag % 100));
    } else {
        snprintf(buf, sz, "%s%ld.%ld", neg, (long)(mag / 10), (long)(mag % 10));
    }
}

/* Minimal float parser without pulling newlib strtod/sscanf %f tables. */
static uint8_t parse_f32(const char *s, float *out)
{
    while (*s == ' ' || *s == '\t') s++;
    if (*s == '\0') return 0;

    float sign = 1.0f;
    if (*s == '-') { sign = -1.0f; s++; }
    else if (*s == '+') { s++; }

    uint8_t digits = 0;
    float val = 0.0f;
    while (*s >= '0' && *s <= '9') {
        val = val * 10.0f + (float)(*s - '0');
        s++;
        digits = 1;
    }
    if (*s == '.') {
        s++;
        float frac = 0.1f;
        while (*s >= '0' && *s <= '9') {
            val += (float)(*s - '0') * frac;
            frac *= 0.1f;
            s++;
            digits = 1;
        }
    }
    while (*s == ' ' || *s == '\t') s++;
    if (!digits || *s != '\0') return 0;
    *out = sign * val;
    return 1;
}

/* Parse one signed integer token; advances *ps past it. */
static uint8_t parse_i32_tok(const char **ps, int32_t *out)
{
    const char *s = *ps;

    while (*s == ' ' || *s == '\t') s++;
    int32_t sign = 1;
    if (*s == '-') { sign = -1; s++; }
    else if (*s == '+') { s++; }
    if (*s < '0' || *s > '9') return 0;

    int32_t val = 0;
    while (*s >= '0' && *s <= '9') {
        val = val * 10 + (*s - '0');
        s++;
    }
    *ps  = s;
    *out = sign * val;
    return 1;
}

static uint8_t parse_i32(const char *s, int32_t *out)
{
    if (!parse_i32_tok(&s, out)) return 0;
    while (*s == ' ' || *s == '\t') s++;
    return (*s == '\0');
}

void console_help(void)
{
    console_printf(
        "cmd: kp/ki/kd/kpb/kdb/kv/kx/kyaw/off/dz <f> | sign/gsign <1|-1> | auto/log <0|1>\n"
        "     drv <v_ticks_s> <turn_pct> (300 ms watchdog)\n"
        "     cal | arm | disarm | stop | stat | zero | scan | help\n");
}

void console_print_stat(const bal_ctrl_t *c)
{
    char kp[16], ki[16], kd[16], kpb[16], kdb[16], kv[16], kx[16], kyaw[16], kt[16];
    char off[16], tr[16], dz[16], roll[16], th[16], vt[16], tc[16];
    fmt_fixed(kp, sizeof kp, c->p.kp, 2);
    fmt_fixed(ki, sizeof ki, c->p.ki, 2);
    fmt_fixed(kd, sizeof kd, c->p.kd, 2);
    fmt_fixed(kpb, sizeof kpb, c->p.kpb, 2);
    fmt_fixed(kdb, sizeof kdb, c->p.kdb, 2);
    fmt_fixed(kv, sizeof kv, c->p.kv, 4);
    fmt_fixed(kx, sizeof kx, c->p.kx, 4);
    fmt_fixed(kyaw, sizeof kyaw, c->p.kyaw, 4);
    fmt_fixed(kt, sizeof kt, c->p.ktrim, 4);
    fmt_fixed(off, sizeof off, c->p.theta_offset, 2);
    fmt_fixed(tr, sizeof tr, c->trim_offset, 2);
    fmt_fixed(dz, sizeof dz, c->p.dz, 1);
    fmt_fixed(roll, sizeof roll, c->roll, 2);
    fmt_fixed(th, sizeof th, c->theta, 2);
    fmt_fixed(vt, sizeof vt, c->v_target, 1);
    fmt_fixed(tc, sizeof tc, c->turn_cmd, 1);

    console_printf(
        "stat st=%s roll=%s th=%s off=%s trim=%s kp=%s ki=%s kd=%s kpb=%s kdb=%s kv=%s kx=%s kyaw=%s kt=%s dz=%s "
        "vt=%s turn=%s drv=%u sign=%d auto=%u\n",
        balance_ctrl_state_str(c->state),
        roll, th, off, tr, kp, ki, kd, kpb, kdb, kv, kx, kyaw, kt, dz, vt, tc,
        (unsigned)c->drv_timeout, (int)c->p.sign, (unsigned)c->p.auto_arm);
}

static void handle_line(bal_ctrl_t *c, const char *line)
{
    float fv;
    int32_t iv;
    char buf[16];

    if (!strcmp(line, "help")) { console_help(); return; }
    if (!strcmp(line, "stat")) { console_print_stat(c); return; }
    if (!strcmp(line, "scan")) { imu_i2c_scan(); return; }

    if (!strcmp(line, "zero")) {
        encoders_zero();
        console_printf("ok zero\n");
        return;
    }
    if (!strcmp(line, "stop") || !strcmp(line, "disarm")) {
        balance_ctrl_disarm(c, 1);
        motors_stop();
        console_printf("ok %s (st=%s auto=0)\n", line, balance_ctrl_state_str(c->state));
        return;
    }
    if (!strcmp(line, "arm")) {
        if (balance_ctrl_arm(c)) {
            console_printf("ok arm\n");
        } else {
            console_printf("err arm refused (st=%s fail=%u)\n",
                           balance_ctrl_state_str(c->state),
                           (unsigned)c->imu_fail_cnt);
        }
        return;
    }
    if (!strcmp(line, "cal")) {
        balance_ctrl_set_offset_here(c);
        fmt_fixed(buf, sizeof buf, c->p.theta_offset, 2);
        console_printf("ok cal off=%s\n", buf);
        return;
    }

    if (!strncmp(line, "kp ", 3) && parse_f32(line + 3, &fv)) {
        c->p.kp = fv;
        fmt_fixed(buf, sizeof buf, fv, 2);
        console_printf("ok kp=%s\n", buf);
        return;
    }
    if (!strncmp(line, "ki ", 3) && parse_f32(line + 3, &fv)) {
        c->p.ki = fv;
        c->int_err = 0.0f;
        fmt_fixed(buf, sizeof buf, fv, 2);
        console_printf("ok ki=%s\n", buf);
        return;
    }
    if (!strncmp(line, "kd ", 3) && parse_f32(line + 3, &fv)) {
        c->p.kd = fv;
        fmt_fixed(buf, sizeof buf, fv, 2);
        console_printf("ok kd=%s\n", buf);
        return;
    }
    if (!strncmp(line, "kpb ", 4) && parse_f32(line + 4, &fv)) {
        if (fv < 0.0f) fv = 0.0f;
        if (fv > 200.0f) fv = 200.0f;
        c->p.kpb = fv;
        fmt_fixed(buf, sizeof buf, fv, 2);
        console_printf("ok kpb=%s\n", buf);
        return;
    }
    if (!strncmp(line, "kdb ", 4) && parse_f32(line + 4, &fv)) {
        if (fv < 0.0f) fv = 0.0f;
        if (fv > 5.0f) fv = 5.0f;
        c->p.kdb = fv;
        fmt_fixed(buf, sizeof buf, fv, 2);
        console_printf("ok kdb=%s\n", buf);
        return;
    }
    if (!strncmp(line, "kv ", 3) && parse_f32(line + 3, &fv)) {
        c->p.kv = fv;
        fmt_fixed(buf, sizeof buf, c->p.kv, 4);
        console_printf("ok kv=%s\n", buf);
        return;
    }
    if (!strncmp(line, "off ", 4) && parse_f32(line + 4, &fv)) {
        c->p.theta_offset = fv;
        c->trim_offset    = 0.0f;
        fmt_fixed(buf, sizeof buf, fv, 2);
        console_printf("ok off=%s\n", buf);
        return;
    }
    if (!strncmp(line, "ktrim ", 6) && parse_f32(line + 6, &fv)) {
        c->p.ktrim = fv;
        if (fv == 0.0f) c->trim_offset = 0.0f;
        fmt_fixed(buf, sizeof buf, fv, 4);
        console_printf("ok ktrim=%s\n", buf);
        return;
    }
    if (!strncmp(line, "kemf ", 5) && parse_f32(line + 5, &fv)) {
        if (fv < 0.0f) fv = 0.0f;
        if (fv > 0.05f) fv = 0.05f;
        c->p.kemf = fv;
        fmt_fixed(buf, sizeof buf, fv, 4);
        console_printf("ok kemf=%s\n", buf);
        return;
    }
    if (!strncmp(line, "kx ", 3) && parse_f32(line + 3, &fv)) {
        if (fv < 0.0f) fv = 0.0f;
        if (fv > 0.05f) fv = 0.05f;
        c->p.kx = fv;
        c->pos_err = 0.0f;
        fmt_fixed(buf, sizeof buf, fv, 4);
        console_printf("ok kx=%s\n", buf);
        return;
    }
    if (!strncmp(line, "kyaw ", 5) && parse_f32(line + 5, &fv)) {
        if (fv < 0.0f) fv = 0.0f;
        if (fv > 1.0f) fv = 1.0f;
        c->p.kyaw = fv;
        c->yaw_err = 0.0f;
        fmt_fixed(buf, sizeof buf, fv, 4);
        console_printf("ok kyaw=%s\n", buf);
        return;
    }
    if (!strncmp(line, "drv ", 4)) {
        const char *s = line + 4;
        int32_t v_tick, turn;
        if (parse_i32_tok(&s, &v_tick) && parse_i32_tok(&s, &turn)) {
            balance_ctrl_drive_set(c, (float)v_tick, (float)turn);
            fmt_fixed(buf, sizeof buf, c->v_target, 1);
            console_printf("ok drv v=%s\n", buf);
            return;
        }
    }
    if (!strncmp(line, "dz ", 3) && parse_f32(line + 3, &fv)) {
        if (fv < 0.0f) fv = 0.0f;
        if (fv > 30.0f) fv = 30.0f;
        c->p.dz = fv;
        fmt_fixed(buf, sizeof buf, fv, 1);
        console_printf("ok dz=%s\n", buf);
        return;
    }
    if (!strncmp(line, "sign ", 5) && parse_i32(line + 5, &iv) && (iv == 1 || iv == -1)) {
        c->p.sign = (int8_t)iv;
        console_printf("ok sign=%d\n", (int)c->p.sign);
        return;
    }
    if (!strncmp(line, "gsign ", 6) && parse_i32(line + 6, &iv) && (iv == 1 || iv == -1)) {
        c->p.gsign = (int8_t)iv;
        console_printf("ok gsign=%d\n", (int)c->p.gsign);
        return;
    }
    if (!strncmp(line, "auto ", 5) && parse_i32(line + 5, &iv) && (iv == 0 || iv == 1)) {
        c->p.auto_arm = (uint8_t)iv;
        console_printf("ok auto=%u\n", (unsigned)c->p.auto_arm);
        return;
    }
    if (!strncmp(line, "log ", 4) && parse_i32(line + 4, &iv) && (iv == 0 || iv == 1)) {
        c->p.log_en = (uint8_t)iv;
        console_printf("ok log=%u\n", (unsigned)c->p.log_en);
        return;
    }

    console_printf("err: unknown cmd '%s'\n", line);
}

void console_poll(bal_ctrl_t *c)
{
    while (s_tail != s_head) {
        char ch = (char)s_ring[s_tail];
        s_tail = (uint16_t)((s_tail + 1u) % RX_RING);

        if (ch == '\r' || ch == '\n') {
            if (s_len) {
                s_line[s_len] = '\0';
                handle_line(c, s_line);
                s_len = 0;
            }
        } else if (ch >= 0x20 && ch < 0x7F && s_len < LINE_MAX - 1u) {
            s_line[s_len++] = ch;
        }
    }
}

void console_print_telemetry(const bal_ctrl_t *c, int32_t enc_l, int32_t enc_r)
{
    char ang[16], rate[16], u[16];
    int32_t v = (int32_t)(c->vel_lpf + (c->vel_lpf >= 0.0f ? 0.5f : -0.5f));

    fmt_fixed(ang, sizeof ang, c->theta, 2);
    fmt_fixed(rate, sizeof rate, c->gx_dps, 1);
    fmt_fixed(u, sizeof u, c->u_cmd, 1);

    console_printf("st=%s ang=%s rate=%s u=%s v=%ld enc=%ld,%ld\n",
                   balance_ctrl_state_str(c->state),
                   ang, rate, u,
                   (long)v, (long)enc_l, (long)enc_r);
}
