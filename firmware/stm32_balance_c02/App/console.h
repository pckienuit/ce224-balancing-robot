#ifndef CONSOLE_H
#define CONSOLE_H

#include <stdint.h>
#include "balance_ctrl.h"

void console_init(void);
void console_poll(bal_ctrl_t *c);
void console_printf(const char *fmt, ...);
void console_print_telemetry(const bal_ctrl_t *c, int32_t enc_l, int32_t enc_r);
void console_print_stat(const bal_ctrl_t *c);
void console_help(void);

#endif
