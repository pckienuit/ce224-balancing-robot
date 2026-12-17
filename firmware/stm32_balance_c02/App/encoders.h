#ifndef ENCODERS_H
#define ENCODERS_H

#include <stdint.h>

void    encoders_init(void);
void    encoders_poll(int32_t *d_left, int32_t *d_right);
void    encoders_zero(void);
int32_t enc_left(void);
int32_t enc_right(void);

#endif
