#ifndef MOTORS_H
#define MOTORS_H

void  motors_init(void);
void  motors_drive_balance(float u_bal_pct);
void  motors_drive_balance_diff(float u_bal_pct, float u_turn_pct);
void  motors_set_raw(int m, float pct);
void  motors_stop(void);
float motors_get_pct(int m);

#endif
