#include "balance_ctrl.h"

#include <math.h>

#define RAD2DEG           57.2957795f
#define GYRO_LSB_PER_DPS  65.5f

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* Move v toward target by at most step, never overshooting. */
static float slew_toward(float v, float target, float step)
{
    if (v < target) return (v + step < target) ? v + step : target;
    if (v > target) return (v - step > target) ? v - step : target;
    return v;
}

void balance_ctrl_init(bal_ctrl_t *c)
{
    *c = (bal_ctrl_t){0};
    c->p.kp           = 10.5f;     /* S6 live optimum: SPAN 2.20 cm, ANG std 0.268 deg */
    c->p.ki           = 1.2f;      /* overcomes GA25 gearbox stiction cleanly */
    c->p.kd           = 0.26f;     /* crisp damping for standstill & hard braking */
    c->p.kpb          = 5.5f;      /* beyond 5.0 deg: smooth extra catch verified in session 3 */
    c->p.kdb          = 0.08f;     /* bidirectional catch damping above 5 deg */
    c->p.kv           = 0.0045f;   /* tightest standstill lock (SPAN 2.20cm, net -0.67cm/11s) */
    c->p.kx           = 0.0f;      /* disabled: prevents 0.25 Hz spring bounce with ktrim */
    c->p.kyaw         = 0.015f;
    c->p.ktrim        = 0.00025f;  /* gentle CG trim (~6-8s time constant, never overshoots) */
    c->p.kemf         = 0.004f;    /* low-buzz Back-EMF comp (eliminates low-speed chatter) */
    c->p.theta_offset = 1.65f;     /* cable-free floor upright CG (measured 1.80-0.21) */
    c->p.dz           = 0.6f;      /* smooth tiny deadzone kills 1.6 Hz backlash buzz */
    c->p.max_pct      = BAL_MAX_PCT_DEFAULT;
    c->p.sign         = 1;
    c->p.gsign        = 1;
    c->p.auto_arm     = 1;
    c->p.log_en       = 1;
    c->state          = BAL_STATE_CALIBRATING;
}

float balance_ctrl_accel_roll(int16_t ay, int16_t az)
{
    return atan2f((float)ay, (float)az) * RAD2DEG;
}

float balance_ctrl_comp_filter(float roll_prev, float gx_dps,
                               int16_t ay, int16_t az, float dt)
{
    float roll_acc = balance_ctrl_accel_roll(ay, az);
    return BAL_COMP_ALPHA * (roll_prev + gx_dps * dt)
         + (1.0f - BAL_COMP_ALPHA) * roll_acc;
}

int16_t balance_ctrl_enc_delta(int16_t now, int16_t last)
{
    return (int16_t)(now - last);
}

/* Smooth deadzone: 0 inside +-0.1%, linear ramp to full dz at +-2.0%,
   constant dz above. Continuous everywhere -> no step kink that the
   GA25 gearbox + velocity loop would ring on. */
float balance_ctrl_apply_deadzone(float u_raw, float dz, float max_pct)
{
    float u = u_raw;
    float a = fabsf(u);

    if (a <= BAL_DZ_ZERO_PCT) return 0.0f;
    if (a < BAL_DZ_RAMP_PCT) {
        u += dz * (u / BAL_DZ_RAMP_PCT);
    } else {
        u += copysignf(dz, u);
    }
    return clampf(u, -max_pct, max_pct);
}

/* Hardware polarity verified 2026-12-07 + user correction:
   - Right wheel = m1 (PE9/PE11): +u drives FORWARD -> m1_right = +u_bal
   - Left  wheel = m2 (PE13/PE14): +u drove BACKWARD -> m2_left = -u_bal */
void balance_ctrl_motor_map(float u_bal, float *m1_right, float *m2_left)
{
    *m1_right = u_bal;
    *m2_left  = -u_bal;
}

/* Differential steering on top of the verified balance polarity:
   turn > 0 -> right wheel slower, left wheel faster (turn right in place). */
void balance_ctrl_motor_map_diff(float u_bal, float u_turn,
                                 float *m1_right, float *m2_left)
{
    *m1_right = clampf(u_bal - u_turn, -BAL_MAX_PCT_DEFAULT, BAL_MAX_PCT_DEFAULT);
    *m2_left  = clampf(-(u_bal + u_turn), -BAL_MAX_PCT_DEFAULT, BAL_MAX_PCT_DEFAULT);
}

void balance_ctrl_drive_set(bal_ctrl_t *c, float v_ticks_s, float turn_pct)
{
    c->v_target   = clampf(v_ticks_s, -BAL_V_TARGET_LIMIT, BAL_V_TARGET_LIMIT);
    c->turn_cmd   = clampf(turn_pct, -BAL_TURN_CMD_LIMIT, BAL_TURN_CMD_LIMIT);
    c->drv_timeout = BAL_DRV_TIMEOUT_TICKS;
}

uint8_t balance_ctrl_cal_sample(bal_ctrl_t *c,
                                int16_t ay, int16_t az,
                                int16_t gx, int16_t gy, int16_t gz,
                                uint8_t imu_ok)
{
    c->u_cmd = 0.0f;

    if (!imu_ok) {
        if (c->imu_fail_cnt < 255u) c->imu_fail_cnt++;
        if (c->imu_fail_cnt >= BAL_IMU_FAIL_LIMIT) {
            c->state = BAL_STATE_FAULT;
        }
        return 0;
    }
    c->imu_fail_cnt = 0;

    c->cal_sum_gx += gx;
    c->cal_sum_gy += gy;
    c->cal_sum_gz += gz;
    c->cal_cnt++;

    if (c->cal_cnt >= BAL_CAL_SAMPLES) {
        float inv = 1.0f / (float)BAL_CAL_SAMPLES;
        c->gx_bias = (float)c->cal_sum_gx * inv;
        c->gy_bias = (float)c->cal_sum_gy * inv;
        c->gz_bias = (float)c->cal_sum_gz * inv;
        c->roll    = balance_ctrl_accel_roll(ay, az);
        c->theta   = c->roll - c->p.theta_offset;
        c->state   = BAL_STATE_DISARMED;
        c->arm_cnt = 0;
        return 1;
    }
    return 0;
}

static void reset_dynamic(bal_ctrl_t *c)
{
    c->u_cmd    = 0.0f;
    c->u_turn   = 0.0f;
    c->int_err  = 0.0f;
    c->vel_lpf  = 0.0f;
    c->gx_lpf   = 0.0f;
    c->pos_err  = 0.0f;
    c->yaw_err  = 0.0f;
    c->v_slewed = 0.0f;
    c->turn_slewed = 0.0f;
    c->arm_cnt  = 0;
}

float balance_ctrl_step(bal_ctrl_t *c,
                        float roll_deg, float gx_dps_raw,
                        int32_t d_enc_l, int32_t d_enc_r,
                        uint8_t imu_ok, float dt)
{
    c->roll   = roll_deg;
    c->gx_dps = gx_dps_raw * (float)c->p.gsign;
    c->theta  = c->roll - (c->p.theta_offset + c->trim_offset);

    /* D-term LPF only; complementary filter keeps using raw gx_dps. */
    c->gx_lpf = (1.0f - BAL_GX_LPF_ALPHA) * c->gx_lpf + BAL_GX_LPF_ALPHA * c->gx_dps;

    if (!imu_ok) {
        if (c->imu_fail_cnt < 255u) c->imu_fail_cnt++;
    } else {
        c->imu_fail_cnt = 0;
    }

    /* Drive watchdog: no drv packet for 300 ms -> stop moving, hold position. */
    if (c->drv_timeout > 0u) {
        if (--c->drv_timeout == 0u) {
            c->v_target = 0.0f;
            c->turn_cmd = 0.0f;
        }
    }

    float vel_raw = 0.5f * (float)(d_enc_l + d_enc_r) / dt;
    c->vel_lpf = (1.0f - BAL_VEL_LPF_ALPHA) * c->vel_lpf + BAL_VEL_LPF_ALPHA * vel_raw;

    if (c->imu_fail_cnt >= BAL_IMU_FAIL_LIMIT) {
        reset_dynamic(c);
        c->state = BAL_STATE_FAULT;
        return 0.0f;
    }

    switch (c->state) {
    case BAL_STATE_CALIBRATING:
    case BAL_STATE_FAULT:
        c->u_cmd  = 0.0f;
        c->u_turn = 0.0f;
        return 0.0f;

    case BAL_STATE_DISARMED:
        c->u_cmd     = 0.0f;
        c->u_turn    = 0.0f;
        c->int_err   = 0.0f;
        c->theta_ref = 0.0f;
        c->pos_err   = 0.0f;
        c->yaw_err   = 0.0f;
        if (c->p.auto_arm && imu_ok && fabsf(c->theta) < BAL_AUTO_ARM_DEG) {
            c->arm_cnt++;
            if (c->arm_cnt >= BAL_AUTO_ARM_TICKS) {
                c->state        = BAL_STATE_ARMED;
                c->arm_cnt      = 0;
                c->fall_latched = 0;
            }
        } else {
            c->arm_cnt = 0;
        }
        return 0.0f;

    case BAL_STATE_ARMED: {
        if (fabsf(c->theta) > BAL_FALL_CUTOFF_DEG) {
            reset_dynamic(c);
            c->fall_latched = 1;
            c->state        = BAL_STATE_DISARMED;
            return 0.0f;
        }

        /* Balance Priority + Overspeed Guard: balance owns the motors during an
           emergency recovery, and driving may never push further into the
           motor saturation zone. v_eff/t_eff are what the slew limiter follows. */
        float v_eff       = c->v_target;
        float t_eff       = c->turn_cmd;
        float slew_scale  = 1.0f;

        if (fabsf(c->theta) > BAL_PRIORITY_DEG) {
            v_eff      = 0.0f;
            t_eff      = 0.0f;
            slew_scale = 1.5f;          /* back off fast: balance wins */
        } else if (fabsf(c->vel_lpf) > BAL_OVERSPEED_TPS &&
                   c->vel_lpf * v_eff > 0.0f) {
            v_eff = 0.0f;               /* never accelerate into saturation */
        }

        /* Slew-rate limit drive + steer commands: a drv step (+1700 -> 0 brake)
           can never demand a wheel speed the motor cannot reach, so torque
           margin for balance always survives. */
        c->v_slewed    = slew_toward(c->v_slewed, v_eff,
                                     BAL_V_SLEW_RATE * slew_scale * dt);
        c->turn_slewed = slew_toward(c->turn_slewed, t_eff,
                                     BAL_TURN_SLEW_RATE * slew_scale * dt);

        /* Gentle position hold + slow adaptive CG trim while standing still.
           Non-minimum phase: drifting backward (vel < 0) means effective offset
           is too small, so trim_offset -= ktrim * vel_lpf * dt increases offset.
           Never learn while driving/sprinting/braking: those transients would
           poison the floor CG estimate. */
        if (c->v_target == 0.0f) {
            c->pos_err = clampf(c->pos_err + 0.5f * (float)(d_enc_l + d_enc_r),
                                -300.0f, 300.0f);
            if (fabsf(c->theta) < BAL_TRIM_ACTIVE_DEG &&
                fabsf(c->v_slewed) <= 5.0f &&
                fabsf(c->vel_lpf) <= 600.0f) {
                c->trim_offset = clampf(c->trim_offset - c->p.ktrim * c->vel_lpf * dt,
                                        -BAL_TRIM_LIMIT_DEG, BAL_TRIM_LIMIT_DEG);
            }
        } else {
            c->pos_err = 0.0f;
        }

        c->theta_ref = clampf(-c->p.kv * (c->vel_lpf - c->v_slewed)
                              - c->p.kx * c->pos_err,
                              -BAL_THETA_REF_LIMIT, BAL_THETA_REF_LIMIT);

        float err = c->theta - c->theta_ref;

        /* Conditional anti-windup: only integrate while the *unboosted* output
           is not pinned at the ceiling in the same direction as the error. */
        float u_emf   = c->p.kemf * c->vel_lpf;
        float u_nosat = c->p.kp * err + c->p.ki * c->int_err + c->p.kd * c->gx_lpf + u_emf;
        if (!(fabsf(u_nosat) >= c->p.max_pct && u_nosat * err > 0.0f)) {
            c->int_err = clampf(c->int_err + err * dt,
                                -BAL_INT_ERR_LIMIT, BAL_INT_ERR_LIMIT);
        }

        float u_raw = (float)c->p.sign *
                      (c->p.kp * err + c->p.ki * c->int_err + c->p.kd * c->gx_lpf + u_emf);

        /* Dual-zone push recovery, gated on TRUE body tilt (never on err):
           a real shove past 5 deg of lean gets a smooth emergency catch, while
           a hard brake near upright (theta ~1.5 deg, theta_ref = -3.2 deg,
           err ~4.7 deg) never falsely fires the boost. kdb is BIDIRECTIONAL:
           it damps the fall AND the high-speed snap-back through 0 deg, so the
           robot settles instead of bouncing back to -6 deg. */
        float ath = fabsf(c->theta);
        if (ath > BAL_BOOST_THRESH_DEG) {
            u_raw += (float)c->p.sign *
                     copysignf(c->p.kpb * (ath - BAL_BOOST_THRESH_DEG), c->theta);
            u_raw += (float)c->p.sign * c->p.kdb * c->gx_lpf;
        }

        c->u_cmd = balance_ctrl_apply_deadzone(u_raw, c->p.dz, c->p.max_pct);

        /* Heading hold when not commanded to turn; else follow slewed turn. */
        if (c->turn_cmd == 0.0f && fabsf(c->turn_slewed) < 0.1f) {
            c->yaw_err = clampf(c->yaw_err + (float)(d_enc_l - d_enc_r),
                                -150.0f, 150.0f);
            c->u_turn  = -c->p.kyaw * c->yaw_err;
        } else {
            c->yaw_err = 0.0f;
            c->u_turn  = c->turn_slewed;
        }
        return c->u_cmd;
    }
    }

    c->u_cmd  = 0.0f;
    c->u_turn = 0.0f;
    return 0.0f;
}

float balance_ctrl_step_raw(bal_ctrl_t *c,
                            int16_t ay, int16_t az,
                            int16_t gx, int16_t gy, int16_t gz,
                            int32_t d_enc_l, int32_t d_enc_r,
                            uint8_t imu_ok, float dt)
{
    if (c->state == BAL_STATE_CALIBRATING) {
        balance_ctrl_cal_sample(c, ay, az, gx, gy, gz, imu_ok);
        return 0.0f;
    }

    if (!imu_ok) {
        return balance_ctrl_step(c, c->roll, 0.0f, d_enc_l, d_enc_r, 0, dt);
    }

    float gx_dps_unflipped = ((float)gx - c->gx_bias) / GYRO_LSB_PER_DPS;
    float gx_signed        = gx_dps_unflipped * (float)c->p.gsign;
    float roll_new         = balance_ctrl_comp_filter(c->roll, gx_signed, ay, az, dt);
    return balance_ctrl_step(c, roll_new, gx_dps_unflipped, d_enc_l, d_enc_r, 1, dt);
}

void balance_ctrl_disarm(bal_ctrl_t *c, uint8_t disable_auto)
{
    c->u_cmd   = 0.0f;
    c->u_turn  = 0.0f;
    c->int_err = 0.0f;
    c->gx_lpf  = 0.0f;
    c->pos_err = 0.0f;
    c->yaw_err = 0.0f;
    c->arm_cnt = 0;
    c->v_target = 0.0f;
    c->turn_cmd = 0.0f;
    c->v_slewed = 0.0f;
    c->turn_slewed = 0.0f;
    c->drv_timeout = 0u;
    if (c->state != BAL_STATE_FAULT && c->state != BAL_STATE_CALIBRATING) {
        c->state = BAL_STATE_DISARMED;
    }
    if (disable_auto) {
        c->p.auto_arm = 0;
    }
}

uint8_t balance_ctrl_arm(bal_ctrl_t *c)
{
    if (c->state == BAL_STATE_CALIBRATING) return 0;
    if (c->imu_fail_cnt >= BAL_IMU_FAIL_LIMIT) return 0;
    if (fabsf(c->theta) >= BAL_FALL_CUTOFF_DEG) return 0;

    c->int_err      = 0.0f;
    c->vel_lpf      = 0.0f;
    c->gx_lpf       = 0.0f;
    c->pos_err      = 0.0f;
    c->yaw_err      = 0.0f;
    c->arm_cnt      = 0;
    c->v_slewed     = 0.0f;
    c->turn_slewed  = 0.0f;
    c->fall_latched = 0;
    c->state        = BAL_STATE_ARMED;
    return 1;
}

void balance_ctrl_set_offset_here(bal_ctrl_t *c)
{
    c->p.theta_offset = c->roll;
    c->trim_offset    = 0.0f;
    c->theta          = 0.0f;
}

const char *balance_ctrl_state_str(bal_state_t st)
{
    switch (st) {
    case BAL_STATE_CALIBRATING: return "CAL";
    case BAL_STATE_DISARMED:    return "DIS";
    case BAL_STATE_ARMED:       return "ARM";
    case BAL_STATE_FAULT:       return "FLT";
    }
    return "UNK";
}
