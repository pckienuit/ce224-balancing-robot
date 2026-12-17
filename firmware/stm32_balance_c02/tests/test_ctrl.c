/* Host unit tests for App/balance_ctrl.{c,h} (no HAL, no hardware). */
#include "../App/balance_ctrl.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DT  0.005f
#define EPS 1e-3f

static void test_boot_and_cal_safety(void)
{
    bal_ctrl_t c;
    balance_ctrl_init(&c);

    assert(c.state == BAL_STATE_CALIBRATING);
    assert(c.u_cmd == 0.0f);

    /* 199 samples stay in CALIBRATING with 0 output; even huge tilt stays 0 */
    for (int i = 0; i < 199; i++) {
        float u = balance_ctrl_step_raw(&c, 5980, 20500, 65, 0, 0, 10, 10, 1, DT);
        assert(u == 0.0f);
        assert(c.state == BAL_STATE_CALIBRATING);
    }

    /* 200th sample completes calibration, computes gyro bias, initializes roll
       directly from atan2(ay, az) (~1.85 deg for ay=691, az=21400), enters DISARMED */
    float u = balance_ctrl_step_raw(&c, 691, 21400, 65, 0, 0, 0, 0, 1, DT);
    assert(u == 0.0f);
    assert(c.state == BAL_STATE_DISARMED);
    assert(fabsf(c.gx_bias - 65.0f) < EPS);
    assert(fabsf(c.roll - balance_ctrl_accel_roll(691, 21400)) < EPS);

    /* Stepping in DISARMED with large tilt (> 8 deg) keeps output 0 */
    u = balance_ctrl_step(&c, 20.0f, 0.0f, 0, 0, 1, DT);
    assert(u == 0.0f);
    assert(c.state == BAL_STATE_DISARMED);
    printf("  [PASS] 1. boot safety & calibration\n");
}

static void test_auto_arm_100_ticks(void)
{
    bal_ctrl_t c;
    balance_ctrl_init(&c);
    c.state = BAL_STATE_DISARMED;

    /* 99 consecutive ticks within +-8 deg of theta_offset (1.85) -> still DISARMED */
    for (int i = 0; i < 99; i++) {
        float u = balance_ctrl_step(&c, 5.0f, 0.0f, 0, 0, 1, DT);
        assert(u == 0.0f);
        assert(c.state == BAL_STATE_DISARMED);
    }

    /* Dip outside +-8 deg resets counter */
    balance_ctrl_step(&c, 12.0f, 0.0f, 0, 0, 1, DT);
    assert(c.arm_cnt == 0);
    assert(c.state == BAL_STATE_DISARMED);

    /* Now 99 ticks again -> still DISARMED */
    for (int i = 0; i < 99; i++) {
        balance_ctrl_step(&c, 2.0f, 0.0f, 0, 0, 1, DT);
        assert(c.state == BAL_STATE_DISARMED);
    }

    /* 100th consecutive tick transitions to ARMED */
    balance_ctrl_step(&c, 2.0f, 0.0f, 0, 0, 1, DT);
    assert(c.state == BAL_STATE_ARMED);

    /* auto_arm=0 prevents auto-arming */
    balance_ctrl_disarm(&c, 1);
    assert(c.p.auto_arm == 0);
    for (int i = 0; i < 150; i++) {
        float u = balance_ctrl_step(&c, 1.85f, 0.0f, 0, 0, 1, DT);
        assert(u == 0.0f);
        assert(c.state == BAL_STATE_DISARMED);
    }
    printf("  [PASS] 2. auto-arm 100 consecutive ticks & manual disarm\n");
}

static void test_fall_cutoff(void)
{
    bal_ctrl_t c;
    balance_ctrl_init(&c);
    c.state = BAL_STATE_ARMED;
    c.p.ki  = 10.0f;
    c.p.max_pct = 500.0f;   /* stay unsaturated so the integrator really winds */

    /* Build up non-zero integrator and motor output */
    float u = balance_ctrl_step(&c, 11.85f, 5.0f, 0, 0, 1, DT);
    assert(u > 0.0f);
    assert(c.int_err > 0.0f);

    /* Exceed 38 deg relative to theta_offset */
    u = balance_ctrl_step(&c, c.p.theta_offset + 38.5f, 10.0f, 0, 0, 1, DT);
    assert(u == 0.0f);
    assert(c.u_cmd == 0.0f);
    assert(c.int_err == 0.0f);
    assert(c.gx_lpf == 0.0f);          /* D-term filter reset on fall */
    assert(c.fall_latched == 1);
    assert(c.state == BAL_STATE_DISARMED);

    /* Manual arm is refused while still tilted past the cutoff (theta is stale 38.5) */
    assert(balance_ctrl_arm(&c) == 0);
    assert(c.state == BAL_STATE_DISARMED);

    /* Upright again -> manual arm allowed, then negative fall also cuts off */
    balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 0, 0, 1, DT);
    assert(balance_ctrl_arm(&c) == 1);
    assert(c.state == BAL_STATE_ARMED);
    u = balance_ctrl_step(&c, c.p.theta_offset - 38.5f, -10.0f, 0, 0, 1, DT);
    assert(u == 0.0f);
    assert(c.state == BAL_STATE_DISARMED);
    assert(c.fall_latched == 1);
    printf("  [PASS] 3. fall cutoff (>38 deg) zeroes motors & clears integrator\n");
}

static void test_imu_fault_cutoff(void)
{
    bal_ctrl_t c;
    balance_ctrl_init(&c);
    c.state = BAL_STATE_ARMED;

    /* 2 consecutive failures don't trip FAULT yet */
    balance_ctrl_step(&c, 6.85f, 0.0f, 0, 0, 0, DT);
    assert(c.state == BAL_STATE_ARMED);
    balance_ctrl_step(&c, 6.85f, 0.0f, 0, 0, 0, DT);
    assert(c.state == BAL_STATE_ARMED);

    /* 1 good read resets failure count */
    balance_ctrl_step(&c, 6.85f, 0.0f, 0, 0, 1, DT);
    assert(c.imu_fail_cnt == 0);
    assert(c.state == BAL_STATE_ARMED);

    /* 3 consecutive failures immediately cut motors & enter FAULT */
    balance_ctrl_step(&c, 6.85f, 0.0f, 0, 0, 0, DT);
    balance_ctrl_step(&c, 6.85f, 0.0f, 0, 0, 0, DT);
    float u = balance_ctrl_step(&c, 6.85f, 0.0f, 0, 0, 0, DT);
    assert(u == 0.0f);
    assert(c.u_cmd == 0.0f);
    assert(c.int_err == 0.0f);
    assert(c.state == BAL_STATE_FAULT);
    printf("  [PASS] 4. IMU fault (>=3 consecutive failures) cuts motors\n");
}

static void test_polarity_and_hardware_mapping(void)
{
    bal_ctrl_t c;
    balance_ctrl_init(&c);
    c.state = BAL_STATE_ARMED;
    c.p.kp = 4.5f;
    c.p.ki = 0.0f;
    c.p.kd = 0.0f;
    c.p.kv = 0.0f;
    c.p.dz = 0.0f;

    /* Positive tilt (+5.0 deg from theta_offset) -> positive u when sign=+1 */
    c.p.sign = 1;
    float u_pos = balance_ctrl_step(&c, c.p.theta_offset + 5.0f, 0.0f, 0, 0, 1, DT);
    assert(u_pos > 20.0f);

    /* Verify user-corrected motor mapping:
       u > 0 (forward) -> m1_right = +u, m2_left = -u */
    float m1_r = 0.0f, m2_l = 0.0f;
    balance_ctrl_motor_map(u_pos, &m1_r, &m2_l);
    assert(fabsf(m1_r - u_pos) < EPS);
    assert(fabsf(m2_l + u_pos) < EPS);

    /* Negative sign=-1 flips output polarity */
    c.p.sign = -1;
    float u_neg = balance_ctrl_step(&c, c.p.theta_offset + 5.0f, 0.0f, 0, 0, 1, DT);
    assert(fabsf(u_neg + u_pos) < EPS);

    /* gsign=-1 flips gyro rate polarity (D-term sees filtered rate) */
    c.p.sign = 1;
    c.p.kp = 0.0f;
    c.p.kd = 1.0f;
    c.p.gsign = 1;
    c.gx_lpf = 0.0f;
    float u_g1 = 0.0f, u_g2 = 0.0f;
    for (int i = 0; i < 12; i++) {
        u_g1 = balance_ctrl_step(&c, c.p.theta_offset, 10.0f, 0, 0, 1, DT);
    }
    c.p.gsign = -1;
    c.gx_lpf = 0.0f;
    for (int i = 0; i < 12; i++) {
        u_g2 = balance_ctrl_step(&c, c.p.theta_offset, 10.0f, 0, 0, 1, DT);
    }
    assert(u_g1 > 9.0f && fabsf(u_g1 + u_g2) < 0.1f);

    /* 16-bit encoder wraparound + negated forward polarity check */
    assert(balance_ctrl_enc_delta((int16_t)0x0002, (int16_t)0xFFFE) == 4);
    assert(-(int32_t)balance_ctrl_enc_delta((int16_t)0xFFFE, (int16_t)0x0002) == 4);
    printf("  [PASS] 5. feedback polarity, motor m1(+u)/m2(-u) & encoder wrap\n");
}

static void test_deadzone_ramp_continuity(void)
{
    /* Below the 0.1% zero band -> exactly 0 */
    assert(balance_ctrl_apply_deadzone(0.0f, 6.0f, BAL_MAX_PCT_DEFAULT) == 0.0f);
    assert(balance_ctrl_apply_deadzone(0.05f, 6.0f, BAL_MAX_PCT_DEFAULT) == 0.0f);
    assert(balance_ctrl_apply_deadzone(-0.05f, 6.0f, BAL_MAX_PCT_DEFAULT) == 0.0f);

    /* Linear ramp inside |u| < 2.0%: u + dz * (u / 2.0) */
    assert(fabsf(balance_ctrl_apply_deadzone(1.0f, 6.0f, BAL_MAX_PCT_DEFAULT) - 4.0f) < EPS);
    assert(fabsf(balance_ctrl_apply_deadzone(-1.0f, 6.0f, BAL_MAX_PCT_DEFAULT) + 4.0f) < EPS);

    /* Full dz from 2.0% upward, continuous with the ramp end */
    assert(fabsf(balance_ctrl_apply_deadzone(2.0f, 6.0f, BAL_MAX_PCT_DEFAULT) - 8.0f) < EPS);
    assert(fabsf(balance_ctrl_apply_deadzone(10.0f, 6.0f, BAL_MAX_PCT_DEFAULT) - 16.0f) < EPS);

    /* No step jump across the old 0.5% discontinuity: slope is only ~dz/2 per % */
    float lo = balance_ctrl_apply_deadzone(0.499f, 6.0f, BAL_MAX_PCT_DEFAULT);
    float hi = balance_ctrl_apply_deadzone(0.501f, 6.0f, BAL_MAX_PCT_DEFAULT);
    assert(fabsf(hi - lo) < 0.02f);

    /* Monotonic, no dead band gap at 0.5% (used to be 0 -> 6.5 jump) */
    assert(balance_ctrl_apply_deadzone(0.6f, 6.0f, BAL_MAX_PCT_DEFAULT) > 1.5f);

    /* Clamp */
    assert(fabsf(balance_ctrl_apply_deadzone(200.0f, 6.0f, BAL_MAX_PCT_DEFAULT) - BAL_MAX_PCT_DEFAULT) < EPS);
    assert(fabsf(balance_ctrl_apply_deadzone(-200.0f, 6.0f, BAL_MAX_PCT_DEFAULT) + BAL_MAX_PCT_DEFAULT) < EPS);
    printf("  [PASS] 6. smooth deadzone ramp (no 0.5%% step) & +-100%% clamp\n");
}

static void test_velocity_loop_direction(void)
{
    bal_ctrl_t c;
    balance_ctrl_init(&c);
    c.state = BAL_STATE_ARMED;
    c.p.kv = 0.01f;
    c.p.kp = 4.5f;
    c.p.kd = 0.0f;
    c.p.dz = 0.0f;

    /* Robot rolling forward (positive encoder deltas on both wheels) at 0 tilt error:
       vel_lpf > 0 -> theta_ref = -Kv * vel_lpf < 0 -> err = 0 - theta_ref > 0 ->
       u_cmd > 0 (accelerates wheels forward to tilt robot back upright). */
    float u = 0.0f;
    for (int i = 0; i < 20; i++) {
        u = balance_ctrl_step(&c, 1.85f, 0.0f, 5, 5, 1, DT);
    }
    assert(c.vel_lpf > 500.0f);
    assert(fabsf(c.theta_ref + BAL_THETA_REF_LIMIT) < EPS);
    assert(u > 14.0f);   /* kp=4.5 * 3.2 deg + integrator */

    /* High speed saturates theta_ref at -BAL_THETA_REF_LIMIT */
    for (int i = 0; i < 50; i++) {
        u = balance_ctrl_step(&c, 1.85f, 0.0f, 50, 50, 1, DT);
    }
    assert(fabsf(c.theta_ref + BAL_THETA_REF_LIMIT) < EPS);
    assert(BAL_THETA_REF_LIMIT == 6.5f);
    printf("  [PASS] 7. velocity loop direction & +-6.5 deg clamp\n");
}

static void test_gyro_lpf_dterm(void)
{
    bal_ctrl_t c;
    balance_ctrl_init(&c);
    c.state = BAL_STATE_ARMED;
    c.p.kp = 0.0f;
    c.p.ki = 0.0f;
    c.p.kd = 1.0f;
    c.p.kv = 0.0f;
    c.p.kx = 0.0f;
    c.p.dz = 0.0f;

    /* Single 100 dps spike: D-term sees only alpha * 100 = 45 on the first tick */
    float u = balance_ctrl_step(&c, c.p.theta_offset, 100.0f, 0, 0, 1, DT);
    assert(fabsf(c.gx_lpf - 45.0f) < 0.01f);
    assert(fabsf(u - 45.0f) < 0.01f);
    /* raw rate preserved for the complementary filter */
    assert(fabsf(c.gx_dps - 100.0f) < EPS);

    /* Spike decays ~0.55 per tick: one-tick noise blip can't slam the motors */
    float prev = c.gx_lpf;
    for (int i = 0; i < 5; i++) {
        balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 0, 0, 1, DT);
        assert(c.gx_lpf < prev);
        assert(c.gx_lpf > prev * 0.5f);
        prev = c.gx_lpf;
    }
    assert(c.gx_lpf < 5.0f);

    /* Steady rate converges to the raw value (no DC attenuation) */
    for (int i = 0; i < 60; i++) {
        balance_ctrl_step(&c, c.p.theta_offset, 20.0f, 0, 0, 1, DT);
    }
    assert(fabsf(c.gx_lpf - 20.0f) < 0.1f);

    /* Reset on disarm */
    balance_ctrl_disarm(&c, 0);
    assert(c.gx_lpf == 0.0f);
    printf("  [PASS] 8. gyro D-term LPF smooths spikes, raw rate untouched\n");
}

static void test_position_hold_and_yaw(void)
{
    bal_ctrl_t c;
    balance_ctrl_init(&c);
    c.state = BAL_STATE_ARMED;
    c.p.kp = 0.0f;
    c.p.ki = 0.0f;
    c.p.kd = 0.0f;
    c.p.kx = 0.0005f;
    c.p.dz = 0.0f;

    /* Rolled forward with no drive command -> position error integrates,
       theta_ref goes negative to walk the robot back. */
    for (int i = 0; i < 10; i++) {
        balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 5, 5, 1, DT);
    }
    assert(fabsf(c.pos_err - 50.0f) < EPS);
    assert(c.theta_ref < -1.0f);

    /* pos_err saturates at +-300 ticks */
    for (int i = 0; i < 100; i++) {
        balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 5, 5, 1, DT);
    }
    assert(fabsf(c.pos_err - 300.0f) < EPS);

    /* Drive command cancels position hold */
    balance_ctrl_drive_set(&c, 400.0f, 0.0f);
    balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 5, 5, 1, DT);
    assert(c.pos_err == 0.0f);

    /* Forward drive target leans the robot forward (positive theta_ref) after
       the slew limiter has ramped v_slewed up to the command. */
    bal_ctrl_t d;
    balance_ctrl_init(&d);
    d.state = BAL_STATE_ARMED;
    d.p.kp = 0.0f;
    d.p.ki = 0.0f;
    d.p.kd = 0.0f;
    d.p.dz = 0.0f;
    balance_ctrl_drive_set(&d, 1000.0f, 0.0f);
    for (int i = 0; i < 120; i++) {
        balance_ctrl_drive_set(&d, 1000.0f, 0.0f);   /* keep drv watchdog alive */
        balance_ctrl_step(&d, d.p.theta_offset, 0.0f, 0, 0, 1, DT);
    }
    assert(fabsf(d.v_slewed - 1000.0f) < EPS);
    assert(fabsf(d.theta_ref - d.p.kv * 1000.0f) < EPS);

    /* Yaw: left/right encoder mismatch integrates, u_turn opposes it */
    bal_ctrl_t y;
    balance_ctrl_init(&y);
    y.state = BAL_STATE_ARMED;
    y.p.kp = 0.0f;
    y.p.ki = 0.0f;
    y.p.kd = 0.0f;
    y.p.dz = 0.0f;
    for (int i = 0; i < 10; i++) {
        balance_ctrl_step(&y, y.p.theta_offset, 0.0f, 5, 0, 1, DT);
    }
    assert(fabsf(y.yaw_err - 50.0f) < EPS);
    assert(y.u_turn < 0.0f);
    assert(fabsf(y.u_turn + 0.015f * 50.0f) < EPS);

    /* yaw_err saturates at +-150 ticks */
    for (int i = 0; i < 100; i++) {
        balance_ctrl_step(&y, y.p.theta_offset, 0.0f, 5, 0, 1, DT);
    }
    assert(fabsf(y.yaw_err - 150.0f) < EPS);

    /* turn_cmd overrides heading hold and clears yaw_err; steering follows the
       slew-limited value (90 %/s -> 10% in ~23 ticks). */
    balance_ctrl_drive_set(&y, 0.0f, 10.0f);
    for (int i = 0; i < 25; i++) {
        balance_ctrl_step(&y, y.p.theta_offset, 0.0f, 5, 0, 1, DT);
    }
    assert(y.yaw_err == 0.0f);
    assert(fabsf(y.turn_slewed - 10.0f) < EPS);
    assert(fabsf(y.u_turn - 10.0f) < EPS);
    printf("  [PASS] 9. position hold & yaw straightening when stationary\n");
}

static void test_drive_command_and_watchdog(void)
{
    float m1 = 0.0f, m2 = 0.0f;

    /* Differential map keeps verified balance polarity, adds steer */
    balance_ctrl_motor_map_diff(10.0f, 0.0f, &m1, &m2);
    assert(fabsf(m1 - 10.0f) < EPS && fabsf(m2 + 10.0f) < EPS);

    balance_ctrl_motor_map_diff(10.0f, 3.0f, &m1, &m2);
    assert(fabsf(m1 - 7.0f) < EPS);          /* right = +(u_bal - u_turn) */
    assert(fabsf(m2 + 13.0f) < EPS);         /* left  = -(u_bal + u_turn) */

    /* Each side clamped to +-100% (full torque available for push recovery) */
    balance_ctrl_motor_map_diff(98.0f, 5.0f, &m1, &m2);
    assert(fabsf(m1 - 93.0f) < EPS);
    assert(fabsf(m2 + BAL_MAX_PCT_DEFAULT) < EPS);

    /* drv sets target + arms the 300 ms (60 tick) watchdog, with clamps */
    bal_ctrl_t c;
    balance_ctrl_init(&c);
    c.state = BAL_STATE_ARMED;
    balance_ctrl_drive_set(&c, 5000.0f, 100.0f);
    assert(fabsf(c.v_target - BAL_V_TARGET_LIMIT) < EPS);
    assert(fabsf(c.turn_cmd - BAL_TURN_CMD_LIMIT) < EPS);
    assert(c.drv_timeout == BAL_DRV_TIMEOUT_TICKS);

    balance_ctrl_drive_set(&c, 600.0f, 10.0f);
    assert(c.drv_timeout == 60u);
    assert(fabsf(c.v_target - 600.0f) < EPS);

    /* 59 ticks: still driving */
    for (int i = 0; i < 59; i++) {
        balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 0, 0, 1, DT);
    }
    assert(c.drv_timeout == 1u);
    assert(fabsf(c.turn_cmd - 10.0f) < EPS);
    assert(fabsf(c.u_turn - 10.0f) < EPS);

    /* 60th tick: watchdog fires -> drive + turn commands back to 0; the slewed
       outputs decay to 0 (steering 10% -> 0 in ~23 ticks), no hard step. */
    balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 0, 0, 1, DT);
    assert(c.drv_timeout == 0u);
    assert(c.v_target == 0.0f);
    assert(c.turn_cmd == 0.0f);
    assert(c.turn_slewed > 0.0f && c.turn_slewed < 10.0f);   /* ramping down */
    for (int i = 0; i < 60; i++) {                           /* 600 -> 0 in ~55 */
        balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 0, 0, 1, DT);
    }
    assert(c.turn_slewed == 0.0f);
    assert(c.v_slewed == 0.0f);
    assert(c.u_turn == 0.0f);

    /* Disarm clears any pending drive command */
    balance_ctrl_drive_set(&c, 300.0f, 5.0f);
    balance_ctrl_disarm(&c, 0);
    assert(c.v_target == 0.0f && c.turn_cmd == 0.0f && c.drv_timeout == 0u);
    printf("  [PASS] 10. drv differential output & 300 ms auto-timeout\n");
}

static void test_adaptive_auto_trim(void)
{
    bal_ctrl_t c;
    balance_ctrl_init(&c);
    c.state = BAL_STATE_ARMED;

    /* Drifting backward (d_enc < 0 -> vel_lpf < 0) increases trim_offset */
    c.p.ktrim = 0.0015f;
    for (int i = 0; i < 40; i++) {
        balance_ctrl_step(&c, c.p.theta_offset, 0.0f, -2, -2, 1, DT);
    }
    assert(c.trim_offset > 0.05f);

    /* Drifting forward reverses trim_offset back toward negative */
    for (int i = 0; i < 120; i++) {
        balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 3, 3, 1, DT);
    }
    assert(c.trim_offset < -0.1f);

    /* Trim clamps at +-BAL_TRIM_LIMIT_DEG (kept under the 600 ticks/s
       speed-freeze so learning stays active) */
    for (int i = 0; i < 2500; i++) {
        balance_ctrl_step(&c, c.p.theta_offset + c.trim_offset, 0.0f, 2, 2, 1, DT);
    }
    assert(fabsf(c.trim_offset + BAL_TRIM_LIMIT_DEG) < EPS);

    /* While driving (v_target != 0), trim_offset stays frozen */
    float saved = c.trim_offset;
    balance_ctrl_drive_set(&c, 500.0f, 0.0f);
    for (int i = 0; i < 20; i++) {
        balance_ctrl_step(&c, c.p.theta_offset + c.trim_offset, 0.0f, -5, -5, 1, DT);
    }
    assert(fabsf(c.trim_offset - saved) < EPS);

    /* cal resets trim_offset to 0 */
    balance_ctrl_set_offset_here(&c);
    assert(c.trim_offset == 0.0f);
    printf("  [PASS] 11. adaptive CG auto-trim direction, clamp & drive-freeze\n");
}

/* Armed controller with only the P path active, unclamped so the boost term
   is directly measurable. */
static void arm_pure(bal_ctrl_t *c, float kpb, float kdb)
{
    balance_ctrl_init(c);
    c->state     = BAL_STATE_ARMED;
    c->p.ki      = 0.0f;
    c->p.kd      = 0.0f;
    c->p.kv      = 0.0f;
    c->p.kx      = 0.0f;
    c->p.kp      = 12.0f;
    c->p.ktrim   = 0.0f;
    c->p.dz      = 0.0f;
    c->p.max_pct = 500.0f;
    c->p.kpb     = kpb;
    c->p.kdb     = kdb;
}

static void test_push_recovery_boost(void)
{
    bal_ctrl_t on, off;

    /* (a) Inside +-5.0 deg the boost is bit-identical to kpb=0: verified
       standing behavior is untouched. */
    const float inside[] = { 0.0f, 1.0f, -1.0f, 3.0f, -3.0f, 4.5f, -4.5f, 5.0f, -5.0f };
    for (unsigned i = 0; i < sizeof inside / sizeof inside[0]; i++) {
        arm_pure(&on, 4.5f, 0.08f);
        arm_pure(&off, 0.0f, 0.0f);
        float u_on  = balance_ctrl_step(&on,  on.p.theta_offset  + inside[i], 0.0f, 0, 0, 1, DT);
        float u_off = balance_ctrl_step(&off, off.p.theta_offset + inside[i], 0.0f, 0, 0, 1, DT);
        assert(fabsf(u_on - u_off) < 1e-6f);
        assert(fabsf(u_on - 12.0f * inside[i]) < EPS);
    }

    /* (b) theta=+6.0 deg: boost adds kpb*(6.0-5.0) = +4.5% on top of 12*6=72. */
    arm_pure(&on, 4.5f, 0.0f);
    arm_pure(&off, 0.0f, 0.0f);
    float u_on  = balance_ctrl_step(&on,  on.p.theta_offset  + 6.0f, 0.0f, 0, 0, 1, DT);
    float u_off = balance_ctrl_step(&off, off.p.theta_offset + 6.0f, 0.0f, 0, 0, 1, DT);
    assert(fabsf(u_off - 72.0f) < EPS);
    assert(fabsf((u_on - u_off) - 4.5f) < EPS);

    /* Same shove the other way: boost is sign-symmetric. */
    arm_pure(&on, 4.5f, 0.0f);
    arm_pure(&off, 0.0f, 0.0f);
    u_on  = balance_ctrl_step(&on,  on.p.theta_offset  - 6.0f, 0.0f, 0, 0, 1, DT);
    u_off = balance_ctrl_step(&off, off.p.theta_offset - 6.0f, 0.0f, 0, 0, 1, DT);
    assert(fabsf(u_off + 72.0f) < EPS);
    assert(fabsf((u_on - u_off) + 4.5f) < EPS);

    /* Big push saturates at the 100% ceiling: 12*8 + 4.5*3 = 109.5 -> 100. */
    bal_ctrl_t sat;
    arm_pure(&sat, 4.5f, 0.0f);
    sat.p.max_pct = BAL_MAX_PCT_DEFAULT;
    float u_sat = balance_ctrl_step(&sat, sat.p.theta_offset + 8.0f, 0.0f, 0, 0, 1, DT);
    assert(fabsf(u_sat - BAL_MAX_PCT_DEFAULT) < EPS);
    assert(BAL_MAX_PCT_DEFAULT == 100.0f);

    /* (c) kdb is BIDIRECTIONAL above the threshold: it adds catch authority
       while tipping further AND brakes the high-speed snap-back (theta > 0,
       gx < 0) that used to overshoot to -6 deg. */
    bal_ctrl_t a, b;
    float ua = 0.0f, ub = 0.0f;
    arm_pure(&a, 4.5f, 0.08f);
    arm_pure(&b, 4.5f, 0.0f);
    for (int i = 0; i < 40; i++) {
        ua = balance_ctrl_step(&a, a.p.theta_offset + 6.0f,  10.0f, 0, 0, 1, DT);
        ub = balance_ctrl_step(&b, b.p.theta_offset + 6.0f,  10.0f, 0, 0, 1, DT);
    }
    assert(fabsf(a.gx_lpf - 10.0f) < 0.1f);          /* LPF converged */
    assert(ua > ub);
    assert(fabsf((ua - ub) - 0.08f * a.gx_lpf) < EPS);

    /* Snap-back (theta > 5, gx < 0): kdb now REMOVES authority -> brakes it. */
    arm_pure(&a, 4.5f, 0.08f);
    arm_pure(&b, 4.5f, 0.0f);
    for (int i = 0; i < 40; i++) {
        ua = balance_ctrl_step(&a, a.p.theta_offset + 6.0f, -10.0f, 0, 0, 1, DT);
        ub = balance_ctrl_step(&b, b.p.theta_offset + 6.0f, -10.0f, 0, 0, 1, DT);
    }
    assert(fabsf(a.gx_lpf + 10.0f) < 0.1f);
    assert(ua < ub);
    assert(fabsf((ua - ub) + 0.08f * 10.0f) < EPS);

    /* Below the threshold kdb stays out of the way even at high rate. */
    arm_pure(&a, 4.5f, 0.08f);
    arm_pure(&b, 4.5f, 0.0f);
    for (int i = 0; i < 40; i++) {
        ua = balance_ctrl_step(&a, a.p.theta_offset + 3.0f, -10.0f, 0, 0, 1, DT);
        ub = balance_ctrl_step(&b, b.p.theta_offset + 3.0f, -10.0f, 0, 0, 1, DT);
    }
    assert(fabsf(ua - ub) < EPS);

    /* Defaults are the tuned values. */
    bal_ctrl_t d;
    balance_ctrl_init(&d);
    assert(fabsf(d.p.kpb - 5.5f) < EPS);
    assert(fabsf(d.p.kdb - 0.08f) < EPS);
    assert(BAL_BOOST_THRESH_DEG == 5.0f);
    printf("  [PASS] 12. dual-zone push boost (>5.0 deg), 100%% ceiling & bidirectional kdb\n");
}

/* Race-stress regression: real CSV showed a +1100 -> 0 hard brake near upright
   faking a push boost, saturating the motor at its physical speed ceiling.
   These checks lock in the 4 surgical fixes. */
static void init_race(bal_ctrl_t *c, float kpb, float kdb)
{
    balance_ctrl_init(c);
    c->state = BAL_STATE_ARMED;
    c->p.kpb = kpb;
    c->p.kdb = kdb;
}

static void test_hard_brake_no_false_boost_and_slew(void)
{
    /* (a) v_target / turn_cmd slew-rate limiting: no instantaneous step. */
    bal_ctrl_t c;
    init_race(&c, 4.5f, 0.08f);
    balance_ctrl_drive_set(&c, 1000.0f, 0.0f);
    balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 0, 0, 1, DT);
    assert(fabsf(c.v_slewed - BAL_V_SLEW_RATE * DT) < EPS);   /* 13 ticks/s */
    assert(c.v_slewed < 1000.0f);

    float prev = c.v_slewed;
    int ramp_ticks = 1;
    while (c.v_slewed < 1000.0f && ramp_ticks < 500) {
        balance_ctrl_drive_set(&c, 1000.0f, 0.0f);   /* keep drv watchdog alive */
        balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 0, 0, 1, DT);
        assert(c.v_slewed >= prev);
        assert(c.v_slewed - prev <= BAL_V_SLEW_RATE * DT + EPS);
        prev = c.v_slewed;
        ramp_ticks++;
    }
    assert(fabsf(c.v_slewed - 1000.0f) < EPS);
    assert(ramp_ticks >= 76 && ramp_ticks <= 78);    /* ~0.39 s ramp, not instant */
    assert(BAL_V_TARGET_LIMIT == 1700.0f);
    assert(BAL_V_SLEW_RATE == 2600.0f);

    /* Steering ramps at 90 %/s and saturates at the command, never above. */
    balance_ctrl_drive_set(&c, 1000.0f, 20.0f);
    balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 0, 0, 1, DT);
    assert(fabsf(c.turn_slewed - BAL_TURN_SLEW_RATE * DT) < EPS);
    for (int i = 0; i < 60; i++) {
        balance_ctrl_drive_set(&c, 1000.0f, 20.0f);
        balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 0, 0, 1, DT);
    }
    assert(fabsf(c.turn_slewed - 20.0f) < EPS);

    /* (b) Hard brake at speed while near upright: theta stays +1.5 deg, err
       swings past 4 deg, yet the boost must never fire (theta is the gate),
       while partial Back-EMF compensation adds braking authority. */
    bal_ctrl_t on, off;
    init_race(&on, 4.5f, 0.08f);
    init_race(&off, 0.0f, 0.0f);
    balance_ctrl_drive_set(&on, 1000.0f, 0.0f);
    balance_ctrl_drive_set(&off, 1000.0f, 0.0f);
    for (int i = 0; i < 150; i++) {                  /* sprint at ~1000 ticks/s */
        balance_ctrl_drive_set(&on,  1000.0f, 0.0f);
        balance_ctrl_drive_set(&off, 1000.0f, 0.0f);
        balance_ctrl_step(&on,  on.p.theta_offset, 0.0f, 5, 5, 1, DT);
        balance_ctrl_step(&off, off.p.theta_offset, 0.0f, 5, 5, 1, DT);
    }
    assert(fabsf(on.v_slewed - 1000.0f) < EPS);

    balance_ctrl_drive_set(&on, 0.0f, 0.0f);         /* HARD BRAKE */
    balance_ctrl_drive_set(&off, 0.0f, 0.0f);
    float roll_brake = on.p.theta_offset + 1.5f;
    float max_abs_err = 0.0f;
    for (int i = 0; i < 120; i++) {
        /* wheels still coasting at ~1200 ticks/s while v_slewed decays */
        float u_on  = balance_ctrl_step(&on,  roll_brake, 0.0f, 6, 6, 1, DT);
        float u_off = balance_ctrl_step(&off, roll_brake, 0.0f, 6, 6, 1, DT);
        assert(fabsf(on.theta - 1.5f) < EPS);                 /* upright-ish */
        assert(fabsf(u_on - u_off) < 1e-6f);                  /* boost never fired */
        float e = fabsf(on.theta - on.theta_ref);
        if (e > max_abs_err) max_abs_err = e;
    }
    /* the old |err| gate WOULD have fired, and braking stays clean */
    assert(max_abs_err > BAL_BOOST_THRESH_DEG);
    assert(on.theta_ref < -3.0f && on.u_cmd > 60.0f && on.u_cmd < BAL_MAX_PCT_DEFAULT);

    /* (c) Conditional anti-windup: pinned output freezes int_err, and the
       integrator still clamps at 8 deg*s when unsaturated. */
    bal_ctrl_t sat;
    init_race(&sat, 4.5f, 0.08f);
    for (int i = 0; i < 100; i++) {
        balance_ctrl_step(&sat, sat.p.theta_offset + 10.0f, 0.0f, 0, 0, 1, DT);
    }
    assert(fabsf(sat.u_cmd - BAL_MAX_PCT_DEFAULT) < EPS);   /* pinned at 100% */
    assert(sat.int_err == 0.0f);                            /* no windup */

    bal_ctrl_t unsat;
    init_race(&unsat, 4.5f, 0.08f);
    unsat.p.max_pct = 500.0f;
    for (int i = 0; i < 500; i++) {
        balance_ctrl_step(&unsat, unsat.p.theta_offset + 6.0f, 0.0f, 0, 0, 1, DT);
    }
    assert(fabsf(unsat.int_err - BAL_INT_ERR_LIMIT) < EPS);
    assert(BAL_INT_ERR_LIMIT == 8.0f);

    /* (d) Sprint-speed coast freezes CG trim; slow standstill drift still learns. */
    bal_ctrl_t tf;
    balance_ctrl_init(&tf);
    tf.state = BAL_STATE_ARMED;
    tf.p.ktrim = 0.0015f;
    for (int i = 0; i < 100; i++) {
        balance_ctrl_step(&tf, tf.p.theta_offset, 0.0f, 5, 5, 1, DT);   /* ~1000 */
    }
    assert(fabsf(tf.vel_lpf) > 600.0f);
    float frozen = tf.trim_offset;
    assert(fabsf(frozen) < 0.05f);       /* only the sub-600 ramp-up ticks learned */
    for (int i = 0; i < 50; i++) {
        balance_ctrl_step(&tf, tf.p.theta_offset, 0.0f, 5, 5, 1, DT);
    }
    assert(tf.trim_offset == frozen);    /* frozen at sprint speed */

    /* v_slewed alone (>5 ticks/s) also freezes it, even at zero wheel speed */
    tf.vel_lpf  = 0.0f;
    tf.v_slewed = 500.0f;
    balance_ctrl_step(&tf, tf.p.theta_offset, 0.0f, 0, 0, 1, DT);
    assert(tf.trim_offset == frozen);

    for (int i = 0; i < 100; i++) {                                    /* ~-200 */
        balance_ctrl_step(&tf, tf.p.theta_offset, 0.0f, -1, -1, 1, DT);
    }
    assert(fabsf(tf.vel_lpf) < 600.0f);
    assert(tf.trim_offset > frozen + 0.01f);   /* slow drift still learns */
    printf("  [PASS] 13. hard-brake slew/boost gate, anti-windup & trim freeze\n");
}

/* Real CSV t=136.2 s fall: full forward drive + turn while leaning 8-9 deg
   saturated the motors with no balance priority. And at 3000+ ticks/s the
   drive loop kept pushing into the saturation zone. */
static void test_balance_priority_and_overspeed_guard(void)
{
    /* (a) |theta| > 6.5 deg: balance owns 100% -- v_slewed & turn_slewed back
       off toward 0 even though v_target=+1500 / turn_cmd=-20 stay commanded. */
    bal_ctrl_t c;
    init_race(&c, 4.5f, 0.08f);
    for (int i = 0; i < 150; i++) {                 /* sprint + steer to the clamps */
        balance_ctrl_drive_set(&c, 1500.0f, -20.0f);
        balance_ctrl_step(&c, c.p.theta_offset, 0.0f, 0, 0, 1, DT);
    }
    assert(fabsf(c.v_slewed - 1500.0f) < EPS);
    assert(fabsf(c.turn_slewed + 20.0f) < EPS);

    float v_before = c.v_slewed;
    balance_ctrl_drive_set(&c, 1500.0f, -20.0f);
    balance_ctrl_step(&c, c.p.theta_offset + 7.0f, 0.0f, 0, 0, 1, DT);  /* > 6.5 */
    assert(c.v_target == 1500.0f && c.turn_cmd == -20.0f);   /* still commanded */
    assert(c.v_slewed < v_before);                           /* but backing off */
    assert(fabsf((v_before - c.v_slewed) - BAL_V_SLEW_RATE * 1.5f * DT) < EPS);

    int ticks = 0;
    while (c.v_slewed > 0.0f && ticks < 500) {
        balance_ctrl_drive_set(&c, 1500.0f, -20.0f);
        balance_ctrl_step(&c, c.p.theta_offset + 7.0f, 0.0f, 0, 0, 1, DT);
        ticks++;
    }
    assert(c.v_slewed == 0.0f);
    assert(fabsf(c.turn_slewed) < EPS);              /* steering released too */
    assert(ticks <= 80);                             /* 1500 / 19.5 ~= 77 ticks */
    assert(BAL_PRIORITY_DEG == 6.5f);

    /* Recovered inside the band: the same command drives again. */
    balance_ctrl_drive_set(&c, 1500.0f, -20.0f);
    balance_ctrl_step(&c, c.p.theta_offset + 2.0f, 0.0f, 0, 0, 1, DT);
    assert(c.v_slewed > 0.0f);

    /* (b) Overspeed guard: above 2100 ticks/s, forward drive is blocked while
       braking (v_target <= 0) still gets through. */
    bal_ctrl_t o;
    init_race(&o, 4.5f, 0.08f);
    for (int i = 0; i < 70; i++) {                   /* v_slewed -> +800 at rest */
        balance_ctrl_drive_set(&o, 800.0f, 0.0f);
        balance_ctrl_step(&o, o.p.theta_offset, 0.0f, 0, 0, 1, DT);
    }
    assert(fabsf(o.v_slewed - 800.0f) < EPS);

    o.vel_lpf = 2200.0f;                             /* wheels at 2200 ticks/s */
    float v800 = o.v_slewed;
    balance_ctrl_drive_set(&o, 800.0f, 0.0f);
    balance_ctrl_step(&o, o.p.theta_offset, 0.0f, 11, 11, 1, DT);
    assert(fabsf(o.vel_lpf - 2200.0f) < EPS);        /* encoders hold the speed */
    assert(o.v_slewed < v800);                       /* blocked, decaying */
    assert(fabsf(o.v_slewed - (v800 - BAL_V_SLEW_RATE * DT)) < EPS);

    for (int i = 0; i < 70; i++) {
        balance_ctrl_drive_set(&o, 800.0f, 0.0f);
        balance_ctrl_step(&o, o.p.theta_offset, 0.0f, 11, 11, 1, DT);
    }
    assert(o.v_slewed == 0.0f);
    assert(BAL_OVERSPEED_TPS == 2100.0f);

    /* Braking is never blocked: v_target <= 0 passes straight through. */
    balance_ctrl_drive_set(&o, -600.0f, 0.0f);
    balance_ctrl_step(&o, o.p.theta_offset, 0.0f, 11, 11, 1, DT);
    assert(o.v_slewed < 0.0f);

    /* (c) Bidirectional kdb brakes the snap-back: theta > 5 deg with gx < 0
       loses authority vs the same lean with kdb off. */
    bal_ctrl_t a, b;
    float ua = 0.0f, ub = 0.0f;
    arm_pure(&a, 4.5f, 0.08f);
    arm_pure(&b, 4.5f, 0.0f);
    for (int i = 0; i < 40; i++) {
        ua = balance_ctrl_step(&a, a.p.theta_offset + 5.5f, -15.0f, 0, 0, 1, DT);
        ub = balance_ctrl_step(&b, b.p.theta_offset + 5.5f, -15.0f, 0, 0, 1, DT);
    }
    assert(fabsf(a.gx_lpf + 15.0f) < 0.1f);
    assert(ua < ub);
    printf("  [PASS] 14. balance priority, overspeed guard & snap-back kdb\n");
}

int main(void)
{
    printf("Running STM32-C02 balance_ctrl host unit tests...\n");
    test_boot_and_cal_safety();
    test_auto_arm_100_ticks();
    test_fall_cutoff();
    test_imu_fault_cutoff();
    test_polarity_and_hardware_mapping();
    test_deadzone_ramp_continuity();
    test_velocity_loop_direction();
    test_gyro_lpf_dterm();
    test_position_hold_and_yaw();
    test_drive_command_and_watchdog();
    test_adaptive_auto_trim();
    test_push_recovery_boost();
    test_hard_brake_no_false_boost_and_slew();
    test_balance_priority_and_overspeed_guard();
    printf("ALL 14 TEST SUITES PASSED!\n");
    return 0;
}
