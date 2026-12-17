#ifndef BALANCE_CTRL_H
#define BALANCE_CTRL_H

#include <stdint.h>

/* Pure math & safety state machine (no HAL): host-testable. */

#define BAL_CAL_SAMPLES       200u     /* 1.0 s @ 200 Hz */
#define BAL_AUTO_ARM_TICKS    100u     /* 0.5 s @ 200 Hz */
#define BAL_AUTO_ARM_DEG      8.0f
#define BAL_FALL_CUTOFF_DEG   38.0f
#define BAL_IMU_FAIL_LIMIT    3u
#define BAL_INT_ERR_LIMIT     8.0f     /* deg*s: tighter, conditional anti-windup */
#define BAL_THETA_REF_LIMIT   6.5f     /* deg: enough authority to brake from high speed */
#define BAL_VEL_LPF_ALPHA     0.15f    /* crisp velocity response, low phase lag */
#define BAL_GX_LPF_ALPHA      0.45f    /* ~25 Hz @ 200 Hz, D-term only */
#define BAL_COMP_ALPHA        0.985f
#define BAL_MAX_PCT_DEFAULT   100.0f   /* full torque headroom for push recovery */
#define BAL_BOOST_THRESH_DEG  5.0f     /* |theta| (true body tilt) beyond this -> boost */
#define BAL_DZ_RAMP_PCT       2.0f     /* linear dz ramp band, no step discontinuity */
#define BAL_DZ_ZERO_PCT       0.1f
#define BAL_DRV_TIMEOUT_TICKS 60u      /* 300 ms @ 200 Hz -> drive command expires */
#define BAL_V_TARGET_LIMIT    1700.0f  /* ticks/s: ~47% of 3600 physical ceiling -> >50% brake margin */
#define BAL_V_SLEW_RATE       2600.0f  /* ticks/s^2: 0->1700 in 0.65 s, no wheel saturation */
#define BAL_PRIORITY_DEG      6.5f     /* deg: beyond this balance owns 100% (drive/turn -> 0) */
#define BAL_OVERSPEED_TPS     2100.0f  /* ticks/s: block accelerating further into saturation */
#define BAL_TURN_SLEW_RATE    90.0f    /* %/s: snappy steer without frame jerk */
#define BAL_TURN_CMD_LIMIT    25.0f    /* PWM % */
#define BAL_TRIM_LIMIT_DEG    5.0f     /* max adaptive CG offset trim */
#define BAL_TRIM_ACTIVE_DEG   12.0f    /* only learn CG trim near upright */

typedef enum {
    BAL_STATE_CALIBRATING = 0,
    BAL_STATE_DISARMED    = 1,
    BAL_STATE_ARMED       = 2,
    BAL_STATE_FAULT       = 3
} bal_state_t;

typedef struct {
    float   kp;
    float   ki;
    float   kd;
    float   kpb;        /* %/deg: extra proportional slope beyond BAL_BOOST_THRESH_DEG */
    float   kdb;        /* %/(deg/s): extra damping only while tipping further over */
    float   kv;
    float   kx;         /* deg/tick: gentle position hold */
    float   kyaw;       /* %/tick: gentle heading hold */
    float   ktrim;      /* deg/tick: slow adaptive CG offset trim */
    float   kemf;       /* %/(ticks/s): partial DC motor Back-EMF compensation */
    float   theta_offset;
    float   dz;
    float   max_pct;
    int8_t  sign;       /* +1 or -1: motor output polarity */
    int8_t  gsign;      /* +1 or -1: gyro roll rate polarity */
    uint8_t auto_arm;   /* 1 = auto-arm when upright */
    uint8_t log_en;     /* 1 = 20 Hz telemetry enabled */
} bal_params_t;

typedef struct {
    bal_params_t p;
    bal_state_t  state;

    float        roll;
    float        gx_dps;
    float        gx_lpf;    /* filtered rate, D-term only */
    float        theta;
    float        theta_ref;
    float        int_err;
    float        vel_lpf;
    float        pos_err;   /* integrated wheel travel, ticks */
    float        yaw_err;   /* integrated L-R encoder diff, ticks */
    float        trim_offset; /* adaptive CG offset learned while standing */
    float        v_target;  /* ticks/s, from drv command */
    float        turn_cmd;  /* PWM %, from drv command */
    float        v_slewed;  /* ticks/s, slew-limited v_target actually used */
    float        turn_slewed; /* PWM %, slew-limited turn_cmd actually used */
    float        u_cmd;
    float        u_turn;

    uint16_t     drv_timeout;   /* ticks left before v_target/turn_cmd reset */
    uint16_t     arm_cnt;
    uint8_t      imu_fail_cnt;
    uint8_t      fall_latched;

    float        gx_bias;
    float        gy_bias;
    float        gz_bias;
    int32_t      cal_sum_gx;
    int32_t      cal_sum_gy;
    int32_t      cal_sum_gz;
    uint16_t     cal_cnt;
} bal_ctrl_t;

void        balance_ctrl_init(bal_ctrl_t *c);
float       balance_ctrl_accel_roll(int16_t ay, int16_t az);
float       balance_ctrl_comp_filter(float roll_prev, float gx_dps,
                                     int16_t ay, int16_t az, float dt);
int16_t     balance_ctrl_enc_delta(int16_t now, int16_t last);
float       balance_ctrl_apply_deadzone(float u_raw, float dz, float max_pct);
void        balance_ctrl_motor_map(float u_bal, float *m1_right, float *m2_left);
void        balance_ctrl_motor_map_diff(float u_bal, float u_turn,
                                        float *m1_right, float *m2_left);

/* Set drive command (e.g. from ESP-NOW C03). Arms a 300 ms watchdog. */
void        balance_ctrl_drive_set(bal_ctrl_t *c, float v_ticks_s, float turn_pct);

/* Feed 1 calibration sample during BAL_STATE_CALIBRATING. Returns 1 when done. */
uint8_t     balance_ctrl_cal_sample(bal_ctrl_t *c,
                                    int16_t ay, int16_t az,
                                    int16_t gx, int16_t gy, int16_t gz,
                                    uint8_t imu_ok);

/* Run one 200 Hz control tick using pre-filtered roll & unflipped gx_dps. */
float       balance_ctrl_step(bal_ctrl_t *c,
                              float roll_deg, float gx_dps_raw,
                              int32_t d_enc_l, int32_t d_enc_r,
                              uint8_t imu_ok, float dt);

/* Run full IMU->filter->control tick from raw MPU-92/65 readings. */
float       balance_ctrl_step_raw(bal_ctrl_t *c,
                                  int16_t ay, int16_t az,
                                  int16_t gx, int16_t gy, int16_t gz,
                                  int32_t d_enc_l, int32_t d_enc_r,
                                  uint8_t imu_ok, float dt);

void        balance_ctrl_disarm(bal_ctrl_t *c, uint8_t disable_auto);
uint8_t     balance_ctrl_arm(bal_ctrl_t *c);
void        balance_ctrl_set_offset_here(bal_ctrl_t *c);
const char *balance_ctrl_state_str(bal_state_t st);

#endif
