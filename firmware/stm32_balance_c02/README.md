# C02 - Cân bằng PID 2 bánh (STM32F407 Discovery)

Build + host test đã xác nhận (`make`, `make test`). **Chưa nạp board, chưa chạy trên phần cứng.**

## Pinout (theo mạch thật)

| Chức năng | Chân | Chi tiết |
|---|---|---|
| Motor PHẢI = m1 | PE9 / PE11 | TIM1 CH1/CH2, AF1, DRV8871 IN1/IN2 |
| Motor TRÁI = m2 | PE13 / PE14 | TIM1 CH3/CH4, AF1, DRV8871 IN1/IN2 |
| Encoder PHẢI | PA15 / PB3 | TIM2 CH1/CH2, AF1, TI1TI2 |
| Encoder TRÁI | PB4 / PB5 | TIM3 CH1/CH2, AF2, TI1TI2 |
| IMU MPU-92/65 | PA8 / PC9 | I2C3 SCL/SDA, AF4, 400 kHz (fallback 100 kHz), 9 xung bus recovery |
| Console | PD8 / PD9 | USART3 TX/RX, AF7, 115200 8N1 |
| LED | PD12/13/14/15 | xanh=ARMED, cam=DISARMED, đỏ=FALL/FAULT, xanh dương=CALIBRATING |

> Lưu ý: README của F01 ghi motor trái = PE9/PE11. Đo lại trên robot thật cho kết quả ngược lại:
> **PE9/PE11 = PHẢI**, **PE13/PE14 = TRÁI**. C02 theo số đo mới.

## Cực tính (đo trên robot thật, ĐỪNG đảo)

| Hạng mục | Quy ước |
|---|---|
| m1 (PE9/PE11) | `+u` chạy TIẾN |
| m2 (PE13/PE14) | `-u` chạy TIẾN (ngược m1) → `balance_ctrl_motor_map()` trả `m1=+u, m2=-u` |
| Encoder phải | `-TIM2` → tiến = đếm DƯƠNG |
| Encoder trái | `-TIM3` → tiến = đếm DƯƠNG |
| Trục nghiêng trước | ROLL, `atan2f(ay, az)`, dựng đứng ≈ +1.85°, nghiêng trước ≈ +16.6° |

## Điều khiển

- PWM 20 kHz: TIM1 PSC=0, ARR=8399. Slow Decay (Brake-PWM):
  `u==0` → 0/0 Coast; `u>0` → CH_A=ARR+1, CH_B=ARR+1−ccr; `u<0` → CH_A=ARR+1−ccr, CH_B=ARR+1.
- Vòng 200 Hz: TIM6 5 ms chỉ set cờ, đọc I2C + PID chạy trong main loop.
- Lọc bù: `roll = 0.985*(roll + gx_dps*dt) + 0.015*roll_acc`, dt = 0.005 s.
- Calib gyro lúc boot: 200 mẫu = 1.0 s, roll khởi tạo từ accel.
- Gain mặc định: Kp=12.0, Ki=1.0, Kd=0.19, Kpb=4.5, Kdb=0.08, Kv=0.0030, off=1.85, dz=1.5 %, sign=+1, gsign=+1.
- Deadzone bù mượt bằng `u += sign(u)*dz` (ramp 0.1→2.0 %), kẹp ±100 %.
- Push-recovery hai vùng, gate theo **góc nghiêng thật** `|theta|` (KHÔNG theo `err`):
  `|theta| > 5.0°` cộng `kpb*(|theta|-5.0)` và `kdb*gx_lpf` **hai chiều** (dập cả lúc ngã tiếp lẫn lúc
  bật ngược qua 0° ở tốc độ cao, nên xe hồi về 0° thay vì nảy sang -6°).
  Nhờ vậy phanh gấp lúc gần thẳng đứng (theta≈1.5°, theta_ref=-3.2°, err≈4.7°) không kích boost.
- Balance Priority: `|theta| > BAL_PRIORITY_DEG=6.5°` → `v_eff=0`, `t_eff=0` (cân bằng chiếm 100 %,
  bỏ lái/tiến trong lúc cứu xe); slew về 0 nhanh 1.5×.
- Overspeed Guard: `|vel_lpf| > BAL_OVERSPEED_TPS=2100` và `vel_lpf*v_eff > 0` → chặn tăng tốc tiếp
  (vẫn cho phanh `v_target <= 0`).
- Slew-rate: `v_target`→`v_slewed` tối đa 1800 ticks/s² tăng / 2200 ticks/s² giảm,
  `turn_cmd`→`turn_slewed` tối đa 90 %/s, `BAL_V_TARGET_LIMIT=1700` ticks/s.
  Giữ lọc `BAL_V_SMOOTH_ALPHA=0.06`, `BAL_THETA_REF_LPF_ALPHA=0.14` và kẹp góc đặt ±5,5°.
  Host test kiểm tra lệnh tốc độ đã lọc từ ±850 về dưới 50 ticks/s trong 0,55 s sau nhả ga;
  không dùng số này làm thời gian dừng bánh trên sàn.
- Anti-windup có điều kiện: chỉ tích `int_err` khi `|u_nosat| < max_pct` hoặc ngược dấu `err`;
  `BAL_INT_ERR_LIMIT=8.0°·s`. Học `trim_offset` bị đóng băng khi đang chạy
  (`v_target!=0 || |v_slewed|>5 || |vel_lpf|>600`).

## State machine

`CALIBRATING` (motor 0/0) → `DISARMED` (0/0) → `ARMED` → `FAULT`.
Auto-arm (`auto 1`): |theta| < 8° liên tục 100 tick (0.5 s) → ARMED.
Cắt ngã: |theta| > 38° hoặc 3 lần đọc IMU lỗi liên tiếp → 0/0 Coast, xoá tích phân, về DISARMED/FAULT.

## Lệnh console

```
kp/ki/kd/kpb/kdb/kv/off/dz <float>   chỉnh gain, offset, deadzone
sign/gsign <1|-1>            đảo cực motor / gyro khi cần
auto/log <0|1>               bật auto-arm, bật telemetry 20 Hz
cal | arm | disarm | stop    hiệu chỉnh offset / arm tay / ngắt / dừng
stat | help                  in tham số / trợ giúp
zero | scan                  encoder = 0 / quét I2C3
```

Telemetry 20 Hz: `st=ARM ang=.. rate=.. u=.. v=.. enc=L,R` (không dùng printf float).

## Build / test

```
make            # -> build/CE224_Balance_C02.{elf,hex,bin}
make test       # host unit test App/balance_ctrl.c (14 suite)
make clean
```

Không flash khi chưa có ủy quyền và chưa kiểm tra nguồn/driver.
