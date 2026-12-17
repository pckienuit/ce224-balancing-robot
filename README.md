# CE224.R13 – Xe hai bánh tự cân bằng điều khiển từ xa (STM32F407 + ESP32)

Kho lưu trữ mã nguồn, mô hình tham chiếu, dữ liệu log thực nghiệm và thiết kế cơ khí CAD cho đồ án **LAB 6 – Thiết kế Hệ thống Nhúng (CE224.R13)** tại Khoa Kỹ thuật Máy tính, Trường Đại học Công nghệ Thông tin (ĐHQG-HCM).

- **Sinh viên thực hiện:** Phan Chí Kiên – MSSV `23520804`
- **Giảng viên phụ trách:** Trần Ngọc Đức

## Cấu trúc thư mục

```text
.
├── firmware/
│   ├── stm32_balance_c02/   # Firmware STM32F407VGT6 (vòng cân bằng 200 Hz, PWM 20 kHz, 14 host unit tests)
│   └── esp32_wifi_rc_c03/   # Firmware ESP32 Wi-Fi SoftAP + Web Joystick + cầu UART 115200 bps
├── simulation/
│   └── robot_can_bang_pid_1.sce  # Tệp mô hình & quét PID trên Scilab do môn cung cấp (nguyên bản)
├── data/                    # Các tệp log thực nghiệm thu trực tiếp từ xe (08/12 và 10/12/2026)
├── analysis/
│   └── reproduce_metrics.py # Script Python (stdlib) tái lập toàn bộ thống kê định lượng trong báo cáo
└── mechanics/
    └── holders_v1/          # Thiết kế CAD khung 3 tầng (140×130×3 mm), file STL in 3D và ảnh lắp ráp
```

## Kiến trúc & ánh xạ chân chính (STM32F407 Discovery)

| Khối | Chân / Giao tiếp | Cấu hình trong mã nguồn |
|---|---|---|
| Motor phải (`m1`) | `PE9 / PE11` (`TIM1 CH1/CH2`) | PWM 20 kHz, chế độ Slow Decay (DRV8871) |
| Motor trái (`m2`) | `PE13 / PE14` (`TIM1 CH3/CH4`) | PWM 20 kHz, cực tính ngược `m1` (`m2 = -u`) |
| Encoder phải | `PA15 / PB3` (`TIM2 CH1/CH2`) | Quadrature TI1TI2 (`-TIM2` tiến là dương) |
| Encoder trái | `PB4 / PB5` (`TIM3 CH1/CH2`) | Quadrature TI1TI2 (`-TIM3` tiến là dương) |
| Cảm biến IMU (`MPU-92/65`) | `PA8 / PC9` (`I2C3`) | 400 kHz (dự phòng 100 kHz), lọc bù $\alpha = 0{,}985$ |
| Cầu UART (`STM32 <-> ESP32`) | `PD8 (TX) -> GPIO16`, `GPIO17 -> PD9 (RX)` | `USART3`, 115200 bit/s, 8N1 |
| Vòng điều khiển | `TIM6` | Ngắt đặt cờ chu kỳ 5 ms (200 Hz) |

## Biên dịch và kiểm thử

### 1. Kiểm thử phần mềm vòng điều khiển STM32 (không cần phần cứng)

```bash
cd firmware/stm32_balance_c02
make test
```

### 2. Biên dịch firmware STM32F407

Yêu cầu `arm-none-eabi-gcc` và gói thư viện `STM32Cube_FW_F4` (truyền đường dẫn qua `CUBEF4_REPO` và `GCC_PATH` nếu cần):

```bash
cd firmware/stm32_balance_c02
make -j4 all CUBEF4_REPO=/path/to/STM32Cube_FW_F4_V1.28.3
```

### 3. Biên dịch firmware ESP32 (PlatformIO)

Đổi giá trị `AP_PASS` trong `firmware/esp32_wifi_rc_c03/src/main.cpp` trước khi nạp lên mạch thật.

```bash
cd firmware/esp32_wifi_rc_c03
pio run
```

### 4. Tái lập số liệu từ dữ liệu log

```bash
python3 analysis/reproduce_metrics.py
```

### 5. Mô hình Scilab

Mở `simulation/robot_can_bang_pid_1.sce` trong SciNotes (Scilab) và nhấn `Execute (F5)`. Tệp hiện giữ nguyên bộ thông số tham chiếu của môn học; khi có số đo thực tế khối lượng $m$, trọng tâm $l$ và quán tính $I$ của xe, cần cập nhật Bước 1 trong tệp trước khi đánh giá gain theo phần cứng thật.

## Giới hạn ghi nhận

- Khối lượng $m$, chiều cao trọng tâm $l$, mô-men quán tính $I$ thực tế, ảnh chụp xe kèm vật chuẩn kích thước và biên bản đo quãng dừng khi ngắt Wi-Fi ngoài sàn chưa được bổ sung vào kho dữ liệu hiện tại.
- Các tệp log trong `data/` là kết quả thử nghiệm nội bộ trên sàn, không thay thế kết quả thi đấu chính thức.
