# Khung + holder CE224: bản dựng thử V1

**Chưa đo linh kiện thật; chưa in/lắp thử. Đây là mô hình bố trí, không phải mô phỏng cân bằng hay chứng nhận an toàn. Không gửi in cả bộ trước khi ướm kích thước.**

## Mở xem
- `view/robot_VIEW_ONLY.3mf`: xe lắp ráp, mở bằng OrcaSlicer. Import như một cụm, không tách rồi auto-arrange. Không slice/in cụm này: nó chứa cả hình mô phỏng pin, board và motor.
- `view/robot_VIEW_ONLY.stl`: bản không màu dự phòng, giữ nguyên vị trí các bộ phận.
- `view/assembly.png`, `view/exploded.png`: ảnh lắp và tách tầng.
- Các màu linh kiện chỉ để phân biệt; hình board là khối bao giả định, không phải CAD chính xác.

## File để in thử
Chỉ dùng thư mục `print/`, đơn vị mm, scale 100%.

| File | Số lượng | Chức năng |
|---|---:|---|
| plate_140x130.stl | 3 | Tấm tầng mới, dày 3 mm; thay cả ba tấm 140x80 cũ |
| motor_bracket.stl | 2 | Gá motor GA25, cùng thiết kế sửa lỗi trước |
| drv_left.stl + drv_right.stl | Mỗi file 1 | Holder hai DRV8871 |
| buck.stl | 1 | Holder LM2596 |
| battery_cradle.stl | 1 | Giá giữ khay pin 3 cell, KHÔNG phải đế tiếp điện |
| bms.stl | 1 | Holder BMS |
| stm32f407.stl | 1 | Holder STM32F407 Discovery |
| esp32.stl | 1 | Holder ESP32 nhận |
| imu.stl | 1 | Holder MPU6500 |

Holder dùng sàn nâng, hai gờ đỡ cạnh PCB và khe luồn đai/dây rút. Có khoảng hở dưới PCB để tránh chân hàn. Không bịa lỗ bắt vít trên PCB; lỗ M3 trên holder dùng bắt xuống tấm tầng. Siết holder xuống tầng trước rồi lắp board. Chọn đường dây rút không đè chip, nút, đầu nối hay anten; nếu mép board có linh kiện/đầu hàn cấn gờ thì phải sửa holder. Chưa xác nhận khả năng giữ chặt khi xe ngã. IMU cần cố định cứng, không dùng đệm mềm dày.

## Bố trí và thay đổi
- Khung mở rộng từ 140x80 thành **140x130 mm** vì mẫu cũ chưa bố trí đủ module. Giữ phương ngang trục bánh 140 mm và lưới M3 bước 10 mm.
- Tầng dưới: motor hai bên; hai driver phía sau, buck phía trước. Tầng giữa: khay pin bên trái, BMS bên phải. Tầng trên: F407 bên trái, ESP32 phía sau bên phải, IMU phía trước bên phải. IMU ở vị trí này để gần STM32, không nằm đúng tâm xe.
- Pin đang lệch trái trong bản bố trí để dành chỗ BMS. **Chưa cân khối lượng/trọng tâm**; có thể cần dịch bộ pin hoặc thay bố trí sau khi cân thật. Không khẳng định đây là bố trí tối ưu đua.
- Trụ tầng dưới cao 45 mm; trụ tầng trên cao 52 mm, mỗi tầng bốn trụ. Đây là khoảng hở thiết kế, không phải kích thước hàng có sẵn đã kiểm kho. Có thể dùng trụ ghép/ống chêm với bu-lông phù hợp; chốt độ cứng và chiều dài ren sau.
- Các tâm trụ ở X=±65, Y=±60 mm. Mặt tấm tầng lần lượt Z=0, 48, 103 mm.
- Cần mua: trụ/ống chêm, bu-lông M3, đai ốc, long đền, đai giữ pin và dây rút. Chưa tính chi phí nhựa, công in và các vật tư này.
- Hai ESP32 không cùng lên xe: mô hình chỉ có RX; TX thuộc tay cầm riêng.

## Kích thước giả định phải đo lại
| Linh kiện | Khối bao PCB/khay dùng dựng (mm) |
|---|---|
| STM32F407 Discovery | 66x97 |
| ESP32 | 28x52 |
| MPU6500 | 25x20 |
| DRV8871 | 23x18 |
| LM2596 | 43x22 |
| BMS | 42x60 |
| Khay 3 cell | 65x80 |

PCB được đỡ tại cao độ 13 mm so với đáy holder. Các số trên không phải số đo sản phẩm thực nhận. Phải đo cả đầu nối, chân cắm xuống dưới, chiều cao linh kiện, đường dây và vít. Motor dùng bản tham khảo GA25 hộp số Ø25, hai lỗ M3 cách 17 mm. Thông tin này vẫn cần đối chiếu motor mua thật.

## In thử và nghiệm thu
- Đề xuất ban đầu: PETG, lớp 0,2 mm, 4 thành; infill 30–40%. Slicer cần xem từng lớp, hỗ trợ ở các phần đáy nâng/khe nếu cần. Không có ước lượng thời gian in đã slice.
- In một holder nhỏ trước để kiểm dung sai, rồi holder F407 và gá motor. Không ép board vào gá hay khoan thêm vào PCB.
- Gắn thử đủ linh kiện khi chưa cấp nguồn; quay bánh bằng tay, kiểm đầu vít, chân cắm, đai và dây không cạ bánh/trục.
- Pin: chỉ giữ khay/pack; nhựa không thay lá tiếp điện, BMS, cách điện hoặc cầu chì. Không hàn thiếc trực tiếp lên cell. Sơ đồ điện và bảo vệ nguồn chưa được kiểm trong mô hình này.

## Bằng chứng kiểm tra số
`checks.json`: mỗi STL in được kiểm kín, hướng mặt nhất quán, thể tích dương, một khối liên thông và nằm trên mặt in; kiểm lỗ holder trùng lưới; kiểm giao thể tích giữa các bộ phận đã mô hình hóa.
**Không bao gồm:** dây, đai, bu-lông, dung sai in, nhiệt, uốn khung, tải va đập, tâm khối lượng hoặc linh kiện thật. Không giao khối trong CAD không chứng minh lắp vừa thực tế.

Chạy lại: `uv run --with manifold3d --with trimesh --with matplotlib python build.py` (kèm `build_frame.py` cùng thư mục). Không cần chạy mã để mở STL/3MF.
