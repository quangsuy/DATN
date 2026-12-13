# Tỉa vị trí từng xe sau khi dừng — 13/12/2026

## Đọc log xe 1

Ở WP1, camera ghi sai số cuối pha quay −3,7° và tại lúc bật dò vạch là −4,1° sau 60,4 mm. Ở WP2, hai giá trị là −2,6° và −11,1° sau 64,5 mm, với sai lệch ngang 11,6 mm. Hai phép kiểm tra có thể dùng hướng tham chiếu khác nhau. Log chưa có tọa độ sau dừng để kết luận xe vượt tâm bao nhiêu. Hãy ghi thêm pose và sai số cuối từ sự kiện waypoint_verified.

## Giao thức trên bản Windows

Coordinator và xe chấp nhận target_dist_mm từ 1 tới 2000, lease từ 1200 tới 1500 ms. Quãng đường âm bị từ chối. Đường drive trực tiếp chấp nhận left/right từ −100 đến +100 và lease từ 50 tới 350 ms. Hai PWM âm cho phép lùi. Khi line=False, firmware đưa hai giá trị tới tầng động cơ. Đây là xung PWM có thời hạn; khoảng dịch chuyển thực phải đo trên bạt. Ramp tiến trong drive.cpp có thể làm xung tiến yếu hơn xung lùi. Không thay gói tin hoặc firmware.

## Luồng đã thay đổi

- board_model.py định nghĩa vùng hợp lệ theo mm trong hệ A1: x từ −250 tới 1152 và y từ −70 tới 992.
- camera_service.py nhận dạng trên tọa độ ảnh nguồn, dùng ROI của xe hoặc quét toàn ảnh để bắt lại ID. Đã bỏ lượt dò bổ sung trên ảnh warped. /warped tiếp tục phục vụ hiển thị. /status.robot_poses và get_fresh_robot_pose có in_map_bounds. Giữ tọa độ ngoài biên. Cờ này mô tả tâm thẻ, không đảm bảo toàn bộ thân xe đã vào bạt.
- serial_coordinator.py xử lý đúng ID đang thực hiện chặng trong đường điều khiển camera. Sau trạng thái arrived hoặc phanh sớm bằng camera, chờ hai lần dò liên tiếp, cùng ID, sai biệt tâm tối đa 5 mm, đều được Pi nhận ít nhất 180 ms sau dừng. Cửa sổ chờ 800 ms sau mỗi lần dừng. Pose điều khiển là số đo thô; EMA phục vụ phần hiển thị. Timestamp của Pi không đo thời điểm phơi sáng trên điện thoại.
- Nếu trong biên và sai số ≤14 mm thì phát waypoint_verified. Bản tin có cam_error_mm và settle_steps. Với sai số đến 75 mm, so hai góc tiến/lùi và chọn chiều xoay ít hơn. Nếu còn lệch quá 22° thì xoay 45 ms, ngược lại tiến hoặc lùi 55 ms. PWM yêu cầu 82, line=False, gửi lệnh 0 sau từng xung. Dấu quay xe 1 theo cấu hình firmware hiện tại. Nếu firmware trên xe đã tự đảo dấu trong thời gian chạy, dấu đó không truyền về Pi; cần kiểm tra trên xe thật.
- Nếu tâm ngoài biên hoặc sai số trên 75 mm, chỉ kéo lùi khi xe đã vượt đích dọc theo chặng vừa chạy, lệch ngang ≤55 mm và đuôi hướng về đích trong 45°. Lùi từng xung 70 ms, đo lại. Khi trong biên và cách đích ≤60 mm, chuyển về tỉa thường. Dùng đích đã được bộ điều phối dành cho xe; không tự nhận một nút khác đang có thể bị chiếm.
- Tối đa 5 xung tổng cộng, kể cả xung xoay và kéo lùi. Sai hướng cứu hộ, sai số tăng sau dịch chuyển hơn 5 mm, góc tăng hơn 3° sau xung xoay, mất pose hoặc hết nhịp đều không được chốt thành công. Giám sát hành lang giữa chặng vẫn dừng khi có lỗi; quy trình trên chỉ áp dụng sau khi kết thúc chặng. Nhánh cứu hộ riêng dưới đây xử lý lệch hành lang khi đang chạy chặng encoder, trước khi hủy hành trình.

## Kiểm thử

Chạy python -m pytest -q pi tại Robot-Controller-main/Robot-Controller-main. Kết quả 88 test và 9 subtest đạt. Các tình huống bổ sung dùng đồng hồ và xe giả lập để kiểm tra lựa chọn xung tiến/lùi, xoay, kéo lùi xe vượt biên và từ chối khi đuôi sai hướng. Chưa đo thời gian nhận lệnh thực, quãng dịch chuyển mỗi xung, độ trễ camera đầu cuối hay độ chính xác 14 mm trên sa bàn. Không ghi đè hai tệp pi_backup hoặc triển khai lên Raspberry Pi.


## Bổ sung cứu hộ giữa chặng encoder

Khi ảnh cho thấy xe đang chạy cách đoạn đã lập tuyến quá 55 mm, Pi phát PWM 0 trước khi đánh giá cứu hộ. Chỉ xe đang thực hiện chặng được phép lùi. Vòng xác nhận dùng ID thật trong ảnh nguồn, có thể đọc ngoài vùng hiển thị /warped. Sau mỗi lần dừng, Pi đợi ít nhất 180 ms theo mốc nhận ảnh và yêu cầu hai lần dò liên tiếp, đúng ID, tâm lệch nhau tối đa 5 mm. Mỗi lần xác nhận có cửa sổ 800 ms.

Điểm tham chiếu là hình chiếu gần nhất trên đoạn đường hiện tại, giới hạn trong hai đầu mút. Đuôi xe phải hướng về điểm này trong 45°. Pi dùng từng xung PWM −82 ở hai bánh trong 70 ms, line=False, dừng trước khi đo lại. Tối đa 5 xung; lần đo tiếp theo phải cho thấy khoảng cách tới đoạn giảm hoặc xe đã vào vùng đạt. Khi tâm nằm trong biên map và cách đoạn tối đa 20 mm, Pi yêu cầu pose mới, đánh giá lại hướng đi và tính quãng đường còn lại tới đúng waypoint. Mỗi chặng chỉ thử cứu hộ một lần. Lỗi trong pha quay, lỗi telemetry hoặc yêu cầu dừng khẩn vẫn kết thúc thao tác. Cơ chế xác nhận đích 14 mm tiếp tục áp dụng sau chặng.

Các trạng thái corridor_recovery_tracking_lost, corridor_recovery_unaligned và corridor_recovery_stalled lần lượt chỉ việc thiếu cặp pose hợp lệ, đuôi sai hướng và lùi không tiến triển hoặc hết số xung. Nhật ký Corridor recovery ghi ID, số xung và khoảng cách tới đoạn trước xung.

Kiểm thử lại bằng python -m pytest -q pi: 90 test và 9 subtest đạt. Ca tích hợp mô phỏng lệch 65 mm, qua hai nhịp lùi còn 40 rồi 8 mm và đi tiếp theo quãng còn lại. Các ca từ chối gồm mất dấu, chỉ thấy xe khác và đuôi lệch hướng. Các số 65, 40 và 8 mm là dữ liệu mô phỏng. Chưa đo trên xe thật. Cần xác nhận mặt nền có thể chạy ở phần ngoài bản đồ; việc nhìn thấy thẻ chỉ xác nhận vị trí, không phát hiện gờ hoặc vật cản.
