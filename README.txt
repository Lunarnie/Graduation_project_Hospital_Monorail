Mô hình mô phỏng hệ thống monorail vận chuyển nội bộ bệnh viện
1. Giới thiệu
Thư mục này chứa mã nguồn và các công cụ phục vụ xây dựng, kiểm tra và phân tích mô hình mô phỏng hệ thống monorail vận chuyển nội bộ bệnh viện. Mô hình tập trung vào hoạt động điều phối phương tiện trên mạng ray, trong đó các phương tiện có thể di chuyển giữa các khu vực chức năng, sử dụng các tuyến bypass và chuyển tầng thông qua thang nâng.

Mục tiêu của mô hình là đánh giá logic vận hành và khả năng phối hợp giữa các thành phần của hệ thống, đặc biệt là cơ chế chiếm dụng tài nguyên, điều phối thang nâng, xử lý yêu cầu có mức ưu tiên khác nhau và lựa chọn tuyến di chuyển khi trạng thái mạng thay đổi.
2. Phạm vi mô hình
Mô hình mô phỏng các thành phần vận hành chính sau:
- Mạng ray có hướng, gồm các tuyến chính và các nhánh kết nối/bypass.
- Phương tiện vận chuyển và quá trình di chuyển giữa các node chức năng.
- Tài nguyên dùng chung trên mạng, bao gồm các đoạn ray, vị trí chờ và thang nâng.
- Cơ chế đặt chỗ và giữ quyền sử dụng thang nâng trong quá trình chuyển tầng.
- Quy tắc ưu tiên phục vụ yêu cầu và xử lý các tình huống có nhiều phương tiện cùng yêu cầu một tài nguyên.
- Cơ chế định tuyến và lựa chọn tuyến thay thế theo trạng thái tài nguyên.
Các tham số hình học, thời gian di chuyển, thời gian chuyển hướng, năng lực phương tiện và quy tắc điều phối được thiết lập trong mã nguồn. Chúng đại diện cho các giả định của mô hình nghiên cứu; không mặc nhiên được xem là thông số đã được xác nhận bằng thử nghiệm cơ khí hoặc dữ liệu vận hành tại bệnh viện thực tế.
3. Cấu trúc thư mục
Tệp/thư mục	Chức năng
monorail_network.py	Mã nguồn chính của mô hình mạng monorail và mô phỏng điều phối phương tiện.
fleet_analysis.py	Công cụ hỗ trợ tổng hợp và phân tích các chỉ tiêu liên quan đến đội phương tiện.
colab_urgent_FIXED_booking_regression.ipynb	Notebook dùng trong môi trường Google Colab; phần kiểm tra chính sách ưu tiên thang nâng được tổ chức tương ứng với bài kiểm thử trong thư mục dbg.
run_all.sh	Tập lệnh điều phối quy trình kiểm tra và chạy mô phỏng theo chế độ quick hoặc full.
dbg/bypass_policy_test.py	Kiểm tra tập trung đối với chính sách sử dụng nhánh bypass.
dbg/lift_priority_policy_test.py	Kiểm tra quy tắc ưu tiên thang nâng trong tình huống đã có phương tiện được đặt chỗ thực tế.
dbg/mutation.py	Công cụ hỗ trợ kiểm tra các thay đổi/biến thể hình học của nhánh cong.
dbg/rebuild_bypass_summary.py	Công cụ tạo lại bảng/tóm tắt liên quan đến nhánh bypass.
4. Logic điều phối thang nâng
Thang nâng được mô hình hóa như một tài nguyên dùng chung. Khi phương tiện được cấp quyền sử dụng thang, mô hình tạo thông tin đặt chỗ gắn với phương tiện đó và các tài nguyên liên quan đến hành trình chuyển tầng.

Thông tin đặt chỗ bao gồm phương tiện sở hữu lượt sử dụng, bến xuất phát, bến đến, tài nguyên lối ra tại tầng đích và node thoát tương ứng. Khi một phương tiện đã có đặt chỗ hợp lệ, lượt sử dụng này được bảo vệ trong quá trình thực hiện hành trình. Một yêu cầu có mức ưu tiên cao hơn đến sau không tự động thay thế hoặc chiếm dụng lượt đã được đặt chỗ; yêu cầu mới được xem xét theo quy tắc điều phối khi tài nguyên có thể được cấp phát an toàn.

Cơ chế trên nhằm tránh tình trạng thay đổi chủ sở hữu thang giữa chừng, đồng thời duy trì tính nhất quán giữa trạng thái cabin, bến thang và các tài nguyên lối vào/lối ra đã được giữ chỗ.
5. Kiểm tra và xác minh logic
Trước khi thực hiện một đợt mô phỏng, quy trình kiểm tra tập trung vào các nhóm nội dung sau:
1. Kiểm tra cú pháp: xác nhận các mô-đun Python có thể biên dịch.
2. Kiểm tra chính sách bypass: kiểm tra các điều kiện lựa chọn và sử dụng tuyến bypass.
3. Kiểm tra đặt chỗ thang nâng: tạo một lượt đặt chỗ thông qua luồng di chuyển thực tế của mô hình; xác nhận chủ sở hữu, bến xuất phát, bến đến, tài nguyên lối ra và node thoát được ghi nhận nhất quán.
4. Kiểm tra không chiếm quyền giữa chừng: duy trì trạng thái phương tiện đã đặt chỗ, phát sinh thêm một yêu cầu khẩn cấp đến sau và kiểm tra phương tiện đang giữ chỗ tiếp tục tiến đến bến đã được dành trước.
5. Kiểm tra biến thể hình học: kiểm tra ảnh hưởng của thay đổi hình học nhánh cong đối với các thành phần liên quan.
Các kiểm tra này nhằm xác minh tính nhất quán của logic mô hình. Kết quả kiểm thử chức năng không thay thế cho việc chạy thực nghiệm DES đầy đủ và cũng không phải là xác nhận về tính khả thi cơ khí của hệ thống.
6. Cách thực hiện kiểm tra
Thực hiện các lệnh từ thư mục gốc của dự án (thư mục chứa monorail_network.py và run_all.sh).
6.1. Biên dịch và chạy các kiểm tra tập trung
python -m py_compile monorail_network.py fleet_analysis.py dbg/*.py
python -I dbg/bypass_policy_test.py
python -I dbg/lift_priority_policy_test.py
6.2. Chạy quy trình quick
MODE=quick bash run_all.sh
Chế độ này dùng để kiểm tra nhanh quy trình tích hợp trước khi thực hiện một đợt mô phỏng quy mô đầy đủ.
6.3. Chạy quy trình full
MODE=full bash run_all.sh
Chế độ này gọi quy trình chạy đầy đủ được cấu hình trong run_all.sh. Trước khi sử dụng các kết quả cho phân tích nghiên cứu, cần kiểm tra log thực thi, trạng thái hoàn tất, cấu hình mô phỏng và các tệp đầu ra được tạo trong lần chạy tương ứng.
7. Trạng thái thực nghiệm của phiên bản
Phiên bản mã nguồn trong gói này bao gồm các điều chỉnh đối với logic ưu tiên và đặt chỗ thang nâng. Các bài kiểm tra tập trung được cung cấp để xác minh rằng một lượt sử dụng thang đã được đặt chỗ thông qua luồng di chuyển thực tế không bị một yêu cầu đến sau chiếm quyền giữa chừng.

Đối với lần cập nhật được mô tả trong gói này, chưa thực hiện một nghiên cứu mô phỏng DES toàn phần. Vì vậy, không sử dụng riêng kết quả kiểm thử hồi quy/chức năng để kết luận về hiệu năng toàn hệ thống, số lượng phương tiện tối ưu, mức độ đáp ứng SLA hoặc khả năng vận hành ổn định trong mọi kịch bản. Các kết luận định lượng cần được rút ra từ một đợt chạy DES đầy đủ với cấu hình, seed, thời gian mô phỏng, warm-up và số replication được ghi nhận rõ ràng.
8. Tái lập và quản lý kết quả
Để bảo đảm khả năng tái lập, mỗi đợt thực nghiệm cần lưu lại tối thiểu:
- Phiên bản mã nguồn được sử dụng.
- Chế độ chạy (quick hoặc full) và toàn bộ tham số đầu vào.
- Seed hoặc quy tắc sinh seed của từng replication.
- Thời gian mô phỏng, thời gian warm-up và số replication.
- Log chạy, trạng thái kiểm thử và các tệp kết quả được sinh ra.
Không ghép các tệp kết quả từ những lần chạy có topology, quy tắc điều phối hoặc cấu hình khác nhau vào cùng một bộ dữ liệu tổng hợp, trừ khi mục tiêu phân tích có nêu rõ sự khác biệt đó.
9. Giới hạn khi diễn giải kết quả
Mô hình là công cụ mô phỏng phục vụ phân tích thiết kế và vận hành hệ thống monorail ở cấp độ nghiên cứu. Các kết quả phụ thuộc vào cấu trúc mạng, tham số đầu vào và quy tắc điều phối được mã hóa. Việc kiểm tra logic phần mềm không xác nhận trực tiếp các yêu cầu về bán kính cong, khoảng hở, tải trọng, độ ổn định, cơ cấu chuyển hướng, liên động an toàn hoặc độ bền của thiết bị thực tế. Những nội dung này cần được đánh giá riêng bằng thiết kế kỹ thuật, kiểm tra cơ khí và thử nghiệm prototype.
