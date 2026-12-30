# ĐỒ ÁN TỐT NGHIỆP
# Hospital Monorail System for Hospital Intralogistics
# 1. Giới thiệu
Repository này lưu trữ các mô hình tính toán được xây dựng trong khuôn khổ đề tài nghiên cứu thiết kế và đánh giá hệ thống monorail phục vụ vận chuyển nội bộ bệnh viện (hospital intralogistics).

Nghiên cứu xem xét các luồng vận chuyển thuốc, bệnh phẩm xét nghiệm và máu giữa kho thuốc và các khu vực chức năng. Phương pháp thực hiện được triển khai theo từng cấp độ mô hình hóa: từ ước lượng quy mô đội xe ban đầu, đánh giá đồng thời số xe và sức chứa khoang, đến mô phỏng hoạt động phương tiện trên mạng ray có xét định tuyến và chiếm dụng tài nguyên.

Các mô hình sử dụng nhu cầu và thông số giả định của bệnh viện tham chiếu. Vì vậy, kết quả là kết quả phân tích theo kịch bản mô phỏng, không phải số liệu vận hành đo trực tiếp tại một bệnh viện thực tế.
# 2. Quy trình nghiên cứu tính toán
Các mã nguồn được tổ chức thành ba giai đoạn nối tiếp nhau.
# Giai đoạn 1 – Sàng lọc quy mô đội xe ban đầu (Preliminary Fleet Sizing)
Giai đoạn này chuẩn hóa nhu cầu vận chuyển cấp hệ thống và ước lượng số phương tiện cần thiết theo năng lực phục vụ giả định của một xe. Mô hình DES được sử dụng để đánh giá đội xe dùng chung, phương án dành riêng phương tiện cho tác vụ khẩn cấp, thời gian chờ, hệ số sử dụng và khả năng đáp ứng khi nhu cầu khẩn cấp tăng đột biến.

Mô hình chưa xét sức chứa nhiều khoang, khoảng cách di chuyển hoặc mạng ray. Kết quả được sử dụng làm cơ sở sàng lọc vùng số lượng phương tiện cần khảo sát ở giai đoạn tiếp theo.
# Giai đoạn 2 – Đánh giá số xe và sức chứa khoang (Pre-Network Fleet Capacity)
Giai đoạn này mở rộng bài toán bằng cách khảo sát đồng thời:
- c: số phương tiện trong đội xe;
- K: sức chứa tối đa của một phương tiện, tính theo số tác vụ/khoang trong một lượt.
Mô hình xét cơ chế phục vụ theo lô (bulk service), khả năng tương thích khi ghép các tác vụ, chính sách điều phối và phân tích độ nhạy đối với các giả định thời gian phục vụ. Kết quả giúp xác định các cấu hình (K, c) đáp ứng những tiêu chí tải và mức phục vụ đã thiết lập trong phạm vi mô hình pre-network.

Giai đoạn này chưa mô phỏng chiều dài tuyến, Dijkstra, thang nâng, blocking hoặc xung đột vật lý trên ray.
# Giai đoạn 3 – Mô phỏng vận hành trên mạng ray (Network-Based Monorail DES)
Giai đoạn này biểu diễn hệ thống ray dưới dạng đồ thị có hướng và mô phỏng hoạt động của nhiều phương tiện trên mạng. Các thành phần chính gồm:
- Mạng ray, các node chức năng, đoạn ray, nhánh bypass và các vị trí chờ;
- Định tuyến theo trọng số thời gian bằng thuật toán Dijkstra;
- Định tuyến lại khi tài nguyên trên tuyến dự kiến không khả dụng;
- Điều phối phương tiện và xử lý các tác vụ có mức ưu tiên khác nhau;
- Thang nâng như một tài nguyên dùng chung, cùng cơ chế đặt chỗ bến đến và lối ra;
- Chiếm dụng tài nguyên, blocking, thời gian chờ, giám sát deadlock và các chỉ tiêu hiệu năng đội xe.
Kết quả network-DES được dùng để đánh giá cấu hình phương tiện trong điều kiện có ràng buộc mạng ray. Do thời gian di chuyển và cạnh tranh tài nguyên được đưa vào mô hình ở giai đoạn này, kết quả không mặc nhiên trùng với kết quả sàng lọc pre-network.
# 3.Giả định và giới hạn
1. Nhu cầu vận chuyển được xây dựng từ các giả định và benchmark tham chiếu; không đồng nhất với dữ liệu khảo sát thực địa.
2. Năng lực phục vụ, thời gian xử lý, tốc độ phương tiện và tham số hình học là các đầu vào mô hình cần được hiệu chỉnh khi có dữ liệu đo hoặc thiết kế kỹ thuật chi tiết.
3. Kết quả pre-network không phản ánh thời gian di chuyển và tắc nghẽn trên mạng ray.
4. Kết quả Network-DES phụ thuộc vào topology, chiều cung, thời gian di chuyển, quy tắc chiếm dụng và chính sách điều phối được cài đặt.
5. Kiểm thử phần mềm xác minh một số hành vi logic cụ thể; không thay thế kiểm chứng cơ khí, an toàn, độ bền hoặc thử nghiệm prototype.
6. Các kết quả mô phỏng chỉ hỗ trợ kết luận trong phạm vi kịch bản và giả định đã khảo sát; không tự động chứng minh nghiệm tối ưu toàn cục hoặc hiệu năng tại bệnh viện thực tế.
