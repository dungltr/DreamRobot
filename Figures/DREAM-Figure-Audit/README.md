# DREAM-IJCAS — Figure Provenance Audit and Regeneration

## Kết luận

Bộ hình mới được tạo **không chạy thêm Gazebo/ROS 2, không thu thập thêm odometry, không đổi DREAM, không đổi số liệu các bảng**. Tái tính toán offline trên dữ liệu đã ghi nhận không phải một chiến dịch thực nghiệm vật lý mới.

- Kiểm toán GitHub: `dungltr/DreamRobot`, commit `bb8e9d3c31ddf74e57943d87901be593f2fd40d0`. Đối chiếu release `063810c1e4e81cede208cd8bba29175507ca701f`: ba CSV A/B/C và các module benchmark liên quan có cùng Git blob SHA-1. Archive physics ở `a2a59b1dbfecf0baa6a7110c8f055543df1eaeb1`, execution commit `e8916e93882a1ad9e1d7443679a5373505750801`.
- 9 PDF được xuất mới, 1 PDF kiến trúc tác giả cung cấp được giữ nguyên. Tổng cộng 10/10 tệp `includegraphics` của hai tệp TeX có mặt. Trong 9 PDF xuất mới có 8 đồ thị dựa trên dữ liệu thực nghiệm lưu trữ hoặc kết quả xử lý offline, và 1 hình minh họa toán học.
- Fig. 5 mới được vẽ từ **đủ 13.769 world poses**; raw gzip đi kèm có Git blob hash khớp byte-for-byte với GitHub. Không tích phân x/y; không dùng bảng để bịa đường cong. Chia hai đoạn tại cực đại x là quy tắc hiển thị, không phải trigger timestamp. Không dùng các landmark full-session YAML để suy đoán forward-only markers.
- Các kiểm tra định lượng A/B/C được thực hiện bằng một implementation JavaScript độc lập của công thức và hàm Python đã đọc, ngay trên dữ liệu đầy đủ lấy từ connector GitHub (4.043 mẫu). Không phải tuyên bố đã chạy các module Python gốc trong phiên này. Mersenne Twister integer seed và `gauss()` của bản độc lập cho 6 giá trị đầu ở seed 5000 trùng Python kiểm tra cục bộ. Các kết quả kiểm tra offline được lưu trong backing CSV.
- Mọi tỷ lệ của Fig. S1 khớp ESM (24 tổ hợp riêng biệt × 50 seed = 1.200 lượt; nominal trùng giữa hai panel). Không có run nào ít hơn 2 landmark. Không phải 1.200 lần chạy Gazebo mới. CSV hiện tại là tổng hợp theo cấu hình, không phải log per-run của Python gốc; script đi kèm xuất per-run khi chạy trên checkout.
- Fig. 3(a,b,c): tất cả 1.695 hàng World C dùng để biểu diễn. Vì môi trường Python không thể clone trực tiếp GitHub (DNS) và connector đọc dữ liệu tách biệt, tọa độ/heading dày được chuyển bằng encoding delta bậc hai với độ phân giải 10^-6 m/rad; kiểm tra FNV-1a của cả ba mảng khớp trước khi vẽ. Sai số lượng tử hóa tối đa 0,5 µm/µrad; **không** dùng đường cong fit để thay tọa độ; timestamp lưới 0,02 s được kiểm chứng sai lệch tối đa 7,11e-15 s. Các marker và initial return pose được trích xuất ở độ chính xác float đầy đủ. Đường return được chạy lại cục bộ từ các knot chính xác bằng mô hình kinematic; endpoint 0,029811011088271194 m khớp bản tính độc lập. Để xuất backing C nguyên độ chính xác của CSV nguồn, dùng script Python gốc bên dưới. Không gọi file `world_C_plot_encoded.json` là raw odometry CSV.
- Fig. 4: 74 điểm được tính trực tiếp từ CSV gốc theo mã release đã hiệu chỉnh spacing 0,2 s cho hybrid. `pareto_grid.csv` lịch sử được tạo theo quy ước cũ, không dùng thay thế. Lọc nondominance chuẩn: không có điểm khác không lớn hơn ở cả hai mục tiêu và nhỏ hơn ở ít nhất một. Dữ liệu trong CSV đồ họa được lưu 9 chữ số thập phân của path error. Đường nét đứt chỉ nối điểm nondominated trên grid, không hàm ý frontier liên tục. Không sửa các bảng.
- Fig. 3(a): chỉ nội suy trong khoảng giữa hai emitted landmarks, không extrapolate trước landmark đầu baseline; không vẽ tiếp đến cuối trace khi không có right landmark. Đây là thay đổi có chủ đích so với helper legacy extrapolate đoạn đầu. Caption đã ghi rõ.
- Fig. 2: giữ `fig1_Architecture_new2.pdf` do tác giả cung cấp. Tệp TikZ cũ `source_data/Architecture_earlier_reference.tex` chỉ là tham chiếu cũ, **không phải nguồn chính xác của PDF mới2**. Không xác nhận hash của bản xuất TikZ chính xác khi chưa có nguồn tác giả; không gán nhãn PASS exact provenance cho sơ đồ này. Có thể lưu mã TikZ cuối trong repository khi tác giả có sẵn.

## Dùng ngay trong dự án

1. Sao lưu bản thảo Final Scientific Polish đang dùng.
2. Copy `DREAM-IJCAS.tex`, `ESM_1.tex` và 10 PDF trong `figures/` vào thư mục bản thảo gốc. Giữ template IJCAS/ESM, bibliography và các dependency của tác giả. Fig. 5 được đổi tên thành `fig9_corridor_groundtruth.pdf`. Không đổi tên hình này về tên kinematic cũ.
3. Hai tệp TeX đã sửa caption và đoạn mô tả tương ứng. Đã kiểm tra bằng so sánh chuỗi: tất cả tabular/tabularx, equation, algorithm/algorithmic và label không đổi. Tất cả includegraphics tồn tại. Chưa biên dịch LaTeX hoàn chỉnh do chưa có bộ lớp template và dependency đầy đủ trong phiên này.
4. Xem `evidence/FIGURE-PROVENANCE.csv`, `evidence/source_blob_manifest.csv`, `evidence/SHA256SUMS.txt`, `evidence/*.diff` và báo cáo `FIGURE-AUDIT-REPORT.md`. Tệp `evidence/figure_contact_sheet.png` cho phép xem nhanh 9 đồ thị (không gồm sơ đồ kiến trúc giữ nguyên).
5. Chạy `latexmk -pdf -interaction=nonstopmode -halt-on-error DREAM-IJCAS.tex` và tương tự `ESM_1.tex` trong môi trường LaTeX gốc. Kiểm tra caption, bố cục và tham chiếu cuối. Không nộp PDF cũ với TeX mới.

## Regeneration — thực hiện từ checkout chính xác (khuyến nghị trước khi nộp)

Không cần source ROS, không khởi động Gazebo, không dùng main() của các script ghi dữ liệu.

```bash
# Trên máy có repository local, từ thư mục DreamRobot:
git worktree add --detach ../DreamRobot-figure-audit bb8e9d3c31ddf74e57943d87901be593f2fd40d0
python3 -m pip install numpy pandas matplotlib
# Từ thư mục gói giải nén (đổi đường dẫn theo máy của anh):
python3 scripts/regenerate_from_pinned_repository.py \
  --repo /absolute/path/DreamRobot-figure-audit \
  --out /absolute/path/DREAM-Figure-Audit-exact
```

Script kiểm tra Git blob trước khi thực hiện, gọi trực tiếp các hàm Python gốc (không chạy chế độ ghi Gazebo), xuất CSV C đầy đủ precision, dữ liệu replay, từng điểm Pareto và từng run Monte Carlo, đối chiếu độc lập với các CSV của gói, dừng bằng lỗi nếu có khác biệt. Tệp `evidence/original_python_reproduction_status.txt` chỉ được tạo với PASS khi toàn bộ entry point thực sự chạy qua. **Script này đã syntax-check, chưa được thực thi trọn vẹn tại đây** do không thể materialize các module nguồn và CSV gốc vào môi trường Python. Các đồ thị kèm theo đã được tạo thực tế từ dữ liệu đã truy xuất và kiểm tra độc lập trong phiên này.

Để chỉ dựng lại các hình đã có backing:

```bash
python3 scripts/render_verified_backing.py
python3 scripts/plot_corridor_groundtruth.py source_data/auto4_run01_gt.log.gz
```

## Đưa kết quả trở lại GitHub

Chưa có thay đổi remote nào được thực hiện. Sau khi chạy full-precision check và biên dịch, lưu gói xác minh ở thư mục `figure_audit/` (scripts, backing_data, report, provenance/hash manifest, figure outputs được phép công bố); cập nhật `publish/DREAM-IJCAS/FINAL-SUBMISSION/verification/Figure-Verification.md` và `Figure-Preflight.csv` để phân biệt vector preflight, source check, independent computation, exact Python reproduction và author-supplied schematic. Không ghi đè CSV/log lịch sử; lưu figure artifacts như một phiên bản mới. Pin commit dữ liệu + commit script + commit archive mới; không tuyên bố dữ liệu được xuất từ HEAD bất kỳ. Không thay nội dung bảng chỉ để khớp hình. Không dùng checksum PDF vector làm bằng chứng duy nhất về dữ liệu, vì metadata PDF có thể thay đổi.
