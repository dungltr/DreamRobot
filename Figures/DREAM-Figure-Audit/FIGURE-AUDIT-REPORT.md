# DREAM — Báo cáo kiểm toán và tái tạo hình vẽ

**Quyết định:** Không phát hiện căn cứ phải thực nghiệm lại Gazebo/ROS 2. Hình corridor đã thay thế bằng dữ liệu vật lý đúng nguồn. Các đường và điểm định lượng khác được tái tạo theo phạm vi của từng giao thức; không biến kinematic replay hoặc Monte Carlo offline thành phép đo physics. Đóng băng dữ liệu và các bảng của Final Scientific Polish. Trước khi nộp, chạy entry point Python gốc để xuất C đầy đủ precision, per-run backing và xác nhận lần cuối, sau đó biên dịch.

## Nguồn và phương pháp

- Repo đọc trực tiếp: https://github.com/dungltr/DreamRobot/tree/bb8e9d3c31ddf74e57943d87901be593f2fd40d0
- Release benchmark: https://github.com/dungltr/DreamRobot/tree/063810c1e4e81cede208cd8bba29175507ca701f
- Dữ liệu Auto-4: https://github.com/dungltr/DreamRobot/tree/a2a59b1dbfecf0baa6a7110c8f055543df1eaeb1/bench_data/gazebo_physics/campaign_20261210T170000Z/auto4/run01
- `source_blob_manifest.csv`: các Git blob hash của raw CSV, script và log. `fig5_world_pose.json`: metadata tính lại từ raw gzip trùng Git blob hash.
- Implementation đối chiếu chạy trong phiên kết nối GitHub, trên toàn bộ CSV ở độ chính xác đọc số IEEE-754, được viết theo các hàm `reconstruct`, `baseline_sampler`, `dream_sampler`, `sweep_angle`, `sweep_angle_speed`, `segment_error`, `fair_n_err`, `simulate_return`, `max_lateral`, `_reconstruct_noisy_bias` và `two_state_return`. Nó không phải việc import các module Python nguyên gốc. Cơ chế RNG integer seed MT19937, Box–Muller gauss cache và thứ tự tiêu thụ noise (bao gồm draw của hệ số process-noise bằng 0) được đối chiếu với Python và source; 6 giá trị gauss đầu của seed 5000 trùng chính xác.

## Fig. 5 — bằng chứng vật lý chính

| Hạng mục | Kết quả |
|---|---|
| Input | `source_data/auto4_run01_gt.log.gz`, 2.720.996 byte |
| Git blob SHA-1 | `90b532a4454f47b0af48b32d0ea5883810c38718` |
| SHA-256 | `1b0e3b9053f39a5e2c1ca47372874e74f1600b06d31c9f801e7267a6deeff43b` |
| Entity | `recovery_robot`, id 34 |
| Mẫu | 13.769, timestamp tăng nghiêm ngặt |
| Thời gian sim | 5.970 đến 240.166 s |
| Cực đại x | 11.981183839104789 m ở index 7238, sim time 129.105 s |
| Last x, y | 0.05448003237873115, -0.010498449769994447 m |
| Last GT | 0.05548235192888538 m, làm tròn 0.05548 m như Table 8 |
| Last constant x,y interval | 2.975 s sim |
| Largest sample displacement | 0.003599998865463544 m |

Màu đường phân biệt trước/sau maximum x. Không xác định timestamp camera failure từ raw pose. Không vẽ landmark không biết phase. Hai vòng tròn và đường tường là geometry nominal đã khai báo trong thiết kế corridor. Dữ liệu `fig5_world_pose.csv` gồm cả timestamp sec/nsec và quaternion. Không suy ra an toàn hay xác nhận bumper logger chỉ từ hình.

## Fig. 3 — dữ liệu World C

1695 mẫu; recorded x/y được bảo toàn trong reconstruction. Heading tham chiếu là tích phân w*dt chứ không phải world-frame yaw đo độc lập. Baseline 33 raw indices, DREAM `[0,10,373]` (3 raw); boundary-inclusive DREAM 4, baseline 35. Mỗi marker trích từ đúng row của CSV; tọa độ không tự tạo. Return kinematic 2.095 mẫu, endpoint 0.029811011088271194 m. Dense arrays hiện tại có độ phân giải 10^-6 đơn vị và đủ 1695 mẫu, đã kiểm tra hash; đây là biểu diễn plot-ready, không phải thay thế file raw. Kiểm tra full-precision Python trước submission. Fig. 3(a) không nội suy ngoài right-open raw intervals.

## Fig. 4 / S2 — các kiểm tra định lượng

| World | Raw DREAM tại tau=0.85/0.90/0.95/0.98/1 | Stored tại 0.98 | Path err 0.98 (m) | Kinematic lateral 0.98 (m) |
|---|---|---:|---:|---:|
| A | 1/1/2/2/61 | 3 | ~0 | 0.00381147 |
| B | 1/1/6/8/128 | 9 | 0.092391326 | 0.146567671 |
| C | 1/1/1/3/160 | 4 | 0.118736239 | 0.121868936 |

15 cấu hình threshold khớp Table S3; 0.292 và 0.147 m ở B tau 0.85 và 0.98 đúng khi làm tròn. Fig. 4 có 74 cấu hình từ B/C: 8 DREAM + 13 net sweep + 9 hybrid + 7 segment-error mỗi world. Phiên bản `84a2798` của hybrid chưa có spacing, phiên bản release/HEAD có 0,2 s; C có một số count khác archive cũ (ví dụ ở angle 0.5: 10 thay 11). Tái tạo theo release mới phù hợp tuyên bố updated speed-hybrid spacing trong manuscript. Dùng nondominance chuẩn có điều kiện ít nhất một bất đẳng thức nghiêm ngặt, không dùng predicate loại chỉ các điểm bị nhỏ hơn đồng thời theo cả hai trục. Grid và frontier được lưu riêng.

## Fig. S1 — audit mẫu số

| World | angular sigma 0.005/0.01/0.02/0.03/0.05 | linear sigma 0.005/0.01/0.02/0.03 |
|---|---|---|
| A | 100/94/70/44/24% | 72/70/58/46% |
| B | 100/92/70/50/22% | 72/70/52/36% |
| C | 100/88/60/44/20% | 66/60/50/38% |

Tổng 24 distinct settings, 1200 noise realizations; 1200/1200 được giữ, 0 bị gate `len(d)<2` loại. Min raw count: A=2, B=7, C=2 trên grid. Cả 24 tỷ lệ match ESM. Kết luận chỉ trong grid này, không bảo đảm không có exclusions ở loss-fraction/bias sweep hoặc nghiên cứu khác. Dữ liệu summary ở `backing_data/figS1_noise.csv`; code full precision sẽ xuất per-run. Không thay đổi benchmark lưu trên GitHub. Kênh `completed` trong two-state numerical loop không phải true-position success.

## Các điểm còn mở

1. Chưa xác minh chính xác từng PDF lịch sử giống export gốc; bộ hình mới thay thế bằng dữ liệu traceable, không tuyên bố pixel identity. Sơ đồ tác giả giữ nguyên, mã TikZ cuối chưa có.
2. Đã tính lại bằng implementation độc lập và vẽ thực tế, nhưng chưa chạy trọn wrapper Python gốc với checkout đầy đủ do môi trường Python không thể clone. Việc này là offline processing, không cần ROS/Gazebo. Không tuyên bố bitwise equivalence với Python gốc. Nếu wrapper phát hiện sai khác, giữ mọi bằng chứng và xử lý trước khi submit; không chỉnh raw logs.
3. Hai TeX đã sửa, kiểm tra cấu trúc và figure path. Chưa biên dịch PDF bài báo hoàn chỉnh. Cần kiểm tra template, font và bố cục cuối sau khi chạy wrapper exact. Không thay dữ liệu bảng hoặc công thức.
4. Không có remote commit/push. Có thể đưa `figure_audit/` lên GitHub khi tác giả xác nhận bản full precision; giữ nguyên lịch sử raw data.
