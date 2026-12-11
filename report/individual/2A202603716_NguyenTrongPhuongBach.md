# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Nguyễn Trọng Phương Bách
- MSSV: 2A202603716
- Repo: https://github.com/AddictHUSTler/K5-L3-Track4-DAY25-NguyenTrongPhuongBach-2A202603716-AV

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng trong AV-SIM. Trễ actuator là phần bọc ngoài của lab (`av_lab/delay.py`), không phải tính năng của AV-SIM gốc.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Cả 3 bãi có đường hợp lệ, tới đích, không va chạm. Độ cong lớn nhất khoảng 0,33 1/m vì cung bo 3 m, dưới ngưỡng 0,40 nhưng lớn hơn 0,22 1/m mà xe quay được, nên xe bám lệch ra ngoài ở góc cua. | 3/3 bãi thành công, độ cong lớn nhất 0,321 / 0,333 / 0,334 1/m, lệch bám lớn nhất 0,342–0,356 m | Đúng | Cung bo 3 m cho độ cong 0,333 1/m. Xe không quay chặt được như vậy nên lệch khoảng 0,35 m, vẫn đủ chỗ trong bãi. |
| A | Stanley hỏng trước ở 30 m/s, trễ 0,3 s (có thể từ 0,2 s), vì v·τ = 9 m lớn hơn nhiều so với 1,4 m tới trục trước. Pure pursuit nhìn trước 15 m > 9 m nên chịu được trễ. | Stanley off_road ở 23 và 30 m/s từ trễ 0,2 s, ở 15 m/s từ trễ 0,3 s. Pure pursuit off_road ở 30 m/s, trễ 0,3 s. | Đúng một phần | Đúng là Stanley hỏng trước, nhưng hỏng sớm hơn (23 m/s, 0,2 s). Sai ở chỗ pure pursuit cũng hỏng ở 30 m/s, 0,3 s: cần so v·τ với l_d/2, không phải với l_d (mục 2). |
| B | Tham số chọn ở trễ 0,1 s vẫn hoàn thành 4/4 ở trễ 0, nhưng ở trễ 0,2 và 0,3 s xe ra khỏi đường, vì controller bám bằng Stanley, giống TN A. | Trễ 0 và 0,1 s: 4/4. Trễ 0,2 s và 0,3 s: 0/4, cả 4 lượt off_road. | Đúng | Controller dùng cùng luật Stanley, ở khoảng 18–23 m/s nên rơi vào cùng vùng hỏng như Stanley 23 m/s ở TN A. |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở 2,8 m: R = L / tan(δ_max) = 2,8 / tan(0,55) = 2,8 / 0,613 = 4,57 m, tức độ cong 0,219 1/m.
- So với bán kính fillet 3 m của `plan_parking` và giới hạn độ cong 0,40 1/m của bãi đỗ: cung bo 3 m có độ cong 0,333 1/m, đạt ngưỡng 0,40 của `check_path` nhưng chặt hơn mức xe làm được (0,219 1/m). Xe không bám đúng cung bo mà đi rộng ra ngoài. Lượt `follow` cho thấy phần lệch này khoảng 0,35 m và vẫn không va chạm.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| 5947212049421849798 | Có | 0,321 | 31,4 | Có (21,0 s, lệch lớn nhất 0,356 m) |
| 12396915154670356314 | Có | 0,333 | 40,2 | Có (26,95 s, lệch lớn nhất 0,353 m) |
| 5085321852531477960 | Có | 0,334 | 36,2 | Có (24,15 s, lệch lớn nhất 0,342 m) |

Nhận xét: bãi đầu tiên có một đảo vật cản ngay trên ô đỗ, nên không thể đi thẳng vào ô từ xa. Bản đầu của `plan_parking` (rút gọn rồi bo góc) để lại góc gấp có độ cong 0,555 1/m và xe va chạm khi bám. Mình thêm bước thử một đoạn vào ô thẳng dài 2–6 m, có thể nghiêng tối đa 0,5 rad so với hướng ô, rồi chọn phương án đầu tiên qua `check_path` và không va chạm theo footprint xe. Sau đó cả 3 bãi đạt, độ cong lớn nhất 0,321–0,334 1/m.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên.

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,002 | ok / 0,001 | ok / 0,001 | ok / 0,076 |
| pure pursuit | 23 | ok / 0,007 | ok / 0,003 | ok / 0,002 | ok / 0,552 |
| pure pursuit | 30 | ok / 0,010 | ok / 0,004 | ok / 0,004 | off_road / 0,628 |
| Stanley | 15 | ok / 0,056 | ok / 0,056 | ok / 0,056 | off_road / 0,387 |
| Stanley | 23 | ok / 0,080 | ok / 0,080 | off_road / 0,326 | off_road / 0,325 |
| Stanley | 30 | ok / 0,095 | ok / 0,095 | off_road / 0,360 | off_road / 0,350 |

- Luật hỏng trước: Stanley, ở 23 m/s và 30 m/s với trễ 0,2 s (off_road, CTE rms 0,326 và 0,360 m). Pure pursuit chỉ hỏng ở 30 m/s, trễ 0,3 s (off_road, CTE rms 0,628 m).
- Cơ chế. Quãng xe đi trong thời gian trễ `v·τ` = 23 · 0,2 = 4,6 m; 30 · 0,3 = 9 m; 15 · 0,3 = 4,5 m. Khoảng nhìn trước của pure pursuit `l_d = max(4, 0,5 v)` = 7,5 m ở 15 m/s, 11,5 m ở 23 m/s, 15 m ở 30 m/s. Stanley đo sai số ở trục trước, chỉ cách tâm xe 1,4 m. Vì vậy Stanley phản ứng với sai số ngay sát xe: chỉ cần v·τ lớn hơn chiều dài trục cơ sở 2,8 m (23 · 0,2 = 4,6 m, 15 · 0,3 = 4,5 m) là xe hỏng. Ở 15 m/s, trễ 0,2 s thì v·τ = 3,0 m, vừa quá 2,8 m: xe vẫn về đích nhưng `jerk_max_settled` tăng từ 1,09 lên 4,41 m/s³. Với pure pursuit, sai số hướng được sửa trong khoảng thời gian `l_d / (2v)` = 0,25 s (khi `l_d = 0,5 v`), tức phải so v·τ với l_d/2. Ở trễ 0,3 s, v·τ vượt l_d/2 ở mọi tốc độ (4,5 > 3,75 m; 6,9 > 5,75 m; 9 > 7,5 m). Lệnh tới chậm hơn thời gian sửa sai nên mỗi lần sửa bị quá đà, dao động lớn dần. Mức tăng theo tốc độ: CTE rms 0,076 m ở 15 m/s, 0,552 m ở 23 m/s, off_road ở 30 m/s. Đây là suy luận từ công thức, chưa đo riêng biên độ dao động.
- Độ êm: so bằng `jerk_max_settled`, không bằng `jerk_max`, vì khi có trễ, n bước đầu hàng đợi còn rỗng nên xe chạy không lái, rồi lệnh đầu tiên tới như một bước nhảy. Bước nhảy này làm `jerk_max` cả lượt khoảng 36–40 m/s³ với mọi luật lái. `jerk_max_settled` bỏ 1 s đầu nên chỉ còn phần do luật lái gây ra.

## 3. Controller cao tốc (TN B)

Controller: bám bằng Stanley trên làn đã lập kế hoạch cộng feed-forward độ cong. Khi xe chậm chắn trước, đổi sang làn kề an toàn có khoảng trống phía trước lớn nhất, theo quỹ đạo bậc 5 với `T = max(4,5 s, min_duration)`. Trên cả 8 seed, xe chỉ đổi làn một lần: sang làn phải trước xe tải, ở khoảng s = 576–597 m.

Quy trình chạy lại (lý do kỹ thuật): `park` và `sweep-delay` chạy lần đầu theo checkpoint, ngay sau TODO 2 và TODO 6, rồi chạy lại sau TODO 7 vì `solution.py` đã đổi. Sau khi có `eval`, mình làm thêm bonus `mpc_step` và `safety_filter` trong cùng `solution.py`, nên `solution_sha` đổi. Theo hướng dẫn chạy lại, mình chạy `python run_lab.py all --mpc --safety`, nên `tune` và `eval` cũng chạy hai lần. Phần controller không đổi, nên lần chạy lại chọn đúng tham số cũ (`k_lat` = 2,5, `k_soft` = 1,0) và cho cùng số đo. Mọi số trong báo cáo lấy từ lần chạy cuối.

- Tham số chọn trên seed tuning ở trễ 0,1 s: `k_lat` = 2,5, `k_soft` = 1,0. Lý do (theo `tune.csv`): cả 9 cặp đều hoàn thành 4/4. Cặp này có CTE rms trung vị nhỏ nhất, 0,2352 m, so với 0,2354 m của (2,5; 2,0) và 0,2499 m của (0,8; 1,0). `k_lat` lớn kéo xe về làn nhanh hơn. `k_soft` gần như không ảnh hưởng ở tốc độ khoảng 18–23 m/s, vì nó nhỏ so với v trong mẫu số `v + k_soft`.
- Seed eval ở trễ 0 (trung vị 4 seed):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Đạt |
| CTE rms (m) | 0,236 | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | 6,208 | ≤ 8 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1,149 | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | 54,95 | | |

- Ở trễ 0,1 s: 4/4 hoàn thành, CTE rms trung vị 0,235 m. Ở trễ 0,2 s: 0/4, cả 4 lượt off_road, tiến độ 0,44–0,45, CTE rms trung vị 0,345 m. Ở trễ 0,3 s: 0/4 off_road, tiến độ khoảng 0,40, CTE rms trung vị 0,366 m. Vì sao: controller dùng Stanley, nên chịu đúng cơ chế ở mục 2. Ở khoảng 18–23 m/s và trễ 0,2 s, v·τ = 3,6–4,6 m, lớn hơn 2,8 m. `k_lat = 2,5` được chọn ở trễ 0,1 s là gain lớn nhất trong lưới, nên khi trễ tăng nó làm dao động mạnh hơn, không giúp được.

## 4. Giới hạn

1. Chỉ là mô phỏng trong AV-SIM với mô hình xe đạp động học 20 Hz, không có trượt lốp. Ngưỡng hỏng (ví dụ Stanley hỏng ở 23 m/s, trễ 0,2 s) không suy ra cho xe thật.
2. TN A chỉ có một seed đường. Không có xe khác thì đường giống nhau với mọi seed, nên mỗi ô của bảng là một lượt chạy. Không có khoảng tin cậy, và các ô sát biên (pure pursuit 23 m/s, 0,3 s về đích với CTE rms 0,552 m) có thể đổi kết quả khi đổi điều kiện đầu.
3. Trễ được mô hình là hàng đợi FIFO cố định, bội của 0,05 s, và trễ đều cho cả lái lẫn ga. Trễ thật thay đổi theo thời gian và khác nhau giữa lái và phanh. TN B chỉ có 4 seed eval, lưới quét chỉ có 3 × 3 giá trị, và `t_lc = 4,5 s` không được chỉnh.

Thảo luận diffusion planner: kết quả TN A gần như không đổi. Hỏng ở TN A nằm ở vòng bám (controller cộng trễ), không nằm ở planner: quỹ đạo từ diffusion vẫn được Stanley hay pure pursuit bám, nên vẫn chịu giới hạn v·τ so với 2,8 m hay l_d/2. Planner học từ dữ liệu chỉ giúp nếu nó sinh quỹ đạo ít cong hơn hoặc chậm hơn ở chỗ khó. Muốn hết hỏng thì controller phải bù trễ, ví dụ dự đoán trạng thái xe sau τ giây.

## 5. Bonus

- MPC, có và không bù trễ, so với pure pursuit và Stanley ở cùng tốc độ và mức trễ: không bù trễ, MPC hoàn thành ở trễ 0 và 0,1 s (CTE rms 0,013 m ở 23 m/s, trễ 0) nhưng off_road từ trễ 0,2 s ở cả 3 tốc độ, giống Stanley. Có bù trễ (`comp_delay = τ`, lăn sai số qua các lệnh đã gửi nhưng chưa tới xe), MPC hoàn thành ở mọi mức trễ và mọi tốc độ: ở 23 m/s, CTE rms 0,018 / 0,022 / 0,027 m ở trễ 0,1 / 0,2 / 0,3 s. So ở 23 m/s, trễ 0,3 s: pure pursuit 0,552 m, Stanley off_road, MPC bù trễ 0,027 m. Đổi lại, MPC bù trễ kém êm hơn: `jerk_max_settled` 12,0 m/s³ ở 23 m/s, trễ 0,3 s, so với 1,3 m/s³ của pure pursuit ở trễ 0,2 s. Bù trễ dùng chính mô hình xe nên chỉ đúng khi mô hình và độ trễ biết trước đều đúng.
- Safety filter: `completed`, `jerk_max_settled` và CTE rms có và không có filter, ở cùng mức trễ (4 seed eval, trung vị):

| Trễ (s) | Không filter: completed / CTE rms (m) / `jerk_max_settled` (m/s³) | Có filter: completed / CTE rms (m) / `jerk_max_settled` (m/s³) | Số bước filter kẹp lái |
|---|---|---|---|
| 0 | 4/4 / 0,236 / 6,21 | 4/4 / 0,236 / 6,21 | 0 |
| 0,2 | 0/4 / 0,345 / 255,7 | 4/4 / 0,235 / 61,49 | 421–427 |
| 0,3 | 0/4 / 0,366 / 261,82 | 4/4 / 0,348 / 59,66 | 601–611 |

  Ở trễ 0 và 0,1 s filter không can thiệp lần nào. Ở trễ 0,2 s, giới hạn gia tốc ngang 3,0 m/s² cho góc lái tối đa atan(3,0 · 2,8 / 22²) ≈ 0,017 rad ở 22 m/s. Điều này chặn biên độ dao động do trễ, nên xe không ra khỏi đường. Cái giá: lái bị kẹp liên tục (421–427 bước, khoảng 20 s), `jerk_max_settled` 61,49 m/s³ (gấp 10 lần lúc trễ 0), gia tốc ngang lớn nhất 3,25 m/s² và khoảng cách nhỏ nhất giảm từ 1,5 m xuống 1,34 m. Phần phanh theo TTC không kích hoạt lần nào. Filter đặt trước hàng đợi trễ và không biết trễ, nên gia tốc ngang thật vẫn vượt 3,0 m/s² một chút.
- Trình bày: `src/av/figures/cte_vs_delay.png`, vẽ bằng `src/av/figures/plot.py` từ `results/delay_sweep.csv`. Ảnh vẽ CTE rms (m, thang log) theo trễ τ (s), mỗi luật một đường, một ô cho mỗi tốc độ, dấu x là off_road.

![CTE rms theo trễ](../../src/av/figures/cte_vs_delay.png)

## Ghi nhận hỗ trợ

Có dùng trợ lý AI (Claude) để hỗ trợ viết code TODO và soạn báo cáo. Số liệu lấy từ `results.json` và `results/*.csv`.

# Nhánh phụ: Robot

Lấy số đo từ `src/robot/results.json` và `src/robot/results/*.csv`. Mọi kết quả là mô phỏng numpy 2D của lab. Thời gian lập kế hoạch đo bằng đồng hồ máy, nên chạy lại sẽ lệch chút ít.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | A* + làm mượt với l_d 0,6 m thắng ở v_ref 0,6 m/s. Với l_d 1,0 m, pure pursuit cắt góc vào trong, nên các đường bám sát vật cản sẽ va chạm. l_d 0,3 m bám sát nhưng chậm hơn ở góc. | Thắng: A* + làm mượt, l_d 0,3 m (5/5, 13,42 s). Va chạm chỉ ở l_d 1,0 m: A* và A* + làm mượt 2/5, RRT* và RRT* + làm mượt 1/5. | Đúng một phần | Đúng planner và đúng chỗ va chạm. Sai l_d: l_d 0,3 m lại nhanh nhất (13,42 s so với 13,87 s ở 0,6 m), vì l_d nhỏ cắt góc ít, robot đi đúng đường đã lập và không phải giảm tốc khi sửa sai. |
| B | Ranh giới gần l_d ≈ W − 0,3 m, tính bằng dây cung ở góc 90°. | Tới đích 5/5 tới l_d = W − 0,2 m với mọi W ≤ 1,4 m. Ở l_d = W chỉ còn 0/5 tới 4/5. | Gần đúng | Đúng dạng tuyến tính, l_d tăng theo W. Ranh giới thật dễ hơn khoảng 0,1 m, vì robot đi theo cung tròn chứ không theo dây cung, nên cắt góc nông hơn mô hình của mình. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: 117/200 điểm với tới được, sai số FK lớn nhất 3,78e-16 m. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2`, tức 0,1 m ≤ r ≤ 0,7 m: 117.
- Điểm `(0,5; 0,2)`: r² = 0,29, cos q2 = (0,29 − 0,16 − 0,09) / (2 · 0,4 · 0,3) = 0,167, q2 = ±1,403 rad. Có 2 nghiệm: (q1, q2) = (0,962; −1,403) với khuỷu lên và (−0,201; 1,403) với khuỷu xuống. Hai nghiệm đối xứng qua đường nối gốc tới điểm đích nên q2 trái dấu.
- Một vật cản điểm sau khi làm phồng 0,25 m trên lưới 0,05 m là đĩa bán kính 0,25 / 0,05 = 5 ô, gồm các ô có di² + dj² ≤ 25: 81 ô.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref` = 0,6 m/s. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5 / 0, 13,76 s | 5 / 0, 14,02 s | 3 / 2, 14,67 s | 11,2 | 14,88 |
| A* + làm mượt | 5 / 0, 13,42 s | 5 / 0, 13,87 s | 3 / 2, 14,55 s | 14,6 | 3,69 |
| RRT* | 5 / 0, 13,56 s | 5 / 0, 13,98 s | 4 / 1, 15,81 s | 213,2 | 7,16 |
| RRT* + làm mượt | 5 / 0, 13,49 s | 5 / 0, 13,94 s | 4 / 1, 15,76 s | 216,4 | 5,27 |

- Cặp được chọn trên seed tuning: A* + làm mượt, `l_d` = 0,3 m. Trên 5 seed eval: tới đích 5/5, thời gian TB 11,76 s, CTE rms trung vị 0,030 m, khoảng hở nhỏ nhất 0,031 m.
- Thời gian lập kế hoạch: ở cùng phòng tuning, A* mất 11,2 ms (trung vị, `n_expanded` trung vị 1611 ô), RRT* mất 213,2 ms (`n_nodes` trung vị 961), chậm hơn khoảng 19 lần. RRT* chạy đủ 1500 vòng dù đã chạm đích, còn A* dừng ngay khi lấy đích ra khỏi hàng đợi.
- Cơ chế của các lượt va chạm: mọi va chạm đều ở `l_d` = 1,0 m. Với A* + làm mượt, khoảng hở nhỏ nhất giảm theo `l_d`: 0,061 m (0,3 m), 0,034 m (0,6 m), −0,006 m (1,0 m). Pure pursuit nhắm điểm cách `l_d` nên cắt góc vào phía trong. Ở TN B đo được độ cắt góc (`cte_max` trung vị, W = 1,6 m) là 0,307 m khi `l_d` = 1,0 m, gấp 6 lần biên 0,05 m mà planner để thêm ngoài bán kính robot (làm phồng 0,25 m = 0,2 + 0,05). Các lượt va chạm có `cte_max` 0,10–0,38 m. Ở seed 742546728243346028 cả 4 planner đều va chạm, nên lỗi nằm ở controller chứ không ở đường đi.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0,6 m/s. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 2 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 3 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

- Quan hệ gần đúng của ranh giới: `l_d ≲ W − 0,2` m thì luôn tới đích, `l_d ≥ W` thì hỏng một phần hoặc hết. Ví dụ W = 1,0 m: 5/5 ở l_d 0,8 m, 2/5 ở 1,0 m, 0/5 ở 1,2 m. W = 0,6 m: 5/5 ở 0,4 m, 0/5 ở 0,6 m.
- Giải thích hình học: robot còn đi được W/2 − 0,2 m về mỗi phía tâm hành lang trước khi chạm tường (bán kính robot 0,2 m). Ở góc, pure pursuit cắt vào trong một đoạn tăng gần tuyến tính theo `l_d`. Đo ở W = 1,6 m, nơi không lượt nào chạm tường: `cte_max` trung vị 0,087 m (l_d 0,4), 0,151 m (0,6), 0,212 m (0,8), 0,307 m (1,0), 0,396 m (1,2), tức khoảng 0,3·l_d. Va chạm khi 0,3·l_d > W/2 − 0,2. Với W = 0,6 m, giới hạn là 0,1 m: l_d 0,4 m cắt 0,087 m (qua), l_d 0,6 m cắt 0,151 m (hỏng), khớp bảng. Với W = 1,2 m, giới hạn là 0,4 m: l_d 1,2 m cắt 0,396 m, sát giới hạn, và đo được 3/5.
- Khi nào quan hệ này có thể sai, và kiểm thế nào: hệ số 0,3 phụ thuộc góc hành lang (60–110° trong lab) và tốc độ. Góc gắt hơn hoặc `v_ref` lớn hơn (robot bị giới hạn `ω ≤ 2 rad/s`, văng ra ngoài) sẽ đổi độ cắt góc. Cách kiểm: gọi `phase_map` trong script riêng với `v_ref = 0,8` m/s, hoặc với hành lang dựng bằng `corridor_world(..., turn_deg=(110, 150))`, rồi so `cte_max` theo `l_d` với giới hạn W/2 − 0,2.
- `l_d` chọn tăng theo `W` (0,4 m ở W = 0,6 m tới 1,2 m ở W = 1,4 và 1,6 m), luôn bằng l_d lớn nhất còn 5/5. Lý do: `choose` xét tỉ lệ tới đích trước, rồi thời gian, và l_d lớn thì đi nhanh hơn chút (W = 1,0 m: 18,72 s trên eval). Vì vậy cấu hình chọn luôn nằm sát ranh giới: khoảng hở nhỏ nhất trên eval chỉ 0,011–0,051 m với W ≤ 1,4 m.

## 4. Giới hạn

1. Chỉ là mô phỏng numpy 2D: robot tròn, unicycle 20 Hz, không trượt bánh, không động lực học. Biên 0,05 m có thể không đủ cho robot thật.
2. Chỉ một tốc độ `v_ref` 0,6 m/s. Hệ số cắt góc 0,3·l_d và ranh giới l_d ≲ W − 0,2 m có thể đổi ở tốc độ khác.
3. Mỗi ô chỉ có 5 seed tuning và 5 seed eval. Các ô 2/5, 3/5, 4/5 có sai số lớn, và các góc hành lang chỉ trong khoảng 60–110°.

Thảo luận diffusion planner: kết quả TN A về `l_d` và TN B vẫn đúng, vì hỏng nằm ở việc pure pursuit cắt góc so với khoảng trống còn lại, không phụ thuộc planner nào sinh đường. Đường diffusion có thể mượt hơn, nhưng nếu nó đi sát vật cản như A* thì l_d 1,0 m vẫn va chạm. Trước khi gửi cho robot, vẫn phải kiểm đường đó trên lưới làm phồng (không va chạm, độ cong) như với planner viết tay.

## So sánh hai nhánh

Ở AV, CTE gần như không đổi theo trễ rồi tăng vọt. Pure pursuit ở 23 m/s có CTE rms 0,007 m (τ = 0 s), 0,002 m (τ = 0,2 s), 0,552 m (τ = 0,3 s). Stanley ở 23 m/s có 0,080 m ở τ = 0 và 0,1 s rồi off_road ở τ = 0,2 s. Đây là ngưỡng mất ổn định: lệnh tới chậm hơn thời gian sửa sai nên dao động lớn dần. Ở Robot, CTE tăng dần đều theo khoảng nhìn trước: A* + làm mượt ở v_ref 0,6 m/s có CTE rms trung vị 0,028 m (l_d 0,3 m), 0,061 m (0,6 m), 0,124 m (1,0 m). Hỏng xảy ra khi độ cắt góc vượt bề rộng còn trống (W/2 − 0,2 m), tức là giới hạn hình học chứ không phải dao động. Điểm chung: đại lượng gây hỏng đều là một quãng đường so với một kích thước hình học (v·τ so với l_d/2 hoặc 2,8 m ở AV, 0,3·l_d so với W/2 − 0,2 m ở Robot).

## Ghi nhận hỗ trợ

Giống phần nhánh chính.
