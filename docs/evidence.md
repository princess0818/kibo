# 實測與決策紀錄

[R6–R9 實測摘要](../status.json) · [R10 選點與限制](r10.md)

## R2 到底卡在哪裡？

Normal 的順序為 6 → 1 → 7 → 3 → 5 → 8 → 9 → 12。CP05 初估 Lv1，微調 3.01 秒後官方判 Lv3。CP09 航段 41.60 秒。全程剩 54.41 秒。[原始判定](../runs/normal/result.json) · [程式日誌](../runs/normal/user_program_output.log)

Hard 的初始順序為 2 → 3 → 5 → 11 → 10 → 8 → 4 → 6 → 9 → 12。預估移動總時間 207.2 秒，過 CP03 後餘裕已降至 −0.7 秒。CP06 後剩 40.69 秒，經 CP09 到終點預估需 61.7 秒，程式改直飛 CP12，實耗 34.12 秒。CP09 是 not attempted。終點判 Lv3，剩約 5.11 秒。九段移動合計 282.10 秒，其他流程合計 12.79 秒，僅縮短等待難以補足預估差距。[原始判定](../runs/hard/result.json) · [搜尋 Only time for goal approach](../runs/hard/user_program_output.log)

## 兩個 Lv2 的證據

| 點 | 判定前導航至中心 | 真值至指令目標 | 一秒後至指令目標 | 導航與真值之差 | 平移旋轉重疊 |
|---|---:|---:|---:|---:|---:|
| CP11 | 13.53 cm | 11.50 cm | 12.20 cm | 0.32 cm | 10.95 s |
| CP10 | 10.02 cm | 8.65 cm | 8.09 cm | 0.24 cm | 17.69 s |

兩點在移動中曾距目標不到 1 cm，當時的姿態與停穩條件未必達標。R2 預估 Lv2，餘裕不足 11 秒而未主動修正。重疊時間與誤差的關聯只有單次觀察，無法確認因果。延長等待對兩點效果不同。[速度分解](../runs/hard/flight.csv)

[兩次比較](../runs/comparison.csv) 採線速度 > 0.02 m/s、角速度 > 0.05 rad/s。Normal CP05 含微調。Hard 的 accel、cruise、decel 按速度變化率 ±0.005 m/s² 分類，overlap 已含在平移內，不要重複相加。low_both 表示都低於門檻，不代表完全靜止。bag 與應用程式計時略有差異。Normal 未重算的真值欄留空。

## 演進與教訓

| 版本 | 紀錄 | 後續用途 |
|---|---|---|
| [CP12 修正](../runs/cp12/) | 294.27 s | 早期終點問題 |
| [Goal log](../runs/goal-log/) | 121.90 分 | 3D 預設路線 |
| [原模板 169](../runs/template169/) | 126.30 分，255.69 s | 模板限制參考 |
| Parallel one-leg / handoff V2 | 117.90 / 114.50 分 | V2 CP01 Lv1，停穩不足有風險 |
| Precision V3 | Hard 89.10 分 | 勿與 Regular R3 混用 |
| [Stability V4](../runs/v4/) | 8/10，CP09 中止後重試，CP12 未通過 | 未證實撞擊 |
| Goal budget V5 | 未取得官方驗證 | 過早保終點可能漏點 |
| Regular R2 → R3 | 見首頁 | 先測 Hard，再回測 Normal |

無連結的舊版數字來自團隊歷史回報。不同隨機地圖不可視為受控對照。

## R16

[策略與離線限制](r16.md) · [官方測試進度](../runs/r16-hard.json)

## R16 與 R17

R16 依官方槽位記錄。槽 3 得 81.90 缺 CP5、11，槽 2 重測得 95.30 缺 CP11。兩場 Illegal=false、finished=true、goal.success=false。槽 1 重測截圖時間歸零，3/10，最後 CP4，無正式分數。

R17 在 KEEP_POSE 時請求 STAND_BY，確認狀態和輸出靜默才接管。按預期位移和角度判斷停滯，記錄同步距離。執行 python check.py 和 python check_r17.py。離線通過不代表官方控制器會接受切換。槽 2、3 已提交，待驗證切換、偏移、同步距離和完賽率。保留 R16b 供回退。
