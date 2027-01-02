R22 六場均在 300 秒內結算。Hard 平均 99.90 分，Very Hard 平均 100.50 分。[Hard](runs/r22-hard.json) · [Very Hard](runs/r22-veryhard.json)

# Kibo-RPC 7 ｜ Regular 組飛行策略

**[R10 Hard](src/R10/krpc_strategy.py) 已提交官方 1.3 三場測試，待出分。** [R9 分析與 R10 回測](docs/r10.md) · [逐場結果](status.json)

| 版本 | 難度 | 網頁分數 | 通過含終點 | Lv3 / Lv2 / Lv1 | 耗時 | 證據 |
|---|---|---:|---:|---:|---:|---|
| R2 | Normal | 129.90 | 8/8 | 8 / 0 / 0 | 245.59 s | [日誌](runs/normal/) |
| R2 | Hard | 87.50 | 9/10 | 7 / 2 / 0 | 294.89 s | [日誌](runs/hard/) |
| R3 | Hard | 86.40 | 9/10 | 7 / 0 / 2 | 276.11 s | [日誌](runs/r3-hard/) |
| R4 | Hard | 91.10 | 9/10 | 8 / 1 / 0 | 289.64 s | [日誌](runs/r4-hard/) |
| R5 | Hard | 59.00 | 6/10 | 5 / 1 / 0 | 294.52 s | [日誌](runs/r5-hard/) |
| R6 | Hard | 90.20 | 9/10 | 6 / 3 / 0 | 277.90 s | [摘要](runs/r6-r6_050727/summary.json) |
| R7 | Hard | 平均 79.13 | 23/30 | 21 / 2 / 0 | 三場 | [摘要](status.json) |
| R8 | Hard | 平均 86.57 | 25/30 | 22 / 3 / 0 | 三場 | [摘要](status.json) |
| R9 | Hard | 平均 92.70 | 27/30 | 26 / 1 / 0 | 三場 | [分析](docs/r10.md) |

分數由隊員從網頁回報。各次地圖或難度不同，不能把 42.40 分差額直接歸因於單一改動。

## 從這裡開始

- **討論策略**　先看 [飛行證據與版本歷程](docs/evidence.md)，再開 [逐航段表](runs/comparison.csv)。點 [建立討論](https://github.com/princess0818/kibo/issues/new/choose) 提出一個可驗證的假設。
- **看路線**　[下載單檔 3D 討論室](https://raw.githubusercontent.com/princess0818/kibo/main/viewer/index.html) 後用 Chrome 或 Edge 開啟。預設是 121.90 分那次，請匯入 runs/normal 或 runs/hard 的 user_program_output.log。直線示意不含物理、碰撞或計分。[操作說明](viewer/README.md)
- **接手程式**　[共同入口](src/user_template.py) → [R2](src/R2/krpc_strategy.py) → [R3](src/R3/krpc_strategy.py) → [測試與打包](docs/engineering.md)。
- **查規則**　[官方文件索引、檔案交接](docs/references.md)。本庫公開，請勿上傳帳戶、登入資訊或未清理的壓縮包。
- **給 AI**　先讀 [AGENTS.md](AGENTS.md)，再看 [結構化狀態](status.json)。可直接貼以下文字。

> 請讀取 https://github.com/princess0818/kibo 的 README、AGENTS.md、status.json 和 docs。用繁體中文說明目前版本、已證實問題、仍待驗證假設。每個數字附檔案依據。先檢查最新 runs 和 Git 紀錄，再提出一個最小變更與可反駁的測試。不要把離線預測當成官方分數。

在儲存庫根目錄用 Python 3.11–3.14 執行 `python check.py` 即可離線檢查，無需 ROS。
