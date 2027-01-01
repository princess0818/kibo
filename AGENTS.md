# AI 與團隊交接

1. 以繁體中文溝通。先讀 README.md、status.json、docs/evidence.md、docs/engineering.md 及最新 runs。若工具看不到 GitHub，請組員提供下載的原始碼 ZIP。
2. 目標為官方 Web Regular。優先合法完成任務、全點通過、Lv3 和時間倍率。歷史 250 分傳聞缺少同條件證據，勿作保證。
3. 保留 src/R2 基準和歷史紀錄。R3 Hard 已測。R10 是候選版本，請先讀 docs/r10.md，並執行 python check_r10.py。共同入口是 R2 的重寫版，並未限定在官方模板 169–176 行。若團隊要求這個限制，另開分支並先比對官方原檔。
4. 逐一核對 result.json 的 Illegal、mission、checkpoint_detail、CP12 和程式日誌。區分網頁回報、實測、回算、假設。不可把 finished 當作全點成功。分析真值僅用於離線診斷。
5. 改完執行 python check.py，交代樣本限制與回退方式。官方測試由隊員操作，勿自行消耗次數。新結果放 runs/新識別碼，更新 status.json、README 和證據頁。不得公開帳號、私密手冊或未審查日誌。
