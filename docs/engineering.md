# 開發、驗證與回退

## 程式地圖

共同入口建立 ROS 客戶端，保留 start、stop、ready，交給 Mission.run。parse_payload 解析檢查點。TspRoutePlanner.plan_optimal_route 用子集合動態規劃選順序，終點最後。plan 再聯合選各點位置和姿態。每段後重算，observe 用成功航段修正耗時。move_once 以 MOVE_TO_ABSOLUTE_TARGET 同送位置和四元數 xyzw，重疊程度由控制器決定。settle 檢查連續新導航樣本，evaluate 估計最低等級，visit 決定修正或送判。report 回報完成。

## R3 改動與代價

- 估時速度 0.18 → 0.135 m/s，加速度 0.06 → 0.0125 m/s²，固定成本 2.5 → 1.7 秒。短距大轉角最高增加 4 秒預估成本。這些數字只影響規劃。
- 10 點以上縮小候選偏移到最多 1.4 cm、半徑 18%。加入小幅 roll 候選，仍需檢查 Lv3 餘裕。可能增加航程。
- 按估計修正時間決定微調。回程移動預留 80% → 93%。fallback 可改訪其他來得及的點，仍可能提早跳點。
- 保留最近三幀取最接近導航時間的有效影像。無同步影像時沿用導航。尚未驗證同步率或實際飛行改善。

## 重現

在根目錄執行，測試腳本需要啟用 Python assertions。以下打包需隊內原始 R2，輸出檔不得已存在。

~~~sh
python check.py
git diff --no-index src/R2/krpc_strategy.py src/R3/krpc_strategy.py
python tools/build.py /path/to/Kibo7-Regular-169R2.tar.gz candidate.tar.gz
~~~

diff 有差異時回傳 1。打包器核對基底 SHA256，僅替換策略，保留檔案模式。gzip 標頭時間可能改變整包雜湊。官方 Web 上傳完整 tar.gz。回退使用原始 R2。離線測試會列出各難度先 R2 後 R3 的估時誤差、18 組合成規劃及模擬流程。以預設起點與前次指令目標近似航段起點，略過微調計分。平均絕對誤差 Normal 2.53 → 1.82 秒，Hard 3.84 → 2.06 秒。相同兩份資料也用來調參，未驗證新地圖或飛行物理。

### 重算 Hard 表格

僅適用此次九段、無重試的 Hard 紀錄。將解壓的 simulation.bag 放入 private/hard。工具依最後九組指令與判定配對，其他場次須先核對事件。真值只供賽後分析。

~~~sh
python -m pip install rosbags==0.11.11
python tools/hard_read.py private/hard
python tools/hard_stats.py private/hard
~~~

### 下次討論的決策

1. 先記錄 R3 Hard 的地圖、雜湊、分數、通過率、終點、每段 ETA、微調、影像與 fallback。
2. 多次測 Hard 和 Normal，依難度分開比較平均分、全點率、終點成功率和耗時。保留失敗案例，避免只選最佳分。
3. 若跳點變多，單獨回測回程預留。若 Lv2 仍集中在轉角大的航段，比較位置偏移、角度與停穩。每次只改一項。
