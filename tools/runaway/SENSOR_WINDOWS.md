# 感測有效性與雙端錄製

這一版的 sbRIO FPGA Driver、Orin Bridge 和五個原生動作控制器需一起安裝或還原。FPGA 位元檔未變動。用原始 NI 工程套用同目錄的 `sbrio.patch`。已套用舊版 patch 的工作區不可直接再套一次。離線狀態機測試可用以下命令執行，DRIVER 指向套用後的 rinbo_fpga_driver。

```bash
g++ -std=c++17 -I"$DRIVER/src" tools/runaway/test_sensor_window.cpp -o /tmp/test_sensor_window
/tmp/test_sensor_window
```

- sbRIO 先處理供電要求，核對 FPGA 的 Digital、Signal 和 Power 控制暫存器及 NI 讀取狀態。感測開啟且連續三筆合格才標記有效。這三筆是軟體讀取條件，無法證明實體電壓已穩定，也不能檢出所有斷線、雜訊或供電異常。
- `driver.csv` 的 `valid_motor=0` 表示主腳計數與 Hall 僅供診斷。原始欄位保留。相鄰兩筆都有效、開啟感測、同一工作階段且沒有缺號時才計算編碼器差值。舊資料的有效位只代表 NI 讀取成功，仍要核對供電要求。
- `/motor/state` 及 `motor_samples.csv` 的 `source_clock` 使用 `acq:<driver>:<acquisition_ns>:<window>`。最後一欄 0 表示無效，其餘值代表本段第一筆有效採集時間。取樣時間來自 sbRIO 的單調時鐘。舊三欄格式只用於離線比對。讀取失敗時可能沒有 ROS 樣本。原始資料保留在 sbRIO 端。
- 通訊可在關感測時建立。感測失效會撤銷舊命令，跨段命令不能直接重新啟用。恢復感測後必須重新確認馬達停止。原生動作逐筆比對 Driver、期間、時間順序。Calibration 和 Standing 紀錄必須符合目前感測期間。請勿手動搬回舊校正檔。
- 原生控制器外的訂閱者也必須先驗證來源、時效及有效位。動力關閉時 ABAD 讀值可能是先前的值。此機制不會偵測供電持續有效期間的反向回授。

## 動作命令失聯鎖定

本次須成對更新 Orin Bridge 與 sbRIO C++ Driver。命令的 frameid 在原本四欄後附上最近收到的 sbRIO 採集時間，五欄為 driver XOR window、Bridge 啟動號、鎖定代數、原始命令序號、採集時間 ns。新舊端不能混搭。只比較 sbRIO 本機單調時間，無需與 Orin 校時。這個時間代表回傳鏈路新鮮度，無法證明控制器用哪一筆回授算出命令。

- 當主馬達、重設或 ABAD 等輸出啟用後，最近一筆有效命令的接收時間、回傳的採集時間都必須未滿 100 ms。與 Bridge 現場命令期限相同。重複、缺欄、順序不符或舊工作階段的主動命令不會延長期限。正常全停後不再等動作命令。
- Driver 在每輪開始和 NI 讀取後檢查期限。逾時要求六路 enable、PWM、reset 清零，ABAD 控制模式歸零，要求斷開動力繼電器，允許剩餘電源關閉。鎖定後持續要求停用，回讀不可再供動作及校正使用。以原本的 Stop 完成關電與服務收尾。單純 SSH 斷線不等於控制失聯。
- 收到回報後，面板顯示 sbRIO 鎖定。確認實體停止，按 x 停止並關電，等顯示成功結束通訊。回主選單按 1 重建通訊，按正常程序重新校正和站立。若顯示未確認關電、仍鎖定或舊 Driver 由外部啟動，先處理現場停機與原控制者，勿直接繼續。網路恢復、急停復歸和電源開關都不能解除同一 Driver 的鎖定。
- driver.csv 保留既有幀長。updated=3 和 command_lock=deadline_expired 表示期限已到，updated=4 和 stale_command 表示收到時已過期或時間異常。motor/state 的 wd3、wd4 標記取代 acq 前綴且期間為零。請核對 write_status、NI 狀態與暫存器時間。無回報時，面板不能遠端證明已停。
- 100 ms 是觸發門檻。實際反應還取決於下一輪 Driver 排程、裝置讀寫與電機。若 Driver 凍結、作業系統停擺或寫入失敗，這段軟體不能保證實體斷電。尚無 LabVIEW FPGA 原始專案及獨立輸出量測。持續收到有效命令時，反向回讀仍只警告。
- 離線執行 python3 tools/runaway/test_driver_watchdog.py "$DRIVER/src"。測試抽取 Driver 的回呼、主迴圈與寫入流程，使用模擬時鐘和暫存器。Bridge 的 test_driver_timeout 目標需明確建置，在 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=232 下執行，沒有 Core 連線。
