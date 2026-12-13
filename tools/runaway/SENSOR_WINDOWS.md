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
