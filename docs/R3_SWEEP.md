# R3 單軸診斷 03v

Orin 的 ~/rinbo_ros_ws 內執行 ./r3.sh 只預覽。先結束其他控制與錄製。機身須架空固定，所有腳及線束淨空，實體防護就位，人員在防護外，專人掌控獨立急停。沿用現場電流、電壓只記錄的設定。

1. Windows ESCON Studio 2.2 的「数据记录」沿用原四通道「模拟输入端1、额定转速、实际电机电流、外部供电」。全程概觀選「单独触发模式」，觸發「使能」，「禁用 → 使能」，延遲 0%，取樣約 100 ms，確認總時間約 25 秒。先開始等待觸發。不要在 Studio 手動使能或寫入控制參數。若要看瞬間修正，可選方向切換單次觸發，取樣約 1.87 ms，保留部分觸發前資料。方向可能在零 PWM 時切換。無觸發不能排除異常。
2. Orin 執行 ./r3.sh run，確認現場後輸入 R3。自動通訊、核對關電、雙端錄製、切換感測和共用馬達繼電器、試動、關電、結束通訊。只有 R3 主腳使能，其餘腳不支撐。Q、空白、Esc、Ctrl+C 要求停止。若異常、斷線或關電未確認，直接使用獨立急停。
3. 等待 Orin 顯示關電確認。ESCON 錄滿後用 Export Recorded Data 匯出 ZIP。Windows PowerShell 執行 scp "D:\Downloads\R3_run.zip" jetson@192.168.30.8:~/，若 SSH 位址不同請替換。回到 Orin 執行 ./r3.sh escon ~/R3_run.zip 看摘要，保留原檔。
4. Orin 顯示下載原始資料、報告的兩行 scp，複製到 Windows PowerShell。重查用 ./r3.sh analyze 或 ./r3.sh analyze YYYYMMDD_HHMMSS 指定場次。下載未完成時可稍後重查。若失聯，從 robot.sh 的 i → sd 查底層錄製。

## 判讀

資料在 ~/rinbo_logs/，報告在 ~/rinbo_logs/exports/R3_場次/。report.txt 是摘要，events.csv 列出事件，trace.csv.gz 是有效使能資料。ctrl_tau 是動作秒數。只使用 R3_SWEEP 的 R3 欄。原始位置格數順時針減少。ctrl_actual_vel_r3 是濾波速度。ctrl_raw_pwm_r3 與 ctrl_limited_pwm_r3 沿用原始角度正負。另算的 requested、forwarded、pwm_forward 順時針為正。用 bridge、command、request 核對傳送，source_ns 對控制樣本。重傳方向矛盾不配對。

控制週期 10 ms，16 秒單向走 90°、再到位 1 秒，三次降速再加速。從右後外側看順時針，不自動返回。採用接線測試控制器，PWM 上限 80。回退達 0.5°、誤差超過 2°、進度超過 92°、約 10 ms 區間平均回讀速度超過 30°/s、控制或回授間隔超過 30 ms 等會要求停止。診斷閾值無法保證實體停止距離。沒看到事件不能排除 Tripod 高速或多軸條件的問題。ESCON 額定轉速欄是命令，四欄無獨立軸速與 DI2 波形，也未與 Orin 共用時鐘。

[原廠 ESCON Studio 匯出與取樣說明](https://support.maxongroup.com/hc/en-us/articles/360019312293-ESCON-Studio-Data-Recorder-Exporting-data-files)
