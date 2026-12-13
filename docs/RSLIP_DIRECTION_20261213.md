# 六腳換向診斷

## 面板怎麼看

- 在 `./robot.sh` 選擇原本的測試。詢問收資料時按 **d**，才會保留 Orin 與 sbRIO 兩端。按 **y** 只有 Orin，略過就不錄製。雙端沿用原先的自動收尾和 SD 卡回收方式。
- Tripod 即時頁和 `fpga` 的六腳頁顯示「要求／暫存器／編碼器」。例如 `L1 +/+/−` 代表 Driver 要求正向、方向暫存器也讀到正向，這次位置卻比上次低。正負以主腳原始格數增減為準。右腳向前時格數會減少。
- `0` 表示該次取樣未變，`?` 表示無法比較。換向當筆、位置重設或取樣不連續時不硬算方向。沒有有效出力時顯示「不比較」。面板約每 0.2 秒取一次摘要，短暫讀回不同或失敗會留下本次 Driver 累計提示。煞車和慣性都可能使回讀和出力短暫相反。
- Tripod 操作維持 `b` 返回、`s` 正常停步、`e` 急停、`x` 停止並關電。反向警告沿用原本條件。此次沒有新增停機條件，也沒有改動失聯鎖定或步態參數。
- 關檔並取回底層檔案後，輸入 `recent` 選場次，複製畫面上的下載指令。若 Orin 中斷，在資料頁用 `sd` 查詢 sbRIO 留存的場次。單獨取回 SD 紀錄時可能沒有同場的 Orin 傳送檔。

## 怎麼查一段異常

先看 `sbrio/report.txt` 的關檔、損壞與缺號。再看 `sbrio/direction_events.csv`。事件包含正常換向，不等於故障次數。

| 欄位或事件 | 用途 |
| --- | --- |
| row、first_row、last_row | 對應同目錄 driver.csv 的資料列，第一筆資料為 1，不含標題。包含事件前 50 ms、後 350 ms，邊界取可覆蓋時間窗的樣本。原始全場保留，重疊區段不複製 |
| full_before、full_after | 0 代表該側不完整。遇到缺號、工作階段切換、時間倒退或相鄰間隔超過 10 ms 就切段 |
| switch | 連續啟用時方向位元變更 |
| register_direction、register_input | 方向或輸入數字與 Driver 命令不同 |
| write_error、read_error | Driver 寫入或高速讀回失敗 |
| opposite_delta | 出力方向不變時，編碼器往相反方向變化。僅供定位，和 Tripod 的持續反向警告條件不同 |
| command_lock | 失聯鎖定，詳細原因見 driver.csv 的 command_lock |

1. 在 `transport.csv` 用 `bridge,command,request` 找命令。is_send=0 表示放入傳送佇列，is_send=1 表示 TCP 傳送嘗試。enable_mask 和 dir_mask 從最低位起為 L1、L2、L3、R1、R2、R3。enqueue_ns、send_start_ns、send_done_ns 都是 Orin 單調時鐘，source_ns 是原始訊息時間。ok=1 表示本機送出完成。dropped 是 Bridge 暫存區累積遺失數。ROS 監看亦可能丟包，找不到對應列不能證明沒送出。
2. `sbrio/direction_sends.csv` 只為事件涉及的命令配對。多次成功傳送或沒有成功紀錄時，時間留空。對端收件證據以 Driver 的紀錄為準，兩台主機的單調時鐘不能直接相減。
3. 在 `sbrio/driver.csv` 看 updated=1 的 rx_ns，再依腳位看 dir_write_ns、pwm_write_ns、fast_read_ns（如 fast_dir_r3）。前兩項是寫入呼叫返回時間，後者是讀完兩個暫存器的時間。讀回每個啟用腳每個有效 Driver 迴圈一次。時間為 0 表示這一輪沒有該操作。檢查 write_status 和 fast_status，負數代表錯誤。舊版 RSL1 留空新增欄位，RSL2 每筆 688 bytes，兩者都有完整性檢查。
4. 編碼器在這一輪寫入之前取樣。方向暫存器只能反映 FPGA 介面可讀的值，無法證明外部腳位波形、驅動器實際輸出或機械位置。控制程式、LabVIEW 位元檔與保護設定維持原有行為。實際讀取成本和能否捕捉極短的變化仍需現場量測。

## 錄製完整性與時間判讀

同一段沒有新資料時，先分開看三種時間。用 `motor_samples.csv` 的 `receipt_monotonic_ns` 看 Orin 錄製程式多久才收到下一筆，用 `transport.csv` 的 `send_start_ns` 看 Bridge 何時嘗試送出，再按命令編號和 sbRIO 的接收紀錄比對。若只有錄製時間出現空隙，不能據此認定控制中斷或腳反轉。

- Bridge 允許多個執行緒同時留下傳送紀錄。每批最多 1,024 筆。暫存區共 8,192 筆，滿時會累計到 `dropped`。這個計數看不到 ROS 監看途中漏掉的訊息。
- Orin 將七份 CSV 交給背景執行緒寫入，保留原有 250 毫秒的同步週期。查詢狀態不必等寫檔，`rows` 顯示已寫出的列數，`pending_csv_items` 包含等待寫入或正在寫入的項目，一項可以含多列傳送紀錄。匯出會先等當時已排入的資料寫完。
- 正常停止會等寫入完成再關檔。若見 `csv_queue_full`，代表待寫資料達到 16 MiB 或 16,384 項的限制。若見 `csv_write_failed`，代表寫入或刷新檔案失敗。兩者都應視為錄製不完整。突然斷電或程序遭終止也可能失去尾段，請保留原始資料夾，檢查 `checkpoint` 和訊息序號。只有檔案關閉成功且最後同步成功才會正式標記 `closed`，這仍無法保證所有上游資料都已送達。
