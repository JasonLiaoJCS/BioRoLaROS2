# Bridge 短暫卡住約 330 毫秒：原因與修正（2026-12-23）

## 現象

`*-rinbo_ros_bridge.log` 出現 `BRIDGE LOOP DELAY`，`interval_ms` 或 `ros_callbacks_ms` 約 310～336。
所有歷史紀錄共 167 次卡頓，其中 146 次在這個範圍，最早可追到 2026 年 9 月。多半在某個 ROS 程式啟動後 1～3 秒發生。

影響：校正後可能被「感測器回讀曾中斷或已失效」中止。馬達指令逾時門檻是 100 毫秒，所以動作中發生也有停機風險。
sbRIO 與網路在卡住時都正常，不要當成斷線處理。

## 原因

ROS 2 Humble 使用的 Fast DDS 2.6.9 預設以共享記憶體在同一台電腦內傳資料。
開啟另一個程式的通道時，`SharedMemGlobal::Port::healthy_check()` 第一次沒過就固定睡
`healthy_check_timeout_ms / 3 = 333` 毫秒，期間握著鎖，Bridge 主執行緒的 `DataWriter::write` 只能等。

常駐程式（面板、錄製）會保留舊通道，而 Bridge 每次建立通訊都是新程式，這個組合最容易遇到。

## 證據

| 測試（都沒有馬達動作） | 使用共享記憶體 | 只用 UDP |
|---|---|---|
| 隔離環境，模擬 Bridge 反覆重啟 | 重現 335、336 毫秒 | 73 次，0 次卡頓 |
| 真的 Bridge，建立通訊 | 6 次，2 次卡頓 | 12 次，0 次卡頓 |

隔離環境中，卡住瞬間的 gdb 堆疊：探索執行緒在 `SharedMemTransport::find_port` 內睡眠，主執行緒在 `DataWriter::write` 等鎖。

## 修正

- `config/dds/udp_only.xml`：只用 UDP 的 Fast DDS 設定。
- `tools/robot_ros_env.bash`（`robot.sh`、`r3.sh`）與 `tools/rslip_panel_server.sh`（面板服務）設定 `FASTRTPS_DEFAULT_PROFILES_FILE`。
  Bridge、校正、站立、Tripod、Manual 都由它們啟動，會沿用同一設定。
- 已自行設定該變數時不覆寫；找不到設定檔時會印出警告。
- 控制參數、步態、停機保護與 100 毫秒逾時都沒有改。

錄製服務沒有改：Bridge 不用共享記憶體後，不會再開啟它的通道。

代價：Bridge CPU 由單一核心的約 56% 升到約 70%（共 6 核心，未上電、錄製中，各量一次）。
錄製缺少的回讀中位數 3.8%（0.5～10.2%），改動前為 5.9%（2.4～8.4%），兩者條件不完全相同。動作時的比較見下方「上電驗證」，那裡有變多。

## 上電驗證（2026-12-23 22:22～22:31）

網路線直連，R1 屏蔽。每輪：建立通訊、上電、校正、五腳 90°/s 轉動約 8 秒（PWM 上限 500）、停止、確認關電。

| | 使用共享記憶體 | 只用 UDP |
|---|---|---|
| 完成 | 8 輪中 6 輪 | 10 輪中 10 輪 |
| Bridge 卡頓 | 有，其中 1 輪因此中止 | 0 次 |
| 錄製缺少的回讀（中位數） | 6.6%（5.2～10.3%） | 11.6%（6.3～12.6%） |
| 最長一段連續缺少 | 10 筆 | 11 筆 |

缺少的回讀在動作時變多，是這個修正的代價。缺口都很短（1 筆約 1 毫秒），控制程式 10 輪都沒有回報逾時或過期。
分析錄製資料時要留意取樣不連續。

尚未驗證：Tripod、落地行走。

## 檢查與還原

檢查是否生效，沒有輸出代表沒有使用共享記憶體：

```bash
grep /dev/shm/fastrtps_ /proc/$(pgrep -f 'lib/rinbo_ros_bridge/rinbo_ros_bridge --ros-args')/maps
```

還原：先停止動作並離開面板，移除上述兩個腳本中的 `FASTRTPS_DEFAULT_PROFILES_FILE` 區塊，再執行
`systemctl --user restart rinbo-panel.service`。
