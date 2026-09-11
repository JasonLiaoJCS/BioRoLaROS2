# 2026-09-11：Standing 切換、Tripod 心跳與監看重播修正

> 正式啟用更新：2026-09-11 17:36:30 已依使用者授權重載。常駐實際版本 `panel-local-v5-20260911`、PID 490024；一般停止鎖／急停鎖皆 false，recorder 與 mirror、原 CSV 不變。以下較早的「尚待重載」描述是安裝當時的歷史狀態；最新證據見 `docs/diagnostics/panel_v5_activation_20260911/activation.json`。本次沒有上電或動作測試。

這次沒有新增／收緊動作、供電或通訊門檻。修正的是正常退出被誤判為故障、舊日誌未標示重播，以及 Bridge 的不必要執行器建構開銷。不要透過放寬電流、PWM 或失聯時間解決生命週期問題。

## 對照現場證據

| Windows 顯示 | 原生證據 | 判定 |
|---|---|---|
| 17:02:20–21 多筆 off ACK timeout | 原生事件 sequence 1/78/83/88，舊 controller epoch `efbb50a35d384f8ebf1d7305a351253e`；當時控制者為 `b8ea7d987db441c1a2be210b7fcb449f` | 歷史重播。舊 timeout 本身仍是真的，不能把它當成 17:02 新發生或當成已關電。舊事件無 wall timestamp，不能由 Windows 顯示時間補造。 |
| 17:04:33 Tripod `c9512ff2e4ae4a62915c98ab75e5b7bd` | `motor arbiter heartbeat became stale after arming`；Bridge 在 ROS 1789117472.684483331 也記錄 active motor command 超過 100ms | 確定是通訊／執行時序監測觸發，並非位置誤差或 PWM 上限。尚無足夠資料分辨 Bridge、FSM、DDS 或系統排程延遲各自的貢獻。 |
| 17:05:06 Standing `78b4bf9aa07e4f2185801ab0f43ba95a` 與下一個 Tripod `64dfdd3a7a95459f82985922c9a3c276` | 正常切換送 SIGINT 後，仍在執行的 callback 查 `/power/state` graph，ROS context 已被預設 signal handler 關閉；下一動作收到 `native_motion_stop_failed` | 原始碼可證實的退出順序競態；不是硬體量測超標。 |

上述動作紀錄的 `controller_version` 都是 **panel-latch-v3-20260911**。磁碟上先前已安裝的 v4/v5 流程，不等於那個常駐程序已載入。唯讀查核目前 PID 274294，啟動時間 16:30:14，仍為 v3；本次不替操作者重載、啟停硬體或結束錄製。

## 實際修正

1. `rinbo_standing.cpp`：SIGINT/SIGTERM 只提出停止要求。單執行緒停止派發並排空當次 callback 後，取消 watchdog/handshake timer，在 ROS context 有效時送出既有交接所需的全腿 disabled 封包，再釋放節點與 shutdown。已完成 Standing 的正常交接保留原生完成紀錄，下一個 Tripod 不會因「context invalid」遭誤擋。未完成、真正故障或停止發布失敗仍不能偽造完成，第一原因不被後續錯誤蓋掉。Calibration 已有相同退出模式，本次不修改其演算法。
2. `rinbo_ros_bridge.cpp`：1kHz 迴圈改用持續存在的 SingleThreadedExecutor，移除每次 free `rclcpp::spin_some(node)` 重建執行器的開銷。執行緒、回呼順序、心跳與 watchdog 判斷維持原來位置；沒有另開「程式卡住也照發心跳」的執行緒。補記 loop interval、ROS callbacks、Core dispatch 的延遲（50ms 僅是日誌顯示門檻，不控制停止）。這是可證實的效能浪費修正，不能單靠離線 benchmark 宣稱已證明現場心跳逾時根因。
3. `motor_arbiter_handshake.hpp`：逾時的第一原因補上實際 age、既有 limit、可信心跳筆數、最大間隔、最近／最大 graph 驗證耗時。時間仍取 callback 入口，不把 graph 查詢耗時算成新鮮回讀。
4. `panel_server.py`：ReadLogs 串流初始快照明確標成歷史。原始歷史文字帶 `[歷史紀錄 time_ns=…]`，歷史 `RSLIP_ACTION_STATUS` 保持格式並加 `historical=true,event_time_ns`。連線後的新事件原樣傳送；不刪歷史、ACK、request/operation ID，也不因監看重連啟動或重送動作。

## 重要參數核對

現場 `/home/jetson/redrhex_site/rinbo_fsm_disabled_leg.yaml` SHA256 仍為：
`5866b8ee7bb6a7733c0757fb0d7dd35995a1f78e3a5ec4defe6507c130c13129`。

原生有效參數逐項比對基準 **0 項差異**。Calibration/Standing `.35/.002/.02`、PWM500；Standing 容差1000、settle0、保持上限300；Tripod `.38/.003/.005`、PWM3300、8秒起步、8→1、摩擦0、5ms濾波、額外slew關閉、有限位置誤差只警告；L3屏蔽保持。電壓18–42V、腿電流5A/25筆、有效回讀／仲裁逾時等完整值均未改。

`parameter_baseline.py check` 仍會因基準建立後既有程式／執行檔修復列出 hash 差異，exit2 不代表參數變動。本次沒有為取得綠燈而改基準、回滾程式或改雜湊。完整結果見 `docs/diagnostics/standing_handoff_20260911/`。

## Windows 最小配合

不增加動作前檢查、不修改參數、不自動重送。主要 action 與 request 格式不變；沿用原生 flow v4/v5 的復歸和完成語意。

- `historical=true` 的 action status 顯示為「歷史結果」，仍可依 request ID 找回斷線期間的操作最終結果；不得讓不相關舊 request 的失敗覆蓋目前操作。
- `[歷史紀錄 …]` 僅供顯示，不從其中的 raw power JSON 判定本次完成／失敗。
- 新操作仍以相符 request/operation ID 的原生 action result 為準；保留底層錯誤以供查閱。

## 現場驗證範圍

離線測試不會證明實體機器人已可正常運轉。操作者明確結束動作並安排維護切換後，才能重載常駐 panel；這不是日常每次按鈕的前置步驟。維護後唯讀確認 controller_version 為 panel-local-v5-20260911，Standing --version 含 standing-handoff-v3。

由操作者自行執行一次 Calibration→Standing→Tripod→StopMotion：Standing 切換應出現 `STANDING HANDOFF READY`，不再出現 context invalid；確認 Tripod 實際開始及正常停止。若再次心跳逾時，立即保留當次首個停止原因、兩端新增延遲欄位及 requested/forwarded 記錄，再判別是哪段延遲；不要在失聯原因未明時連續重跑或提高保護門檻。錄製器與 mirror 在本次檔案部署、通訊收尾及監看重連中維持獨立。

## 離線效能量測的界線

localhost-only domain232、無控制 topic、無 Core 的 C++ 測試，每次 10,000 次空 executor 派發、各三次。中位數 CPU：每次重建 218.018ms，保留 executor 104.323ms；wall time 733.222ms→615.841ms。這只量到 executor 管理開銷，不能換算成整台機器人效能提升，也不能當成已重現現場 250ms 心跳中斷。原始數據與測試程式在診斷目錄。

## 本次驗證與正式檔案安裝結果（17:32）

- Python 原生控制台：386 passed；另外在 domain232/localhost-only 跑原先需 ROS 環境的 feedback 測試，1 passed。安裝目錄版本再驗證 117 passed。
- FSM：12 個測試組全部通過，包含 204 個 gtest case 與 1 個退役入口測試。Standing 14 case（含新加入的正常 SIGINT/SIGTERM 交接、未完成停止、第一故障保留）、Calibration、Tripod、仲裁/記錄器相容、來源／無效回讀、各腿屏蔽與控制參數回歸均通過。
- Bridge：3 組、27 個 case 全通過；供電 ownership/epoch、冪等操作、Off 搶占與 PWM 限幅原有測試保持通過。
- 正式 `build` 中 Cali/Standing/Tripod/Manual/Bridge 共 5 個執行檔已原子替換並備份，對應 `install` 的 symlink 已逐一核對。真正 `ros2 run rinbo_fsm rinbo_standing --version` 回覆含 `standing-handoff-v3`。完整路徑和 SHA256 在 `deployment.json`；備份在 `/home/jetson/.local/state/rinbo-deploy-backups/20260911-173238-standing-handoff/`。
- 上一輪本地控制台與本次監看修正的 Python 檔案已一併安裝，磁碟版本 `panel-local-v5-20260911`。**常駐仍是 panel-latch-v3-20260911，PID 274294、epoch 未變，沒有宣稱已載入 v5。** C++ 修正供下一次原生啟動使用；控制台流程與重播標記需在現場維護時重載常駐程序才生效。
- 安裝前／後重要有效參數差異皆為 0，現場 YAML hash 與 r15 原始副本完全相同。Calibration 原始碼與 Tripod 軌跡原始碼本次未修改；兩者重新編譯只納入共用心跳診斷欄位。
- Recorder PID 53632、mirror PID 53631 的執行路徑與 start_ticks 均未變；不停止錄製、不換 CSV、不接管 sbRIO、不啟動實機供電或動作。

單次維護切換由操作者在完成 Stop、確認可切換的現場時機執行 `systemctl --user restart rinbo-panel.service`。之後唯讀 CheckConnection 回報的版本才可視為常駐載入證據；不要僅由檔案版本推定。維護切換後的實機動作／心跳確認仍由現場操作者執行，本次未自動測動作。
