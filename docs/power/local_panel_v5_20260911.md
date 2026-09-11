# 本地控制台 v5：與 Windows 共用 Orin 原生控制者

> 正式啟用更新：2026-09-11 17:36:30 已依使用者授權重載。常駐實際版本 `panel-local-v5-20260911`、PID 490024；一般停止鎖／急停鎖皆 false，recorder 與 mirror、原 CSV 不變。以下較早的「尚待重載」描述是安裝當時的歷史狀態；最新證據見 `docs/diagnostics/panel_v5_activation_20260911/activation.json`。本次沒有上電或動作測試。

版本：`panel-local-v5-20260911`。這是操作介面與生命週期修正，未修改實驗參數。

## 實際修正

- `robot.sh` 仍載入工作區來源，但正式互動模式改用 `local_panel.PanelRuntime`。它透過本機 Unix socket 呼叫常駐控制者，不再持有 `console.lock`、建立另一個 ROS observer、Bridge、SSH master 或 guardian。
- 同時開啟 Windows、本地視窗可讀同一份狀態。修改要求由同一個原生 worker 仲裁；不透過廣泛 kill、刪除鎖或關閉其他 SSH 取得控制權。
- **1 連線檢查**直接用 v4 的 Communications：識別並收尾原生舊動作、刷新自有 SSH 連線、封存過期 sbRIO 身分紀錄、沿用正確服務、必要時建立缺少的服務，再驗證本次 Off 與新回讀。未認證控制者、不同目標、真實硬體故障仍回報第一個原因。
- **3 逐腳執行**沿用原本 `Runtime.execute` 的選腳校正、Manual、感測器保持流程；改由常駐控制者執行，重新核對有效校正，不信任視窗傳來的校正布林值。所有電源 CLI 改走既有具 request ID 的 JSON 原生協定；Off 與急停共用序列化通道。
- 新動作啟動與停止共用 launch lock，停止之後不得再啟動下一個 FSM 或恢復感測器／Relay。一般 Q 使用 Stop 關電；明確的 StopMotion 取消 Manual 時只停程序，再由原生停止程序核對新鮮停用回讀。真正動作故障仍嘗試 Off。
- 修正完成通知的競態：以前先公開 completed/failed，稍後才清 active/urgent；立即下一次操作偶爾收到過期 `controller_busy`。現在提交結果與釋放操作資格在同一把鎖內完成。
- 正在處理原生操作而暫緩讀取狀態時，顯示「處理中」，不把缺少欄位推定成 Bridge 已不存在。
- 每個修改只送一次；後續進度用 ReadLogs。回覆遺失或控制者 epoch 改變不重送動作，保留 request ID 供追查。
- 設定編輯仍用原生 `rinbo_legs` 驗證及版本檢查，操作台不套用固定參數預設作為通訊門檻。只查看或進入選單不改值。

## 按鍵

| 按鍵 | 行為 |
|---|---|
| 1 | 自動整理並建立通訊，保持關電 |
| 2、3 | 保留逐腳動作設定與執行（含原生判定所需的選腳校正／供電） |
| 4 | Stop：結束實驗、驗證關電、收尾原生服務；留在選單 |
| 5／Enter | 查看／刷新狀態，顯示原生操作編號與第一個原因 |
| 6～15 | 保留網路、出力、選腳、收藏、復原、現場模式及到位／追蹤限制 |
| 16 | PowerOn：冪等開啟動力，已達成則不重跑開電順序 |
| 17／18／19 | Calibration／Standing／Tripod；原生完成紀錄與條件仍生效 |
| 20 | StopMotion：只停止動作，保留供電；硬體狀態未知會明列 |
| 21 | EmergencyStop：急停，可搶占原生操作 |
| 22 | ResetEmergency：明確復歸急停、確認關電並恢復通訊，不自動開電 |
| 0 | Stop 成功後離開；失敗留在選單顯示原因 |
| b | 只離開監看，不停止共用 Runtime、動作或錄製 |

完整步態：**1 → 16 → 17 → 18 → 19**；停止步態用 **20**，結束實驗用 **4**。
單腳調機仍為 **2 → 3**，3 可自行完成必要連線；現場連續試調可沿用既有 **14**。
真正急停後只需 **22 → 16**，之後再明確選動作。一般停止未確認則用一次 **1** 恢復。

Standing／Tripod 的 running 只表示已啟動，畫面不宣稱已完成到位。Calibration 等到原生終態；等待期間 Q／空白／Esc／Ctrl+C 送 Stop。等待本視窗發起的動作時，正常處理到 SIGHUP/TERM 也要求 Stop；閒置視窗關閉只脫離監看。無法傳達的斷線會保留原生 operation ID，不假裝已停機。

`./robot.sh --demo` 可演練新按鍵，不連設備；`./robot.sh --check` 只核對安裝與設定。

## 相容 API（Windows 不需更改既有主操作）

`tools/rslip_panel_client.py --request-base64 ...` 與 protocol=1 保持不變。CheckConnection 新增 `capabilities` 與 `controller_target`。新增操作皆選用，不要求 Windows 使用：

```json
{"protocol":1,"request_id":"0123456789abcdef0123456789abcdef","action":"Manual","sbrio_ip":"192.168.30.254","orin_ip":"192.168.30.8","ros_domain_id":99,"stream":false,"data":{"plan":{"duration_s":3,"max_pwm":80,"max_speed_deg_s":10,"acceleration_deg_s2":10,"legs":{"L2":{"mode":"relative","move_deg":5}}},"site_hash":"必須是本次原生設定的真實 hash"}}
```

以上是契約範例，不是本次測試授權，也不可用示例 hash 啟動。

- `Manual` data：`plan`、`site_hash`；server 即時回 started，ReadLogs 最終 completed 才表示逐腳流程完成。最後維持 sensors，不是全部關電。
- `TuneLimits` data：`stage`（calibration/standing/tripod）、`updates`（原生欄位字典）、`dry_run`（bool）、`revision`（int）。範圍、版本與動作鎖由現有原生工具判定。
- `SetLegMask` data：`operation`（disable/enable/enable-all）、`names`（腳名陣列）；這是操作者明確修改，不因啟動面板而執行。存在通訊時沿用原生先關電流程。
- 選用 `sbrio_port`：預設 50051。不同埠納入 ownership、重複停止與 closed_session 比對，不會誤沿用其他目標的停止紀錄。
- ReadLogs、Stop、EmergencyStop 等既有結果與 exit/native_exit_code 保持相容。新增字段不代表硬體回讀；`native_session_closed` 仍明列沒有本次新硬體 ACK。

本地的設定操作可以啟動**不接通硬體的控制服務**；通訊初始化仍只由明確 Communications 觸發。停止不需先跑唯讀前置檢查。

## 安裝、生效與現場驗證

`tools/deploy_local_panel_update.py --apply` 只備份並安裝 Python 模組，不重啟服務、不送任何硬體指令。`robot.sh` 下次開啟使用來源新版；常駐控制者必須在現場明確完成 Stop 後重載，才有新操作能力。

安裝與常駐實際版本、測試及 recorder PID/開檔證據在 `docs/diagnostics/local_panel_20260911/`。以 activation-status.json 為準，不以磁碟版本冒充已生效。

本次驗證：控制套件 **385 passed、1 skipped**（該項要求隔離 ROS 環境），另以 `ROS_DOMAIN_ID=232 ROS_LOCALHOST_ONLY=1` 執行該回讀測試 **1 passed**；安裝路徑的本地／panel／停止恢復測試 **116 passed**。`robot.sh --check` 通過，完整新按鍵的 `--demo` 流程通過。初次測試揭露的完成通知競態已修正；兩個新測試的 mock 校正 epoch 缺漏也已補齊後重測。

現場設定 SHA256 維持 `5866b8ee7bb6a7733c0757fb0d7dd35995a1f78e3a5ec4defe6507c130c13129`。基準檢查仍回報任務開始前已存在的來源／執行檔差異，沒有藉此恢復或重設任何參數。

現場最小驗證：

1. 結束目前動作後，由操作者按 Stop，確認 completed；再執行 `systemctl --user restart rinbo-panel.service`。不需要停止 recorder。
2. 開兩個 `./robot.sh`，確認原生版本為 v5；第二個視窗選 b，第一個仍能讀狀態。
3. 按 1：應一次完成整理及本次 Off；不得自行開電。重按 1 不建立第二份 Bridge。
4. 操作者允許上電後才按 16，重按應 already_satisfied；依序驗證原生动作與 20、4。兩個視窗各自顯示同一份操作結果。
5. 以現場條件測一次 21 → 22，確認保持關電；錄製 PID、run_dir 與已開 CSV 不改變。

若關電 ACK 未確認、回讀失效或現場動作异常，停止本次測試並依原生原因處理，不以畫面成功替代硬體證據。
