# Orin R-Slip：arming 後心跳容忍時間

本次依 2026-09-11 使用者明確指示，將可信 motor arbiter 心跳在完成 arming（輸出前握手）後的停機門檻，由預設 0.250 秒改為 1.000 秒。**這是放寬容忍時間，尚未證實或修復延遲根因。** 未修改 Windows 啟動器、Bridge 程式或其他 watchdog，也未更新永久參數基準副本。

## 來源、執行檔與配置

- 工作區：`/home/jetson/rinbo_ros_ws`。已讀取根目錄 `AGENTS.md`、重要參數文件及固定 manifest；`src/`、`tools/` 下無額外 AGENTS.md。
- 正式操作台由 `rinbo_control/panel_native.py` 呼叫 `Runtime._start()`，後者透過 ROS package index 選取 `install/rinbo_fsm/lib/rinbo_fsm/` 的原生執行檔。
- `rinbo_cali`、`rinbo_standing`、`rinbo_tripod`、`rinbo_manual`、`rinbo_legs` 的 install 路徑為 symlink，指向本工作區 `build/rinbo_fsm/`。CMake 的來源目錄是 `src/rinbo_fsm/`。
- 唯一現場配置：`/home/jetson/redrhex_site/rinbo_fsm_disabled_leg.yaml`。動作入口用 `RobotConfig::load()` → `node_options()` 注入有效值；不接受 Windows 或命令列 `-p` 繞過現場設定。
- 開始工作時沒有上述動作程序；Bridge PID 61956 使用 `install/rinbo_ros_bridge/lib/rinbo_ros_bridge/rinbo_ros_bridge`，載入安裝版 `redrhex_safe.yaml`，`core_ip:=192.168.30.254`。本次不重啟它。硬體 domain 99；測試只用 localhost/domain 231。
- 修改前的有效配置、site YAML、所改來源快照及基準差異保存在 `docs/diagnostics/arbiter_heartbeat_20260911/`。原先設定符合基準，但 Cali/Standing/Tripod/Manual、handshake、Bridge、motion_limits 及四支執行檔已有舊基準雜湊差異；本次未撤銷這些既有修復。

## 行為與呼叫關係

參數名稱沿用 `safety.motor_arbiter_heartbeat_stale_s`，配置位置為三個區塊：

```yaml
parameters:
  rinbo_cali:
    safety:
      motor_arbiter_heartbeat_stale_s: 1.0
  rinbo_standing:
    safety:
      motor_arbiter_heartbeat_stale_s: 1.0
  rinbo_tripod_rslip:
    safety:
      motor_arbiter_heartbeat_stale_s: 1.0
```

上面僅為欄位示意，不可拿它覆蓋完整現場檔。Manual 原本就繼承 Standing 的通訊保護，因此同一項心跳條件同步生效；其獨立增益與 PWM 不變。

| 判斷 | 修改後 |
|---|---|
| 首次可信心跳／rearm／首次 arming | 保留 0.250 秒新鮮度；若配置更嚴格則採較小值。仍須唯一 Bridge 來源、GID、epoch、相關 rearm ACK 與 ACK 後 ready |
| 已 arming，age ≤ 0.250 秒 | 正常；若之前已警告，記錄一次恢復 |
| 已 arming，0.250 < age ≤ 配置門檻 | 輸出許可仍可成立，其他保護照常；警告最多每秒一次 |
| 已 arming，age > 配置門檻 | 回報 safety violation，禁止輸出；預設超過 1.000 秒停止 |
| 收到 ready=false、可信來源／控制端身分撤銷、boot/latch epoch 改變 | 原有終止性 fault 規則不變，不等待心跳逾時；後續 ready=true 不清除 fault |
| 配置值 | 必須有限且在 `(0, 1.0]`；拒絕 NaN、±Inf、0、負數、超過 1 秒 |

三種動作與 Manual 都建立 `MotorArbiterHandshake`。動作回授 callback／安全 timer 會呼叫 `violation()`；發出命令時還會呼叫 `ready_for_output()`／`mark_active_command_published()`。三者現在使用同一個依 arming 階段選擇門檻的函式，因此沒有另一個 250 ms 的同用途輸出閘門提前擋下動作。首次 ready callback 也檢查舊的 250 ms 新鮮度，避免剛收到 ACK/ready 就把尚未符合首次握手要求的舊心跳當成已 arming 的容忍期。

接收時間仍只由可信 heartbeat callback 更新，且在同步 graph 查詢前取時間；不偽造樣本、不在檢查或恢復時重設接收時間、不接受不可信來源、不擴張重試期限。所有心跳經過時間和警告節流使用 `std::chrono::steady_clock`。測試可注入 C++ steady 時間函式，正式呼叫端使用預設 steady clock，沒有 ROS／現場配置的時鐘覆寫入口。

警告與恢復包含 `action`（ROS 動作節點名稱）、`age_s`、`limit_s`、`epoch=boot_id:latch_generation`。停止訊息保留原有 `trusted_count`、`max_gap_s`、graph 查詢耗時並新增 action/epoch。恢復訊息每個已警告的延遲事件一次；節流期間未輸出的短暫警告不額外產生恢復訊息。

以下不同用途保護未放寬：Bridge 活躍命令間隔 100 ms、命令來源年齡 100 ms、FSM active ACK 250 ms、motor-state watchdog 250 ms、motor-state source age 100 ms、power stale 500 ms、power source age 350 ms、初始握手期限 5 秒。若命令串流或回授也中斷，仍可能先被這些獨立保護停止。急停、供電、無效回授、腿屏蔽、控制增益與軌跡均未修改。

## 心跳路徑檢查與尚未解決的問題

Bridge 每 50 ms 發布 best-effort/depth-one heartbeat，同時另發 ready/epoch。發布位於 1 kHz 主迴圈內，依序執行 ROS `executor.spin_some()`、`core::spinOnce()`，再取得 `mutex_grpc_motor_cmd` 檢查 watchdog／發布心跳；因此 ROS callback、mutex 等待或執行緒排程都可能延後發布。實際編譯包含的 `install/include/NodeHandler.h` 中，`core::spinOnce()` 本身只通知 condition variable，不能把它直接說成同步網路等待。該標頭的底層 Publisher 發送執行緒卻會持有 `queue_mutex_` 呼叫 socket `Send()`；主迴圈／ROS callback 的 publish 也需要同一個 queue mutex，存在網路發送間接阻塞的可能。此第三方路徑未在本次修改。

接收端使用 callback 起始時間，每個可信 heartbeat 都同步核對 heartbeat 發布者與 motor/power command graph；動作採單執行緒 executor，因此較慢的控制／回授／記錄 callback、DDS 發現查詢或排程都可能延後心跳處理。沒有發現可直接以本次證據確認的唯一根因。

使用者提供的 `graph_validation_s=0.000064`、歷史最大 `0.001367` 秒，遠小於 255 ms；因此該筆紀錄不支持「本次 graph 查詢耗掉 250 ms」的判定。`max_gap_s=0.058314` 是已成功接收樣本之間的歷史間隔；正在發生、尚未收到下一筆的缺口不在其中。現有 Empty heartbeat 沒有來源 timestamp，單靠此筆無法區分發布晚、DDS 延遲、接收排程晚或丟包。

## 使用、恢復與現場驗證

設定在每次啟動原生動作時讀取；ROS 參數標記 read_only，拒絕執行中熱更新，避免顯示值和實際停機門檻不一致。重建 install symlink 所指向的程式後，下次由正式 Orin 入口啟動便使用新程式。無需重啟 Bridge 或操作台服務。

專用設定指令只修改此心跳欄位，其他配置保留。它會取得設定鎖、確認沒有動作程序，遞增 revision/hash，並使舊 Calibration／Standing 成功紀錄失效；不會上電、發動作命令、啟停服務或回填成功紀錄。僅預覽不寫入、不占用動作鎖。

恢復原門檻：

```bash
cd /home/jetson/rinbo_ros_ws
./install/rinbo_fsm/lib/rinbo_fsm/rinbo_legs heartbeat-timeout 0.250 --dry-run
./install/rinbo_fsm/lib/rinbo_fsm/rinbo_legs heartbeat-timeout 0.250
./install/rinbo_fsm/lib/rinbo_fsm/rinbo_legs status --json
```

改回本次 1 秒設定則將數值改為 `1.000`。這些動作不修改 `standard_20260909_r15`；永久基準仍是舊 250 ms，本次差異應保留為明確授權的調整，不應為了讓 baseline check 變綠而改標準副本。

尚未執行：實機重新 Calibration → Standing → Tripod、持續運轉下的真實心跳延遲／恢復、現場撤銷控制權與 epoch 變動停止延遲、硬體急停／低電壓／回授故障的重新驗證，以及延遲根因的實機追蹤。離線結果不能當作這些實機驗證已完成。

## 修改檔案與離線驗證方法

| 檔案（相對工作區） | 修改內容 |
|---|---|
| `src/rinbo_fsm/src/motor_arbiter_handshake.hpp` | 分開初次／已 arming 新鮮度；輸出閘門一致；節流警告／恢復；steady clock 測試入口；參數啟動時唯讀 |
| `src/rinbo_fsm/src/safety_invariants.hpp` | 僅心跳預設／上限改 1 秒；初次新鮮度和警告仍 250 ms；其他保護固定值不變 |
| `src/rinbo_fsm/src/robot_config.cpp`、`robot_config.hpp` | 共用預設 1 秒；受鎖保護的單一心跳設定操作、revision/hash 更新、使舊紀錄失效 |
| `src/rinbo_fsm/src/rinbo_legs.cpp` | `heartbeat-timeout SECONDS [--dry-run]` CLI |
| `src/rinbo_fsm/test/test_motor_arbiter_handshake.cpp` | 模擬時間邊界、警告節流／恢復、非法配置、ROS 初始參數和唯讀保護 |
| `src/rinbo_fsm/test/test_motor_recorder_compat.cpp` | 假 Bridge 與真實 ROS 訂閱路徑：延遲、恢復、逾時、ready 撤銷、boot/latch 改變、首次 arming 與 ACK 原有限制 |
| `src/rinbo_fsm/test/test_robot_config.cpp` | 預設／0.25 還原、非法 YAML／CLI 值、其他參數不變、鎖與動作程序阻擋、預覽不寫入、版本與紀錄失效 |

重現編譯及測試（沒有任何動作／上電指令）：

```bash
cd /home/jetson/rinbo_ros_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
cmake --build build/rinbo_fsm -j 2
ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 ctest --test-dir build/rinbo_fsm --output-on-failure
ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 ctest --test-dir build/rinbo_ros_bridge --output-on-failure
python3 tools/parameter_baseline.py check
```

Bridge 目前建置樹註冊的這一組僅執行既有的純離線 power-command epoch-guard 單元測試，不啟動 Bridge。FSM 回歸包含 Calibration、Standing、Tripod、Manual、power/input guards、控制速度與 effort 等既有保護。新增時間測試覆蓋 0／50／250／251／300／999／1000／1001 ms、延遲後恢復、時間倒退，以及 grace 期間的控制權／epoch 終止。


## 最終結果

- Orin/aarch64 上完成五支原生執行檔及相關測試重建；`build-final.log` 無編譯錯誤，原有 install symlink 指向新產物。
- FSM 全部 12 個 CTest target 通過：217 個 Google Test 個案，加上退役 sine-sweep 拒絕執行檢查；Bridge 既有離線 epoch-guard target 亦通過。完整結果見 [verification.json](diagnostics/arbiter_heartbeat_20260911/verification.json)、[FSM 測試紀錄](diagnostics/arbiter_heartbeat_20260911/fsm-regression.log)及同目錄 XML。
- 初次提前測試時，有一項舊測試仍假定 0.251 秒非法，已更新成 1.001 秒；兩項設定測試則被 PID 75784 的既有程序偵測攔下（當時尚在編譯，該檢查會掃描所有程序參數中的動作檔名；PID 已退出，不能斷定其來源）。完成編譯後順序執行的完整回歸全數通過，未放寬程序保護。
- 六種非法 CLI 值均拒絕且未改檔。新配置為 **revision 16**、SHA256 `3486ef14535ba4aff05f6c4b977bb3d884c8897014f501aa53ea2eaa61f0b603`；只新增三個動作的 `motor_arbiter_heartbeat_stale_s: 1` 並遞增版本。Cali/Standing/Tripod 安裝版各自的 `--check-config` 都讀回 1 秒。
- 比較修改前後完整有效值，只有 Cali/Standing/Tripod/Manual 的同一心跳欄位由 0.25 變 1。其餘控制參數、供電與通訊保護、L3 屏蔽均相同；site YAML 除三個心跳欄位及 revision 外，解析後完全一致。
- `parameter_baseline.py check` 最後返回 **2**：保留四個已授權的心跳值差異，以及需審查的來源／執行檔雜湊差異。固定 manifest／基準副本完整性正常，未更新永久標準。
- 0.250 秒恢復指令已做唯讀預覽，預覽會產生 revision 17；未實際恢復。所有讀回及恢復預覽都未改變已套用的配置。
- 最後唯讀程序檢查未看到 Bridge 或原生動作程序，開始時的 Bridge PID 61956 已退出；原因未確認。本次工具呼叫未執行任何服務啟停、上電或硬體動作，亦未為此自行重啟 Bridge。參見 `processes-after.txt`。
