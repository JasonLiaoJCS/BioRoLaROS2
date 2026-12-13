# R-Slip 暴轉調查與候選修復

> 以下是部署前的調查快照。最新版 GitHub 驗證、面板按鍵與成對還原請看[操作手冊](RSLIP_OPERATE_20261213.md)。

**結論：有可重現的失效模式，尚未證明 16:16 事故的唯一根因。目前不建議恢復帶動力步態測試。** 現場順序為先 R3、再六腳高速旋轉，之後操作者切斷整機電源。沒有同步影像、主腳底層連續資料或確切開始時間。重啟不能當作暴轉的起因。未做任何實機動作或切換服務。

[還原](SEMI_STABLE_20261213_RESTORE.md) · [操作、測試及部署邊界](RSLIP_TRACE_20261213.md)

## 現場證據

時間均為 Orin 在該輪的 UTC+8，跨重啟不假設主機時鐘連續。原始位置用 counts（編碼器刻度），圈數按程式 54984.83 counts/rev 換算，未經額外實體標定。工作目錄 `~/rinbo_backups/semi-stable-20261213` 下有 replay.txt、comparison.txt、earlier.txt、match.txt 和不修改原始檔的 recovered/。事故目錄 `~/rinbo_logs/20261213_161640_Tripod-96a0752b40b748ab9bdea908ab9a718c_14599`。日誌根目錄 `~/.local/state/rinbo_control/logs/20261212-210553-1477`，以下用檔名前綴簡稱。

| 時間 | 可驗證事件 |
|---|---|
| 16:03:40 早一輪 | 08-rinbo_tripod.log 和獨立 CSV 出現兩次 R3 反向回讀，下節詳述。16:04:07.487 在 STOPPING 後出現 SAFETY_STOP。 |
| 16:06:31 附近 | 20-rinbo_tripod.log 另一輪完成起步、達 T=1，16:07:36.417 顯示 Fully stopped。使用這一輪作為對照。 |
| 16:16:40 | 新錄製開始。Power 另有最多 2 秒預錄。 |
| 16:16:43.836 → .916 | 12-rinbo_ros_bridge.log 記錄發布者切換，重新取得停用封包後解除鎖定。23-rinbo_tripod.log 仍在等待 active ACK。 |
| 16:16:43.958246 | 第一筆 STARTUP。 |
| 16:16:51.957564 | STARTUP 轉 RUNNING。過渡列帶舊 group flag，下一列 B 未啟動。 |
| 16:16:53.539682 | B 持續開始。 |
| 16:16:59.214、16:17:13.544 | 瞬間速度尖峰，不能當作目擊起點。 |
| 16:17:11.509207 | power_samples 最後完整接收，25,817 列，尾部 159 bytes。 |
| 16:17:13.505 至 .608 | .ros/log/rinbo_tripod_17955_1797149802074.log、panel-events.log.1 和 23 日誌最後的 TRACE。核對 .ros/log/rinbo_ros_bridge_15689_1797149086034.log 及 12 日誌未見能延伸至最後六腳暴轉的硬體證據。 |
| 16:17:16.622087 | commands 最後完整接收，48,382 列，尾部 87 bytes。 |
| 16:17:16.632793 | controller 最後完整 stamp，錄製收到時間 .654681，25,763 列，187 bytes 不完整，T=3.064954，tau=4.852323，cycle=12，仍 RUNNING。 |
| 16:17:16.655341 | summary 最後完整列，3,572 列，後有 976 bytes 殘列。motor age 0.466 ms、power age 0.297 ms。此刻距上次安全事件 788.829 秒，對應 16:04:07。 |
| 16:17:42.043 至 .051 | 四檔 mtime。均在 4096 bytes 整數邊界終止。這是檔案系統資訊，無法確定精確切電時間或可遺失秒數。 |
| 重啟後 | panel-events.log 同一 Operation ID 對應 state_unknown / 31，panel_server.py:117–118 的 controller_restarted: no automatic replay。沒有正常收尾的證明。 |

### 早一輪真正出現的異常

`20261213_160340_Tripod-9b8b069df45d4f0f8253173d91d47fb3_14599` 可供獨立診斷。下表用 Tripod 正方向，右腳已反號。每一段從該段 R3 回讀高點到其後低點，依 command stamp 篩選，可能漏掉未被 Recorder 收到的命令。

| R3 時段 | 實際控制座標 | 同時目標變化 | requested / forwarded | 該段命令 |
|---|---:|---:|---:|---|
| 16:04:04.132–.399 | 267239 → 182254，減 84985 | +10630 | 192 / 192 | dir=0，reset=0，PWM 542 至 3300 |
| 16:04:04.910–05.196 | 296577 → 210583，減 85994 | +6790 | 199 / 199 | dir=0，reset=0，PWM 133 至 3300 |

第一段 .096 已超過 500 刻度誤差，.132 回讀開始退，.165 原始 i_6 絕對值超過 1 A，.175 PWM 飽和，.406 誤差達 96598.53，.416 i_6 達 13.4873 A。第二段 04.972 再飽和，05.201 誤差達 92680.16，05.218 i_6 約 13.29 A。兩個分析窗的 summary Hall 有 2 和 6 次邊緣，最大 motor age 分別為 40.128、5.271 ms。i_6 是 YAML 指定給 R3 的通道，未獨立證實線路。ADC、命令和位置非同時鎖存，不能推論電流致因或馬達實體角度。

已證明這一輪回授持續移動且與目標反向時，P 項會放大，R3 原始 PWM 峰值 37219，最後受既有 3300 上限限制。沒有看到對應的反向指令或 reset。這可能形成正回授式惡化，**初始偏離的來源仍未知**。應優先確認命令在下游是否完整、每腳方向與實際寄存器、循環期間的 encoder/Hall 及獨立角度，不能用更平滑的 D 項解釋掉這個現象。這一輪和本次事故不可合併。

### 事故資料重算

* 控制器樣本平均 788.44 Hz，debug seq 無缺號。相鄰時間最小、中位、p99、最大為 0.197、1.123、2.910、22.364 ms。RUNNING motor age 中位 0.706、最大 30.980 ms。用最後完整 summary 倒推一秒，最大是 **19.922 ms**（16:17:16.644056），同列 power age 20.801 ms。Windows 所列 5.037 ms 是 .585 那列，與最後一秒的完整列範圍不同。這些是 Recorder 自己的接收年齡。
* Controller 時間窗內按完整 stamp 和命令 seq 交集配到 23,748 對，所有命令欄位零差異。整個檔含起步前交接有 24,177 對，兩邊各另有 14 筆未配。controller_debug.seq 與 motor command seq 是不同計數器，不能直接相減算網路掉包。forwarded 代表 Core 收到 Bridge 的入列要求，不代表硬體確認。控制器最低母線 22.9395 V，最大腳電流 0.8954 A，八路原始電流絕對值峰值 1.1631 A。不能外推到未保存時段。
* RUNNING 的 A 組 R3 約 11.890 圈、R1/L2 各約 11.891。summary R3 Hall 13 個下降沿，平均間距 55010.42 counts。六腳峰值位置誤差 526.4，原始 PWM 571.8，最大相鄰輸出差約 115.7。R3 分別為 355.9、504.5、107.6。未見該區間多轉數圈或 PWM 飽和。Hall 與 encoder 都經同一條回傳路徑，並非兩個獨立的外部實體量測。
* 同控制狀態比較 20 與 23 完整 TRACE。RUNNING、B 啟用狀態一致，T 差 ≤0.025，A、B phase 各差 ≤0.015，匹配到本次 208 列，最低 T 約 3.69。先前 / 此次的 R3 最大絕對誤差 230.06 / 217.44，濾後速度 62223 / 60288，PWM 364.12 / 387.55。六腳最大誤差 365.13 / 386.78，PWM 418.59 / 435.32。20 的最後 RUNNING TRACE 到 T=1，但本次沒有對等資料。TRACE 約 10 Hz，不能當成完整 kHz 回授。另以 12/12 21:15:51 完整 CSV 做工具回放，未混入同條件統計。
* sbRIO 備份 `home/admin/.local/state/rinbo-control/b8ffd7bb67544791bab66c5f5ce92122/driver-log.tb7niW` 有 787 組每 1000 次 mainLoop 印一次的側擺讀值。可對照的第 743–767 組按 power seq+1 找最近 summary，22 組六腳完全相等，3 組最多差 1 刻度，在 ±20 ms 內均可找到相等值。多數側擺長時間不動，這只能佐證對應。開頭較早已有 socket 錯誤並重新接入，無逐筆戳可歸到事故。若無缺行，末組可能到 seq 787000，晚於最後完整 TRACE 769041。無主馬達位置、電流及輸出可補回。sbRIO 系統鐘與 Orin 偏移顯著，不能用兩機檔案日期相減。

### 速度與輸出

| R3 時間 | 相鄰位置差 | dt µs | raw counts/s | 後向約 50 ms 平均 | 濾後估算 | D 貢獻 | 原始 PWM |
|---|---:|---:|---:|---:|---:|---:|---:|
| 16:16:59.214 | 42 | 235.748 | 178156 | 34283 | 36876 | −9.87 | 207.62 |
| 16:17:13.544 | 68 | 245.956 | 276472 | 60904 | 64487 | −14.29 | 330.79 |

舊版 dt 是 Orin 經發布者驗證後的 ROS 時間差，沒有 FPGA 取樣戳。回呼擠在一起就會放大差分。原始位置、速度進 debug，控制用 v_f += dt/(0.005+dt) × (v_raw−v_f)，首筆直接用 raw。逆推 dt 與重播濾波互相核對。雙組啟用時重算原始 PWM 與 CSV 差異中位 0.00049、p99 0.007、最大 0.031。沒有 KI。當下 D 項不大，這兩筆無法證明實體暴轉。


## 控制與回授資料流

除候選段落外，行號對應備份當時版本。`F` 是 `src/rinbo_fsm/src`，`B` 是 `src/rinbo_ros_bridge`，`D` 是 sbRIO `/home/admin/rinbo_sbRIO_ws/rinbo_fpga_driver`。

```text
筆電 SSH / robot.sh → 使用者服務 rinbo-panel → 原生 Tripod 進程
Orin  F/rinbo_tripod.cpp
      起步 → A/B 參考角、速度 → P + D + FF → PWM 截幅、方向、使能
        ↓ ROS 2 /motor/command
      B/src/rinbo_ros_bridge.cpp  發布者身分、時間、rearm、鎖定、仲裁
        ├→ monitor/motor_requested 和 motor_forwarded → Recorder
        ↓ Core 註冊 gRPC :50051；資料用獨立 TCP 串流和 protobuf
sbRIO grpccore 協調連接 → driver Subscriber / motor_data_cb
      → spinOnce 通知 → processMotorCommands → NI API 逐腳寫入
FPGA  EN、DIR、input_voltage、state、reset → 驅動器 → 馬達 → 傳動及腿
        ↓ encoder / Hall → FPGA I32 位置、U32 ticks、Bool Hall
sbRIO ModuleIO 逐欄讀取 → motorPack + powerboardPack → TCP
        └→ 候選被動快照 → 有界佇列 → 獨立落盤（不需要 Orin）
Orin  grpc_motor_state_cb → /motor/state → ROS input guard、仲裁握手
      → 座標轉換 → 速度差分、低通 → 下一次閉迴路
      /power/state、controller_debug、命令鏡像 → Recorder / CSV
```

| 層與來源 | 更新、時間、失效行為 |
|---|---|
| `robot.sh`、`tools/rslip_panel_server.sh`、`src/rinbo_control/rinbo_control/{panel_server,sbrio}.py` | 面板按請求啟動，非週期控制。sbrio.py:33–39 設定 CORE_LOCAL_IP、CORE_MASTER_ADDR、grpccore 與 driver 路徑。Windows 或 SSH 畫面不在閉迴路；畫面卡住不能說明 FPGA 狀態。 |
| `F/rinbo_tripod.cpp:187–237,1025–1175,1188–1340,1448–1525` | 依通過驗證的 motor/state 回呼更新一次。Command depth 10，motor feedback reliable/volatile/latest 1。沒有獨立高速計時器在無回呼時推進步態。Group A 是 R1 L2 R3，B 是 L1 R2 L3，延後半週期約 0.2018。8 秒起步，T=max(1,T−0.0002×dt/0.001)，tau += dt/T，週期約 0.4035。共用 T、tau、cycle 及狀態，每腳各有 previous position、濾波、home、PWM 歷史。 |
| `F/{tripod_reference.hpp:9–12,motion_effort.hpp:28–39,control_velocity.hpp:12–31}` | 左正右負座標。0.38×位置差 + 0.003×(目標速度−濾後速度) + 0.005×目標速度，無積分、摩擦 0、上限 3300、額外 slew 關。左 PWM≥0 時 dir=true，右 PWM<0 時 true。cmd_voltage 是命令幅值。 |
| `F/{ros_input_guard.hpp:110–185,motor_arbiter_handshake.hpp:395 起,safety_invariants.hpp,tripod_power_policy.hpp}` | 核對唯一發布者/GID、序號、時間、Bridge epoch、停用/啟用 ACK、心跳。motor source age ≤0.1 s，沒回授 0.25 s、50 ms timer，power stale 0.5 s，心跳 1 s。現場電流電壓停機關閉，有限位置誤差 WARN ONLY。 |
| `B/src/rinbo_ros_bridge.cpp:383–410,457–541,559–720,913–1012,1247–1338` | 1 kHz WallRate 目標。收到命令先鏡像，執行時間與序號、單一控制者、最大值、rearm 等檢查，再賦獨立 wire seq 和 Orin 戳，送 Core 後鏡像原 header。100 ms 命令過期或流失效沿用鎖定，每 20 ms 重送停用，5 個新停用樣本 rearm，50 ms 心跳。只在下行暢通時才可能送達。 |
| `B/src/power_operation_protocol.hpp:12–20`，`B/transport/NodeHandler.h` 與 `D/transport-recovery-20260914/NodeHandler.h:267–347` | gRPC 負責註冊，TCP 以小端 4 bytes 長度加 protobuf 傳資料，兩邊非同一更新時鐘。queue 取最後值，非逐筆消費；可以跳號及重交舊封包。回程 Bridge 排除重複、回退的裝置序號或 wall stamp，保留 seq，ROS stamp 改用 Orin 接收時間。裝置重開後可能持續拒收，須重新建立通訊與授權。 |
| `D/src/fpga_server.cpp:9–22,98–105,114–175,207–258,267–287` | 一輪含 spinOnce 通知、非同步回呼、共用 mutex、命令、電源寫讀、馬達讀取、兩路發布，然後 usleep(1000)。不是硬性 1 kHz，沒有證據顯示此處執行 PD。power seq 使用遞增前的值，motor seq 增加 1，gettimeofday 為封裝時間，非 FPGA 時鐘。沒新命令時未見該 driver 主迴圈自行清除最後輸出。 |
| `D/src/fpga_handler.cpp:15–108,114–177,210–277`，`D/include/NiFpga_FPGA_POWER_RS485_v2.h` | 六腳 L1 L2 L3 R1 R2 R3 映射到實體寄存器 3 2 1 6 5 4。八組主腳 register bank 一起調換，ABAD 不調換。R3 的 EncoderPosition4 0x1811C、DIR4 0x1813A、EN4 0x1813E、input_voltage4 0x1812E。逐一寫入，float 幅值夾在 0..4096 再轉 U16，可能截尾小於 1。state 固定 true，reset 是兩次布林寫入。位置 I32 轉 float 後超過 2²⁴ 可能失去個位精度。程式用 register 而非讀 DMA FIFO。 |
| `D/src/dashboard.hpp:33–68,95`、`console.cpp:102–130` | 另有經 device mutex 的按需 READ，可讀控制寄存器，手動 GUI 模式另有寫入入口。事故是否有獨立寫入沒有證據。沒有實際 PWM 波形、真實繼電器接點或 encoder 電氣有效性證明。FPGA 內部更新率、計數器重置與 watchdog、驅動硬體保護均待原始設計或量測。 |
| `src/rinbo_data_recorder/src/rinbo_data_recorder.cpp:60–96,240–284,411–443,619–669` 和 `recorder_methods.inc:82–108` | ROS 單 executor，command best effort 100、state reliable 50。summary 100 Hz 拼接各 topic 最新值，非同時快照；來源時間與 Recorder 接收時間不同。 |

## 根因、可信度與修正

| 判定 | 問題及位置 | 證據、能解釋的範圍 | 措施與驗證 |
|---|---|---|---|
| 已確認 | Orin 錄製尾段不同步 | 上表四個落盤邊界，summary 還能看到更新的 power。多個檔分別回寫，不能把 CSV 結尾視為通訊停止。 | 背景同步、原子檢查點、原檔不動。程序終止及恢復測試通過，斷電界限未實測。 |
| 已確認 | Orin `handle_motion_sample` 用 callback dt | 同組速度同時放大，短 dt 可複現。主要影響差分，不足以解釋兩次大幅反向或六腳暴轉。 | 新 driver 的 acq 時間算速度與濾波，步態時鐘未變。舊 driver 沒戳沿用原路徑。 |
| 已確認 | Orin `state_callback` 先覆蓋上一筆接收時間 | 舊程式若回授恢復早於延遲的 watchdog 回呼，會漏掉已超時的間隔。無資料時 tau 沒有持續走，下一筆卻可能一次跨過缺口。 | 寫回時間前查同一個 0.25 s 限制。拒絕同一工作中來源換代、時鐘倒退或失效，既有失聯流程保持鎖定。300 ms 測例不追趕、不自動恢復。 |
| 已確認 | sbRIO `ModuleIO::read_ep_/read_tc_/read_he_` | 失敗可能未賦值；ModuleIO 與 FpgaHandler 各有 status，原 motorPack 不看逐次回傳。能形成假的新鮮位置。 | 初始化，逐次記錄 NI status。任一主通道失效不發布混合幀，六腳不分開改相位。電源 ADC 失敗不發布假值。六路及全失敗 mock 通過。 |
| 已確認 | 兩端 `TCPSocket.h::SocketHandler/readBody/Send` | 原 MSG_PEEK 可短讀，MSG_WAITALL 遇 EOF 仍可能不足，忽略解析結果，長度無界，send 未驗短寫。封包損壞可能造成預設欄位或中斷。 | 專案私有標頭精讀、精寫、1 MiB 上限、解析失敗關閉該串流。測試分段、截頭、截身、解析錯誤、超長。沒有改系統共用標頭。 |
| 已確認 | sbRIO `dispatch_latest → motor_data_cb → processMotorCommands` | 舊 queue.back 可反覆觸發命令，含 reset。上層已送停用不保證另一端收到。 | socket 標記接收次數和時間，批次只取最新。driver nonce、Bridge 啟動單調時間、latch 世代、wire seq 防重播；新世代先停用。拒絕舊有效負載但仍可去使能。跨工作、亂序與重複測試通過。不會讓已經寫進硬體的命令自動消失。 |
| 高度可疑，限 16:03 輪 | R3 控制方向與回讀矛盾 | 同向命令、兩次負位移、i_6 增大、Hall 邊緣與 P 項飽和。優先查轉送後方向、驅動、encoder 或外力。 | 下次對照 NI 寫入與 control register、實體轉軸影片，核對方向。不能認定同一故障重現於 16:16。 |
| 高度可疑 | 事故關鍵資料在持久化尾段以外 | mtime 比完整資料晚約 25 秒，sbRIO 側擺另有後續樣本。 | 兩端獨立記錄。無法用 mtime 定義切電點，也不能斷言目擊只在缺口內。 |
| 未證 | 單路固定、部分寫入、錯線、機械滑動、FPGA reset、單向斷訊、排隊、鎖競爭 | driver 狀態可正常而位置不變，六路並非同時讀寫。spinOnce 非同步，有跨週期延遲。既有 device mutex 和資料 mutex 可防部分競爭，未證明完整迴路無 race 或超時。 | 記錄每腿 read/write、接收與使用時間。固定值不作斷線，無 reset 指示時不自動假設 wrap 或歸零。無額外單腳屏蔽。 |
| 已排除或不支持，限可讀範圍 | KI windup、純粹沒回呼仍推進 tau、早輪 epoch 事件誤當事故、回傳可見的長期超時與飽和 | 控制公式、回呼結構、時間軸和樣本統計可核對。沒有發現主腳軟體順序前後不對稱、R3 在事故可讀資料有多圈偏離、或已配對命令被 Bridge 變更。 | 不調增益、不更改方向、不將 reboot 指為根因。未能排除未記錄時段或下游問題。 |

## 恢復的明確邊界

短缺包但仍在原有時限內，使用兩個有效快照之間的實際量測間隔。無新有效幀時不更新六腳 previous position、濾波、誤差或軌跡。長間隔或無效來源走既有停止與 rearm，停止後清除測速時鐘和濾波，首次故障快照保留，舊物件不重新出力。下一次由操作者重新取得授權，依既有校正和站立條件重新建立狀態；首幀只設共同起點，tau、cycle 歸新工作初值，下一有效幀才計算速度。不提供熱接續、歷史 PWM 重播或零突跳保證。未調鬆任何急停、失聯、電源回授或重新授權條件。

仍有明確限制。若網路只斷下行，軟體防重播無法清除 FPGA 已保持的輸出。即使序號遞增也可能是一路排隊的過時資料。裝置戳是六路掃描起點，非同一 FPGA latch。底層若以成功狀態重複錯誤數字，仍無法只靠軟體證實哪顆 encoder 壞。Bridge 開機單調時鐘在 Orin 重啟後可能變小，配對 driver 會拒絕倒退世代，須在無動力維護流程重新建立兩端工作階段，不能以重送動作解決。新欄位是關聯與排序，沒有提供密碼學認證。不得在缺少底層保持與解除輸出證據的情況下視作故障已排除。
