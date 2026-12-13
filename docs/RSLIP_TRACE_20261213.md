# 兩端錄製、離線驗證與部署條件

> 以下是部署前的調查快照。最新版 GitHub 驗證、面板按鍵與成對還原請看[操作手冊](RSLIP_OPERATE_20261213.md)。

**目前可直接使用 Orin 的離線工具。sbRIO 採集需要新版 driver，尚未安裝。** 不要在修復目錄執行 robot.sh，複製的 install 仍含絕對路徑，可能會指向舊安裝。此處所有控制測試皆使用副本、模擬或 localhost。原始檔、歷史資料和工作階段不可覆蓋。

## 先看已保存的實驗

```bash
cd ~/rinbo_runaway_20261213
b="$HOME/rinbo_backups/semi-stable-20261213"
run=$(echo ~/rinbo_logs/20261213_161640_Tripod-*)
old=$(echo ~/rinbo_logs/20261213_160340_Tripod-*)
logs="$HOME/.local/state/rinbo_control/logs/20261212-210553-1477"
python3 tools/runaway/replay.py "$run" "$old"
python3 tools/runaway/compare.py "$logs"/{20,23}-rinbo_tripod.log
python3 tools/runaway/earlier.py "$old" "$run"
python3 tools/runaway/match_driver.py "$b"/verify/home/admin/.local/state/rinbo-control/b8*/driver-log.tb* "$run"
python3 tools/runaway/recover_orin.py
python3 tools/runaway/recover_orin.py "$run" "$(mktemp -d)/complete"
MPLBACKEND=Agg python3 tools/runaway/plot.py "$old" --window 19.9 22.1 --out /tmp/r3-detail
```

已有的 `incident-state.png`、`incident-wire.png`、`earlier-state.png`、`earlier-wire.png` 在 b 目錄。帶圖形環境的電腦安裝 Python 3、numpy、pandas、matplotlib 後，在同一工具目錄執行 `python3 plot.py 錄製目錄`，用視窗工具列放大、平移、重設。純 SSH 可用 `--window 起點秒 終點秒 --out 檔名前綴` 任意重畫，時間 0 是第一筆控制器戳。原始檔不改動。舊資料用 summary 的原始位置和 power seq，沒有 motor acquisition 配對時會明示缺資料。

`recover_orin.py` 只複製欄位數正確、引號完整、結尾有換行的連續前段，遇缺列或毀損不推補。以新目錄存放。舊版 metadata 無法證明關閉狀態，標為 legacy / unknown；未正常結束的新版有 open 標記或檢查點缺失。它不能偵測所有內容毀損或重建未落盤的資料。大檔回放與繪圖需足夠記憶體，建議先將原檔保留在另一部機器。

## 需要後續授權的部署

1. 在另一份 NI Linux RT 7.1 x64 相容建置環境解開 sbrio.tar。以 `home/admin/rinbo_sbRIO_ws` 為工作目錄，執行 `patch --dry-run -p1 < /path/to/sbrio.patch`，再只對該副本套用 `patch -p1`。已離線核對套用後與 sb-fix 一致。不要直接覆蓋遠端。不能只從 sbRIO Git checkout 重建，舊 repo 有忽略檔、現場修改及未配置的 submodule。
2. 以該副本為 HOME 下的 rinbo_sbRIO_ws，保留相同的 NI API、C++14、yaml-cpp、gRPC/protobuf 與第三方版本。檢查 CMakeLists 中硬編碼的原路徑及產物目的地，僅在隔離環境用 `cmake -S rinbo_fpga_driver -B candidate-build -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`。確認 include 搜尋第一順位是修補後的 transport-recovery-20260914，然後 `cmake --build candidate-build --target fpga_driver -j2`。以 link.txt、ldd 或 readelf、雜湊、模擬 NI 寄存器測試驗證。舊 build_candidate.py 會找原始絕對路徑，不能用它直接建候選。sbRIO 原生連結和 NI runtime 尚未測試。
3. Orin 新版是 `src/rinbo_fsm/src/{acquisition_clock.hpp,rinbo_tripod.cpp}`、`src/rinbo_ros_bridge/{src/rinbo_ros_bridge.cpp,transport/TCPSocket.h}` 和 `src/rinbo_data_recorder/src/{checkpoint.hpp,recorder_methods.inc,rinbo_data_recorder.cpp}`。獨立編出 b/fsm/rinbo_tripod、b/bridge/rinbo_ros_bridge、b/rec/rinbo_data_recorder，見 candidate.sha256。維護窗口內先備份最新現役檔，確認動力隔離與控制者解除。配對更新 Bridge、Tripod、sbRIO driver，Recorder 依既有 release 機制新增獨立路徑並核對 panel 真正執行的 release。重新載入相關服務必須另經授權。不得更動 bitfile、系統共用 TCP header、網路設定、校正／站立紀錄或基礎參數。不要混用新 driver 和舊 Bridge，新 driver 會拒絕沒有工作階段的啟用要求。
4. **部署門檻**包括先在未接馬達的測試環境比對指令順序、所有停用及 reset、無網路、延遲資料、驅動重開、停用重送、實際寄存器、指令保持和硬體解除輸出；核對每條 encoder 與馬達軸及 Hall、時鐘、繼電器真實回授和獨立影片。尤其要驗證 Orin → sbRIO 單向失聯後底層最後輸出的處理，現有資料不能證明會自己解除。另測 SD 寫入、耐久、vfat 的 fsync/rename 和中斷恢復。通過前不能視為可上機行走版。若失敗，依 [回復文件](SEMI_STABLE_20261213_RESTORE.md) 成組退回。
5. 經授權後另將 `tools/runaway/sbrio_recorder.py` 複製到 sbRIO 的 `/home/admin/sbrio_recorder.py`。僅用 Python 標準庫，不設服務、不裝套件。這次未傳送至 sbRIO。

## 新版 sbRIO 操作

從 Orin SSH 到已確認身分的 sbRIO，或直接在 sbRIO 終端執行以下指令。每個命令只處理錄製。實驗名稱可換成兩端共同的 run ID，先開始再測試，最後停止。沒有 driver 資料時顯示 listening，未收到任何幀不算成功。若 Orin 斷網，背景程序仍會繼續工作。

```bash
cd /home/admin
python3 sbrio_recorder.py start tripod-test-01
python3 sbrio_recorder.py status
python3 sbrio_recorder.py monitor
```

Ctrl+C 離開 monitor，不停止背景錄製。觀察 frames 是否增加、六腳位置、封包及有效命令年齡、gaps、duplicate、rejected 和 ring drops。driver stream silent 表示沒新快照，無法據此直接判斷哪條網路斷線。時間顯示為該快照內年齡，心跳過期或 boot 不符時勿把舊畫面當成即時資料。

```bash
python3 sbrio_recorder.py stop
python3 sbrio_recorder.py list
python3 sbrio_recorder.py latest
python3 sbrio_recorder.py verify
```

每次新建 `/media/mmcblk0p1/rslip-traces/run-機器UTC時間`，其中 status.json 記錄開機 ID、實驗名稱和狀態。這是 sbRIO 的時鐘，可能偏離本機數小時。預設僅在 SD 已掛載時開始，剩餘小於 128 MiB 結束並報錯，不刪歷史。目錄可在測試環境用 RSLIP_TRACE_ROOT 指定。一般使用只允許一個接收器。斷電後先複製整個目錄，再恢復。

回 Orin 執行以下指令。請使用這次已確認身分的位址，保留 SSH 主機金鑰檢查。從 list 選舊筆時，可直接把 remote 改為該筆完整目錄。

```bash
cd ~/rinbo_runaway_20261213
read -rp '已核對的 sbRIO IP ' ip
remote=$(ssh "admin@$ip" 'python3 /home/admin/sbrio_recorder.py latest')
dest=$(mktemp -d)
scp -O -r "admin@$ip:$remote" "$dest/"
local_run="$dest/$(basename "$remote")"
python3 tools/runaway/sbrio_recorder.py verify "$local_run"
python3 tools/runaway/sbrio_recorder.py export "$local_run" "$dest/driver.csv"
```

舊版 scp 若不認得 -O 可去掉。verify 檢查 header、長度、CRC32、chunk 編號、序列、正常結束和總筆數。export 在驗證未通過時會報不完整，改用新名稱取出可讀段。保持 .part、損壞檔和原始資料不動。

```bash
python3 tools/runaway/sbrio_recorder.py recover "$local_run" "$dest/recovered.csv"
python3 tools/runaway/plot.py "$run" --sb "$dest/driver.csv"
```

最後一行只適用同一輪且含新版 motor_samples.csv 的 Orin 錄製，請將 run 指向那輪。舊事故無法補齊。

## 如何讀取資料

* sbRIO `src/{capture.hpp,command_order.hpp,fpga_server.cpp,fpga_handler.cpp,dashboard.hpp}`、`include/fpga_handler.hpp`、`transport-recovery-20260914/{NodeHandler.h,TCPSocket.h}` 的差異集中於 `tools/runaway/sbrio.patch`。既有掃描快照複製到預配置 1024 格單生產者佇列（可用 1023），另一條 thread 發非阻塞本機 UNIX datagram，Python 獨立收檔。不開第二個 NI session，不再讀 FIFO，不在擷取迴圈格式化 CSV 或等待磁碟。通訊識別字串與原有 protobuf 仍有配置成本，未保證硬即時。每輪 496 bytes，約 1 kHz 時原始資料約 1.79 GB/小時。約 200 ms 或 512 筆成一塊，小端格式 RSL1，含起訖單調時間、序號、筆數和 CRC32。先寫 .part，fsync、rename、同步目錄，定期存 status。CRC 可識別隨機損壞，無法驗證來源身分。
* seq 為 driver 迴圈序號，start_ns、acq_ns、end_ns 為 sbRIO 單調時間；wall_ns 為本機實時。dt_ns 為相鄰起點差，exec_ns 截到發布後、複製及 console 前，並非 FPGA 執行時間。dt 分布可算 jitter，無硬性 deadline 故無虛構 missed deadline。enc_* 是逐路 I32，delta_* 遇缺包、讀失敗或換代留空。tick、hall 與三個 status 分開記錄。valid_motor=0 不能拿零值當實測。raw velocity 可用有效相鄰位置差除以 acq 時間差，不能跨 reset 或數值環繞直接計算。
* packets、packet_ns 計成功解碼的封包及被派發時保留的最近接收時間。rx_ns 對應被接受命令的 socket 時間，valid_ns 為主迴圈採用時刻，command_age_ns 用 end 減 rx。command 是 wire seq，request 是控制端 seq，bridge、latch 和 session 分辨進程與工作階段。accepted、duplicate、rejected、out_of_order 在最新值派發處統計；skipped 也可能來自覆蓋，不能等同實體網路丟包。overflow 是 driver 佇列損失，send_failures 包括 recorder 未啟動時的送出失敗，應看實驗中增量。
* updated=1 才表示本圈有新命令，received_* 是已接受的要求，pwm_* 是交給 NI 的整數，enable、direction、reset 是命令。write_status_* 是各腳寫入操作的合併結果，負值表示可能部分成功；last_write_ns 是最近六腳主馬達寫入都未報錯的時間。updated=0 沿用上次資訊，2 僅處理停用。非每一筆線上封包都有獨立完整 payload。reg_* 僅在既有 Console::snapshot 真的執行時順帶複製，查看 register_ns 與 register_status。沒有新 READ 時欄位空白或保留舊時間，不主動輪詢。這些是 FPGA 控制寄存器，無法證明物理 PWM 或驅動軸動作。
* adc_0..15 來自現有 16 個 U16，v_0..7、i_0..7 是換算值，power 為 NI ADC 讀狀態。digital_req、signal_req、power_req 是請求位元。真正 relay 接點、FPGA clock、硬體 reset/overflow、驅動器轉速、電流保護內部狀態、TCP reconnect/timeout 完整次數和 FPGA watchdog 均 unavailable。不能拿讀值沒變當故障，不能拿 NI 成功當整機正常。
* Orin `motor_samples.csv` 新增接收 ROS 戳、Bridge 戳、來源 seq、`acq:driver識別:單調奈秒`、本地 monotonic、六腳原始位置。metadata 包含 boot ID。離線先以實驗名稱選兩端資料，再按 driver 識別、acq、seq 精確關聯。控制命令另用 request、bridge、latch、command 及時間查找，不能用 seq 跨進程直接相等。圖表把兩端序列疊加以目視核對，沒有把未配對封包當成收到。
* 在同一固定偏移段，Orin 送出戳 − sbRIO 接收戳為偏移下界，Orin 收到戳 − sbRIO 擷取戳為上界。plot 取最大下界和最小上界中點，列印半寬；無對應、界線互斥、重啟或飄移造成矛盾時拒絕配對，需先分段。僅為延遲非負及時鐘穩定假設下的估計。無同步影片時不能驗證外部轉速。


## 斷電保留與量測結果

Orin 是 ext4 / NVMe，裝置回報 write back。C++ 逐列 flush 只讓資料交給核心，不保證 page cache、檔案長度和裝置快取都已持久化。舊版未逐檔 fdatasync，寫入量、排程及回寫時刻不同，可同時出現四個不同尾端。無法僅靠事故後的檔案判斷每一層究竟丟了多少。

新版保留 CSV，另開檔案描述符，背景執行 fdatasync、同步 checkpoint.tmp、rename 和目錄 fsync。open/closed 檢查點列出每個檔至少已同步的 bytes，不保證該處為換行，也不是跨檔同一時刻。關閉時另做最後一次，啟動時提示殘留的 open。每筆控制命令都不等磁碟。既有 Recorder 本身仍同步格式化及 flush，與背景磁碟同步競爭會使它延遲。這次沒有改動 ROS QoS。沒有 Orin 逐塊 CRC，只有 sbRIO 使用分塊 CRC。

以下為 Orin 本機在同一台 NVMe 上的短測 `bench3`，不是 sbRIO 或真實控制延遲。模擬器每毫秒寫五列約 1.2 KB，另起一個 1 kHz 定時執行緒。p99 表示 99% 的觀測不超過該延遲。CPU 以單核心 100% 為基準，包含計時執行緒。沒有用這個基準測試預測馬達行為。

| 寫入方法 | CPU | 寫入端 p99 / 最大延遲 ms | 獨立定時器 p99 / 最大 µs | 未同步區間 |
|---|---:|---:|---:|---|
| 只 flush | 4.45% | 0.076 / 0.267 | 77.8 / 317 | 取決於核心與儲存，未知 |
| 100 ms | 5.87% | 5.30 / 28.15 | 77.7 / 310 | 約 100 ms 加同步及排隊 |
| 250 ms，候選 | 4.88% | 25.61 / 28.72 | 80.3 / 215 | 約 250 ms 加同步及排隊 |
| 1000 ms | 4.90% | 17.41 / 28.99 | 90.8 / 251 | 約 1 s 加同步及排隊 |

選 250 ms 平衡同步次數和可恢復時間。上述是完成上一輪同步後的等待間隔，不能作為最大資料損失界限。Orin 強制終止測試中 commands.csv 檢查點為 269295 bytes、可見 325930 bytes，約差 235 列。sbRIO 模擬器以 200 ms 為目標，另受 50 ms socket 等候、佇列及落盤耗時影響。突然切電、SD 損壞或硬體未履行 flush 可能損失更久。須預先開始錄製，並無未啟動前的歷史追溯。

* `probe.cpp` 基線定時器模擬 CPU 0.94%，加入快照與送出執行緒 2.19%，4,000 筆 1 kHz 模擬無缺號，最大 push 約 1.70 µs。另一輪 5,000 筆全收，獨立 Python 寫入程序約 10.25% 單核。不是 NI x86 實測。sbRIO-9629 原機為四個邏輯處理器，PREEMPT_RT 4.14.87、RAM 約 1887 MiB，查詢時可用約 1750 MiB，根分割區約 1.9 GB 可用，SD 為 /dev/mmcblk0p1、vfat 約 58 GB。未運行 driver 時唯讀 /proc/stat 一秒差約 0.25% 非閒置。GCC 7.3、Python 3.5.5，查過必要標準庫，未安裝套件。
* 受控截斷一個 chunk 使 verify 失敗，recover 保留其餘 3765/4000，明確標出 235 筆缺口。另一輪在 1600 筆發送中途 SIGKILL 收檔程序，恢復 1011 筆且沒有虛報 closed，包含收檔程序結束後才送出的資料在內不能計算為已錄資料損失。無儲存目錄會回報失敗。停用消費者填滿 1023 筆時再推入直接失敗，不阻塞產生者。真實 SD 慢寫或卡死下的上限尚未知。
* `test_recorder_ros.py` 在 ROS_DOMAIN_ID=231、ROS_LOCALHOST_ONLY=1，發送合成狀態，觸發未關閉提示、完整收下 2000/2000、正常關閉並核對檔案長度。`test_sources.py` 三項測試含時鐘錯配、重啟、固定值、讀失敗、數值重設、截尾及原檔保留。
* `test_tripod_multileg` 37、`test_latest_state_safety` 30、`test_latest_packet` 6、`test_control_velocity` 5、`test_motion_effort` 4，合計 82 項通過。新增六腳 600 次同時鐘對照，兩組實作的目標、位置誤差、速度、raw PWM 和輸出陣列逐項一致，最大命令差及相鄰變化量差為 0。測試 fixture 與現場參數分開。模擬 42 counts / 1 ms，舊回呼間隔被擠到 0.236 ms 時濾速 48128，修後 42000，KD 造成的輸出差約 18.39。300 ms 缺口後拒絕前進與自動續跑。短缺口、時間倒退、重包、亂序、換 driver、換 Bridge、latch 和重播另由 probe 驗證。
* `check_driver.sh` 在 Orin 以一次性架構替身及本機 protobuf 進行語法檢查。`io_test.cpp` 用 socketpair 及真實 ModuleIO 加模擬 NI 讀值驗證短封包、六腳各自讀取失敗、全失敗及恢復，也執行既有 leg_registers 對照。NI 讀成功但實體卡住、計數器換圈與 reset 無旗標時無法自動判別，未把它們當作有效性判斷已解決。未做整套實機連線中斷測試。
* 完整可讀 CSV 與前輪 TRACE 是離線數據重算，未透過真實 Bridge 或馬達播放。舊資料缺少 acq 戳，無法得出若事故當時套用新控制器會有的實體軌跡。未重現實體暴轉，也沒有證明修復可完全消除它。

## 重跑離線測試

在此 Orin 的原始工作區載入 ROS 環境後，到候選目錄。這些路徑對應本次獨立建置，未執行安裝。check_driver 只在臨時拷貝適配 NI 標頭，bench 僅操作自己建立的測試程序及檔案。bench 會佔用本地記錄 socket，正式收檔時不要執行。

```bash
cd ~/rinbo_ros_ws
source tools/robot_ros_env.bash "$PWD"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=231
cd ~/rinbo_runaway_20261213
b="$HOME/rinbo_backups/semi-stable-20261213"
export DRIVER="$b/sb-fix/rinbo_fpga_driver"
export DRIVER_SRC="$DRIVER/src" CURSES_TAR="$b/sb-curses.tar"
"$b/fsm/test_tripod_multileg"
"$b/fsm/test_latest_state_safety"
"$b/fsm/test_control_velocity"
"$b/fsm/test_motion_effort"
"$b/bridge/test_latest_packet"
python3 tools/runaway/test_sources.py
/usr/bin/python3 tools/runaway/test_recorder_ros.py "$b/rec/rinbo_data_recorder"
bash tools/runaway/check_driver.sh
bash tools/runaway/bench.sh
```

`python3 tools/parameter_baseline.py check` 於原工作區前後輸出逐位元相同。歷史 manifest 含原絕對路徑，直接在 worktree 跑會拒絕不同根目錄。另由原工具 `Standard(root=候選目錄)` 讀取，確認實際控制值與備份、現役均一致，結果見 candidate-comparison.json。未修訂基準、revision、原有設定或現役執行檔。
