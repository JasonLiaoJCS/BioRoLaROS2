# 指定 ONNX 與 encoder-only：Orin 操作及開發交接

只想照順序操作，先看[最短操作表](SIM2REAL_QUICKSTART_ZH_TW.md)。

本次交付可以**下載核對模型、執行 CPU 推論、唯讀錄取 encoder、做具名假設的 shadow，以及開發／訓練新的 encoder-only actor**。尚不能按照最後一步讓 RL 接管實機：原模型沒有通過相容性驗收；原生 RL motor transport／Standing-to-RL 交接仍未實作完成。`RLStart` 會明確拒絕，並非已成功控制但輸出被全部限成 0。

「servo 可以用」已納入需求；本機訊息有六路 servo encoder，但沒有每腳 servo enable 欄位，與「每腳可單獨停用」不能畫等號。所有現場運動由操作者啟動。依後續「直接發布」指示，已在面板未連線、無動作時切換服務；沒有上電或啟動 Calibration、Standing、Tripod、RL，recorder PID 8561 保持執行。

## 1. 先理解資料經過哪裡

```mermaid
flowchart LR
    E[6 main＋6 ABAD encoder] --> P[零位／方向／比例／因果差分]
    P --> O[實測 30 維 history＋獨立 command]
    O --> A[新 encoder-only actor：尚未訓練]
    A --> D[新動作解碼：速度6＋ABAD位置6]
    D --> C[原生 PD＋前饋公式：離線候選已測]
    C --> B[原生 PWM／電流／通信保護]
    B --> M[原生 mask 最終邊界]
    M --> N[原生 motor writer／ACK：RL transport 待完成]
    P --> L[舊56維：缺前9維]
    L --> S[具名姿態假設 shadow；只有診斷檔]
```

| 名詞 | 白話說明 |
|---|---|
| observation／obs | policy 每次判斷所讀的一組數字 |
| actor／policy | ONNX 內的神經網路；不包含完整馬達控制程式 |
| decoder | 將神經網路輸出轉成主驅動速度與 ABAD 位置 |
| baseline | 已核定的原生參數與保護來源；本次沒有更改 |
| mask | 原生屏蔽腳名單，與感測資料是否有效分開 |
| shadow | 讀取資料及計算，沒有 motor、arbiter 或 estop publisher |
| prepare | 本版是 CPU 載入／推論診斷；程序結束後不保持模型常駐，也不取得控制權 |
| ACK | Bridge 回覆已接收的命令；不是「命令送出」就算完成 |

## 2. 實際查到的版本與模型

- 原生 workspace：`/home/jetson/rinbo_ros_ws`；branch `safety/tripod-limits`；修改前 HEAD `600291890049f0d3e3c6550d2e6ae49b541301d4`，修改前工作樹乾淨。
- 真正的訓練 repo：`/home/jetson/RedRhex`，本機 HEAD `4ffeb5ae60e482980afda10c2cbd7df05d6e9266`。`/home/jetson/RedRHex` 是另一個目錄，不能混用。
- 另外獨立抓取的 upstream main：`7b2761ebff750313e4df7cc1a3bab1544a87e097`。唯讀 Git 位於 `/home/jetson/redrhex_models/upstream-audit.git`；没有切換任何原生 checkout。
- 實際 socket 回讀的常駐面板：`panel-local-v5-20260911`。當時 `communications_not_established`，無 Bridge／原生動作程序。以前 Stop 的回讀只作歷史紀錄。
- 發布面板版本：`panel-local-v6-sim2real-20260911`。**2026-09-11 22:10:55 已從 ROS install 啟動，PID 61116；socket 確認版本，RLPrepare／RLStatus 通過。** [發布證據](diagnostics/sim2real_20260911/publication/panel-after.json)。原生整機入口保留；尚未完成 RL 馬達控制交接。
- 模型已放入版本化模型庫，未切 active 指標：

```text
/home/jetson/redrhex_models/legacy-20260618-fbcde81/policy.onnx
/home/jetson/redrhex_models/legacy-20260618-fbcde81/manifest.json
SHA256 972cbaaefaa7213f38aeff5ea88e20a18b028bda1d025cb84d5e2b75e312b9bf
大小 66933 bytes
```

[完整模型報告](diagnostics/sim2real_20260911/model-report.json)包含全部 mean/divisor、I/O、版本與測速。Python 3.10.12、aarch64、L4T R36.4.3、ONNX 1.17.0、ONNX Runtime 1.23.2，實際使用 CPU provider。20 次熱身後、200 次量測樣本的 p50 約 0.061 ms、p99 約 0.224 ms；不是保證負載下的即時控制期限。JetPack 套件版號沒有另行推定。

模型是 `obs float32 [1,56] → actions float32 [1,12]`，IR8／opset18，PyTorch producer 2.7.0。內建 Sub/Div normalization，metadata 空白。不得加第二套 running normalizer。

| 這顆 legacy56 模型的判斷 | 結果 |
|---|---|
| 可否載入 | 可以；hash、checker、完整 I/O 與 CPU 推論通過 |
| 是否找回原始來源 | 找回上传 commit 與配套程式；未找到原 checkpoint、當次 params、training commit 或正常 play 紀錄 |
| 是否符合今天感測條件 | 不符合：12 encoder 沒有前9維機身狀態 |
| 是否通過閉迴路模擬 | 沒有；合成數值測試不能代替模擬 |
| 是否通過硬體驗證 | 沒有；唯讀監測也未收到當前 motor/state |

[來源](https://github.com/Big-Hero-Hex/RedRHex/tree/fbcde81f97c999140718f4f7e215bf61ba6826dc)的歷史 README 指向 `/home/jasonliao/RedRhex/RedRhex/logs/rsl_rl/redrhex_wheg/2026-02-08_15-06-43_wheg_locomotion_v3/exported/policy.onnx`。這是線索，不代表 Orin 存在該檔，更不代表同名檔 hash 相同。6/18 是 Git 上傳時間，不是訓練時間。已查本機 RedRHex、models、Documents、Downloads，未找到 checkpoint；未擅自登入未知訓練工作站。

## 3. Observation 逐欄來源

以下範圍採 Python 寫法，右邊數字不包含。例如 `0:3` 是第0、1、2欄。

| legacy 欄位 | 實機來源／frame／單位與 scale | 當前有效性／缺測策略／training parity |
|---|---|---|
| 0:3 base linear velocity | 需要 body frame 的外部速度估測，m/s | unavailable；cmd_vel 不能冒充速度 |
| 3:6 angular velocity | 未來 IMU gyro，轉到 training body frame，rad/s | unavailable；encoder 差分只能估关節速度 |
| 6:9 gravity | 未來已對準 IMU 的 projected gravity，單位向量 | unavailable；shadow 才容許具名負Y／負Z姿態假設 |
| 9:15 sin(main q) | `/motor/state` 六 main `.position` 原生 counts → 校正後 rad → sin | 通道存在；本次無回授、12路 scale/sign/zero 未驗證 |
| 15:21 cos(main q) | 同一筆 q → cos | 同上，不另取下一個時間點 |
| 21:27 main qdot/(2π) | 同一批 main counts 的因果差分，rad/s÷2π | 首次、重置、過期／跳變均不得有效；5ms濾波是新候選前處理，legacy training parity 尚未證明 |
| 27:33 ABAD q/0.61096 | `/motor/state` servo `.position_encoder` → 校正後 rad | 保留 measured；不能拿 target 或0覆蓋 |
| 33:39 ABAD qdot | 同一批 servo encoder 差分，rad/s | 與 main 同樣檢查時間／重置／counter wrap |
| 39:42 command | command snapshot 的 vx,vy m/s、wz rad/s | 每個控制 tick 同一筆 snapshot；過期停止；shadow 用專屬topic |
| 42:44 phase sin/cos | 訓練環境的 gait phase | 不是encoder感測器；shadow用標示為假設的經過時間，不能當訓練phase parity |
| 44:56 previous actions | 歷史 `_pre_physics_step` 保存先前clipped action；觀測相對inference lag2 | 切換／重置清空；沒有 checkpoint 對照證明 |

所有 encoder 共用 `/motor/state.header.seq/stamp/frame_id` 與接收端 monotonic time。工具核對 `/rinbo_ros2_bridge` 唯一 graph publisher；本機 Humble Python callback不提供GID，因此這個shadow是graph身分檢查，不能宣稱有原生C++的callback GID認證，source age≤0.10s；有校正時另檢查 sample gap≤0.25s。重複 seq、倒序時間不更新有效性。12欄来自同一封訊息，**但訊息沒有逐通道有效旗標或採樣時間，不能證明12個實體感測器同時更新**。每顆是否接通／凍結、方向、比例，仍須現場逐腳證據。

`calibration.template.json` 的每通道比例、方向、零位、counter period、最大可信關節速度都是 `null`。這是刻意保留的未知，不能用舊 profile 的 ABAD `1000 counts/rad` 或混用 native 55296／54984.83 counts/rev 填過門檻。用實際一圈／已知角度量測填入，保留原始資料檔與revision。因果差分使用 source dt，處理counter wrap、累積角度、首次樣本、重置與最大跳變；無法判別的跳變使資料無效，不能悄悄修成0。

另從今天21:16:53–21:18:27的實機recorder取得[12通道錄製證據](diagnostics/sim2real_20260911/recorded-12-channel-evidence.json)：9,351列的整體motor_state age≤0.10s，12欄均有限。R1/R2/R3/L1/L2主encoder有明顯變化，L3 main固定1；SR1範圍1940–1948、SR2 2067–2074、SR3 984–993、SL1固定741、SL2 2561–2569、SL3 3279–3287。這支持「6路servo有真實讀值」，但不是現在仍連線或逐顆有效健康的證明；記錄行可能重用同一封訊息，固定值也可能只是靜止。仍需逐腳已知角度／方向測試確認scale、zero、sign與凍結問題。

## 4. Mapping、mask 與基準

| policy index | 腳 | main topic field／joint | ABAD action index／field／joint |
|---:|---|---|---|
| 0 | RF→R1 | r1 / Revolute_15 | 6 / sr1 / Revolute_14 |
| 1 | RM→R2 | r2 / Revolute_7 | 7 / sr2 / Revolute_6 |
| 2 | RR→R3 | r3 / Revolute_12 | 8 / sr3 / Revolute_11 |
| 3 | LF→L1 | l1 / Revolute_18 | 9 / sl1 / Revolute_17 |
| 4 | LM→L2 | l2 / Revolute_23 | 10 / sl2 / Revolute_22 |
| 5 | LR→L3 | l3 / Revolute_24 | 11 / sl3 / Revolute_21 |

軟體證據：原生 `MotorStateStamped.msg`／`MotorCmdStamped.msg`、Bridge gRPC逐欄轉送、既有 backend 的 `POLICY_TO_RINBO_LEGS`／`POLICY_ABAD_INDEX_BY_RINBO_SERVO` 與 `redrhex_contract.py`；還欠實體線束與encoder逐腳確認，不能只靠註解宣稱硬體mapping驗證完。

唯一設定來源 `/home/jetson/redrhex_site/rinbo_fsm_disabled_leg.yaml`，頂層 `disabled_legs` 經原生工具產生 `hardware.disabled_legs`。本次唯讀讀回 revision15，SHA `5866b8ee7bb6a7733c0757fb0d7dd35995a1f78e3a5ec4defe6507c130c13129`，L3 屏蔽。程式按此檔讀取，不另設RL名單。檔案變更使 shadow 的舊 snapshot 失效，重做prepare／history；無效設定拒絕讀取，不回退enable-all。

原生 `disabled_legs.hpp` 最終邊界清掉該 main 的enable／PWM／方向／reset。`ServoCmd` 只有position，`MotorCmdStamped` 只有全域servo_control_mode。因此**本機原生屏蔽是main-only；連著的ABAD仍可能被全域servo控制**。原生Standing自己也輸出這項限制。需要既有且經確認的物理隔離，或實作／驗證每腳servo停用介面，才能說整腳不動。新decoder在離線結果提供獨立`abad_enable`，但當前訊息無處傳它；這正是RLStart拒絕的原因之一。將target改0、改當前角度，或僅raw action歸0，都不能滿足整腳停用。

停用輸出不代表停用觀測：若L3 encoder正常，新路徑仍保留真值；若壞了，樣本無效，需要帶相同缺測規則重訓，不能臨時補名義站姿。五腿輸出mask也不等於模型會五腿穩定行走。

完整162項[baseline→有效磁碟參數→RL對照](diagnostics/sim2real_20260911/baseline-runtime-rl.md)及[JSON](diagnostics/sim2real_20260911/baseline-runtime-rl.json)。本次參數差異為0；原有7個來源及4個執行檔hash差異獨立記錄，不重建基準。沒有在跑的原生controller，所以effective runtime欄明寫unavailable。

| 原生層 | 沿用值與語意 |
|---|---|
| Cali／Standing | KP .35、KD .002、K_FF .02，PWM500；5ms速度濾波，摩擦0 |
| Standing完成／保持 | 到位1000counts、settle0；保持cap300、保留阻尼 |
| Tripod | .38/.003/.005，PWM3300，8秒起步、8→1，額外slew關閉 |
| 供電與通信 | 18–42V／5筆；腿電流5A／25筆；motor stale .25s、power .5s、native arbiter／ACK不變 |

原生是位置PD＋速度前饋，沒有Ki：`PWM = KP×位置誤差counts + KD×(目標速度−回授速度)counts/s + K_FF×目標速度 + 摩擦項`。KP單位PWM/counts，KD與K_FF單位PWM/(counts/s)。`native_target.cpp`直接包含同一份`motion_effort.hpp`、`control_velocity.hpp`；速度先以已測signed rad/count轉counts/s，再按dt積分目標位置，交接目標以當前多圈counts起始。此離線候選使用明確選定的Tripod envelope，沒有在Standing上偷套3300。正式原生RL transport還沒接入，因此不宣稱新loop已在硬體驗證。

## 5. 首次使用：全部在 Orin 終端

即使終端視窗開在Windows，SSH登入後下列命令仍是**在Orin執行**。Windows原生面板繼續使用既有連線設定，不新增另一套mask。

```bash
cd /home/jetson/rinbo_ros_ws
source /opt/ros/humble/setup.bash
source /home/jetson/rinbo_ros_ws/install/setup.bash
export ROS_DOMAIN_ID=99
python3 tools/sim2real_cli.py status
python3 tools/sim2real_cli.py native CheckConnection
```

native工具從`~/.local/state/rinbo_control/settings.json`讀取現有sbRIO與Orin位址。必要時可明確加`--sbrio-ip ... --orin-ip ... --domain ...`；不依文件的舊IP猜測。`CheckConnection`唯讀且不啟動服務。若`controller_unavailable`，使用你原本Windows面板的Communications入口；不要另外開第二個Bridge。

第一次或換檔案才重做模型核對；日常不需要每次重跑所有測試：

```bash
python3 tools/sim2real_cli.py inspect --output /tmp/legacy56-model-check.json
python3 -m tools.sim2real.verify
```

成功：模型report的loadable=true，其餘驗證狀態仍依證據為false。baseline check exit2若僅列已記錄的code hash差異，按文件審查，不能改基準hash消音。

## 6. 現場日常原生流程

**以下命令會操作設備，只在現場有人照看時執行。** 在Windows既有面板按同名按鈕亦可。每一步等ReadLogs／CheckConnection顯示原生完成，再做下一步；`started`不是`completed`。

```bash
# Orin：首次進入這個terminal先完成上一節source。
python3 tools/sim2real_cli.py native Communications
python3 tools/sim2real_cli.py native CheckConnection
python3 tools/sim2real_cli.py native PowerOn
python3 tools/sim2real_cli.py native Calibration
python3 tools/sim2real_cli.py native ReadLogs
# 等 Calibration DONE、乾淨退出，依原生完成紀錄判定。
python3 tools/sim2real_cli.py native Standing
python3 tools/sim2real_cli.py native ReadLogs
# 等 STANDING HANDOFF READY／原生完成紀錄；保留原生保持語意。
python3 tools/sim2real_cli.py native Tripod
# 現場確認運動；完成後正常停止Tripod：
python3 tools/sim2real_cli.py native StopMotion
python3 tools/sim2real_cli.py native CheckConnection
# 確認停止完成／回讀與動力保留，再重新Calibration、Standing：
python3 tools/sim2real_cli.py native Calibration
python3 tools/sim2real_cli.py native ReadLogs
python3 tools/sim2real_cli.py native Standing
python3 tools/sim2real_cli.py native ReadLogs
```

失敗時先看reason、power readiness、mask revision、當次operation id與ACK，不重啟Bridge掩蓋fault，不復活舊完成紀錄。`StopMotion`沿用正常動作收尾；`Stop`是停止並關電／清理，不能替代上面的動力保留交接。正常Tripod停止有原生2秒減速／5秒期限。

原生流程進到第二次Standing後，**目前可接下節的唯讀shadow；不可宣稱已完成Standing→RL motor authority**。舊`enable_motors`可能啟動自己的INIT_STAND，不要用它接管本次流程。

## 7. 載入、shadow、前進命令與停止

目前直接可用，不必重載面板：

```bash
# Orin，terminal A：準備CPU模型。結果僅是診斷。
python3 tools/sim2real_cli.py inspect --output /tmp/legacy56-prepared.json
# 原始12通道記錄；filename必須新建，避免覆蓋證據。
python3 tools/sim2real_cli.py shadow --duration 30 --output /tmp/encoder-shadow-01.jsonl
python3 -m tools.sim2real.analyze_feedback /tmp/encoder-shadow-01.jsonl --output /tmp/encoder-shadow-01-summary.json
```

沒有`--calibration`時，只保存raw counts，不擅自換算rad。成功收到資料會列通道範圍與seq；沒有資料顯示`no_live_feedback`。靜止時數值不變不等於encoder壞了，也不等於它正常。

待實測校正填好後，才能跑由encoder建立的56維具名假設推論：

```bash
# Orin，terminal A；此檔由現場量測後建立，交付的是同名template，不是已完成的校正。
python3 tools/sim2real_cli.py shadow --duration 30 \
  --calibration /home/jetson/redrhex_models/calibration-measured.json \
  --assumption upright_negative_y --output /tmp/legacy56-shadow-02.jsonl
# Orin，terminal B；必須同樣source ROS/setup，ROS_DOMAIN_ID=99。
python3 tools/sim2real_cli.py forward --vx 0.22 --duration 10
```

forward以20Hz送往**`/redrhex/shadow/cmd_vel`**，最多60秒、預設10秒；會處理Ctrl+C、SIGTERM、SSH的SIGHUP並結束重發，最後送0。這個topic只給shadow，不會動機器人。觀測與診斷讀同一command snapshot，0.25秒過期後為invalid／0。資料列顯示`policy_computing`、`raw_action`、`clip_fraction`、`command.age_s`、`assumption`、mask與`motor_authority=false`。shadow按telemetry到達頻率推論，phase按經過時間構造，並未宣稱重現訓練時鐘或完整閉迴路。

`.22 m/s`只是歷史stage5的取樣範圍下緣；不是已測底盤速度。舊mode gate是`vx>0.10`，`.10`仍OTHER，`.05`也不是FWD。`.20`可作數值診斷，但不把它當當次模型已驗證的指令。啟動RL不自動產生forward。

| 操作 | 實際效果 |
|---|---|
| Ctrl+C shadow／forward | 結束這個唯讀／診斷命令程序，不代表停止其他原生Standing或Tripod |
| `native StopMotion` | 原生正常停止與回讀，是否有動作／動力狀態依原生判定 |
| `native EmergencyStop` | 原生真正急停與關電／鎖定流程 |
| `native ResetEmergency` | 沿用原生確認／復歸；不能用`/estop=false`替代 |
| `native Stop` | 原生停止、關電及工作階段清理 |

```bash
# Orin：需要真正停止原生設備時，使用明確原生操作。
python3 tools/sim2real_cli.py native StopMotion
# 緊急狀況：
python3 tools/sim2real_cli.py native EmergencyStop
# 排除原因後，依原生提示：
python3 tools/sim2real_cli.py native ResetEmergency
```

舊`/cmd_vel` Twist的單位仍是linear.x/vy m/s、angular.z rad/s，但本次**没有開放實機RL的publisher工具**，因為接收／原生輸出鏈路未完成。不要把上面的shadow topic改成`/cmd_vel`就當部署完成。已修復舊RL controller的外部命令過期／零命令停止及measured ABAD更新路徑；這不使舊backend成為合格native transport。

## 8. 已發布版本與rollback

已發布至 ROS install 並實際載入；下面的安裝命令留供以後更新使用，現在不需再執行。發布時修正了 RLPrepare 誤用狀態目錄的錯誤，並補上面板入口測試。原始失敗及修正後回讀均保留在 [publication](diagnostics/sim2real_20260911/publication/runtime-summary.json)。安裝包是來源／證據與訓練材料副本，不要直接解壓覆蓋目前工作區。

`tools/rslip_panel_server.sh` 現在優先載入 install；原入口優先載入 src，會使安裝檔 rollback 無法影響服務。其他面板模組逐檔確認與來源一致。未來更改 src 後須安裝、再於空閒時切換服務；磁碟版本不代表執行中版本。

以下由現場操作者於**原生Stop完成、錄製已適當收尾、其他控制終端已退出後**執行。安裝器不自動停止／啟動服務，會拒絕仍在跑的控制器。

```bash
# Orin：先預覽，沒有任何設備動作。
cd /home/jetson/rinbo_ros_ws
python3 tools/deploy_sim2real.py
# 現場維護：先完成原生Stop，讀回completed，退出原生console。
python3 tools/sim2real_cli.py native Stop
python3 tools/sim2real_cli.py native CheckConnection
# 只有確認上述原生收尾完成後，停止惰性面板服務以更新Python檔。
systemctl --user stop rinbo-panel.service
python3 tools/deploy_sim2real.py --apply
# 記下工具輸出的backup目錄，再由操作者啟用面板：
systemctl --user start rinbo-panel.service
python3 tools/sim2real_cli.py native CheckConnection
python3 tools/sim2real_cli.py native RLPrepare
python3 tools/sim2real_cli.py native RLStatus
python3 tools/sim2real_cli.py native RLStart
```

預期版本v6；RLPrepare completed只代表CPU診斷，resident_policy_loaded=false。RLStart目前rejected並列原因，沒有writer、沒有Standing交接。RLNormalStop在本版回覆RL未啟動，不干擾原生Standing／Tripod。舊v5不識別RL指令時會回unsupported，屬於「尚未載入新服務」而非ONNX壞掉。

需回復時，先同樣完成原生Stop與停止面板，在Orin執行（將BACKUP替換成安裝時實際輸出的目錄）：

```bash
python3 tools/deploy_sim2real.py --rollback /home/jetson/.local/state/rinbo-deploy-backups/BACKUP --apply
systemctl --user start rinbo-panel.service
python3 tools/sim2real_cli.py native CheckConnection
python3 tools/parameter_baseline.py check
```

rollback只還原對應安裝的五份Python檔；對已被後續修改的安裝檔拒絕覆蓋。保留新的 install 啟動入口，才能載入還原的版本。模型庫／baseline不回退；不改revision、成功紀錄或既有動作參數。

本次先發布再修正入口，共有兩次安裝。若要回到發布前 v5，須先完成原生 Stop、退出控制終端並停止面板，然後**依下列順序完成兩次 rollback，最後才啟動面板**：

```bash
# Orin；面板服務已停止且沒有動作程序。
python3 tools/deploy_sim2real.py --rollback /home/jetson/.local/state/rinbo-deploy-backups/sim2real-20260911-221055 --apply
python3 tools/deploy_sim2real.py --rollback /home/jetson/.local/state/rinbo-deploy-backups/sim2real-20260911-220934 --apply
systemctl --user start rinbo-panel.service
python3 tools/sim2real_cli.py native CheckConnection
```

## 9. encoder-only 訓練／匯出路線

這是**另一顆尚未訓練的actor**：`encoder_history float32 [1,32,30] + command float32 [1,3] → actions float32 [1,12]`。125Hz、H32是本次新契約的共同候選設計，並非已追回legacy權重的rate；要改H／rate必须train與runtime一起改。

每幀sin6/cos6/main velocity6/ABAD實測position6/velocity6；新契約明定main velocity÷2π、ABAD position÷.61096。history從舊到新，不用未來樣本補過去、不補出假的32筆有效資料。重置／缺漏重新累積。actor只看這些訊號與command；critic另外看模擬機身真實狀態來學習評分。重用upstream V2的通用causal TCN／normalizer類別，**沒有重用V2的36維IMU observation或其權重**。

本版採asymmetric PPO從頭訓練，沒有拿飽和的legacy模型當teacher。新decoder是有界main速度6＋ABAD位置6，沒有依賴缺失gravity的legacy mode/CPG。main原生PD／前饋以同一C++原碼執行；把PWM轉模擬扭矩／電流必須有量測係數和有效工作範圍。ABAD採已量得的伺服響應及力矩限值，不沿用8Nm／1000counts/rad的未驗證舊假設。

### 必備資料（缺一項不冒充可訓練）

- 可用Isaac Lab／相容NVIDIA GPU的訓練電腦；本機`isaaclab`不存在。
- 完整USD及引用資產樹、USD SHA、實測native Standing時12關節姿態；不能默默改成legacy ±π/4。
- `calibration-measured.json`：從[校正範本](../training/encoder_only/calibration.template.json)填入12通道實測值，帶證據路徑與revision。
- [assets範本](../training/encoder_only/assets.template.json)：PWM→Nm／A量測、主速度範圍、ABAD中心／範圍／剛性／阻尼／力矩上限、encoder噪音／延遲、實測feedback Hz、供電、disabled servo物理機制。
- native site snapshot與`rinbo_legs status --json`的有效值，两者hash／revision一致。本次[site副本](diagnostics/sim2real_20260911/site-snapshot.yaml)和[effective](diagnostics/sim2real_20260911/native-effective.json)可作版本起點，正式訓練須核對當時現場仍一致。

PWM→扭矩／電流線性係數只是此candidate支持的辨識模型，若實測顯著非線性，先擴充共享致動器模型及驗證，不能硬填平均值宣稱全範圍匹配。候選feedback250Hz、policy125Hz；若實際回授率不同，需共同改前處理／訓練節奏。訓練模擬有原生電流25筆門檻及同mask，但真實通訊失聯／ACK／供電突變仍由原生transport驗證，不能由模擬通過代替。

### 訓練電腦命令

先在**訓練電腦**啟用你已安裝且可運行Isaac Lab的Python環境。將交付包解壓成`~/rinbo_sim2real_candidate`，把完整USD／量測檔放到同機可讀位置。以下clone固定歷史程式供新adapter使用，不改Orin控制repo：

```bash
# 訓練電腦；Isaac Lab的Python環境已啟用。
cd ~
git clone https://github.com/Big-Hero-Hex/RedRHex.git redrhex-training-fbcde81
cd ~/redrhex-training-fbcde81
git checkout --detach fbcde81f97c999140718f4f7e215bf61ba6826dc
python -m pip install -e source/RedRhex
cd ~/rinbo_sim2real_candidate
python -c "import isaaclab, torch; print(torch.__version__, torch.cuda.is_available())"
c++ -std=c++17 -O2 -fPIC -shared -I src/rinbo_fsm/src \
  training/encoder_only/native_target.cpp -o training/encoder_only/libnative_target.so
python -m pytest -q tests/sim2real/test_training_and_admission.py -k 'encoder_actor or ppo_update or random_checkpoint'
# 將assets.template.json复制成assets-measured.json，填入量測檔絕對路徑及數值。
python -m training.encoder_only.train --assets training/encoder_only/assets-measured.json \
  --output runs/encoder-only-v1 --iterations 1500 --num-envs 16 --device cuda:0 --headless
python -m training.encoder_only.export \
  --checkpoint runs/encoder-only-v1/checkpoint-001500.pt --output models/encoder-only-v1-export
python -m training.encoder_only.evaluate --assets training/encoder_only/assets-measured.json \
  --bundle models/encoder-only-v1-export --output runs/encoder-only-v1/evaluation.json \
  --seconds 10 --trials 5 --device cuda:0 --headless
```

export輸出checkpoint SHA、模型 SHA、contract、mask／baseline／calibration／assets SHA與50組Torch/ONNX合成parity；保持`motor_eligible=false`。評估記錄world displacement、跌倒、PWM飽和、非零action下command停止後的速度。其forward投影方向需依實測frame確認；不是只看encoder轉動。Isaac adapter本機只做語法／共用核心檢查，未跑過SimulationApp，訓練工作站的首次整合與閉迴路驗證仍待完成；不能把這份可執行候選當作已實測成功的train recipe。

正式驗收需至少5次相同mask、無IMU、相同前處理／延遲／噪音／包絡的閉迴路，前進方向正確、每次位移可重複、無跌倒、飽和未持續主導輸出，停止後在原生期限內有disabled/ACK。實際前進距離／允許偏差應由現場場地需求訂定，未在本次虛構門檻或成果。

## 10. 以後換模型、改observation、加IMU

1. 每次export建立新目錄，先核對SHA／manifest，不能覆蓋原來policy.onnx。legacy56與encoder-only用各自adapter，shape相同也不代表語意相同。
2. Orin先離線驗證新encoder模型，可使用真實回放NPZ，key為`encoder_history float32 [N,32,30]`與`command float32 [N,3]`：

```bash
# Orin，從workspace root執行。
python3 -m training.encoder_only.check_bundle \
  --bundle /home/jetson/redrhex_models/encoder-only-v1-export \
  --replay /home/jetson/redrhex_models/encoder-replay.npz --output /tmp/encoder-actions.npz
```

3. 本次尚無合格新權重，因此上述bundle／replay需完成真實訓練／錄製後產生；指令不會自己創造合格policy。原生active路徑不會被這個指令切換。
4. 改輸入需一起改training、export、manifest、runtime與parity。直接刪56維前9欄會讓第一層shape錯；補常數不等於舊模型學會忽略它。原始0通過embedded normalizer未必是normalized0。
5. 若要新增validity mask，也要一起訓練／export。感測壞腳可否補值由訓練缺測規則決定，不是motor mask自動決定。
6. 將來IMU先確認mount、axis、body frame、source age與bias。gyro能支援角速度、融合結果能支援gravity；仍不能直接提供無漂移base linear velocity。採新contract或重訓／驗證既有56維路線，不改欄位讓面板變綠。

## 11. 現場驗收及尚缺工作

先用第7節raw recorder記錄；不要啟第二個motor writer。既有`rinbo_data_recorder`是原生arbiter已允許的純observer，其他未知controller仍拒絕。

| 階段 | 操作者確認／保存的證據 |
|---|---|
| 靜態 | 12欄seq/time、各通道合理值；設備與線束名稱、比例／sign／zero、校正revision |
| 架空 | 每隻enabled main與ABAD確有正確encoder反應；原生disabled腳的main停用；ABAD獨立停用或物理隔離證據 |
| 控制鏈 | 真正RL writer仍待完成；完成後保存Standing釋放、epoch、controller identity、command seq與ACK/rearm，確認只有一個writer |
| 前進採用 | 非零cmd、age<timeout、policy inference seq前進、decoder目標非零、原生PWM及各層clip，對照電流5A／25筆與baseline |
| 正常停止 | cmd停止／Ctrl+C／SSH失聯後，即使residual非零也不能驅動；保存第一fault、disabled輸出及ACK，不只看publish成功 |
| 異常 | sensor stale、推論NaN／卡住、epoch改變、第二writer、SIGINT／crash、EmergencyStop／ResetEmergency；原生通信watchdog保持有效 |
| 限定落地 | 通過前項後，小範圍逐次記錄方向、量尺距離、時間及至少5次重複性；影片與外部量測證明底盤前進 |

工作期間現場曾建立通訊並執行原生Calibration：[中途面板回讀](diagnostics/sim2real_20260911/panel-live-after.json)顯示motor_fresh與六個main角度；已另外唯讀保存[Bridge有效參數](diagnostics/sim2real_20260911/bridge-runtime-parameters.yaml)及[載入執行檔hash](diagnostics/sim2real_20260911/bridge-loaded.json)。第一次連線採樣暴露Humble callback相容問題，已修正並加入隔離ROS測試；修正後現場Bridge已結束，8秒採樣仍無資料。最終面板回到backend_unavailable。沒有取得足以驗證12通道、尤其6個ABAD的現場樣本，不能以中途main角度取代這項驗收。

本次完成的是離線模型／資料／訓練候選與模型診斷API；**還缺**：12路有效現場回授及物理校正、每腳ABAD停用證據／介面、實測致動器模型、可用Isaac訓練執行、合格新权重、閉迴路模擬，以及原生RL writer／Standing交接與全套ACK異常退出整合。原生Cali／Standing／Tripod的舊測試通過，不能拿來當新增RL交接測試通過。

[測試與結果](diagnostics/sim2real_20260911/verification.json)、[原版常駐讀回](diagnostics/sim2real_20260911/panel-live-before.json)、[唯讀感測結果](diagnostics/sim2real_20260911/feedback-readonly.jsonl)、[歷史decoder差異](diagnostics/sim2real_20260911/archived-decoder-parity.json)供審查。未完成項目要繼續工程整合，不能靠變更mask、提高PWM、填fake IMU或跳過artifact gate完成。
