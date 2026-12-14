# 2026-12-14 純 R-SLIP 檔案追軌

## 面板操作

在 Orin 的 ~/rinbo_ros_ws 執行 `./robot.sh --demo` 可純演練。選單每個輸入按 Enter。進入 `g → y` 後，選 `1` 看 mixed606，或 `2` 看純 R-SLIP。選表不啟動。按 `v` 看起始角度，Enter 回速度選單，`up` 回檔案清單。原本的 `track`、`track-cad` 和軌跡首頁的 `run` 保留原用途。

實機只由現場操作員依 [R-Slip實驗操作流程](https://docs.google.com/document/d/1pjiSYoOCuj5KxAScAZF902NAY1NPS5NK/edit?usp=drivesdk&ouid=115227238363833797383&rtpof=true&sd=true) 執行。該文件的多終端手動操作與面板共用同一設備，勿同時啟動第二個 Bridge 或控制程序。以下是面板路徑。

1. 固定架空且防護就位後，在 Orin 執行 `cd ~/rinbo_ros_ws && ./robot.sh`。進 `g`，依序 `1` 通訊、`2` 開啟動力、`3` 校正、`4` 站立。每步等完成。若校正或站立也詢問錄製，按 Enter 略過，讓步態獨立成檔。等 Standing 保持就緒。
2. 每場都從 Standing 保持中進入 `y → 2`。第一場選 `1`（0.1×），第二場選 `2`（0.25×），第三場選 `3`（1×）。可用 `ref 0.1`、`ref 0.25`、`ref 1` 直接選純 R-SLIP，單獨輸入 `ref` 只預覽。每場選 `y` 錄 Orin，或 `d` 加錄 sbRIO。略過或遇到既有錄製會取消新追軌。先確認本場有錄製、方向正確、零點符合實際姿勢、A 組 R1/L2/R3 同時到預期觸地姿勢，B 組 L1/R2/L3 相差半週期，再決定下一場。
3. 正常停止用 `s`，確認已停及錄製已關檔，`b` 退出監看。需要下一場時回 `g`，依面板狀態重新完成站立，若已關電則從通訊、上電與校正重新開始。全速架空驗收後，若依實驗室程序需在全速轉到地面，僅使用已驗證能讓人員遠離轉動部件的下降設備，沿用該場錄製。勿手持運轉中的機器人下架。沒有這項條件就停在架空驗收。參考 [旋轉部件防護原則](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.212)。
4. 正常結束按 `s` 停步，等停妥再按 `x` 停止並關電，確認關電回覆。`b` 單獨使用只離開。任一腳持續反轉、PWM 卡在 ±3300、母線低於 19 V 或起步振盪，立即停止、關閉繼電器並保留資料。異常時用現場獨立急停，面板 `e` 急停、`x` 停止並關電。19 V 是操作員觀察條件，現有電流電壓自動停機未開啟。未驗證 CH7 等於驅動母線。
5. 面板 `i → r` 按時間取回資料。原生錄製在 ~/rinbo_logs/，名稱含 RSLIPref_x0p1、RSLIPref_x0p25 或 RSLIPref_x1 及請求識別碼。實驗結束後將 controller_samples.csv、power_samples.csv、commands.csv、events.csv、metadata.yaml、summary.csv 依既有 xz 格式傳至實驗室 Drive 的 RedRHex_Tripod實機測試/raw_logs，保留原始檔案。

## 比較與驗證

| 項目 | mixed606 | 純 R-SLIP |
|---|---|---|
| 匯入 Orin | 2026-12-04 | 2026-12-14 |
| 來源 | 12/12 使用的 RL 訓練軌跡 | [實驗室主表](https://drive.google.com/drive/folders/1NhaPLY_xTLkDfw_UfEASs43LBUHOKxE9)，無 RL 殘差與轉向修正 |
| 速度範圍，表內前饋 rad/s | 0.38443 至 21.43193 | 0.64535 至 19.76783 |
| 相對 Standing 左前／左中／左後 | +105.40°／−28.44°／+101.93° | +108.64°／−24.26°／+108.64° |
| 相對 Standing 右前／右中／右後 | −33.32°／+101.83°／−25.33° | −24.26°／+108.64°／−24.26° |
| 每圈格數 | 12/12 為 54,984.83，目前 54,984.33 | 54,984.33 |
| 原生錄製 | 沿用既有選擇 | 每次獨立 RSLIPref |

兩表各 473 筆，週期 0.473295198575171 秒。使用目前 Standing 六腳回讀當零，不假設 Standing 和 CAD 或 Cali 重合。按操作員確認保留主表，L1、R2、L3 起步分別多 3.24°、6.81°、6.71°。未使用替代零點表。先以原本 8 秒平滑對位，等到位後再用 8 秒將速度從零線性增加到選定倍率。全速時第 1、4、8 秒 T ratio 約 8、2、1。

舊面板資料庫的 210426、211551 請求均是 mixed606 ×1。兩份 metadata.yaml 的 profile 為 tripod_safety，錄製版為 panel-bac25f4413c8e283。可參照 Git 25fd5c1。舊版 RUNNING 切換那筆仍記 tau=0.055128 和 ratio=8，位置是表首。後續兩場分別 17,968 及 13,506 筆按原始 tau 重算，最大差 0.209、0.151 格，無需另移相位。

程式從 src/rinbo_control/rinbo_control/cycle_file.py 檢查 config/trajectories/ 主表雜湊、依 LF/LM/LR/RF/RM/RR 排序。panel_native.py 把獨立 JSON 計畫以 --cycle-plan 交給 rinbo_tripod。src/rinbo_fsm/src/file_cycle.hpp 的 FileCycle::sample 線性插值，每圈加 2π。保留右側原生符號。未改預設 Tripod、錄製器、增益、PWM 限制、時間、保護或原表。

在 Orin 直接呼叫 C++ 函式，不啟動控制節點。0.1、0.25、1 倍各檢查到速後四圈，按原包 counts × 54984.33 / 54984.83 比較相對位移。新表 34,056 個腳位目標，最大誤差 0.00928 格，另轉 float32 後小於 0.039 格，速度 5,647.48 至 172,988.83 格/秒（原速）。兩組內各三腳完全一致，按半週期交叉插值最大差 0.361 格以內。未額外移相。跨圈左右極限差低於 0.000001 格。

原版在 Orin 的 -O2 測試中，1,000 個精確整圈時刻有 463 個出現無效值。第 9 圈餘差約負 2.22×10⁻¹⁶ 秒，使第一列與自身插值時分母為零。不開最佳化時同樣測試出現 0 次。修正只把負餘差歸零。兩表各三速、六腳各 1,000 圈，檢查邊界前後和本點，共 108,000 點通過。這未證明實機反轉成因，亦未驗證負載下追蹤。

原始驗證輸出與備份位於 ~/rslip_reference_20261214/verification_20261214_225813/。查看 checksums.txt、previous.txt、output.txt、edges.txt、installed-tests.log、install.log。備份在 installed-before 和 backup-fsm。實驗尚未進行。
