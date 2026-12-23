# SSH 完整指令表

日常操作先看 [操作說明書](ROBOT_TERMINAL_QUICKSTART.md)，面板內輸入 `h` 可看短教學。

## 整機動作與全域停止

| 指令 | 功能 | 保留的文字指令 |
|---|---|---|
| `1` | 建立／整理通訊 | `connect`、`通訊` |
| `2` | 開啟動力 | `on`、`動力` |
| `3` | Calibration | `cali`、`calibration`、`校正` |
| `4` | Standing | `stand`、`standing`、`站立` |
| `ready` | 確認一次後依序做通訊、動力、校正、站立；失敗就停，不重試 | `準備`、`一鍵準備` |
| `3 d`、`4 d` | 校正、站立並雙端錄製；`y` 只錄 Orin，`n` 不錄 | `cali d`、`stand d` |
| `legcheck` | 最近一場雙端錄製中，各腳有沒有倒轉（只讀檔案） | `健檢` |
| `5` | Tripod | `tripod` |
| `6` | Policy 接管 | `takeover` |
| `7` | Policy 前進 | `forward` |
| `s` | 正常停動作，保留動力 | `stopmotion`、`停動作` |
| `stop-rl` | 原生 RL 正常停止 | — |
| `x` | 停止並關電 | `off`、`stop`、`關電` |
| `e` | 急停 | `estop`、`急停` |
| `reset` | 急停復歸 | `reset-estop` |
| `q`、`0` | 停止、關電、離開面板 | — |
| `b` | 只離開面板 | `detach` |

接線頁輸入 1～6 只選腳，回整機用 `g`。舊版 8～30 的裸數字已停用；使用下列命名入口。編輯工具內有自己的數字選單，依當頁提示操作。

## 逐腳（m／mmore）

| 指令 | 功能 |
|---|---|
| `do`／`go L2 v 10` | 設定本次動作後執行，或直接指定單腳動作；可能需要校正。 |
| `fav` | 選收藏編號後執行，保留目前計畫。 |
| `m1` | 編輯腳位與動作：小轉一下、移到角度、速度旋轉、相位旋轉 |
| `m2`／`go` | 檢查並執行逐腳計畫 |
| `m3` | 載入常用小角度／低速範例 |
| `m4` | 動作收藏：儲存、載入、刪除 |
| `m5` | 快速調整：反轉、半速、倍速、複製 |
| `m6` | 復原本次開啟後的上一次計畫，最多 20 次 |
| `m7` | 調整計畫出力上限 |
| `m9` | 計畫出力、速度、加速度限制 |
| `m8` | 現場模式／一般模式；現場模式 m2 可直接開始動作 |
| `m0`／`r` | 載入入門預設，尚未執行 |
| `plan` | 查看完整計畫，尚未執行 |
| `help-manual` | 四種動作、收藏與快捷輸入的完整解釋 |

快捷輸入保留：`L2 +5`、`L2 v 10`、`L2 a 90`、`L2 p 180 10`、`time 5`、`pwm 30`、`speed 20`、`acc 20`。只改計畫，`m2` 才執行。

## RL／模型（p／pmore）

| 指令 | 功能 |
|---|---|
| `models`／`模型` | 模型庫：1 匯入、2 切換版本、3 CPU 檢查、4 Sim2Real 報告、0 返回 |
| `check`／`check-policy` | CPU 模型診斷，不取得馬達控制權 |
| `ps`／`policy-status` | 當前控制權、實際載入與下次選用模型 |
| `measure` | Encoder 角度量測：記點、查看、重測，不轉動馬達 |

## 設定與查詢

| 指令 | 功能 |
|---|---|
| `c1` | sbRIO／Orin 網路位址與通訊埠 |
| `c2` | 腳位屏蔽／解除 |
| `c3` | 原生到位／追蹤限制 |
| `d`／`status` | 詳細回讀、服務版本、設定 revision／hash、日誌路徑 |
| `log`／`result` | 最近原生結果、第一原因 |
| `hist`／`history` | 原生操作歷史 |
| `last` | 本終端的完整最近訊息 |

## 導覽與說明（只切畫面）

`main`／`home`／`back`／`整機` 回主頁；`m`／`manual`／`逐腳` 逐腳頁；`p`／`policy`／`rl` RL 頁；`a`／`settings`／`設定` 設定頁；`logs`／`紀錄` 紀錄頁；`mmore` 逐腳進階；`pmore` RL 工具。

`h`／`help`／`?` 教學目錄；`h1` Tripod；`h2` RL；`h3` 換模型；`h4` 逐腳；`h5` 停止與故障；`all` 全部功能。

Enter 單獨使用只更新；查詢／教學看完後 Enter 返回。TTY 終端原地更新畫面，保留 scrollback；重導到檔案時輸出純文字，不加清畫面控制碼。

## 工具箱

在面板輸入 `tools` 開啟分類，或用 `/關鍵字` 搜尋，例如 `/錄製`。輸入畫面上的 t 編號或工具名即可使用，畫面會逐欄詢問參數。每個終端可同時執行一個工具，`tool-log` 查看輸出，`tool-stop` 結束本終端的工具。離開面板會收掉本終端的工具程序。演練模式只顯示對應指令。

| 分類 | 可用功能 |
|---|---|
| `record` 錄製與監看 | `rec-status` 狀態、`rec-start` 具名錄製、`rec-stop` 關檔、`rec-export` 匯出快照、`monitor` 本機網頁、`monitor-lan` 區網網頁 |
| `sensors` 感測器與診斷 | `fault` 馬達／電源快照、`watch` 短時回讀、`bringup` 通訊檢查、`cv7` 讀取 IMU、`imu-align` 量測靜止姿態、`uart` 腳位配置、`health` 主機與網路記錄 |
| `config-tools` 設定與基準 | `site` 完整有效參數、`baseline` 基準比對、`restore-preview` 恢復預覽、`tripod-preview` 步態參數預覽、`heartbeat-preview` 心跳逾時預覽。現場可調的到位／追蹤限制在 `c3` |
| `model-tools` 模型與回放 | `v13-check`、`v13-replay`、`inspect-model` 固定 legacy56 模型、`shadow` 原始編碼器錄製、`shadow-policy` 有校準檔的影子推論、`bridge-hash`、`audit` 原生報告、`compare` 訓練向量比對、`feedback-report` 實驗回讀分析 |

也可以在另一個終端使用。以下只列清單或說明，不啟動工具。

```bash
./robot.sh tools --help
./robot.sh tools rec-start --help
./robot.sh tools v13-replay --help
```

獨立執行工具會保留原程式的完整輸出與結束碼。`baseline` 和 `restore-preview` 回傳 2 表示需要核對比對結果。報告輸出路徑請按實驗命名，已有的報告可能被原工具覆寫。

原生控制與逐腳動作使用主面板；模型匯入與選用在 `models`。完整恢復程序見[參數基準](IMPORTANT_PARAMETER_BASELINE.md)，訓練資料格式見[模型比對說明](SIM2REAL_PARITY_QUICKSTART.md)，舊版錄製交接見[原生記錄器說明](recording/native_recorder_v2.md)。

### 逐軸接線快測

在面板輸入 `w` 或 `接線` 選腳。選好後 `j` 試主腳、`k` 試側擺，`v` 展開進階選項。輸入腳名可換腳，`ok` 和 `看到 SL2` 分別記錄目視相符或實際動的通道。也可在首頁直接輸入 `j L2` 或 `k L2`，或直接輸入 `試 L2 +5`、`abad L2 +20`、`abad L2 到 2565`。輸入 `方向 L2` 教一次外側視角，即可用 `試 L2 順轉 90`。用 `encoder L2`／`encoder SL2` 手動核對回授，`接線結果` 查看本次核對進度。操作條件與回讀判讀見 [逐軸快測](ROBOT_TERMINAL_QUICKSTART.md#換線後單獨測一隻主腳或-abad)。
