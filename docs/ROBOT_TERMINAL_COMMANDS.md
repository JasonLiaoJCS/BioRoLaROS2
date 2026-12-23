# SSH 完整指令表

日常操作先看 [操作說明書](ROBOT_TERMINAL_QUICKSTART.md)，面板內輸入 `h` 可看短教學，`/關鍵字` 可搜尋指令。

整機頁、首頁的 1～7 是整機動作。接線頁的 1～6 只選腳，軌跡頁的數字只選檔案，要回整機請輸入 `g`。舊版 8～30 的裸數字已停用。

下面的表由程式產生，和面板用同一份指令。要修改請改 `src/rinbo_control/rinbo_control/commands.py`，再用 `python3 -m rinbo_control.commands` 重新輸出。

## 停止鍵

選單裡輸入後按 Enter。等待動作、監看步態、看讀值時不用按 Enter。每個畫面意思相同。

| 按鍵 | 結果 |
|---|---|
| `s` | 停動作，保留動力 |
| `x`、空白鍵、Esc | 停止並關電 |
| `e` | 急停並鎖定，排除原因後用 `reset` 復歸 |

`q` 在等待動作時也是停止並關電，在只看讀值的畫面只會返回。選單裡的空白鍵沒有作用。

## 指令

### 整機

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `1` | 建立通訊 | `connect`、`通訊` |
| `2` | 開啟動力 | `on`、`動力` |
| `3` | 校正 | `cali`、`calibration`、`校正` |
| `4` | 站立 | `stand`、`standing`、`站立` |
| `5` | Tripod 三腳步態 | `tripod` |
| `ready` | 確認一次，1 到 4 依序做完，失敗就停 | `準備`、`一鍵準備` |
| `3 d` | 3、4、5 後加 d 雙端錄製，y 只錄 Orin，n 不錄，不再詢問 | — |
| `live` | 監看步態、倍率與停止原因 | `步態監看` |
| `tr` | 設定目標 T ratio，也可輸入 ratio 2 | `設倍率`、`ratio`、`倍率` |
| `u` | 單腳 T ratio 測試，也可輸入 single L2 | `single`、`單腳倍率` |

### 軌跡

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `y` | 選檔案、預覽、播放 | `軌跡` |
| `track 0.1` | 播放 mixed606，數字是速度；只打 track 是預覽 | `preview`、`軌跡預覽` |
| `ref 0.1` | 播放純 R-SLIP；只打 ref 是預覽 | — |
| `track-cad 0.1` | 依實測 CAD 零位播放 mixed606 | — |
| `align` | 儲存 CAD 對照，先用 measure 量角 | — |

### 停止與離開

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `s` | 停動作，保留動力 | `stopmotion`、`停動作` |
| `x` | 停止並關電 | `off`、`stop`、`關電` |
| `e` | 急停 | `estop`、`急停` |
| `reset` | 急停復歸 | `reset-estop` |
| `q` | 關電並離開，會先確認；0 相同 | — |
| `b` | 只離開面板，動作和動力可能繼續 | `detach` |

### 動一隻腳，馬上動

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `w` | 選腳後快測主腳、側擺與接線 | `wire`、`接線` |
| `j L2` | 主腳轉 +5° | — |
| `k L2` | 側擺 +20 刻度 | — |
| `jog L2 +5` | 主腳指定角度，也可用 cw 90、ccw 90 | `試` |
| `abad L2 +20` | 側擺相對刻度；abad L2 to 2565 到指定刻度 | — |
| `dir L2` | 手轉教順時針方向 | `direction`、`方向` |
| `encoder SL2` | 手動核對編碼器通道 | `讀線` |
| `wire-all` | 逐一引導六腳主腳與側擺，每次 Enter 才動 | `全部接線` |
| `wire-status` | 本次接線紀錄 | `接線結果` |

### 多腳計畫，先編再執行

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `m` | 逐腳計畫頁 | `manual`、`逐腳`、`mmore` |
| `m1` | 編輯動作 | — |
| `m2` | 檢查並執行目前計畫 | — |
| `m3` | 常用範例 | — |
| `m4` | 管理收藏 | — |
| `m5` | 反轉、半速、倍速、複製 | — |
| `m6` | 復原上一份計畫 | — |
| `m7` | 只調出力上限 | — |
| `m9` | 出力、速度與加速度上限 | — |
| `m8` | 現場模式，開啟後 m2 直接開始 | — |
| `m0` | 換成入門預設計畫 | — |
| `plan` | 查看完整計畫 | — |
| `do` | 設定後直接執行 | — |
| `fav` | 選收藏後執行 | — |
| `go L2 v 10` | 執行一次，不改計畫 | — |
| `L2 +5` | 只改計畫，不會動；另有 L2 v 10、L2 a 90、L2 p 180 10 | — |
| `time 5` | 只改計畫；另有 pwm 30、speed 20、acc 20 | — |

### 模型

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `p` | RL 頁 | `policy`、`rl` |
| `6` | RL 接管 | `takeover` |
| `7` | RL 前進 | `forward` |
| `stop-rl` | 正常停止 RL | — |
| `models` | 模型匯入、切換與 Sim2Real 報告 | `模型` |
| `check` | 檢查模型 | `check-policy` |
| `ps` | 查看 RL 控制權 | `policy-status` |
| `measure` | 用量角器量 Encoder | — |
| `pmore` | RL 工具頁 | — |

### 讀值，只讀不動

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `counts` | 即時 12 路編碼器 | `encoders`、`讀值`、`編碼器` |
| `fpga` | FPGA 位置、方向、電壓電流與暫存器 | `encoder-view` |
| `d` | 通訊、供電、Hall 與版本 | `status`、`link` |

### 錄製與資料

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `i` | 讀值與錄製頁 | `data`、`資料` |
| `r` | 場次清單：下載、健檢、補取；recent 相同 | `recent`、`最近錄製` |
| `z` | 打包最近一場 | `rec-export` |
| `legcheck` | 最近一場雙端錄製，各腳有沒有倒轉 | `健檢` |
| `rec-start` | 開始具名錄製 | — |
| `rec-status` | 查看錄製進度 | — |
| `rec-stop` | 結束錄製並關檔 | — |
| `sd` | 查 sbRIO SD 卡上的全部場次 | — |
| `fpga-start` | 另存 FPGA 原始資料 | — |
| `fpga-stop` | FPGA 資料關檔 | — |
| `hall-turn` | 架空六腳量一圈，會轉動，需雙端錄製 | — |
| `r3` | R3 單軸診斷的執行方式 | — |

### 設定

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `a` | 設定頁 | `settings`、`設定` |
| `c1` | sbRIO 候選位址，平常會自動找到 | — |
| `c2` | 腳位屏蔽與解除 | — |
| `c3` | 到位與追蹤限制 | — |
| `c4` | 和基準參數比對，只讀 | — |

### 結果與紀錄

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `log` | 最近結果、原因與本次訊息 | `result`、`logs`、`紀錄` |
| `hist` | 較早的操作 | `history` |
| `last` | 本終端完整訊息 | — |

### 工具

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `tools` | 工具箱 | `工具`、`工具箱` |
| `record` | 錄製與網頁監看 | — |
| `sensors` | 感測器與診斷 | — |
| `config-tools` | 設定與基準 | — |
| `model-tools` | 模型分析，少用 | — |
| `tool-log` | 看工具輸出 | — |
| `tool-stop` | 結束本終端工具 | — |

### 頁面與說明

| 輸入 | 功能 | 也可輸入 |
|---|---|---|
| `main` | 首頁 | `home`、`back` |
| `g` | 整機操作 | `整機`、`流程`、`check-link` |
| `more` | 更多功能 | `更多` |
| `up` | 上一層 | `回`、`返回` |
| `h` | 主題教學 | `help`、`?` |
| `help-manual` | 逐腳動作與快捷輸入 | — |
| `all` | 全部指令；輸入 /關鍵字 搜尋 | — |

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

在面板輸入 `w` 或 `接線` 選腳。選好後 `j` 試主腳、`k` 試側擺，`v` 展開進階選項。輸入腳名可換腳，`ok` 和 `看到 SL2` 分別記錄目視相符或實際動的通道。也可在首頁直接輸入 `j L2` 或 `k L2`，或直接輸入 `試 L2 +5`、`abad L2 +20`、`abad L2 到 2565`。輸入 `dir L2` 教一次外側視角，即可用 `試 L2 順轉 90`。用 `encoder L2`／`encoder SL2` 手動核對回授，`接線結果` 查看本次核對進度。操作條件與回讀判讀見 [逐軸快測](ROBOT_TERMINAL_QUICKSTART.md#換線後單獨測一隻主腳或-abad)。
