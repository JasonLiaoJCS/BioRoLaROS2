# V13 450 維模型：離線整合

分支：`feat/policy-450-observations`。

已將 [Drive 交接包](https://drive.google.com/file/d/1adO3VFyqqLDSKLxCt3EF6euIGn1kFMWC/view)
保存在 `models/v13_d4_2531/`，檔案保持原樣並通過全部 SHA256 校驗。
`tools/sim2real/v13.py` 提供專用推論與歷史管理，`tools/sim2real_cli.py`
提供 CPU 檢查與感測資料離線回放。這些入口不啟動 ROS、不發布馬達命令。
目前尚未接通實機控制；缺少的訊號與校正資料見下表。

## 模型差異

| 項目 | 目前原生 policy | 新 V13 |
| --- | --- | --- |
| 輸入 | `[1,56]` | `[1,450]`，本次 50 維＋前八次 50 維 |
| 輸出 | 12 個動作，另外解碼 | `actions` 六動作、`drive_velocity_rad_s` 六速度 |
| 頻率 | 125 Hz | 60 Hz |
| 關節順序 | R1,R2,R3,L1,L2,L3 | RM,RF,RR,LR,LM,LF |
| 歷史 | 舊版動作延遲 | 新到舊八幀、上一個限幅動作，重置時歸零 |
| 速度觀測縮放 | 除以 2π | 除以 23.4 |
| 步態時鐘 | 原生架高測試的固定時鐘 | 接地回授、起步與相位落後調節 |

模型已包含正規化、限幅、三腳平均與速度解碼；外部不要重複處理。
速度單位是 rad/s（每秒弧度），含模擬關節方向。動作全零仍對應
11.25 rad/s 的前進幅值，不能把零動作當停止命令。

## 重跑驗證

在工作區根目錄執行：

```bash
python3 tools/sim2real_cli.py v13-check
python3 -m pytest -q tests/sim2real/test_v13.py
```

第一個命令檢查模型、交接檔案及 323 組原始網路參考輸出；不改交接包。
第二個命令另檢查每個欄位、跨歷史窗口的資料順序、上一個動作、重置、
無效輸入／輸出與時間戳。CPU 對照是合成資料驗證，不是實機行走驗證。

結果保存在 `docs/diagnostics/policy450_20260914/`。
本機實測 323 組參考輸入通過，動作最大絕對誤差 `1.27852e-5`、
速度最大絕對誤差 `4.81606e-5 rad/s`；新增 22 項離線測試通過。

## 離線感測資料回放

```bash
python3 tools/sim2real_cli.py v13-replay \
  --input /path/to/calibrated-sensors.jsonl \
  --output /tmp/v13-inference.jsonl
```

JSONL 是每行一筆 JSON。輸入每行是一個已對齊的 60 Hz 策略控制步，需包含：

- `timestamp_s`：同一時鐘的秒數，嚴格遞增；相鄰步距為 1/60 秒，允許 0.1 ms 的記錄誤差。
- `leg_order`：`["RM","RF","RR","LR","LM","LF"]`，所有六元素陣列均使用此順序。
- `linear_velocity_native`、`angular_velocity_native`、`gravity_native`：三元素，模擬原生機體座標的線速度、角速度、單位重力方向。
- `drive_angle_rad`、`drive_velocity_rad_s`：六個已校準驅動關節角度與速度。
- `abad_angle_rad`、`abad_velocity_rad_s`：六個 ABAD 側向關節相對靜止角度與速度。
- `command`：本次交接只涵蓋 `[0.5,0,0]`。
- `clock_sin_cos`：經獨立驗證的接地回授時鐘，兩元素 sine/cosine。
- `reset`：可省略；明確重置時為 `true`。資料中斷後須重置，清除歷史與前次動作。

上一個動作由推論器管理，輸入不要另加 `previous_actions`。缺少訊號或非有限值
會拒絕處理；不補零、不插值。輸出保留每步真正的 450 維輸入及兩個命名輸出，
現有輸出檔不會覆寫。回放中途失敗時可能留下已完成的前段記錄；必須以命令成功
結束及回報 `passed: true` 判斷整段是否通過。

## 實機整合仍需的資料

| 新模型所需 | 現有程式證據 | 尚需確認 |
| --- | --- | --- |
| 機身線速度 | 舊 ROS 控制器可接收 `/odom` | 估計器來源、座標系、單位、時間戳與誤差 |
| IMU 角速度／重力 | 舊控制器可接收 `/imu/data` | 實際 publisher、安裝姿態與校正 |
| 驅動與 ABAD 角度／速度 | 舊控制器接收 `/joint_states`；原生 worker 僅收六驅動編碼器 | 六腳對應、零點、齒比、正反向、ABAD 是否真實回饋或固定 |
| 接地修正時鐘 | 交接包有訓練端參考來源 | 六腳接地估計、起步／轉換／相位調節移植與一致性驗證 |
| 原生控制接線 | 現有私有通道為 14 個 double，無上述完整狀態 | 新訊號契約、60 Hz 調度、就緒檢查，之後才能接線 |

僅有訂閱程式不代表現場已發布有效訊號。不可把舊架高測試中的機身／ABAD 假設
直接套入此模型；也不可沿用舊時鐘或只放寬尺寸檢查。原生模型庫與舊 worker
目前仍拒絕此模型，避免誤用 12 動作解碼器。

訓練端保留 `hardware_ready: false`、`nonpromotable: true`。
模型在 16 個重用的模擬情境中均曾低於 8 cm 高度門檻，尚無實機驗證。
本次未修改原生控制參數、現場設定、模型選用、服務或 enable 狀態。
開始前已存在的 L3 與心跳逾時基準差異記錄在 `baseline-before.txt`，不自動恢復。
完成後基準檢查列出的差異與開始前一致。檢查期間另觀察到
`src/rinbo_fsm/src/rinbo_tripod.cpp` 與
`src/rinbo_ros_bridge/src/rinbo_ros_bridge.cpp` 的雜湊變化；本次未編輯這兩支檔案，
也未撤銷其變動。前後核對記錄為 `protected-before.json`、`protected-after.json`。
