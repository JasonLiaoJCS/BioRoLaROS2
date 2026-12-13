# Orin SSH：Standing → Policy → 前進

本版 **SSH 控制台 v5／原生服務 v7 以上** 已加入馬達接管。適用你確認的**機身固定、腳離地、L3 ABAD 已獨立斷電**實驗。不是落地行走驗收。

在 VS Code 的 Orin SSH 終端：

```bash
cd /home/jetson/rinbo_ros_ws
./robot.sh
```

舊選單先按 `b` 再重新執行。一次選一項，等完成再繼續。

| 步驟 | 選單 | 成功畫面／作用 |
|---|---|---|
| 建立 sbRIO、Orin、ROS Bridge 通訊 | **1** | 通訊就緒；不用另開 Bridge |
| 開動力 | **2** | 動力已開啟 |
| Calibration | **3** | 校正完成 |
| Standing | **4** | 站立就緒，保持中 |
| 練 Tripod（需要時） | **5** | 開始行走；**s** 正常停止，保留動力 |
| Tripod 後重新準備 | **3 → 4** | 逐項等校正、站立完成 |
| 檢查已放好的 ONNX（可選） | **check** | CPU 診斷完成，尚未接管 |
| **讓 Policy 接管** | **6** | **RL 接管就緒**；此時還沒送前進命令 |
| **持續前進命令** | **7** | Enter 採用 **vx=0.20、10 秒**；每秒送 20 次 |
| 停 RL，保留動力 | **stop-rl** 或 **s** | 原生減速、停用输出、確認回讀；10 秒結束也會自動正常停 RL |
| 關電 | **x** | 停止並關電 |

**最短路徑：`1 → 2 → 3 → 4 → 6 → 7`。已經 Standing 保持中就從 6 開始。**

v4 已重新編號，**x 關電**；舊 8～30 數字入口停用。看到 `POLICY READY`、控制權 `True`、`vx=0`，就是接管成功、等待命令，**下一步按 7**。新版面板重按 6 會先查詢現有接管，提示下一步；不另開控制程序。若原生服務仍回報「requires current native Standing」，先按 **ps**；原 Policy 仍就緒就直接 **7**，不用重建通訊或校正。

- 前進期間 **Q／空白／Esc／Ctrl+C**：停止並關電。SSH 掉線或命令停止更新超過 **0.25 秒**，原生控制器自行停用輸出。
- **ps** 看實際控制權、模型、前進命令、飽和比例；**log** 看第一個失敗原因；**d** 看 encoder／電流回讀。
- 正常停 RL 後，重新 **4 → 6 → 7**。若保護停機已使校正失效，依原因重新 **3 → 4**；急停則先 **reset** 復歸。
- 前 8 秒會平順起步；不要把剛開始的小輸出當成沒有接管。
- `vx=0.20` 是給模型的前進要求，**不是實測底盤速度**。本版只接受前進 `0.10 < vx ≤ 0.45`；不開放側移或轉向。

## 模型放哪裡

新模型放 `/home/jetson/redrhex_models/incoming/`，面板輸入 **models** 匯入與選用。6 會載入目前選用的版本。完整步驟見 [換模型教學](POLICY_MODELS_QUICKSTART.md)。

未另選版本時，沿用原本這顆，不用再上傳：

```text
/home/jetson/redrhex_models/legacy-20260618-fbcde81/policy.onnx
```

SHA256：`972cbaaefaa7213f38aeff5ea88e20a18b028bda1d025cb84d5e2b75e312b9bf`。

check 是一次性診斷；6 啟動持續推論，經原生 ACK 才顯示接管就緒；7 才送前進命令。換頁 `p` 不會啟動。

## 這版實際控制什麼

```text
原生 encoder → 架空觀測 → ONNX → 原始動作解碼
→ 主輪速度目標 → 原生 counts PD／PWM／保護 → 原生屏蔽 → Bridge
```

使用 profile `legacy56-rig-relative`：主輪以本次 Standing 回讀為相對起點，固定機身姿態採負 Y 重力假設，ABAD 保留原本站立伺服目標。ABAD 角度在模型內採固定假設；ps 同時保留 ABAD 原始 counts，**不宣稱假設值是實測角度**。不重新執行舊 RL 的 INIT_STAND。

軟體屏蔽只讀原生設定。L3 主輪在最終輸出強制停用；L3 ABAD 沿用你確認的獨立斷電。全域伺服介面不能獨立停用單腳；若增加其他屏蔽腳，本版會要求相應物理隔離證據，不能假裝已停用。

這顆模型在目前診斷輸入仍有 action 飽和，尚無配套 checkpoint／落地模擬驗證。可以練接管與架空反應，不能據此認定五腿已能穩定往前走。角度量測 measure 保留為工具，**不是這個架空流程的必做步驟**。

## 不用選單的前進命令

另一個 Orin SSH 終端，在 6 已接管後：

```bash
cd /home/jetson/rinbo_ros_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=99
python3 tools/sim2real_cli.py rig-forward --vx 0.20 --duration 10
```

既有 `forward` 子命令仍是 shadow 診斷；**實機架空用 `rig-forward`**。不要把 shadow 當成已送馬達命令。

## 以後換 Policy

**放入 incoming → models → 1 匯入 → 選用 → 6 接管 → 7 前進**。原 Policy 還在運行時先 s 停妥，再 4 → 6 → 7；不用修改程式碼。models → 2 可以切回舊版。

目前支援相同 RedRhex 觀測／動作格式。ONNX 自帶相容格式標記時可直接匯入；否則需要訓練端的同名 `.policy.json`。檔案範本、資料夾與相容條件見 [換模型教學](POLICY_MODELS_QUICKSTART.md)。

訓練同樣讀原生屏蔽 snapshot，不能把 L3 在訓練裡重新啟用。encoder-only 訓練／匯出包見 [SIM2REAL_ENCODER_ONLY_20260911.md](SIM2REAL_ENCODER_ONLY_20260911.md)。接管工程與保護測試見 [NATIVE_POLICY_IMPLEMENTATION.md](NATIVE_POLICY_IMPLEMENTATION.md)。
