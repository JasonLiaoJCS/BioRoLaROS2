# Native Policy 接管交付（2026-09-12）

已安裝並確認常駐載入 `panel-local-v7-policy-20260911`，SSH 選單 v3.3。操作見 [最短流程](SIM2REAL_QUICKSTART_ZH_TW.md)。本次只執行離線測試、安裝與空閒服務切換，沒有開電、校正、站立或 RL 實機運動。

## 控制與生命週期

- `RLPrepare`：選用版本的 hash／格式／CPU 推論檢查，不取得馬達權限。
- `RLStart`：要求當前原生 Standing 已保持就緒；先完成 CPU 準備，再釋放 Standing、確認停用輸出，啟動 `rinbo_policy`。
- `MotionSession::Policy`：沿用設定鎖、運動鎖、boot／revision／hash 校正與站立前提，消耗本次 Standing 紀錄，不偽造完成紀錄。
- 原生 C++ 以既有 identity／epoch／sequence／rearm ACK／active ACK 取得權限。確認前不發非零 PWM；確認後等明確前進命令。
- Python ONNX worker 只有私人 socketpair，沒有 ROS node、Bridge 或 motor publisher。原生回讀 → worker 目標 → 原生控制器 → 唯一 `/motor/command` writer。
- `RLCommand` 限定目前 session、原始 monotonic 時戳、嚴格前進範圍。服務不重發命令；推論結果不能延長命令壽命。
- 命令逾時 0.25 秒、推論逾時 0.1 秒、NaN、來源／仲裁異常、回讀失聯、外部設定變更皆停止。舊／未來／重複推論 echo 被拒絕。
- `RLNormalStop`／SIGINT 使用原生 2 秒減速後送停用封包；面板再等真正的新鮮 disabled 回讀及零 writer。急停／關電仍走現行全關 ACK，失聯不依賴模型自己學會停。
- worker 正常退出、崩潰及父程序消失都有回收路徑；原生程序死亡仍由 Bridge 的既有命令 watchdog 處理。

## 架空 profile 與重要參數

profile：`legacy56-rig-relative`，由模型庫選用相容 ONNX，不自動允許落地。

| 項目 | 生效來源與行為 |
|---|---|
| KP／KD／FF、PWM、friction、5ms filter | 直接讀目前 `rinbo_tripod_rslip` 設定；當前 .38／.003／.005、3300、friction 0；counts／counts/s，沒有舊 bench PWM=120 換算 |
| 主輪座標 | 原生 Tripod 54984.83 counts/rev；轉到 raw counts 迴路，右側位置與 PWM 的兩次符號反轉互相抵消 |
| RL 方向（2026-09-14 修正） | 模型與 raw counts 同號：前進 L 增、R 減；q、qdot 與目標轉換不取負。先前誤用 Standing 方向，見 [方向修正紀錄](diagnostics/rl_direction_20260914/README.md) |
| 模型零位 | 本次 Standing 相對原點映射到模型 init q；這是具名架空假設，不是已量得的 Hall→URDF 絕對角度 |
| 54500 | 保留操作者報告；未偷偷替換 Cali／Standing 的 55296 或 Tripod 的 54984.83 |
| 啟動 | RL 以原生 `startup_duration=8s` 平順加入速度目標；前 8 秒為起步 |
| 軌跡 | RL 使用模型 125Hz 解碼；不執行原生 Tripod 多項式及其 8→1 時間軌跡，原 Tripod 程式與設定未改 |
| slew／position error | 讀同一原生設定；當前額外 PWM slew 關閉、有限追蹤誤差警告。非有限值與無法分辨的半圈 encoder 跳變仍停止 |
| 電壓／電流 | 共享已驗證的原生 power guard；18–42V、5A、25 samples，回讀來源與逾時另由原生 guard 檢查 |
| 供電／通訊 | 現行 native source／age／GID／ACK；沒有新增 Bridge、取消 heartbeat 或繞過急停 |
| 機身訊號 | 固定架空、零機身速度／角速度、負 Y gravity 假設；姿態保護仍標 `unavailable` |
| ABAD | 模型使用固定角度假設；實體保持原生 Standing 目標，原始 encoder counts 另存，不冒充已校正弧度 |
| L3 | 唯一軟體 mask 仍是原生設定；最終 main enable=false、PWM=0；ABAD 靠操作者已確認的獨立斷電，非假造 per-leg API |
| 其他屏蔽 | 軟體仍接受原生 mask；若還有未提供物理隔離證據的 masked ABAD，架空啟動拒絕，而非默默重新啟用 |

原生 C++ 最終輸出再檢查回讀／power／control timing、mask 與設定檔變更。模型 action clip 與 native PWM cap 的層次分開；固定模型仍有 action 飽和，狀態明示比例，不能將此視為模型已通過行走驗收。

`POLICY TRACE` 與 session 狀態保留 model profile、命令 age、原始主輪／ABAD counts、相對原點、target counts、target counts/s、PWM、clip fraction 及第一個故障。面板以目前程序存活、session 及新鮮狀態限制 authority 顯示；歷史 ready 檔案不會復活權限。

## 離線驗證

- 9 組原生測試、186 個案例通過：包括新增 target／實際 ROS ACK→PWM→停止案例，以及 Calibration／Standing／Tripod／Manual、仲裁、recorder、設定生命週期回歸。
- 新增原生線路案例覆蓋正常減速、deadman、推論失聯、NaN、motor／power stale、急停、epoch／heartbeat、第二 writer、設定變更。Bridge 是隔離 domain 231 的 ROS mock，沒有 gRPC／硬體。
- 面板 413 個測試通過；另 1 個 feedback 測試在獨立 ROS domain 232 通過，合計 414 個。
- 實際指定 ONNX 的 4 個 worker 測試通過：零命令即使 actions 飽和仍無驅動、有效前進非零且有界、命令檔過期／重播、真實子程序 socketpair 及父端斷線。
- 已由重載後的 v7 服務完成 `RLPrepare` 與 `RLStatus`，確認模型、transport 版本；這是 CPU／狀態驗證，沒有運動。

證據：[diagnostics/native_policy_20260912](diagnostics/native_policy_20260912)。`parameter_baseline.py check` 修改前後仍只有既有 heartbeat 1.0s 對 r15 基準 0.25s 的四筆有效參數差異；本次未修改 site、基準副本或 hash。source／binary hash 差異另列，不為消除差異而回退其他工作。

## 安裝與回復

部署清單及逐檔 hash：[deployment.json](diagnostics/native_policy_20260912/deployment.json)。備份：

```text
/home/jetson/.local/state/rinbo-deploy-backups/native-policy-v1-20260912-000121/
```

如要回復舊服務，先在面板 **4** 確認停止關電，再執行以下 Orin 命令。這只回復安裝產物，不回退 source／設定／校正紀錄：

```bash
cd /home/jetson/rinbo_ros_ws
systemctl --user stop rinbo-panel.service
python3 - <<'PY'
import json, shutil
from pathlib import Path
root=Path('/home/jetson/.local/state/rinbo-deploy-backups/native-policy-v1-20260912-000121')
for row in json.loads((root/'manifest.json').read_text())['files']:
    target=Path(row['installed'])
    if row['backup']:
        temp=target.with_name(target.name+'.rollback.tmp')
        shutil.copy2(row['backup'],temp)
        temp.replace(target)
    else:
        target.unlink(missing_ok=True)
PY
systemctl --user start rinbo-panel.service
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTHONPATH="$PWD/install/rinbo_control/lib/python3.10/site-packages" python3 -m rinbo_control.console
```

最後一行使用備份還原的舊安裝版選單；`robot.sh` 仍指向目前開發 source，不會被回復動作偷偷覆寫。未執行本文件的回復步驟。

2026-09-14 模型庫：worker 在啟動時讀取 `selected-policy.json`、核對獨立版本 hash，完成 CPU 檢查後將實際載入模型寫入本次 session 的 `.model.json`，才送 RLPREADY。運行中改選用只影響下一次。SSH 客戶端也會讀本次 session 身分，兼容尚未重載的 v7 服務；不靠舊服務寫死的模型名稱推斷正在使用哪顆。詳見 [換模型操作](POLICY_MODELS_QUICKSTART.md)。
