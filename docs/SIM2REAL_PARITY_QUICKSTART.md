# Sim2Real：先確認接法，再比對效果

目前接法是 `legacy56-rig-relative`，只用於固定架空。姿態、機身速度、ABAD 角度是固定假設，主腿零位相對 Standing。**不能把它當成已驗證的落地控制器，也不能保證模擬與實體效果一模一樣。**

## 你現在怎麼用

1. `./robot.sh` → `models` → `4`：產生 Sim2Real 報告，不開電、不接管。
2. 在 VS Code 開啟 `~/.local/state/rinbo_control/sim2real-audit.json`。
3. 看 `model_sha256` 確認模型、`saturation_per_channel` 看 12 路 action 是否一直被裁切、`action_influence` 看 RL 是否改變目標速度。這些是合成輸入診斷，不能代替走路驗證。
4. 換模型仍用 `models` → `1` 匯入；檔案放 `~/redrhex_models/incoming/`。詳細步驟見 [換模型](POLICY_MODELS_QUICKSTART.md)。

報告的 `runtime` 可交給訓練電腦核對：56 維輸入順序、兩拍 action 歷史、8 ms 時間步、左右方向、Standing 相對零位、屏蔽腳位、實際原生控制參數與程式雜湊都有列出。它是 Orin 設定快照，不是讓訓練端盲目複製的硬體校正值。

## 電腦端應該對齊什麼

| 項目 | Orin 現況 |
|---|---|
| 模型 | 用 SHA256 比對相同權重；同為 56→12 仍可能語意不同 |
| 輸入 | R1 R2 R3 L1 L2 L3；encoder 有回讀，姿態與 ABAD 是假設 |
| 零位 | 第一筆 encoder 對齊訓練初始 ±45°；不是已量得的 URDF 零位 |
| 方向 | 原始 encoder 左增、右減為前進；換成 Policy 順序後仍保留符號 |
| 時間 | 每次推論使用 0.008 s；vx=0 重設相位和 action 歷史 |
| 輸出 | 步態基礎速度加 RL 修正，再經原生起步／停止、PD、PWM |
| 腳位 | 原生六腳基準全開；報告以當次現場屏蔿名單為準。主腿 encoder 仍進模型；ABAD 供電需獨立核對 |
| 真機差異 | 致動器反應、負載、延遲、噪聲與地面摩擦尚未完成辨識 |

訓練端請依本次報告的 `runtime.disabled_legs` 對齊實際停用條件。若訓練模型需要真實姿態或 ABAD 回饋，必須補齊回饋或重新訓練符合現有感測條件的模型。不能靠任意補零達成等效。

## 用訓練紀錄定位差異

訓練端須獨立輸出下列 NPZ，再複製到 Orin。**預期結果必須來自訓練端；不能用本機 worker 產生答案再宣稱模擬通過。**

`metadata` 是一個 JSON 字串，包含：

```json
{"schema":"rinbo_rig_replay_v1","producer":"training_simulator","training_revision":"填實際版本","profile":"legacy56-rig-relative","model_sha256":"填 ONNX SHA256"}
```

| NPZ 欄位 | 形狀／內容 |
|---|---|
| `native_observation` | N×14：序號、該回合相對秒數、L1 L2 L3 R1 R2 R3 的原始 counts 六路、同順序已濾波 counts/s 六路 |
| `vx` | N：0 或大於 0.1 且不超過 0.45 |
| `episode_start` | N：0/1；第一筆必須為 1，每個新回合重設 adapter |
| `expected_policy_input` | N×56：訓練端實際送進 ONNX 的輸入 |
| `expected_raw_action` | N×12：ONNX 原始輸出，尚未裁切 |
| `expected_raw_target_counts_s` | N×6：訓練端經動作解碼及 counts 轉換的目標，尚未經原生 ramp／PD／PWM／現場腳位屏蔽；順序 L1 L2 L3 R1 R2 R3；vx=0 全零 |

128～20000 筆，包含停止與前進。每回合序號、時間遞增，必須從當時的初始零位開始，不能任意截取中段。輸出用 `numpy.savez`，不要 pickle。訓練端輸入不符合架空假設時，應保留真實差異；不要修改紀錄來湊通過。

在 Orin 執行（只用 CPU、不碰設備）：

```bash
cd /home/jetson/rinbo_ros_ws
python3 tools/sim2real/runtime_audit.py compare \
  --vectors /實際路徑/sim-replay.npz \
  --output /tmp/sim2real-comparison.json
```

退出碼 0＝提供的樣本一致；2＝有計算差異；1＝檔案或格式錯誤。報告會指出第一個不同樣本／通道，輸入差異還會顯示是角度、速度、command 或 action 歷史。容差：輸入 1e-6、action 1e-5、目標 0.02 counts/s；沒有放寬來掩蓋誤差。

這一關檢查輸入→ONNX→解碼→counts 目標。通過後，仍須對照原生輸出紀錄與模擬致動器，量化追蹤、延遲與實際移動；本工具不會將軟體一致改標成物理一致。現有 `training/encoder_only` 是另一套尚未訓練完成的候選格式，不能直接替換此模型。

## 已有真機紀錄怎麼檢查

從 `logs` 找到該次原生 RL 紀錄，使用只含單次 session 的完整日誌：

```bash
python3 tools/sim2real/runtime_audit.py feedback \
  --recording /實際路徑/run-rinbo_policy.log \
  --output /tmp/rl-feedback.json
```

報告列出真正取得控制權的樣本數、各腿實測／目標移動量、追蹤誤差、PWM 到上限次數與第一個錯誤。L3 屏蔽時應看到其 `max_abs_pwm` 為 0。這是已記錄約 10 Hz 的回讀證據，不是每一拍，也不能用 encoder 轉動量冒充機身前進距離。
