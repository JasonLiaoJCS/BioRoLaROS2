# 換 ONNX：放檔 → models 選用 → 6 接管

面板 v5 保留 `models`。舊面板按 **b**，重新 `./robot.sh`；**p** 頁會顯示下次使用的模型。

## 你每次要做的事

1. 在 VS Code SSH 把新檔案放到：

   ```text
   /home/jetson/redrhex_models/incoming/my-policy.onnx
   ```

   檔名自訂，以 `.onnx` 結尾。有配套格式說明時，一起放同名 `my-policy.policy.json`。
2. 面板輸入 **models** → **1 匯入** → 選檔案。檢查通過後，選 **1 選用此模型**，再 **0 返回**。
3. 正常準備 **1 → 2 → 3 → 4**，再 **6 接管 → 7 前進**。已經站立就緒可從 6 開始。7 的兩次 Enter 採用 vx=0.20／10 秒。

若原 Policy 還在執行，**s 停妥 → 4 站立 → 6 重新接管 → 7 前進**。匯入／選用本身不會上電、停動作或替換運行中的模型。

- **ps**：查看本次實際載入的模型，以及下次選用的模型。
- **models → 2**：切換已匯入版本，也能切回原模型。
- **models → 3** 或 **check**：CPU 檢查，不接管馬達。
- **s**：正常停止；**x**：停止並關電。

## 檔案怎麼保存、怎麼載入

```text
~/redrhex_models/
  incoming/                  ← 你放新 ONNX 和配套說明
  library/模型名-hash/
    policy.onnx              ← 匯入後自動保存的獨立版本
    model.json               ← 自動記錄格式、路徑、hash
  selected-policy.json       ← models 自動保存下次選用版本
  legacy-20260618-fbcde81/    ← 原模型保留，可切回
```

你只需要操作 `incoming` 和面板，不必改程式或編輯 `selected-policy.json`。新接管程序會讀取選用紀錄、核對 hash、載入 ONNX；此後保持同一份權重。原生控制服務不用因為每次換模型而重啟。

改同名上傳檔案後要重新匯入；新內容會成為新版本。不要覆蓋 `library` 裡的模型，hash 不符會拒絕啟動。

## 哪些模型可以直接換

目前支援本機已實作的 **RedRhex legacy56-rig-relative**：float32 `[1,56] → [1,12]`、相同觀測／動作解碼、125Hz、內嵌正規化、R1 R2 R3 L1 L2 L3 順序。主輪保留已修正的 L 增／R 減前進方向。原生控制依現場屏蔿名單與保護條件決定各腳輸出。

ONNX 若內嵌以下相容標記，可只上傳一個 `.onnx`：

```text
redrhex.observation_contract = redrhex_obs56_v2_action_lag2
redrhex.action_contract      = redrhex_stage5_residual_v1
redrhex.policy_input_layout  = single_56
redrhex.normalizer           = embedded
```

若沒有內嵌標記，請讓訓練／匯出端提供同名 `.policy.json`。範本已放在 `incoming/policy.template.json`，內容如下：

```json
{
  "schema_version": 1,
  "profile": "legacy56-rig-relative",
  "observation_contract": "redrhex_obs56_v2_action_lag2",
  "action_contract": "redrhex_stage5_residual_v1",
  "input_layout": "single_56",
  "normalizer": "embedded",
  "control_dt_s": 0.008,
  "joint_order": ["R1", "R2", "R3", "L1", "L2", "L3"]
}
```

這是訓練格式聲明；只有實際符合時才能使用，不能替不明模型直接貼標。相同尺寸但不同關節順序、動作意義或正規化的模型，仍需要對應接法。encoder-only/history 模型也不能直接套進此格式。

匯入會檢查格式、hash、32 組有限推論，以及 ONNX 內部是否明示不相容／不可部署。**通過代表可由這套架空接法載入，不代表已會穩定走路。** 現階段仍依既有固定架空條件測試。
