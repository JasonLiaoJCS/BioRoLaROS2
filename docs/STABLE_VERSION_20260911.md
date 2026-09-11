# 🟢 穩定版：stable-2026-09-11

**這是使用者於 2026-09-11 指定的「目前比較穩定」版本，作為日後還原的固定保存點。** 使用者已明確要求包含當時全部未提交修改。

| 項目 | 內容 |
|---|---|
| 固定 Git 標籤 | `stable-2026-09-11` |
| 保存分支 | `stable/2026-09-11` |
| GitHub 儲存庫 | `JasonLiaoJCS/BioRoLaROS2` |
| 主要內容 | 本地控制台 v5、Windows 共用原生控制者、Standing 交接與 Bridge 診斷修正，以及全部既有未提交文件、測試和診斷紀錄 |
| 重要參數標準 | `standard_20260909_r15`，保持原有永久基準 |

Git 標籤是指向特定提交的固定名稱。**請勿移動、覆蓋或刪除此標籤**；以後選定另一個穩定版時另建日期標籤。保存分支也應保留，後續開發使用其他分支。

GitHub 上傳完成後，可在儲存庫的 **Tags** 找到 `stable-2026-09-11`，或在分支選單選擇 `stable/2026-09-11`。遠端是否已有此標記，以 `git ls-remote origin refs/tags/stable-2026-09-11` 的實際結果為準；本文件本身不代表已成功上傳。

## 保存範圍與核對結果

此次凍結程式版本，沒有修改控制邏輯或參數，沒有建置、部署、重啟服務、上電或操作機器人。「穩定」是使用者指定的還原點，不表示此次重新完成了所有實機驗證。

- 全部 77 個原有未提交檔案逐一記錄 SHA256（用來核對檔案內容是否一致），見 [保存清單](diagnostics/stable_20260911/snapshot.json)。
- 現場參數檔 SHA256 為 `5866b8ee7bb6a7733c0757fb0d7dd35995a1f78e3a5ec4defe6507c130c13129`，與原始基準一致。
- 基準檢查回傳 2：存在先前修正造成的來源／執行檔差異，未列出參數差異。完整清單見 [保存前檢查](diagnostics/stable_20260911/baseline-before.txt) 與 [保存後檢查](diagnostics/stable_20260911/baseline-after.txt)。未修改固定基準來消除差異。
- 先前修正的測試與限制見 [Standing 修正紀錄](diagnostics/standing_handoff_20260911/summary.json)；其中記錄心跳事件根因尚未完全確認。這些是既有結果，不是本次重新執行的測試。

Git 保存程式、已納管設定與文件。被忽略的 `build/`、`install/`、`log/`，以及工作區外的現場設定、服務、執行狀態與錄製資料，不會因切換 Git 版本而自動還原。永久參數副本仍在 `config/parameter_baselines/standard_20260909_r15/`；不要以舊成功紀錄代替重新校正。

## 日後取得這份穩定版程式

以下會在**新目錄**建立這份程式，不覆寫目前工作區。選一個尚不存在的目錄名稱：

```bash
cd /home/jetson/rinbo_ros_ws
git fetch origin tag stable-2026-09-11
git worktree add --detach /home/jetson/rinbo_ros_ws_stable_20260911 stable-2026-09-11
git -C /home/jetson/rinbo_ros_ws_stable_20260911 describe --tags --exact-match
```

最後一行應顯示 `stable-2026-09-11`。如果本機已有此標籤，沒有網路時可略過 `git fetch`。

這些步驟只取回程式；實際讓機器人使用舊版，還需要在確認設備停止後依該版本的部署流程重建、安裝並核對設定。不要在設備運動中直接更換執行中的版本。需要恢復參數時，另依 [重要參數基準](IMPORTANT_PARAMETER_BASELINE.md) 先預覽、再明確套用，不能把設定 revision 直接退回 15。

## 上傳與遠端核對

有此儲存庫寫入權限的 GitHub 登入後，在原工作區執行：

```bash
git push --atomic origin refs/heads/stable/2026-09-11 refs/tags/stable-2026-09-11
git ls-remote origin refs/heads/stable/2026-09-11 'refs/tags/stable-2026-09-11*'
```

保存分支的提交雜湊應與 `refs/tags/stable-2026-09-11^{}` 相同。這是附註標籤，標籤本身另有雜湊，屬於正常情況。此上傳只新增保存分支與標籤。
