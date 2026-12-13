# R-Slip 新版面板與還原

本次已完成離線回放、Orin 模擬、NI 原生編譯和 SD 合成測試。實體暴轉根因仍待確認。保留現場既有參數、六腳位置、電流電壓監測設定與急停流程。軟體拒絕舊封包不能保證清除 FPGA 先前已保持的輸出。先做以下無動力驗收。

## 驗收和找資料

從 Orin 執行。以下操作都不啟動馬達。最後一項需要已能以 SSH 存取同一台 sbRIO。

```bash
cd ~/rinbo_ros_ws
./robot.sh --check
./robot.sh --demo
./robot.sh recent
./robot.sh sd
```

* 演練時輸入 `i` 看資料頁，`r` 按時間查 Orin，`Enter` 返回。演練不讀取實機 SD 卡。
* 實機面板的測試提示有 `Enter` 略過、`y` 只錄 Orin、`d` 同時錄 Orin 和 sbRIO、`q` 取消。雙端模式會等待底層資料，未確認便取消該次新動作。已有人手動錄 Orin 時先結束該筆。手動錄製仍由原操作人關檔。停止動作用 `s`，停止並關電用 `x`，急停用 `e`。關檔與下載在背景處理。
* 正常結束後，等底層檔案取回，輸入 `i → r → 編號`，在筆電的 PowerShell 或終端機貼上畫面的 scp。下載資料夾含 Orin 原檔、driver-run.json 配對編號、sbrio/driver.csv、原始區塊與 report.txt。若看見尚未取回，可稍後刷新。
* 斷線後可直接執行 `./robot.sh recent` 或 `./robot.sh sd`。後者使用上次儲存的 IP，核對 SSH 身分，不要求控制服務運作。IP 若變動，先用面板確認新位址。兩端時鐘存在偏移，優先比對配對編號。SD 清單顯示最近 100 場，`sd+`、`sd-` 翻頁。輸入 `sd1` 取回本頁第一筆，或 `sdt1` 結束該場仍在進行的錄製並取回。關檔指令不會停止機器人。另取的檔案在 `~/rinbo_logs/driver-recovery/`，可直接複製畫面的 scp。Orin 空間不足時原檔留在 SD 卡。
* 清單出現中斷、缺號、未關檔時，請保留原始區塊。CSV 僅包含可解析的資料，無法補回尚未寫入或斷電遺失的部分。資料檢查、離線出圖與時間對齊見 [工具說明](RSLIP_TRACE_20261213.md)。事故分析見 [調查紀錄](RSLIP_RUNAWAY_20261213.md)。

## 整組還原

先由操作者確認機器停妥、動力已切離、原生通訊和錄製已結束、所有面板已退出。兩台保持網路及 SSH 連線。只還原本次換上的程式，保留使用者的設定、實驗資料與校正狀態。請勿單獨換回 Bridge 或 driver。

```bash
cd ~/rinbo_backups/semi-stable-20261213/deploy
/usr/bin/python3 pair.py verify
/usr/bin/python3 pair.py undo
/usr/bin/python3 pair.py restored
```

第一步驗證新版，第二步停止空閒面板並還原兩端，再核對舊檔；只在原本服務有運作時重載面板。第三步可獨立確認舊版。若顯示 busy、版本不符、SSH 中斷或其他錯誤，暫停實機操作，不要強制覆蓋。修復連線並確認兩端都停妥後，重跑 undo 和 restored。若面板原本已因錯誤停下，核對成功後執行 `systemctl --user start rinbo-panel.service`。還原不會上電或重新校正。維持 Orin 的 deploy 和 sbRIO 的 /home/admin/rslip-stage-20261213/final 兩個目錄。

## GitHub 備份

舊版標籤 `semi-stable-20261213` 指向 `25fd5c1`。新版分支為 `fix/rslip-runaway-and-feedback-recovery`。加密備份獨立分支為 `backup/rslip-encrypted-20261213`。原始 29 個分片已從 GitHub 取回核對。請將 Orin 的 `~/rinbo_backups/semi-stable-20261213/deploy/restore-key.txt` 另外離線保管。金鑰沒有上傳。若 Orin 磁碟損壞且沒有金鑰，無法從 GitHub 解密。

下列解密流程在具備足夠容量的 Linux 上執行，使用空目錄，讓 GPG 提示輸入金鑰。先核對檔案再依[原始快照還原文件](SEMI_STABLE_20261213_RESTORE.md)解包到隔離環境。

```bash
set -eo pipefail
git clone --depth 1 --single-branch -b backup/rslip-encrypted-20261213 https://github.com/JasonLiaoJCS/BioRoLaROS2.git vault
cd vault
sha256sum -c SHA256SUMS
mkdir ../original
cat rslip.tar.zst.gpg.[0-9][0-9] | gpg --decrypt | zstd -d | tar xf - -C ../original
(cd ../original && sha256sum -c SHA256SUMS)
```

新版 NI driver 原始碼可由原始 sbRIO 工作區套用 `tools/runaway/sbrio.patch`，另放入 `tools/runaway/sbrio_recorder.py` 到 rinbo_fpga_driver。現場 NI 以 `build_ni.py` 在獨立目錄沿用原機編譯與連結設定。FPGA 位元檔沿用原版。
