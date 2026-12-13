# 2026-12-13 現役版存檔與還原

> 以下是部署前的調查快照。最新版 GitHub 驗證、面板按鍵與成對還原請看[操作手冊](RSLIP_OPERATE_20261213.md)。

這份 Semi-Stable 保留暴轉問題。還原只能重現原始軟體，不能證明機器可安全行走。現場未部署任何修復，也沒有重啟服務、上電或操作馬達。

## 版本與範圍

* Orin 在 `/home/jetson/rinbo_ros_ws`，原分支 `feat/policy-450-observations`，原 HEAD `600291890049f0d3e3c6550d2e6ae49b541301d4`。原工作區有大量未提交內容。用獨立 index 建立快照，原始狀態留在 `status.txt`。Git 原本有失效的 checkpoint 引用，另存只包含可驗證歷史的 bundle。
* [GitHub 專案](https://github.com/JasonLiaoJCS/BioRoLaROS2)，備份分支 `backup/semi-stable-20261213`，附註標籤 `semi-stable-20261213`，提交 `25fd5c1d0eb0d2f496d85d0428aeaf3a2dfddf53`，標籤物件 `875664bbec669ceba8015dfc6b8dad249f66485a`。HTTPS 未有可用登入，SSH 公鑰被拒。遠端查無此分支和標籤，**目前只有本機備份**。沒有強制推送。現場資產、原始實驗、憑證與私人備份勿上傳。
* 修復目錄 `/home/jetson/rinbo_runaway_20261213` 與 sbRIO 備份內 `sb-fix` 均使用 `fix/rslip-runaway-and-feedback-recovery`。後者是 Orin 上的離線副本。sbRIO 原始 repo 為 ShuWei-Yang/FPGA_Driver，main 原 HEAD `c7ddce6734ddce8c18a4e98cdccc72b48e42700a`，副本同名標籤的提交 `9be753982d1d034c1c416024d8959a6997dbb391`，候選 `21c226a3691b5cca1fd39353ee7665c2c3d40eeb`。未推至他人 repo。現場 .gitmodules 缺 third_party/grpc 對應，eigen、grpc_core、yaml-cpp 都有實體目錄。還原以完整 tar 為準，勿只做 submodule update。
* 私有備份目錄 `/home/jetson/rinbo_backups/semi-stable-20261213`。`orin.tar.zst` 含工作區和 .git、build/install、日誌、外部 redrhex_site、redrhex_models、Rinbo systemd 使用者設定、ROS 紀錄和相關外部工作樹。現場 panel.sock 是執行期 socket，由服務自行建立，不入檔。`sbrio.tar` 含 /home/admin/rinbo_sbRIO_ws、啟動腳本、控制狀態日誌及系統識別、FPGA 啟動資訊。這是應用備份，未複製整部作業系統。`orin.bundle` 與 `sbrio.bundle` 可獨立讀 Git，不能取代兩個 tar。機器上唯一一份備份仍有同一磁碟損壞風險。
* 環境清單見 `versions.txt`、`dpkg.tsv`、`python.txt`、`services`、`sb-inventory.txt`、`sb-environment.txt`、`sb-needed` 與 `sb-libraries.txt`。Orin Ubuntu 22.04.5、5.15.148-tegra、aarch64、ROS Humble。初查 rinbo-panel.service PID 1474，Recorder inactive。`tools/rslip_panel_server.sh` 和 `tools/rinbo_recorder_server.sh` 分別啟動兩個服務。版本判據是現場可執行檔雜湊、日誌、設定與 metadata。未證明所有 Orin 執行檔可逐位元重建。事故紀錄指向獨立 release，不能拿同名的另一個版本比對。
* sbRIO 經現有已授權 SSH 與固定 Ed25519 公鑰核驗，當時 192.168.30.4，NI-sbRIO-9629-020D704D。檢查時有 lvrt-daemon，未見 grpccore 或 fpga_driver 正在執行，不能宣稱已讀取當時 FPGA 內正在執行的邏輯。build/fpga_driver 與 main-leg-order.PvOD3d/fpga_driver.new 完全相同，該目錄 src/fpga_handler.cpp 與現場源碼相同。transport-recovery-20260914/deployment.json 記的是較早版，不能照它的 f966… 雜湊還原。
* FPGA 只取得 C API、NI driver、介面與編譯後的 bitfile。在可查的兩台主機沒有找到 .vi、.lvproj。未查閱其他 Windows 電腦。C API Generator 19.0，指定 RIO0，signature `8C0C6BDE5024BA4053EF4E6ADBF5DB00`。程式開啟相對路徑，實際工作目錄是 build。另一個 NiFpga_RS485_v2.lvbitx 不是指定版本。

## SHA-256

`SHA256SUMS` 管理容器。`orin-files.sha256`、`site.sha256`、`sb-files.sha256`、`deployed.sha256` 分別保存工作區、外部設定與實驗、sbRIO 和現役檔案清單。以下只列關鍵檔。

| 項目 | SHA-256 |
|---|---|
| orin.tar.zst | 62b1ef373ca4f972192e6bc2ac98054079ed13821631cb5e60fe611dee0c00a8 |
| sbrio.tar | ecc0f8510e1051a774edc577b731287d12e409179d46a10bc9f799dd9fa6647d |
| rinbo_tripod | 0ff0ffbb74ac8c7813b9225cf3f65d01b02dcbe7007db2aa2412074e9154f30b |
| rinbo_ros_bridge | 5f06a4452f02ff09718296f7049649dcd08384efc0148f6586884a41b5856636 |
| panel-bac25f4413c8e283/rinbo_data_recorder | bac25f4413c8e283d698e2f0917a3a80beb145ec5a9b5a40451194d78acaffa3 |
| redrhex_site/rinbo_fsm_disabled_leg.yaml rev 36 | 59776095ba69c30e14959273b50874b58c3beaa2ff51fafc56720d2ecc0ed5ca |
| install/bin/grpccore | 20f56da6d967944db2f035144df8ff72aa6254ca8b1eb9f0ec6e15dd77bbdf3c |
| build/fpga_driver | 056d761137e1fdac5f59fabfe2d600ef4f89134944f2ed2155b51d6563c15166 |
| build/NiFpga_FPGA_POWER_RS485_v2.lvbitx | 78975be61bf8b65db6744835626fdb071e41b45c3d8d8cd29065cb0e21e762f7 |
| include/NiFpga_FPGA_POWER_RS485_v2.h | fd44b8b7c97e7447f410961aaf7e6f1f40b09e2e01b7421f02acc2c348c9ae4d |

## 先在空目錄核對

```bash
set -e
b="$HOME/rinbo_backups/semi-stable-20261213"
cd "$b"
sha256sum -c SHA256SUMS
dst=$(mktemp -d)
tar --zstd -xpf orin.tar.zst -C "$dst"
tar -xpf sbrio.tar -C "$dst"
(cd "$dst/rinbo_ros_ws" && sha256sum -c --quiet "$b/orin-files.sha256")
(cd "$dst" && sha256sum -c --quiet "$b/site.sha256")
(cd "$dst/home/admin/rinbo_sbRIO_ws" && sha256sum -c --quiet "$b/sb-files.sha256")
git clone -b backup/semi-stable-20261213 orin.bundle "$dst/source"
git -C "$dst/source" rev-parse 'semi-stable-20261213^{}'
git clone --no-checkout sbrio.bundle "$dst/sb-source"
git -C "$dst/sb-source" rev-parse 'semi-stable-20261213^{}'
```

兩個封存均已獨立解開至 verify，兩個 bundle 已重新 clone。請勿在還原目錄執行 robot.sh。install 裡有絕對符號連結，可能指向現役 build。核對二進位檔時直接讀取解開的 build 原檔。

## 現場回復流程（未執行）

1. 若只是放棄此次候選，不需回復現役檔。若日後已部署，先停妥、隔離動力、解除所有控制者並取得維護授權。另存當下的完整備份、配置差異及新實驗，保留新舊兩套版本。禁止把 tar 直接解到 / 或覆蓋家目錄。
2. Orin 以已驗證副本的工作區和配套 build/install 建立同檔案系統的待換目錄，保留原來的路徑結構及權限。在離線維護窗口停止控制服務後，將原目錄改名保留，將待換目錄換回原絕對路徑，檢查所有 readlink、systemd ExecStart、Recorder release、模型、軌跡與 deployed.sha256。不要把 .local/state、舊 PID、舊任務、舊網址、校正或站立成功紀錄回填。設定另行比對 effective.json 和現場 revision，需調整時循專案設定流程提高 revision、重算 hash。保留新資料，不重放操作。
3. sbRIO 先重新確認主機身分與當前位址，在同架構、同 NI runtime 的獨立目錄比對共享庫、config/config.yaml、install/bin/grpccore、build/fpga_driver、build 下指定的 lvbitx、對應 include、transport 及原始碼。主機上的啟動來源為 Orin `src/rinbo_control/rinbo_control/sbrio.py` 的現場路徑與環境，不能依賴舊 start_fpga_driver.sh 固定位址。需要回復時在同一維護窗口先另存現役版本，停用控制者後以配對檔案整組置換，核對檔案模式和雜湊。只回復 driver 時仍需確認原有 bitfile 雜湊與 API signature，若 bitfile 損壞，從副本 build 還原同名檔，不寫 FPGA flash、不改開機載入。未在 sbRIO 做還原或重新下載 bitfile。
4. 核對 `python3 tools/parameter_baseline.py check` 與 `baseline-before.txt`，原有 heartbeat 1 s、電流與電壓關閉等差異應保留。不要用舊參數基準覆蓋。後續先在無動力條件另行驗證通訊、實際讀值、停用回授與 rearm，取得新的現場授權後才可做任何動作。

## GitHub 補存

具備該 repo 寫入權限的環境可用下列指令，只送指定兩個引用。確認最後三列雜湊對應分支、標籤與剝除標籤後的提交。若名稱已被別人使用，先核對，禁止 force。

```bash
cd ~/rinbo_backups/semi-stable-20261213/restored-source
url=https://github.com/JasonLiaoJCS/BioRoLaROS2.git
git push --atomic "$url" refs/heads/backup/semi-stable-20261213 refs/tags/semi-stable-20261213
git ls-remote "$url" refs/heads/backup/semi-stable-20261213 'refs/tags/semi-stable-20261213*'
```

## 必須保留的執行檔差異

`src/rinbo_control/rinbo_control/runtime.py:199–204,327` 使用 ament package prefix 下面的 lib 路徑。現役 Bridge 是 install 裡的獨立檔案，符合 `docs/diagnostics/stable_recovery_20260914/orin-deployment.json`。另有一個較早的 build/rinbo_ros_bridge/rinbo_ros_bridge，SHA-256 為 `73f73bb8d8ae2bbc8e6337c721d33db3902c70af9638004882d7827a46ac9fd1`，Build ID 和 .text 都不同，沒有現役版本的 dispatch_latest 符號。復原時不要用它代替 install 中的 5f06… 版本。Tripod 的 install 連結則指向實際 build 產物。
