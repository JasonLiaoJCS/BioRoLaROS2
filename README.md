# Rinbo ROS 工作區

**R-Slip 暴轉研究**　[驗收計畫、各階段證據與下一步](docs/RSLIP_ACCEPTANCE_20261213.md)

> ## 🟢 穩定版還原點：2026-09-11
>
> **使用者指定的相對穩定版本：`stable-2026-09-11`。** 已包含當時全部未提交修改、本地控制台 v5 與 Standing 交接修正。
>
> **日後需要回復時，以此固定標籤為準。** [版本內容與還原步驟](docs/STABLE_VERSION_20260911.md)。後續修改不會自動更新此標籤。

**重要參數已固定：修改控制程式前先讀 [重要參數基準](docs/IMPORTANT_PARAMETER_BASELINE.md)。** 內含全部標準值、差異檢查與快速恢復指令；協作規則見 [AGENTS.md](AGENTS.md)。

**執行 `./robot.sh` 開啟機器人操作台。** 主畫面操作通訊、動力、校正、站立與步態。輸入 `tools` 可用錄製、監看、感測器與模型工具，或用 `/關鍵字` 找指令。[操作說明書](docs/ROBOT_TERMINAL_QUICKSTART.md)

**不知道要看哪份教學，先開 [三大工作入口](docs/README.md)。**

裡面依「單腳測試」「Sim2Real」「腿部啟用／屏蔽」分類，並列出教學、設定檔和程式碼位置。

電源重按開啟、發布者交接與 Windows 整合，見 [電源操作 v2 契約](docs/power/power_handoff_v2_20260911.md)（成對部署候選，非自動上線）。

Windows 原生控制入口、操作結果與部署：[Orin panel API v1](docs/power/orin_panel_api_v1.md)。
