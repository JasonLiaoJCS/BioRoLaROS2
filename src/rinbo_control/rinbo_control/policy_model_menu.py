"""SSH model import/selection, completely separate from motor actions."""
from pathlib import Path
from .policy_models import PolicyLibrary, selection_label


def pick(rows, ask, say, label):
    if not rows:
        say('目前沒有項目。');return None
    for i,row in enumerate(rows,1):say(f'  {i}  {label(row)}')
    while True:
        choice=ask('選擇編號；Enter／q 返回').strip().lower()
        if choice in ('','q','0'):return None
        if choice.isascii() and choice.isdecimal() and 1<=int(choice)<=len(rows):return rows[int(choice)-1]
        say('請輸入上面列出的編號。')


def wizard(ask,say,*,library=None,demo=False):
    if demo:
        say('【演練】新模型放 ~/redrhex_models/incoming/；models 匯入與選用。演練不讀寫真實模型庫。')
        return '模型管理演練；未匯入、未選用模型。'
    library=library or PolicyLibrary();library.setup()
    result='模型管理已返回；沒有啟動動作。'
    while True:
        say('\n【模型管理】')
        say('新檔案放這裡：'+str(library.incoming))
        say('已選用（下次接管）：'+selection_label(library))
        say('1 匯入新 ONNX｜2 切換已匯入版本｜3 檢查已選用｜4 Sim2Real 報告｜0 返回')
        say('換模型不會啟動馬達；正在執行的模型不會被替換。')
        choice=ask('選擇').strip().lower()
        if choice in ('','0','q'):return result
        try:
            if choice=='1':
                selected=pick(library.candidates(),ask,say,lambda p:str(p.relative_to(library.incoming)))
                if selected is None:continue
                say('正在做 CPU 格式／推論檢查…')
                record,diagnostic=library.import_model(selected)
                say('匯入完成：'+record['id'])
                say('檢查輸入下的 action 飽和比例：'+str(diagnostic.get('clip_fraction','未知')))
                say('1 選用此模型（下次接管）｜Enter 保留目前模型')
                if ask('選擇').strip()=='1':
                    library.select(record['id'])
                    result='已選用 '+record['id']+'；完成站立後 6 接管 → 7 前進。'
                else:result='已匯入 '+record['id']+'；目前選用未變。'
                say(result)
            elif choice=='2':
                selected=pick(library.versions(),ask,say,
                              lambda r:r['id']+('【損壞：'+r['error']+'】' if r.get('error') else ''))
                if selected is None:continue
                if selected.get('error'):raise ValueError(selected['error'])
                say('檢查後切換下次使用的版本…')
                record,_=library.select(selected['id'])
                result='已選用 '+record['id']+'；正在執行的模型保持原樣。'
                say(result)
            elif choice=='3':
                from .policy_models import inspect_record
                d=inspect_record(library.selected())
                say(f'檢查通過：{d["model_id"]}；SHA256 {d["model_sha256"]}')
                say('CPU 格式／推論通過；實際走路效果仍需架空試轉與訓練驗證。')
                for warning in d.get('warnings',[]):say(warning)
            elif choice=='4':
                import subprocess
                import sys
                from .policy_models import workspace_root
                report=Path.home()/'.local/state/rinbo_control/sim2real-audit.json'
                say('正在執行離線分析；不接管馬達…')
                try:
                    run=subprocess.run([sys.executable,str(workspace_root()/'tools/sim2real/runtime_audit.py'),
                        'audit','--output',str(report)],capture_output=True,text=True,timeout=30)
                except subprocess.TimeoutExpired as exc:
                    raise ValueError('分析超過 30 秒；未取得新報告。') from exc
                if run.returncode:raise ValueError((run.stderr or run.stdout)[-1500:])
                import json
                data=json.loads(report.read_text())
                say('報告模型：'+data['model_id'])
                say('診斷 action 飽和比例：'+str(data['clip_fraction']))
                say('RL 對各主腿目標的最大影響 rad/s（L1 L2 L3 R1 R2 R3）：')
                say(str(data['action_influence']['max_abs_velocity_difference_rad_s']))
                disabled = data['runtime']['disabled_legs']
                say('此數值在原生屏蔽之前。報告所用設定的屏蔽腳：'+('、'.join(disabled) or '無（六腳可用）'))
                say('模擬一致性：待訓練紀錄比對；目前只適用固定架空。')
                say('完整報告：'+str(report))
                say('比對方式：docs/SIM2REAL_PARITY_QUICKSTART.md')
                result='Sim2Real 離線報告已更新；沒有啟動動作。'
            else:say('請選 0～4。')
        except (OSError,ValueError,RuntimeError) as exc:
            say('未完成：'+str(exc))
            say('原本選用的模型保留。格式不同的 ONNX 必須先提供相應的觀測／動作接法。')
