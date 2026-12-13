"""Versioned ONNX library. File-only operations; never starts ROS or motors."""
import copy
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path.home()/'redrhex_models'
PROFILE = 'legacy56-rig-relative'
LEGACY_SHA = '972cbaaefaa7213f38aeff5ea88e20a18b028bda1d025cb84d5e2b75e312b9bf'
# Export-side declarations. Shape alone cannot identify observation/action semantics.
CONTRACT = dict(schema_version=1, profile=PROFILE,
    observation_contract='redrhex_obs56_v2_action_lag2',
    action_contract='redrhex_stage5_residual_v1', input_layout='single_56',
    normalizer='embedded', control_dt_s=.008,
    joint_order=['R1','R2','R3','L1','L2','L3'])


def atomic_json(path, value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    fd,name=tempfile.mkstemp(prefix='.'+path.name,dir=path.parent)
    try:
        with os.fdopen(fd,'w') as f:
            json.dump(value,f,ensure_ascii=False,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
        os.replace(name,path)
    finally:
        if os.path.exists(name):os.unlink(name)


def validate_contract(value):
    if not isinstance(value,dict):raise ValueError('模型說明必須是 JSON object。')
    for key,expected in CONTRACT.items():
        if value.get(key)!=expected:
            raise ValueError(f'不相容的模型格式：{key}={value.get(key)!r}；本機需要 {expected!r}。')
    return copy.deepcopy(CONTRACT)


def validate_record(value):
    if not isinstance(value,dict):raise ValueError('模型選用紀錄損壞；請重新 models 選用。')
    validate_contract(value.get('contract'))
    if not isinstance(value.get('id'),str) or not re.fullmatch('[a-zA-Z0-9_-]{1,120}',value['id']):
        raise ValueError('invalid model id')
    if not isinstance(value.get('sha256'),str) or not re.fullmatch('[0-9a-f]{64}',value['sha256']):
        raise ValueError('invalid model SHA256')
    if not isinstance(value.get('model_path'),str) or not Path(value['model_path']).is_absolute():
        raise ValueError('模型路徑必須是絕對路徑。')
    if value.get('provenance') not in ('existing_user_rig_experiment','exporter_contract','embedded_contract'):
        raise ValueError('模型缺少格式來源說明。')
    if value.get('provenance')=='existing_user_rig_experiment' and value['sha256']!=LEGACY_SHA:
        raise ValueError('舊模型例外只適用原本已指定的模型。')
    return dict(value)


def checked_bytes(record):
    validate_record(record)
    data=Path(record['model_path']).read_bytes()
    if hashlib.sha256(data).hexdigest()!=record['sha256']:
        raise ValueError('模型檔案已變更，與選用版本 hash 不符；請重新匯入，不能覆蓋已選用檔案。')
    return data


def workspace_root():
    for parent in Path(__file__).resolve().parents:
        if (parent/'tools/sim2real/native_worker.py').is_file():return parent
    raise FileNotFoundError('native policy worker not found')


def inspect_record(record):
    checked_bytes(record)
    # Isolate runtime failures/unsupported ONNX in a bounded CPU-only process.
    try:
        proc=subprocess.run([sys.executable,str(workspace_root()/'tools/sim2real/native_worker.py'),
                             '--check','--record-json',json.dumps(record)],
                            capture_output=True,text=True,timeout=30)
    except subprocess.TimeoutExpired as exc:
        raise ValueError('模型 CPU 檢查超過 30 秒，未匯入／選用。') from exc
    if proc.returncode:
        raise ValueError('模型檢查未通過：'+(proc.stderr or proc.stdout)[-1800:])
    answer=json.loads(proc.stdout)
    if answer.get('model_sha256')!=record['sha256']:raise ValueError('模型檢查結果不符')
    return answer


class PolicyLibrary:
    def __init__(self, root=ROOT):
        self.root=Path(root)
        self.incoming=self.root/'incoming'
        self.releases=self.root/'library'
        self.selection=self.root/'selected-policy.json'

    def builtin(self):
        return dict(id='legacy-20260618-fbcde81',
                    model_path=str((self.root/'legacy-20260618-fbcde81/policy.onnx').absolute()),
                    sha256=LEGACY_SHA,contract=copy.deepcopy(CONTRACT),provenance='existing_user_rig_experiment')

    def selected(self):
        # Absence means the explicit existing default; corruption never falls back.
        if not self.selection.exists():return self.builtin()
        value=validate_record(json.loads(self.selection.read_text()))
        expected=self.lookup(value['id'])
        if value!=expected:raise ValueError('選用紀錄與模型版本不符；請用 models 重新選用。')
        return value

    def lookup(self, model_id):
        if model_id==self.builtin()['id']:return self.builtin()
        if not re.fullmatch('[a-zA-Z0-9_-]{1,120}',model_id):raise ValueError('invalid model id')
        record=validate_record(json.loads((self.releases/model_id/'model.json').read_text()))
        if record['id']!=model_id or Path(record['model_path'])!=(self.releases/model_id/'policy.onnx').absolute():
            raise ValueError('模型版本與路徑不符')
        return record

    def versions(self):
        rows=[self.builtin()]
        if self.releases.exists():
            for path in sorted(self.releases.glob('*/model.json')):
                try:rows.append(self.lookup(path.parent.name))
                except (OSError,ValueError) as exc:
                    rows.append(dict(id=path.parent.name,error=str(exc)))
        return rows

    def candidates(self):
        return sorted(p for p in self.incoming.rglob('*') if p.is_file() and p.suffix.lower()=='.onnx')

    def setup(self):
        self.incoming.mkdir(parents=True,exist_ok=True)
        self.releases.mkdir(parents=True,exist_ok=True)
        template=self.incoming/'policy.template.json'
        if not template.exists():atomic_json(template,CONTRACT)

    def import_model(self, path, inspector=inspect_record):
        path=Path(path).resolve()
        if not path.is_relative_to(self.incoming.resolve()):raise ValueError('請先把 ONNX 放入 incoming 資料夾。')
        data=path.read_bytes();sha=hashlib.sha256(data).hexdigest()
        sidecar=path.with_suffix('.policy.json')
        # The original bytes already have an explicitly authorized rig exception.
        if sha==LEGACY_SHA:
            contract=copy.deepcopy(CONTRACT)
        elif sidecar.is_file():
            contract=validate_contract(json.loads(sidecar.read_text()))
        else:
            # ONNX may carry the exact contract itself; the CPU inspector must
            # verify every metadata key before accepting this declaration.
            contract=copy.deepcopy(CONTRACT)
        slug=re.sub('[^a-zA-Z0-9_-]','-',path.stem)[:60].strip('-') or 'policy'
        model_id=slug+'-'+sha[:16]
        # Inspect an immutable snapshot of the source bytes, never the changing upload.
        self.releases.mkdir(parents=True,exist_ok=True)
        with tempfile.TemporaryDirectory(prefix='.import-',dir=self.releases) as folder:
            temp=Path(folder);model=temp/'policy.onnx';model.write_bytes(data)
            record=dict(id=model_id,model_path=str(model.absolute()),sha256=sha,contract=contract,
                        provenance='exporter_contract' if sidecar.is_file() or sha==LEGACY_SHA else 'embedded_contract')
            diagnostic=inspector(record)
            final=self.releases/model_id
            record['model_path']=str((final/'policy.onnx').absolute())
            atomic_json(temp/'model.json',record)
            if final.exists():
                old=self.lookup(model_id);checked_bytes(old)
                if old!=record:raise ValueError('同版本已存在但內容不同；保留原版本，未覆蓋。')
            else:
                # os.rename fails if an existing nonempty version raced this import.
                os.rename(temp,final)
        return record,diagnostic

    def select(self, model_id, inspector=inspect_record):
        record=self.lookup(model_id)
        diagnostic=inspector(record)
        # Inspect again before commit to catch accidental overwrites while checking.
        checked_bytes(record)
        atomic_json(self.selection,record)
        return record,diagnostic


def selection_label(library=None):
    try:
        r=(library or PolicyLibrary()).selected()
        return r['id']+' ['+r['sha256'][:12]+']'
    except (OSError,ValueError) as exc:return '未選妥：'+str(exc)


def annotate_status(response, state_dir):
    """Also works with an already-loaded v7 service; no hardware mutations.

    A worker publishes its immutable loaded identity before RLPREADY. Only the
    native service's current live authority can label that identity as running.
    """
    if response.get('exit_code'):return response
    result=dict(response);data=dict(response.get('data') or {})
    try:data['selected_model']=PolicyLibrary().selected()
    except (OSError,ValueError) as exc:data['selection_error']=str(exc)
    data['model_library_root']=str(ROOT)
    session=data.get('session')
    live=data.get('motor_authority') and data.get('resident_policy_loaded')
    if live and isinstance(session,str) and re.fullmatch('[0-9a-f]{32}',session):
        try:
            loaded=json.loads((Path(state_dir)/'rl'/f'{session}.model.json').read_text())
            if loaded['session']!=session:raise ValueError('loaded model session mismatch')
            record=validate_record(loaded['model'])
            data.update(model_path=record['model_path'],model_sha256=record['sha256'],
                        loaded_model=record,model_identity_source='native_worker_session')
        except (OSError,ValueError,KeyError):
            data.update(model_path='未取得本次載入紀錄（舊程序或紀錄缺失）',
                        model_sha256=None,model_identity_source='unavailable')
    elif data.get('selected_model'):
        r=data['selected_model']
        data.update(model_path=r['model_path'],model_sha256=r['sha256'],model_identity_source='selected_for_next_start')
    diagnostic=data.get('diagnostic') or {}
    if response.get('action')=='RLPrepare' and diagnostic.get('model_record'):
        inspected=validate_record(diagnostic['model_record'])
        data['inspected_model']=inspected
        if not live:
            data.update(model_path=inspected['model_path'],model_sha256=inspected['sha256'],
                        model_identity_source='cpu_inspection')
    result['data']=data
    return result
