"""Real ONNX model swaps in temporary libraries and private IPC, no ROS."""
import importlib.util
import json
from pathlib import Path
import socket
import subprocess
import sys
import time
import uuid

import numpy as np
import onnx
from onnx import TensorProto,helper,numpy_helper
import pytest

ROOT=Path(__file__).parents[1]
sys.path.insert(0,str(ROOT/'src/rinbo_control'))
from rinbo_control.policy_models import PolicyLibrary,CONTRACT,atomic_json,inspect_record,annotate_status
spec=importlib.util.spec_from_file_location('model_worker',ROOT/'tools/sim2real/native_worker.py')
w=importlib.util.module_from_spec(spec);spec.loader.exec_module(w)


def create_model(path,value=0.,width=56,metadata=None):
    path.parent.mkdir(parents=True,exist_ok=True)
    output=numpy_helper.from_array(np.full((1,12),value,dtype=np.float32),name='output')
    graph=helper.make_graph([helper.make_node('Constant',[],['action'],value=output)],'test_policy',
        [helper.make_tensor_value_info('obs',TensorProto.FLOAT,[1,width])],
        [helper.make_tensor_value_info('action',TensorProto.FLOAT,[1,12])])
    model=helper.make_model(graph,opset_imports=[helper.make_opsetid('',17)]);model.ir_version=8
    for key,val in (metadata or {}).items():
        item=model.metadata_props.add();item.key=key;item.value=val
    onnx.save(model,path)
    return path


@pytest.fixture
def library(tmp_path):
    lib=PolicyLibrary(tmp_path/'models');lib.setup();return lib


def import_fixture(lib,name='new',value=0.):
    path=create_model(lib.incoming/(name+'.onnx'),value)
    atomic_json(path.with_suffix('.policy.json'),CONTRACT)
    return lib.import_model(path)[0]


def test_missing_or_wrong_contract_does_not_change_selection(library):
    before=library.selected()
    path=create_model(library.incoming/'unknown.onnx')
    with pytest.raises(ValueError,match='缺少格式'):library.import_model(path)
    atomic_json(path.with_suffix('.policy.json'),dict(CONTRACT,action_contract='other'))
    with pytest.raises(ValueError,match='action_contract'):library.import_model(path)
    assert library.selected()==before and not library.selection.exists()


@pytest.mark.parametrize('width,value,metadata',[(280,0,None),(56,float('nan'),None),
    (56,0,{'redrhex.quality_status':'quality_rejected'}),
    (56,0,{'redrhex.action_contract':'other'})])
def test_shape_nan_and_conflicting_metadata_are_rejected(library,width,value,metadata):
    path=create_model(library.incoming/'bad.onnx',value,width,metadata)
    atomic_json(path.with_suffix('.policy.json'),CONTRACT)
    with pytest.raises(ValueError):library.import_model(path)
    assert not library.selection.exists()
    assert not list(library.releases.glob('*/model.json'))


def test_embedded_contract_can_import_onnx_without_sidecar(library):
    meta={'redrhex.observation_contract':'redrhex_obs56_v2_action_lag2',
          'redrhex.action_contract':'redrhex_stage5_residual_v1',
          'redrhex.policy_input_layout':'single_56','redrhex.normalizer':'embedded'}
    path=create_model(library.incoming/'embedded.onnx',metadata=meta)
    record,_=library.import_model(path)
    assert record['provenance']=='embedded_contract'
    library.select(record['id'])
    assert library.selected()==record


def test_selection_persists_and_old_versions_remain(library):
    a=import_fixture(library,'a',0);b=import_fixture(library,'b',.4)
    assert library.selected()['id']=='legacy-20260618-fbcde81' # importing alone is inert
    library.select(a['id']);assert PolicyLibrary(library.root).selected()==a
    library.select(b['id']);assert PolicyLibrary(library.root).selected()==b
    library.select(a['id']);assert library.selected()==a
    assert Path(a['model_path']).is_file() and Path(b['model_path']).is_file()


def test_changed_bytes_and_corrupt_selection_do_not_fallback(library):
    a=import_fixture(library);library.select(a['id'])
    Path(a['model_path']).write_bytes(b'changed')
    with pytest.raises(ValueError,match='hash'):inspect_record(library.selected())
    with pytest.raises(ValueError):library.select(a['id'])
    library.selection.write_text('{')
    with pytest.raises(ValueError):library.selected()


def test_upload_overwrite_cannot_change_imported_bytes(library):
    a=import_fixture(library,'uploaded')
    create_model(library.incoming/'uploaded.onnx',.7)
    b,_=library.import_model(library.incoming/'uploaded.onnx')
    assert a['sha256']!=b['sha256'] and a['id']!=b['id']
    inspect_record(a);inspect_record(b)


def test_running_worker_keeps_loaded_model_after_next_selection(library,tmp_path,monkeypatch):
    a=import_fixture(library,'one',.1);b=import_fixture(library,'two',.8)
    library.select(a['id'])
    session_id=uuid.uuid4().hex
    parent,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    state=tmp_path/'state'
    process=subprocess.Popen([sys.executable,w.__file__,'--fd',str(child.fileno()),'--session',session_id,
                              '--library-root',str(library.root),'--state-dir',str(state)],
                             pass_fds=(child.fileno(),),stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    child.close();parent.settimeout(15)
    try:
        assert parent.recv(32)==b'RLPREADY'
        identity=json.loads((state/'rl'/f'{session_id}.model.json').read_text())
        assert identity['model']['sha256']==a['sha256']
        library.select(b['id'])
        assert library.selected()['sha256']==b['sha256']
        parent.sendall(w.OBS.pack(1,time.monotonic(),*([0.]*12)))
        output=w.TARGET.unpack(parent.recv(w.TARGET.size+1))
        assert not any(output[4:10])
        assert json.loads((state/'rl'/f'{session_id}.model.json').read_text())==identity
        monkeypatch.setattr('rinbo_control.policy_models.PolicyLibrary',lambda:library)
        reply=annotate_status(dict(exit_code=0,data=dict(session=session_id,motor_authority=True,resident_policy_loaded=True)),state)
        assert reply['data']['model_sha256']==a['sha256']
        assert reply['data']['selected_model']['sha256']==b['sha256']
        parent.close();assert process.wait(5)==0
    finally:
        parent.close()
        if process.poll() is None:process.kill()
        process.communicate(timeout=3)


def test_model_menu_import_select_and_return_never_issues_motion(library):
    from rinbo_control.policy_model_menu import wizard
    path=create_model(library.incoming/'menu.onnx',.2)
    atomic_json(path.with_suffix('.policy.json'),CONTRACT)
    choices=iter(['1','1','1','0']);output=[]
    result=wizard(lambda _:next(choices),output.append,library=library)
    assert library.selected()['id'].startswith('menu-')
    assert '已選用' in result and '6 接管' in result
    assert any(str(library.incoming) in line for line in output)


def test_repeated_takeover_with_pending_new_model_does_not_switch_live_owner(tmp_path,monkeypatch):
    from rinbo_control.local_panel import PanelRuntime
    monkeypatch.setattr('rinbo_control.local_panel.PanelRuntime.read',lambda *a:dict(exit_code=0,
        data=dict(motor_authority=True,state='ready',native_state={'readiness':'ready'},
                  model_sha256='a'*64,selected_model={'sha256':'b'*64})))
    def forbidden(*a,**k):pytest.fail('repeat request mutated native owner')
    r=PanelRuntime(tmp_path,lambda _:None,transport=forbidden)
    reply=r.run_action('RLStart')
    assert reply['observation_only'] and '本次仍使用原模型' in reply['operator_message']
    assert 's 停妥' in reply['operator_message']


def test_cpu_check_never_labels_candidate_as_running_model(library,tmp_path,monkeypatch):
    a=import_fixture(library,'running',.1);b=import_fixture(library,'candidate',.2)
    library.select(b['id']);session='a'*32
    atomic_json(tmp_path/'rl'/f'{session}.model.json',dict(session=session,model=a))
    monkeypatch.setattr('rinbo_control.policy_models.PolicyLibrary',lambda:library)
    response=dict(action='RLPrepare',exit_code=0,data=dict(session=session,
        motor_authority=True,resident_policy_loaded=True,diagnostic=dict(model_record=b)))
    d=annotate_status(response,tmp_path)['data']
    assert d['model_sha256']==a['sha256'] and d['inspected_model']==b
    assert d['selected_model']==b
    (tmp_path/'rl'/f'{session}.model.json').unlink()
    d=annotate_status(response,tmp_path)['data']
    assert d['model_sha256'] is None and d['model_identity_source']=='unavailable'
