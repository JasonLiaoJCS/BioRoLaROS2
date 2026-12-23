import json
import threading
import time
from types import SimpleNamespace

import pytest

from rinbo_control import sbrio_discovery as d
from rinbo_control.panel_server import Controller
from test_panel_api import Fake, request

LAB = d.Network('192.168.30.0/24','test-lan','192.168.30.8',frozenset({'192.168.30.8','192.168.30.164'}))
WIFI = d.Network('192.168.0.0/24','test-wifi','192.168.0.101',frozenset({'192.168.0.101'}))
OLD, NEW = '192.168.30.254', '192.168.30.4'

@pytest.fixture
def lan(monkeypatch):
    scene = SimpleNamespace(network=LAB, ips={NEW}, ready=True, probes=[], neighbors={})
    monkeypatch.setattr(d,'network',lambda:scene.network)
    monkeypatch.setattr(d.Network,'routes_to',lambda net,ip:net.eligible(ip))
    monkeypatch.setattr(d,'neighbors',lambda net:scene.neighbors)
    def tcp(net,ip,port,timeout):
        assert net.eligible(ip)
        scene.probes.append(ip)
        return ip in scene.ips
    monkeypatch.setattr(d,'tcp',tcp)
    monkeypatch.setattr(d,'read_keys',lambda net,ip:{d.FINGERPRINT} if ip in scene.ips else set())
    monkeypatch.setattr(d,'control_ready',lambda *args:scene.ready)
    return scene


def terminal(discovery):
    reply = discovery.poll(50051)
    while reply['state']=='searching':
        discovery.job.join(1)
        reply=discovery.poll(50051)
    return reply


def test_dhcp_success_and_restart(tmp_path,lan):
    discovery=d.Discovery(tmp_path)
    found=terminal(discovery)
    assert found['ip']==NEW and found['ssh_port_open'] is True
    assert OLD in lan.probes and len(lan.probes)>2
    assert json.loads(discovery.path.read_text())=={LAB.cidr:NEW}
    lan.probes.clear()
    assert terminal(d.Discovery(tmp_path))['ip']==NEW
    assert lan.probes==[NEW]


def test_offline_service_retains_previous_address(tmp_path,lan):
    discovery=d.Discovery(tmp_path)
    discovery.remember(LAB,OLD)
    lan.ready=False
    lan.neighbors={NEW:{'lladdr':d.MAC}}
    assert terminal(discovery)['state']=='identified'
    assert lan.probes==[OLD,NEW]
    assert discovery.saved(LAB)==OLD
    lan.probes.clear()
    lan.neighbors={}
    discovery.completed=0
    # Once identity is known, a closed Core port alone never triggers a sweep.
    assert terminal(discovery)['ip']==NEW
    assert lan.probes==[NEW]


def test_stale_mac_and_wrong_key(monkeypatch,lan):
    lan.neighbors={NEW:{'lladdr':d.MAC,'state':['STALE']}}
    monkeypatch.setattr(d.subprocess,'run',lambda *args,**kw:SimpleNamespace(returncode=0))
    assert not d.identify(LAB,NEW,False)
    lan.neighbors[NEW]['state']=['REACHABLE']
    assert d.identify(LAB,NEW,False)
    monkeypatch.setattr(d,'read_keys',lambda *_:{'another-key'})
    assert not d.identify(LAB,NEW,True)


def test_ambiguous_not_found_and_backoff(tmp_path,lan):
    lan.ips={NEW,'192.168.30.13'}
    lan.neighbors={ip:{} for ip in lan.ips}
    discovery=d.Discovery(tmp_path)
    assert '多個' in terminal(discovery)['message']
    assert not discovery.path.exists()
    lan.ips.clear()
    discovery.invalidate()
    assert '找不到' in terminal(discovery)['message']
    before=len(lan.probes)
    assert terminal(discovery)['state']=='failed' and len(lan.probes)==before


@pytest.mark.parametrize('close',[False,True])
def test_one_job_discards_stale_result(tmp_path,monkeypatch,lan,close):
    discovery=d.Discovery(tmp_path)
    started=threading.Event()
    release=threading.Event()
    def delayed(*args, **kwargs):
        started.set()
        release.wait(2)
        return NEW
    monkeypatch.setattr(d,'discover',delayed)
    assert discovery.poll(50051)['state']=='searching' and started.wait(1)
    worker=discovery.job
    for _ in range(8):
        assert discovery.poll(50051)['state']=='searching' and discovery.job is worker
    if close:
        discovery.close()
    else:
        lan.network=WIFI
        assert discovery.poll(50051)['state']=='searching'
    release.set()
    worker.join(2)
    assert not discovery.path.exists() and discovery.info.get('ip') is None


def test_protocol_connect_coalesces_and_uses_resolved_target(tmp_path,lan):
    class Backend(Fake):
        def prepare_endpoint(self,req): self.target=None
        def check_cancel(self): assert not self.cancel.is_set()
    discovery=d.Discovery(tmp_path)
    ctl=Controller(tmp_path,Backend,discovery)
    try:
        ctl.native.block.clear()
        a,b=request(),request()
        assert ctl.submit(a)['status']=='started'
        assert ctl.submit(b)['coalesced_with']==a['request_id']
        ctl.native.block.set()
        for _ in range(100):
            if ctl.active is None: break
            time.sleep(.02)
        rows={r['request_id']:r for r in ctl.operations()}
        assert rows[a['request_id']]['status']==rows[b['request_id']]['status']=='completed'
        assert ctl.native.events.count('Communications')==1
        assert ctl.native.target[:2]==(NEW,LAB.src)
        check=ctl.submit(request('CheckConnection'))
        assert check['data']['discovery']['ip']==NEW
        assert ctl.control_request(request('PowerOn'))['sbrio_ip']==NEW
        assert discovery.saved(LAB)==NEW
        assert 'PowerOn' not in ctl.native.events
    finally:
        discovery.close()
        ctl.shutdown.set()
        ctl.worker.join(2)


def test_untrusted_old_ownership_token_is_never_migrated(tmp_path, monkeypatch):
    from rinbo_control.sbrio import RemoteServices
    remote = RemoteServices(tmp_path)
    receipt=json.dumps(dict(ip=OLD,port=50051,token='1'*32))
    remote.record.write_text(receipt)
    monkeypatch.setattr(d.subprocess,'run',lambda *a,**kw:SimpleNamespace(stdout=''))
    try:
        for _ in range(2):
            with pytest.raises(RuntimeError,match='身分未知'):
                remote.retarget(NEW,50051,OLD)
            assert remote.record.read_text()==receipt
    finally:
        remote.close()


def test_changed_address_rebinds_only_an_existing_idle_transport(tmp_path, lan):
    class Bridge(Fake):
        motion = None
        def check_cancel(self): assert not self.cancel.is_set()
        def prepare_endpoint(self,req): self.target=None
        def reconnect_transport(self,req):
            self.events.append('transport_only')
            return dict(transport_only=True)
    lan.ips={OLD}
    disc=d.Discovery(tmp_path)
    ctl=Controller(tmp_path,Bridge,disc)
    def idle():
        end=time.monotonic()+3
        while ctl.active and time.monotonic()<end:
            time.sleep(.01)
        assert not ctl.active
    try:
        ctl.submit(request())
        idle()
        assert disc.saved(LAB)==OLD
        lan.ips={NEW}
        disc.completed=0
        lan.neighbors={NEW:{}}
        assert ctl.submit(request('CheckConnection'))['data']['discovery']['state']=='searching'
        disc.job.join(2)
        ctl.submit(request('CheckConnection'))
        idle()
        assert ctl.native.target[:2]==(NEW,LAB.src) and disc.saved(LAB)==NEW
        assert ctl.native.events==['Communications','transport_only']
    finally:
        disc.close()
        ctl.shutdown.set()
        ctl.worker.join(2)


def test_connect_retries_new_identity_once_when_old_handshake_fails(tmp_path,lan):
    class Changing(Fake):
        def prepare_endpoint(self,req):
            self.target=None
        def check_cancel(self):
            assert not self.cancel.is_set()
        def execute(self,req):
            self.events.append((req['action'],req['sbrio_ip']))
            if req['sbrio_ip']==OLD:
                lan.ips={NEW}
                raise RuntimeError('old transport closed')
            return dict(recovery_verified=True)
    from test_panel_api import done
    lan.ips={OLD}
    disc=d.Discovery(tmp_path)
    ctl=Controller(tmp_path,Changing,disc)
    try:
        req=request()
        ctl.submit(req)
        assert done(ctl,req)['status']=='completed'
        assert ctl.native.events==[('Communications',OLD),('Communications',NEW)]
        assert disc.saved(LAB)==NEW
    finally:
        disc.close()
        ctl.shutdown.set()
        ctl.worker.join(2)


def test_separate_subnet_preferences(tmp_path,lan):
    disc=d.Discovery(tmp_path)
    assert terminal(disc)['ip']==NEW
    lan.network=WIFI
    wifi_ip='192.168.0.110'
    lan.ips={wifi_ip}
    lan.neighbors={wifi_ip:{}}
    lan.probes.clear()
    assert terminal(disc)['ip']==wifi_ip
    assert lan.probes==[d.DEFAULTS[WIFI.cidr],wifi_ip]
    assert json.loads(disc.path.read_text())=={WIFI.cidr:wifi_ip,LAB.cidr:NEW}


@pytest.mark.parametrize('header,ready',[(bytes.fromhex('000000040000000000'),True),(b'HTTP/1.0 ',False)])
def test_control_health_requires_http2_settings(header,ready):
    import socket
    with socket.socket() as listener:
        listener.bind(('127.0.0.1',0))
        listener.listen(1)
        received=[]
        def respond():
            conn,_=listener.accept()
            with conn:
                received.append(conn.recv(128))
                conn.sendall(header)
        peer=threading.Thread(target=respond)
        peer.start()
        assert d.control_ready(SimpleNamespace(src='127.0.0.1'),'127.0.0.1',listener.getsockname()[1])==ready
        peer.join(2)
        assert received==[b'PRI * HTTP/2.0\r\n\r\nSM\r\n\r\n'+bytes.fromhex('000000040000000000')]


ETH, RADIO = 'test-eth', 'test-radio'
WIFI_ROUTES = [{'dst':'default','dev':RADIO,'gateway':'192.168.30.1','metric':600},
               {'dst':'192.168.30.0/24','dev':RADIO,'scope':'link','metric':600}]
LAB_ROUTES = [{'dst':'default','dev':ETH,'gateway':'192.168.30.1','metric':100},
              {'dst':'192.168.30.0/24','dev':ETH,'scope':'link','metric':100}]
DIRECT_ROUTES = [{'dst':'192.168.0.0/24','dev':ETH,'scope':'link','metric':100}]


@pytest.fixture
def host(monkeypatch, tmp_path):
    """Kernel view of one wired port and one radio, with longest-prefix routing."""
    for dev in (ETH, RADIO):
        (tmp_path/dev).mkdir()
    (tmp_path/RADIO/'phy80211').mkdir()
    monkeypatch.setattr(d,'SYS_NET',tmp_path)
    def build(addresses, routes, down=()):
        def matches(dst, ip):
            return dst=='default' or d.ipaddress.ip_address(ip) in d.ipaddress.ip_network(dst)
        def ip_json(*args):
            if args==('addr','show'):
                return [{'ifname':dev,'flags':['UP'] if dev in down else ['UP','LOWER_UP'],
                         'addr_info':[{'local':ip}]} for dev,ip in addresses.items()]
            if args==('route','show'):
                return routes
            assert args[:2]==('route','get')
            r=min((r for r in routes if matches(r['dst'],args[2])),
                  key=lambda r:(-(0 if r['dst']=='default' else d.ipaddress.ip_network(r['dst']).prefixlen),r['metric']))
            return [{'dev':r['dev'],'prefsrc':addresses[r['dev']],**({'gateway':r['gateway']} if 'gateway' in r else {})}]
        monkeypatch.setattr(d,'ip_json',ip_json)
    return build


def test_direct_cable_wins_over_wifi_with_default_route(host):
    host({ETH:'192.168.0.10',RADIO:'192.168.30.164'}, DIRECT_ROUTES+WIFI_ROUTES)
    net=d.network()
    assert (net.cidr,net.dev,net.src)==('192.168.0.0/24',ETH,'192.168.0.10')
    assert net.routes_to('192.168.0.100') and not net.routes_to('192.168.30.4')


def test_present_lab_wiring_is_unchanged(host):
    host({ETH:'192.168.30.8',RADIO:'192.168.30.164'}, LAB_ROUTES+WIFI_ROUTES)
    net=d.network()
    assert (net.cidr,net.dev,net.src)==('192.168.30.0/24',ETH,'192.168.30.8')


@pytest.mark.parametrize('addresses,routes,down',[
    ({RADIO:'192.168.30.164'}, WIFI_ROUTES, ()),                                       # cable address withdrawn
    ({ETH:'192.168.30.8',RADIO:'192.168.30.164'}, LAB_ROUTES+WIFI_ROUTES, (ETH,)),      # carrier just lost
    ({ETH:'192.168.0.10',RADIO:'192.168.30.164'}, DIRECT_ROUTES+WIFI_ROUTES, (ETH,)),   # direct carrier just lost
    ({ETH:'10.0.0.1',RADIO:'192.168.30.164'}, WIFI_ROUTES, ()),                         # cable on an unknown LAN
])
def test_lost_cable_never_falls_back_to_wifi(host,tmp_path,lan_probe,addresses,routes,down):
    host(addresses,routes,down)
    with pytest.raises(RuntimeError,match='不會改走 Wi-Fi'):
        d.network()
    discovery=d.Discovery(tmp_path)
    reply=discovery.poll(50051)
    assert reply['state']=='failed' and '有線' in reply['message']
    assert discovery.job is None and lan_probe==[] and not discovery.path.exists()


@pytest.fixture
def lan_probe(monkeypatch):
    probes=[]
    monkeypatch.setattr(d,'tcp',lambda *args:probes.append(args) or False)
    return probes


def test_cable_loss_after_discovery_drops_the_endpoint(host,tmp_path,monkeypatch):
    monkeypatch.setattr(d,'discover',lambda *args,**kw:'192.168.0.100')
    monkeypatch.setattr(d,'control_ready',lambda *args:True)
    host({ETH:'192.168.0.10',RADIO:'192.168.30.164'}, DIRECT_ROUTES+WIFI_ROUTES)
    discovery=d.Discovery(tmp_path)
    found=terminal(discovery)
    assert found['ip']=='192.168.0.100' and found['interface']==ETH and discovery.current(found)
    host({RADIO:'192.168.30.164'}, WIFI_ROUTES)
    assert discovery.poll(50051)['state']=='failed'
    with pytest.raises(RuntimeError,match='不會改走 Wi-Fi'):
        discovery.resolve(50051,lambda:False)


def test_radio_is_recognised_by_either_kernel_marker(tmp_path,monkeypatch):
    monkeypatch.setattr(d,'SYS_NET',tmp_path)
    for dev,marker in (('a','phy80211'),('b','wireless'),('c',None)):
        (tmp_path/dev).mkdir()
        if marker: (tmp_path/dev/marker).mkdir()
    assert [d.is_wireless(dev) for dev in 'abc']==[True,True,False]
