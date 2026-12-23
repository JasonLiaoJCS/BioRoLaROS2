"""Read-only discovery of one pinned NI controller on directly attached LANs."""
import base64
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import hashlib
import ipaddress
import json
from pathlib import Path
import socket
import subprocess
import tempfile
import threading
import time

from .plans import atomic_json, load_settings

DEFAULTS = {'192.168.30.0/24': '192.168.30.254', '192.168.0.0/24': '192.168.0.100'}
MAC = '00:80:2f:35:d3:af'
FINGERPRINT = 'SHA256:lRg90K8CK+rKWn/TXA/72HQTkJuJmCihhVZn4zPlsnY'
PUBLIC_KEY = 'ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIP1ii0tSO7xsCfdGkoH5cm4o2nGeWoydJ681Y8PiMBb8'
SYS_NET = Path('/sys/class/net')


def ip_json(*args):
    return json.loads(subprocess.check_output(['ip', '-j', '-4', *args], text=True, timeout=1))


@dataclass(frozen=True)
class Network:
    cidr: str
    dev: str
    src: str
    local: frozenset

    def eligible(self, ip):
        net = ipaddress.ip_network(self.cidr)
        try:
            addr = ipaddress.IPv4Address(ip)
        except ValueError:
            return False
        return addr in net and addr not in (net.network_address, net.broadcast_address) and ip not in self.local

    def routes_to(self, ip):
        route = ip_json('route', 'get', ip)[0]
        return (route.get('dev'), route.get('prefsrc'), route.get('gateway')) == (self.dev, self.src, None)


def is_wireless(dev):
    return any((SYS_NET/dev/marker).exists() for marker in ('phy80211', 'wireless'))


def network():
    """Pick the wired LAN that reaches the sbRIO.

    Motor commands stop the robot after 100 ms of silence, so a radio is never a
    candidate: losing the cable must fail visibly instead of moving to Wi-Fi.
    """
    interfaces = ip_json('addr', 'show')
    local = frozenset(a['local'] for i in interfaces for a in i.get('addr_info', []))
    up = {i['ifname'] for i in interfaces if 'UP' in i['flags'] and 'LOWER_UP' in i['flags']}
    routes = ip_json('route', 'show')
    options = []
    for r in routes:
        cidr, dev = r['dst'], r.get('dev')
        if cidr not in DEFAULTS or dev not in up or r.get('scope') != 'link' or 'linkdown' in r.get('flags', []):
            continue
        if is_wireless(dev):
            continue
        actual = ip_json('route', 'get', DEFAULTS[cidr])[0]
        if actual.get('dev') == dev and not actual.get('gateway') and actual.get('prefsrc') in local:
            default_metric = min((v.get('metric', 0) for v in routes if v['dst']=='default' and v.get('dev')==dev), default=2**31)
            options.append(((default_metric, r.get('metric', 0)), Network(cidr, dev, actual['prefsrc'], local)))
    if not options:
        raise RuntimeError('有線網路沒有接到 sbRIO 的網段，請檢查網路線、接頭和 Orin 的有線 IP。馬達控制不會改走 Wi-Fi')
    best = min(rank for rank, _ in options)
    winners = {n for rank, n in options if rank == best}
    if len(winners) != 1:
        raise RuntimeError('有多個同優先序的機器人網路，無法唯一選定')
    return winners.pop()


def neighbors(net):
    return {r['dst']: r for r in ip_json('neigh', 'show', 'dev', net.dev) if net.eligible(r['dst'])}


def tcp(net, ip, port, timeout):
    try:
        with socket.create_connection((ip, port), timeout, source_address=(net.src, 0)):
            return True
    except OSError:
        return False


def control_ready(net, ip, port):
    # The Core uses cleartext gRPC. Exchange HTTP/2 SETTINGS, no RPC stream.
    try:
        with socket.create_connection((ip,port),.6,source_address=(net.src,0)) as sock:
            sock.sendall(b'PRI * HTTP/2.0\r\n\r\nSM\r\n\r\n'+bytes.fromhex('000000040000000000'))
            with sock.makefile('rb') as stream:
                header = stream.read(9)
                size = int.from_bytes(header[:3], 'big')
                return (len(header)==9 and header[3:]==bytes.fromhex('040000000000')
                        and size<=16384 and size%6==0 and len(stream.read(size))==size)
    except OSError:
        return False


def key_fingerprints(text):
    found = set()
    for line in text.splitlines():
        words = line.split()
        if len(words) >= 3 and words[1] == 'ssh-ed25519':
            data = base64.b64decode(words[2], validate=True)
            found.add('SHA256:'+base64.b64encode(hashlib.sha256(data).digest()).decode().rstrip('='))
    return found


def read_keys(net, ip):
    try:
        result = subprocess.run(['ssh-keyscan', '-T', '1', '-t', 'ed25519', ip],
                                capture_output=True, text=True, timeout=1.4)
        keys = key_fingerprints(result.stdout)
        if keys:
            return keys
    except subprocess.TimeoutExpired:
        pass
    with tempfile.TemporaryDirectory(prefix='rinbo-identify-') as directory:
        hosts = Path(directory)/'hosts'
        args = ['ssh', '-F', '/dev/null', '-N', '-T', '-b', net.src,
                '-o', 'HostKeyAlgorithms=ssh-ed25519', '-o', 'KexAlgorithms=curve25519-sha256',
                '-o', 'PreferredAuthentications=none', '-o', 'PubkeyAuthentication=no',
                '-o', 'PasswordAuthentication=no', '-o', 'KbdInteractiveAuthentication=no',
                '-o', 'IdentityAgent=none', '-o', 'BatchMode=yes', '-o', 'UpdateHostKeys=no',
                '-o', 'GlobalKnownHostsFile=/dev/null', '-o', 'UserKnownHostsFile='+str(hosts),
                '-o', 'StrictHostKeyChecking=accept-new', '-o', 'ConnectTimeout=1', 'admin@'+ip]
        try:
            subprocess.run(args, stdin=subprocess.DEVNULL, capture_output=True, timeout=1.5)
        except subprocess.TimeoutExpired:
            pass
        return key_fingerprints(hosts.read_text()) if hosts.exists() else set()


def identify(net, ip, ssh_open):
    if not net.routes_to(ip):
        return False
    keys = read_keys(net, ip) if ssh_open else set()
    if keys:
        return keys == {FINGERPRINT}
    if neighbors(net).get(ip, {}).get('lladdr', '').lower() != MAC:
        return False
    ping = subprocess.run(['ping','-n','-I',net.dev,'-c','1','-W','1',ip],
                          capture_output=True, timeout=1.5)
    fresh = neighbors(net).get(ip, {})
    return (ping.returncode == 0 and fresh.get('lladdr','').lower() == MAC
            and bool(set(fresh.get('state', [])) & {'REACHABLE','PERMANENT'}))


def discover(net, preferred, progress, valid, *, ssh_results=None):
    """Fast path, then neighbor/default candidates, then bounded batches."""
    deadline = time.monotonic()+12
    checked = set()
    def guard():
        if not valid() or time.monotonic() >= deadline:
            raise RuntimeError('尋址已取消或逾時，請重新檢查連線')
    def probe(ip):
        guard()
        if not net.routes_to(ip):
            return False
        return tcp(net, ip, 22, .65)
    def verified(ip, opened):
        if not identify(net, ip, opened):
            return False
        if ssh_results is not None:
            ssh_results[ip] = opened
        return True
    def candidates(pool, ips):
        choices = list(dict.fromkeys(ip for ip in ips if net.eligible(ip) and ip not in checked))
        checked.update(choices)
        matched = []
        for offset in range(0, len(choices), 32):
            guard()
            batch = choices[offset:offset+32]
            for ip, opened in zip(batch, pool.map(probe, batch)):
                guard()
                if (opened or ip in mac_candidates) and verified(ip, opened):
                    matched.append(ip)
        if len(matched)>1:
            raise RuntimeError('有多個通過身分驗證的位址，保留原設定')
        return next(iter(matched), None)
    with ThreadPoolExecutor(max_workers=32) as pool:
        guard()
        preferred = preferred if net.eligible(preferred) else DEFAULTS[net.cidr]
        if net.eligible(preferred) and verified(preferred, probe(preferred)):
            return preferred
        checked.add(preferred)
        progress('正在核對鄰居表和已知位址')
        rows = neighbors(net)
        mac_candidates = {ip for ip,r in rows.items() if r.get('lladdr','').lower()==MAC}
        ip = candidates(pool, [*sorted(mac_candidates), DEFAULTS[net.cidr], *rows])
        if ip:
            return ip
        progress('正在搜尋 '+net.cidr+'（'+net.dev+'）')
        ip = candidates(pool, map(str, ipaddress.ip_network(net.cidr).hosts()))
        if not ip:
            raise RuntimeError('在 '+net.cidr+' 找不到通過身分驗證的 sbRIO')
        return ip


class Discovery:
    """One daemon-owned job and one last-success file for every panel client."""
    def __init__(self, root):
        self.root = Path(root)
        self.path = self.root/'sbrio-networks.json'
        self.lock = threading.RLock()
        self.job = None
        self.scope = None
        self.generation = 0
        self.completed = 0.
        self.info = {}
        self.closed = False

    def saved(self, net):
        records = json.loads(self.path.read_text()) if self.path.exists() else {}
        return records.get(net.cidr) or load_settings(self.root/'settings.json').get('ip') or DEFAULTS[net.cidr]

    def remember(self, net, ip):
        records = json.loads(self.path.read_text()) if self.path.exists() else {}
        if records.get(net.cidr) != ip:
            records[net.cidr] = ip
            atomic_json(self.path, records)

    def close(self):
        with self.lock:
            self.closed = True
            self.generation += 1

    def poll(self, port, *, live=False, save=True):
        try:
            scope = (network(), port)
        except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as exc:
            scope = None
            error = str(exc)
        with self.lock:
            if self.scope != scope:
                self.generation += 1
                self.scope, self.info, self.completed = scope, {}, 0.
            if not scope or self.closed:
                return {'state':'failed','message':error if not scope else '尋址已關閉'}
            if self.job and self.job.is_alive():
                return dict(self.info) if self.info else {'state':'searching','message':'等待舊網路搜尋結束'}
            ttl = 5 if self.info.get('state')=='failed' else 2
            if self.completed and (time.monotonic()-self.completed<ttl or
                                   (live and self.info.get('state')=='ready' and self.info.get('ip')==live)):
                if save and self.info.get('state')=='ready':
                    self.remember(scope[0],self.info['ip'])
                return dict(self.info)
            preferred = self.info.get('ip')
            self.info = {'state':'searching','message':'正在核對 sbRIO 身分'}
            self.job = threading.Thread(target=self._run, args=(*scope,self.generation,preferred),daemon=True)
            self.job.start()
            return dict(self.info)

    def _run(self, net, port, generation, preferred):
        def valid():
            return self.generation == generation and not self.closed
        def progress(message):
            with self.lock:
                if valid(): self.info['message'] = message
        try:
            ssh_results = {}
            ip = discover(net, preferred or self.saved(net), progress, valid,
                          ssh_results=ssh_results)
            ready = control_ready(net, ip, port)
            if network()!=net or not net.routes_to(ip):
                raise RuntimeError('路由已切換，已忽略舊結果')
            info = dict(state='ready' if ready else 'identified', ip=ip, local_ip=net.src,
                        interface=net.dev, network=net.cidr, port=port,
                        ssh_port_open=ssh_results.get(ip),
                        message='sbRIO 控制埠已連通' if ready else '找到 sbRIO，控制服務未就緒')
        except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
            info = {'state':'failed','message':str(exc)}
        with self.lock:
            if valid():
                self.info, self.completed = info, time.monotonic()

    def invalidate(self):
        with self.lock:
            self.generation += 1
            self.info, self.completed = {}, 0.

    def resolve(self, port, cancel):
        end = time.monotonic()+16
        while time.monotonic()<end and not cancel():
            info = self.poll(port,save=False)
            if info['state'] in ('identified','ready'): return info
            if info['state']=='failed': raise RuntimeError(info['message'])
            time.sleep(.08)
        raise RuntimeError('已停止等待尋址')

    def current(self, info):
        net = network()
        with self.lock:
            return (not self.closed and self.scope == (net, info['port'])
                    and (net.dev,net.src,net.cidr)==(info['interface'],info['local_ip'],info['network'])
                    and self.info.get('ip') == info['ip'] and self.info.get('state')=='ready'
                    and net.routes_to(info['ip']))

    def connected(self, info):
        with self.lock:
            net = network()
            if self.closed or self.scope != (net,info['port']) or net.dev!=info['interface'] or net.src!=info['local_ip'] or net.cidr!=info['network'] or not net.routes_to(info['ip']):
                raise RuntimeError('建立通訊期間路由已切換，保留上次成功位址')
            self.remember(net, info['ip'])
            self.info = dict(info, state='ready', message='sbRIO 通訊已驗證')
            self.completed = time.monotonic()
