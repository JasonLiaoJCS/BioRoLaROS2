"""Compare sparse TRIPOD_TRACE only in matched RUNNING phase bins."""
import re,sys
import numpy as np

def frames(path):
    for line in open(path,errors='replace'):
        if 'TRIPOD_TRACE' not in line or 'phase=RUNNING' not in line: continue
        head,*legs=line.split(' | ')
        def values(s):
            return {k:float(v) for k,v in re.findall(r'(\w+)=([-+.0-9eE]+)(?=\s|$)',s)}
        h=values(head)
        if len(legs)<6 or 'source_seq' not in h: continue
        fields=[values(z) for z in legs[:6]]
        if not all('pwm_output' in z for z in fields): continue
        yield (h['ratio'],h['phase_A'],h['phase_B'],h['group_b_active'],h['source_seq'],
               *[z[k] for k in ('signed_error','filtered_v','pwm_output') for z in fields])

if __name__=='__main__':
    a,b=[np.array(list(frames(p))) for p in sys.argv[1:]]
    print('TRACE rows / last ratio,seq',[(len(z),z[-1,[0,4]]) for z in [a,b]])
    pairs=[]
    for r in b:
        delta=np.abs(a[:,:4]-r[:4])
        ok=(delta[:,0]<=.025)&(delta[:,1]<=.015)&(delta[:,2]<=.015)&(delta[:,3]==0)
        if ok.any(): pairs.append([a[ok][np.argmin(delta[ok,1])],r])
    print('matched',len(pairs))
    for z in np.asarray(pairs).transpose(1,0,2):
        print('peaks ratio, R3 e,filtered v,pwm,all e,pwm',z[:,0].min(),np.max(np.abs(z[:,[10,16,22]]),axis=0),abs(z[:,5:11]).max(),abs(z[:,17:23]).max())
