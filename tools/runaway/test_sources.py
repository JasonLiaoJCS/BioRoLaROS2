import unittest
import io
from pathlib import Path
from tempfile import TemporaryDirectory
from contextlib import redirect_stdout
import pandas as pd
from plot import align
import sbrio_recorder as sb
from recover_orin import recover

class Tests(unittest.TestCase):
    def test_alignment(self):
        # Two machines with arbitrary epoch offset. No nearest-wall joins.
        m=pd.DataFrame(dict(source_clock=['acq:7:100','acq:7:500:80'],message_seq=[11,12],
                            message_stamp_ns=[1100,1500]))
        r=pd.DataFrame(dict(session=[7,7],seq=[11,12],acq_ns=[100,500],
                            rx_ns=[50,450],request_wall_ns=[950,1350],updated=[1,1]))
        match,aligned=align(m,r)
        self.assertEqual(len(match),2)
        self.assertAlmostEqual(aligned.aligned.iloc[0]*1e9,1050)
        r.request_wall_ns+=200
        with self.assertRaises(ValueError): align(m,r)
        r.session=2
        with self.assertRaises(ValueError): align(m,r)

    def test_invalid_source_and_reset(self):
        # Identical positions are legal. No invented encoder reset flag.
        with TemporaryDirectory() as d:
            run=Path(d)
            data=[]
            for i in range(7):
                sample=dict.fromkeys(sb.KEYS,0)
                sample.update(digital_req=1,signal_req=int(i!=5),session=4,seq=i,start_ns=100*i,enc_r3=0 if i==4 else 12345,
                              ep_status_r3=-501 if i==2 else 0,valid_motor=int(i!=2))
                data.append(sb.FRAME.pack(*[sample[k] for k in sb.KEYS]))
            (run/'00000000.bin').write_bytes(sb.encode(0,b''.join(data)))
            out=run/'out.csv'
            self.assertTrue(sb.convert(run,out,True))
            r=pd.read_csv(out)
            self.assertEqual(r.delta_r3[1],0)
            self.assertTrue(r.delta_r3[2:4].isna().all())
            self.assertEqual(r.delta_r3[4],-12345)
            self.assertFalse(r.valid_motor[2])
            self.assertTrue(r.delta_r3[5:].isna().all())
            with self.assertRaises(FileExistsError): sb.convert(run,out,True)

    def test_csv(self):
        with TemporaryDirectory() as d:
            run=Path(d)
            data=b'foo,bar\n1,"a\nb"\n2,3\n4,'
            (run/'s.csv').write_bytes(data)
            recover(run,run/'new')
            self.assertEqual((run/'new/s.csv').read_bytes(),data[:-2])
            self.assertEqual((run/'s.csv').read_bytes(),data)
if __name__=='__main__':
    unittest.main()


def test_watchdog_csv(tmp_path):
    rows=[]
    for i,code in enumerate([1,3,4]):
        r=dict.fromkeys(sb.KEYS,0)
        r.update(session=41,seq=i,start_ns=i+1,updated=code)
        rows.append(sb.FRAME.pack(*[r[k] for k in sb.KEYS]))
    (tmp_path/'00000000.bin').write_bytes(sb.encode(0,b''.join(rows)))
    out=tmp_path/'data.csv'
    assert sb.convert(tmp_path,out,True)
    assert pd.read_csv(out).command_lock.fillna('').tolist()==['','deadline_expired','stale_command']
