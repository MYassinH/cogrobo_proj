"""Exercise authenticated native transport without opening the hardware SDK."""
import json
from pathlib import Path
import socket
import sys
import threading
import time
from types import SimpleNamespace
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'haptic'))
from bridge import HapticBridge


class TransportTests(unittest.TestCase):
    def setUp(self):
        server=socket.create_server(('127.0.0.1',0));server.settimeout(.01)
        self.a=SimpleNamespace(server=server,stopping=threading.Event(),lock=threading.RLock(),
            token='test-token',connection=None,sample=None,sample_at=-100.,feedback=None,
            feedback_at=-100.,transport={'feedback_packets':0,'max_feedback_gap_s':0.,
                                        'max_feedback_queue_age_s':0.})
        self.thread=threading.Thread(target=HapticBridge.serve,args=(self.a,),daemon=True)
        self.thread.start()
        self.client=socket.create_connection(server.getsockname());self.client.settimeout(1.)
        self.pending=b''

    def tearDown(self):
        self.a.stopping.set();self.client.close();self.thread.join(1.)
        self.a.server.close()
        self.assertFalse(self.thread.is_alive(),'Native transport did not stop')

    def send(self,packet):
        self.client.sendall((json.dumps(packet)+'\n').encode())

    def wait(self,predicate):
        end=time.monotonic()+1.
        while time.monotonic()<end:
            if predicate():return
            time.sleep(.001)
        self.fail('Transport did not update')

    def hello(self):
        self.send({'type':'hello','session':'physical-session','token':self.a.token})
        self.wait(lambda:self.a.connection=='physical-session')

    def feedback(self,sequence):
        with self.a.lock:
            self.a.feedback={'type':'touchx_feedback','session':'physical-session','seq':sequence,
                             'ready':False,'enabled':False}
            self.a.feedback_at=time.monotonic()

    def receive(self):
        while b'\n' not in self.pending:self.pending+=self.client.recv(8192)
        line,self.pending=self.pending.split(b'\n',1)
        return json.loads(line)

    def sample(self,sequence,age=0.):
        return {'type':'touchx_sample','session':'physical-session','seq':sequence,
                'position_m':[.01,.02,.03],'velocity_m_s':[0.,0.,0.],
                'commanded_force_N':[0.,0.,0.],'calibrated':True,'clutch_armed':True,
                'buttons':0,'engaged':False,'sample_age_ms':age}

    def test_feedback_flows_without_another_device_sample(self):
        self.hello()
        for seq in (1,2,3):
            self.feedback(seq)
            self.assertEqual(self.receive()['seq'],seq)
        self.wait(lambda:self.a.transport['feedback_packets']==3)
        self.assertIsNone(self.a.sample)

    def test_sample_timestamp_preserves_measured_age(self):
        self.hello();before=time.monotonic();self.send(self.sample(1,40.))
        self.wait(lambda:self.a.sample is not None)
        self.assertEqual(self.a.sample['seq'],1)
        self.assertLessEqual(self.a.sample_at,time.monotonic()-.039)
        self.assertGreaterEqual(self.a.sample_at,before-.041)

    def test_invalid_pairing_cannot_receive_feedback(self):
        self.feedback(1)
        self.send({'type':'hello','session':'physical-session','token':'wrong'})
        self.assertEqual(self.client.recv(8192),b'')
        self.assertEqual(self.a.transport['feedback_packets'],0)

    def test_stale_device_input_still_closes_the_session(self):
        self.hello();self.send(self.sample(1,100.1))
        self.assertEqual(self.client.recv(8192),b'')
        self.wait(lambda:self.a.connection is None)
        self.assertIsNone(self.a.sample)

    def test_stronger_bounded_force_keeps_samples_and_feedback_connected(self):
        self.hello()
        for sequence,force in enumerate(([1.75,0.,0.],[1.2,1.2,0.],[0.,0.,0.]),1):
            packet=self.sample(sequence);packet.update(commanded_force_N=force,maximum_force_N=1.75)
            self.send(packet)
            self.wait(lambda:self.a.sample is not None and self.a.sample['seq']==sequence)
            self.assertEqual(self.a.sample['commanded_force_N'],force)
            self.feedback(sequence);self.assertEqual(self.receive()['seq'],sequence)
            self.assertEqual(self.a.connection,'physical-session')

    def test_force_vector_over_native_cap_closes_even_with_valid_individual_components(self):
        self.hello();packet=self.sample(1);packet['commanded_force_N']=[1.3,1.3,0.]
        self.send(packet);self.assertEqual(self.client.recv(8192),b'')
        self.wait(lambda:self.a.connection is None)

    def test_axis_force_above_native_cap_closes_the_session(self):
        self.hello();packet=self.sample(1);packet['commanded_force_N']=[1.8,0.,0.]
        self.send(packet);self.assertEqual(self.client.recv(8192),b'')
        self.wait(lambda:self.a.connection is None)


if __name__=='__main__':unittest.main()
