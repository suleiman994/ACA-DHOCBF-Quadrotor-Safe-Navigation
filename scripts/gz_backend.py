"""Exact simulation clock checks; transport errors are fatal. SITL only."""
import os
os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION','python')
os.environ['GZ_PARTITION']='X500_FULL_V1'
import time,numpy as np
from gz.transport13 import Node
from gz.msgs10.double_v_pb2 import Double_V
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.world_control_pb2 import WorldControl
class Backend:
    def __init__(self,pl):self.pl=pl;self.node=Node();self.t=None;self.seq=0
    def request(self,topic,msg,resp,timeout=3000):
        ok,r=self.node.request(topic,msg,type(msg),resp,timeout)
        if not ok:raise RuntimeError('Service failed: '+topic)
        return r
    def state(self):
        r=self.request('/x500_v1/state',Empty(),Double_V);v=np.array(r.data,float)
        if len(v)!=21 or not np.all(np.isfinite(v)):return None
        return v
    def wait(self,cond,timeout=15):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            a=self.state()
            if a is not None and cond(a):return a
            time.sleep(.005)
        raise RuntimeError('No matching state/command acknowledgement; do not press Play')
    def initialize(self):
        # World paused; one step makes native velocity components available.
        c=WorldControl();c.pause=True;c.multi_step=1
        if not self.request('/world/research_pickup/control',c,Boolean).data:raise RuntimeError('initial step refused')
        a=self.wait(lambda a:a[0]>=.001-1e-9);self.t=a[0];self.seq=int(a[3]);return self.pl.to_com(a[4:])
    def step(self,u,n=20):
        if self.t is None:raise RuntimeError('initialize first')
        msg=Double_V();msg.data.extend(map(float,u));self.seq+=1
        if not self.request('/x500_v1/set_motors',msg,Boolean).data:raise RuntimeError('motor input rejected')
        # Wait for command component to be installed while paused, before advancing time.
        self.wait(lambda a:int(a[3])==self.seq and abs(a[0]-self.t)<1e-8)
        c=WorldControl();c.pause=True;c.multi_step=n
        if not self.request('/world/research_pickup/control',c,Boolean).data:raise RuntimeError('step rejected')
        target=self.t+n*.001;a=self.wait(lambda a:a[0]>=target-1e-9)
        if abs(a[0]-target)>1e-8 or int(a[3])!=self.seq:raise RuntimeError('clock or actuator sequence mismatch')
        self.t=a[0];return self.pl.to_com(a[4:])
