"""Latched brake/hold supervisor; braking is measured, not presumed instantaneous."""
import numpy as np


def slow(state):
    return bool(np.linalg.norm(state['base_twist'][:2])<.025 and abs(state['base_twist'][2])<.05 and np.max(np.abs(state['dq'][:6]))<.03)


class SafetySupervisor:
    def __init__(self):
        self.mode='tracking'
        self.reason=None
        self.hold=None
        self.start=None
        self.dwell=0.

    def brake(self,state,now,reason,limits):
        if self.mode!='tracking':
            return
        self.mode='braking'; self.reason=str(reason); self.start=float(now)
        self.hold=np.asarray(state['q'],dtype=float).copy()
        self.hold[:6]=np.clip(self.hold[:6],limits[:,0]+1e-7,limits[:,1]-1e-7)

    def update(self,state,dt,now,timeout):
        if self.mode!='braking':
            return
        self.dwell=self.dwell+dt if slow(state) else 0.
        if self.dwell>=.5:
            self.mode='hold'
        elif now-self.start>=timeout:
            self.mode='fault'
