"""Adapter for dynamic Cartesian QP (including optional secondary stage)."""
import numpy as np
from .dynamic_collision_constraints import robust_rows,rate_constraints
from .safety_supervisor import SafetySupervisor


class DynamicCollisionController:
    def __init__(self,cartesian,oracle,settings,enabled=True):
        self.cartesian,self.oracle,self.settings=cartesian,oracle,settings
        self.enabled=enabled
        self.previous=np.zeros(9)
        self.supervisor=SafetySupervisor()

    def command(self,state,target):
        cart=self.cartesian
        extra=rate_constraints(self.previous,cart.settings.dt,self.settings)
        details=[]
        if self.enabled:
            rows=self.oracle.sample(gradients=True)
            collision,details=robust_rows(rows,cart.kin.basis(state),cart.runtime.data.qvel,self.settings)
            extra=extra.append(collision)
        cmd=cart.command(state,target,extra=extra)
        if cmd.velocity is not None:
            self.previous=cmd.velocity.copy()
        return cmd,details

    def brake_step(self):
        """Zero drive reference plus measured arm hold; actual velocity decays dynamically."""
        self.cartesian.runtime.step(np.zeros(3),self.supervisor.hold,np.zeros(7))
