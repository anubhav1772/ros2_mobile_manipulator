"""Conditional robust velocity dampers and command-rate limits."""
from dataclasses import dataclass
import json
from pathlib import Path
import numpy as np
from .motion_constraints import LinearConstraints


@dataclass(frozen=True)
class RobustSettings:
    alpha: float = 3.
    activation_m: float = .065
    cutoff_m: float = .15
    delay_s: float = .04
    clearance_decel_m_s2: float = .4
    velocity_error: tuple = (.04,.04,.05,.06,.06,.06,.06,.06,.06)
    command_acceleration: tuple = (.35,.35,.6,.8,.8,.8,.8,.8,.8)
    reserve_time_s: float = .03
    residual_gain: float = 1.5
    tolerance_m: float = 1e-6
    monitor_dt: float = .005
    brake_timeout_s: float = 3.

    def __post_init__(self):
        scalars = [self.alpha,self.activation_m,self.cutoff_m,self.delay_s,self.clearance_decel_m_s2,self.reserve_time_s,self.residual_gain,self.tolerance_m,self.monitor_dt,self.brake_timeout_s]
        if not np.isfinite(scalars).all() or min(scalars)<=0 or self.residual_gain<1 or self.cutoff_m<=self.activation_m or self.tolerance_m>=self.activation_m:
            raise ValueError('Invalid robustness settings')
        for name in ('velocity_error','command_acceleration'):
            x=np.asarray(getattr(self,name),dtype=float)
            if x.shape!=(9,) or not np.isfinite(x).all() or np.any(x<0) or (name=='command_acceleration' and np.any(x==0)):
                raise ValueError(f'Invalid {name}')
            object.__setattr__(self,name,tuple(map(float,x)))

    @classmethod
    def load(cls,path):
        return cls(**json.loads(Path(path).read_text()))


def rate_constraints(previous, dt, cfg):
    previous=np.asarray(previous,dtype=float)
    if previous.shape!=(9,) or not np.isfinite(previous).all() or not np.isfinite(dt) or dt<=0:
        raise ValueError('Invalid previous command or dt')
    du=dt*np.asarray(cfg.command_acceleration)
    return LinearConstraints(np.eye(9),previous-du,previous+du)


def stopping_distance(approach, delay, decel):
    v=np.maximum(0.,np.asarray(approach,dtype=float))
    if not np.isfinite(v).all() or not np.isfinite([delay,decel]).all() or delay<0 or decel<=0:
        raise ValueError('Invalid stopping model')
    return v*delay+v*v/(2*decel)


def robust_rows(rows,B,qvel,cfg):
    """Jd u >= -alpha*(gap - reserve - braking) + error support + adverse residual.

    Error envelope and clearance deceleration are experimental assumptions. Measured
    residual is adverse-rate compensated, not a certified future disturbance bound.
    No uniform inflation of tight, nearly invariant mechanical interface margins.
    """
    B,qvel=np.asarray(B,dtype=float),np.asarray(qvel,dtype=float)
    if B.ndim!=2 or B.shape[1]!=9 or qvel.shape!=(B.shape[0],) or not np.isfinite(B).all() or not np.isfinite(qvel).all() or np.linalg.matrix_rank(B)!=9:
        raise ValueError('Invalid native velocity basis')
    measured=np.linalg.lstsq(B,qvel,rcond=None)[0]
    residual=qvel-B@measured
    A,lower,details=[],[],[]
    for row in rows:
        if not np.isfinite([row.distance,row.margin]).all() or row.margin<0:
            raise ValueError(f'Invalid clearance {row.pair}')
        if row.capped:
            if row.gap<=cfg.activation_m:
                raise ValueError(f'Insufficient cutoff {row.pair}')
            continue
        if row.distance<=1e-9 or row.gap < -cfg.tolerance_m:
            raise ValueError(f'Invalid measured clearance {row.pair}')
        if row.gap>cfg.activation_m:
            continue
        g=np.asarray(row.native_gradient,dtype=float)
        if g.shape!=(B.shape[0],) or not np.isfinite(g).all():
            raise ValueError(f'Unavailable native gradient {row.pair}')
        j=g@B
        support=float(np.abs(j)@cfg.velocity_error)
        passive=float(g@residual)
        adverse=cfg.residual_gain*max(0.,-passive)
        approach=max(0.,-float(g@qvel))
        brake=float(stopping_distance(approach,cfg.delay_s,cfg.clearance_decel_m_s2))
        reserve=cfg.reserve_time_s*(support+adverse)
        bound=-cfg.alpha*(row.gap-reserve-brake)+support+adverse
        A.append(j); lower.append(bound)
        details.append(dict(pair=row.pair,gap_m=row.gap,approach_m_s=approach,braking_m=brake,reserve_m=reserve,error_support_m_s=support,adverse_residual_m_s=adverse,lower_m_s=bound))
    return LinearConstraints(np.asarray(A).reshape(-1,9),np.asarray(lower),np.full(len(A),np.inf)),details
