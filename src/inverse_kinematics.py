import time
import numpy as np

# 三轴共面俯仰角之和；腕滚转抵消底座转角。零偏由官方 body 四元数得到。
ROLL_OFFSET = 2*np.arctan2(.0172091,.706897)
A = np.array([[0,1,1,1,0],[-1,0,0,0,1.]])
W = .08  # m/rad，统一位置与方向误差的尺度


def solve(kin,xyz,start,pitch=np.pi/2,method='dls',limit=80):
    t = time.perf_counter()
    lo,hi = kin.r.lo[:5],kin.r.hi[:5]
    q = np.clip(start[:5],lo,hi)
    peak, minimum = 0., np.inf
    for k in range(limit+1):
        p,_ = kin.fk(q)
        dp = xyz-p
        da = [pitch,ROLL_OFFSET]-A@q
        ok = np.linalg.norm(dp)<.0001 and np.max(abs(da))<.001
        if ok or k==limit:
            break
        J = np.vstack([kin.jac()[0], W*A])
        e = np.r_[dp,W*da]
        # 奇异方向的 1/s 被 s/(s²+λ²) 替代。两种方法共用限幅和限位投影。
        U,s,Vt = np.linalg.svd(J,full_matrices=False)
        minimum = min(minimum,s[-1])
        if method=='dls':
            lam = .002+.012*max(0,1-s[-1]/.02)
            gain = s/(s*s+lam*lam)
        else:
            gain = np.divide(1.,s,out=np.zeros_like(s),where=s>1e-12)
        dq = Vt.T@(gain*(U.T@e))
        peak = max(peak,np.linalg.norm(dq))
        q = np.clip(q+dq/max(1,np.linalg.norm(dq)/.24),lo,hi)
    return q,dict(ok=bool(ok),iters=k,residual_mm=np.linalg.norm(dp)*1000,
                  direction_rad=max(abs(da)),raw_step_rad=peak,min_sigma=minimum if k else None,
                  solve_ms=(time.perf_counter()-t)*1000)
