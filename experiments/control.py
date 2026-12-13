from src.robot_model import *
from src.controller import Controller
from src.inverse_kinematics import solve


def benchmark():
    summary=[]
    for mode in ['step','smooth']:
        r=Robot()
        c=Controller(r,mode,trace=True)
        goal,info=solve(c.kin,[.235,-.085,.067],HOME)
        assert info['ok']
        goal=np.r_[goal,HOME[-1]]
        c.move('move',goal,.85)
        c.move('hold',goal,.65)
        save(f'results/{mode}.csv',c.logs)
        def mat(key,n=5):
            return np.array([[row[key+str(i)] for i in range(n)] for row in c.logs])
        def rms(a):
            return np.sqrt(np.mean(a*a))
        e=mat('q')-mat('ref')
        terminal=np.linalg.norm(mat('p',3)-c.kin.fk(goal)[0],axis=1)*1000
        bad=np.flatnonzero((terminal>2)|(np.max(abs(mat('q')-goal[:5]),axis=1)>.01))
        k=bad[-1]+1 if len(bad) else 0
        summary.append(dict(mode=mode,tcp_rmse_mm=rms(np.array(c.errors)),tcp_max_mm=max(c.errors),
                    joint_rmse_rad=rms(e),joint_peak_rad=abs(e).max(),peak_rad_s=abs(mat('v')).max(),
                    jerk_rms_rad_s3=rms(np.diff(mat('v'),n=2,axis=0)/c.dt**2),
                    peak_Nm=abs(mat('tau')).max(),rms_Nm=rms(mat('tau')),
                    completion_s=(k+1)*c.dt if k<len(terminal) else None,
                    settle_after_command_s=max(0,(k+1)*c.dt-(.01 if mode=='step' else .85)) if k<len(terminal) else None,
                    final_mm=terminal[-1],window_s=1.5))
    save('results/control.csv',summary)

if __name__=='__main__':
    benchmark()
