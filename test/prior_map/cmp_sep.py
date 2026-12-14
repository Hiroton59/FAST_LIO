"""統合型の軌跡（FAST-LIO の /Odometry，map→IMU）を base_link に直し，分離型の結果（loc_recorder の json の loc，map→base_link）と比べる．
使い方: python3 cmp_sep.py 分離型.json 統合型_odom.csv ...
"""
import sys, json, numpy as np, warnings; warnings.filterwarnings('ignore')
from scipy.spatial.transform import Rotation as R
Ti=np.eye(4); Ti[:3,:3]=R.from_euler('y',0.2618).as_matrix(); Ti[:3,3]=[0.2992,0.0233,0.0545]; Tii=np.linalg.inv(Ti)
ref=np.array(json.load(open(sys.argv[1]))['loc'])
for f in sys.argv[2:]:
    o=np.loadtxt(f,delimiter=',')
    B=[]
    for r in o:
        T=np.eye(4); T[:3,:3]=R.from_quat(r[4:8]).as_matrix(); T[:3,3]=r[1:4]; T=T@Tii
        B.append([r[0],*T[:3,3],R.from_matrix(T[:3,:3]).as_euler('xyz')[2]])
    B=np.array(B)
    t=ref[:,0]; m=(t>=B[0,0])&(t<=B[-1,0]); t=t[m]
    p=np.stack([np.interp(t,B[:,0],B[:,i]) for i in (1,2)],1)
    yb=np.unwrap(B[:,4]); y=np.interp(t,B[:,0],yb)
    yr=R.from_quat(ref[m,4:8]).as_euler('xyz')[:,2]
    d=np.linalg.norm(p-ref[m,1:3],axis=1); dy=np.degrees(np.angle(np.exp(1j*(y-yr))))
    print(f'{f}: n={len(t)} xy RMS {np.sqrt((d**2).mean()):.3f} m max {d.max():.3f} m (t={t[d.argmax()]-B[0,0]:.1f}s), yaw max {abs(dy).max():.2f} deg; start {B[0,1:3].round(3)} end {B[-1,1:3].round(3)} z range {B[:,3].min():.3f}..{B[:,3].max():.3f}')
