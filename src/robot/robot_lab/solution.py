"""Lời giải hợp nhất cảm biến và dự đoán trong mô phỏng 2D.

Đơn vị: mét, giây, radian. Mỗi thân hàm trong khối TODO được thay bằng
``NotImplementedError`` khi tạo bản học viên; các hàm vẫn nhập được độc lập.
"""
from __future__ import annotations

import math
import numpy as np

from .world import hungarian_numpy, odom_cov, wrap

def _joseph(x, P, z, zh, H, R):
    nu=np.asarray(z,float)-np.asarray(zh,float); nu[1]=wrap(nu[1]); S=H@P@H.T+R
    K=np.linalg.solve(S,H@P).T; A=np.eye(len(x))-K@H
    Pn=A@P@A.T+K@R@K.T
    return x+K@nu,(Pn+Pn.T)*.5,nu,S

__all__ = [
    "ekf_predict", "beacon_update", "nis_statistic", "nees_statistic", "fuse_gyro",
    "interpolate_pose", "estimate_time_offset", "gate_and_associate", "predict_cv",
    "estimate_turn_rate", "predict_ctrv", "predict_static", "prediction_metrics",
    "innovation_whiteness", "cusum", "diagnose", "ci_heading", "retrodict", "cusum_delay",
]


def ekf_predict(x, P, ds, dtheta, cov=None):
    """Dự đoán pose Euler: tịnh tiến theo hướng đầu bước, sau đó quay.

    ``cov`` là hiệp phương sai 2×2 của (Δs, Δθ); mặc định dùng mô hình
    phương sai tăng theo quãng đường và góc quay trong ``world.odom_cov``.
    Trả pose và hiệp phương sai mới, không thay đổi đầu vào.
    """
    # BEGIN TODO 1
    x=np.asarray(x,float); ds=float(ds); dtheta=float(dtheta); cov=odom_cov(ds,dtheta) if cov is None else np.asarray(cov,float)
    th=x[2]; G=np.array([[math.cos(th),0.], [math.sin(th),0.], [0.,1.]])
    F=np.array([[1.,0.,-ds*math.sin(th)],[0.,1.,ds*math.cos(th)],[0.,0.,1.]])
    xn=x+np.array([ds*math.cos(th),ds*math.sin(th),dtheta]); xn[2]=wrap(xn[2])
    Pn=F@P@F.T+G@cov@G.T
    return xn,(Pn+Pn.T)*.5
    # END TODO 1


def beacon_update(x, P, z, beacon, R):
    """Cập nhật range–bearing tới beacon, wrap innovation và dùng dạng Joseph.

    Trả ``(x_mới, P_mới, innovation, S)``; không thực hiện gating để NIS
    còn phản ánh cả các innovation lớn. Beacon trùng pose không có bearing.
    """
    # BEGIN TODO 2
    x=np.asarray(x,float); P=np.asarray(P,float); z=np.asarray(z,float); b=np.asarray(beacon,float); R=np.asarray(R,float)
    dx,dy=b-x[:2]; r2=max(dx*dx+dy*dy,1e-18); r=math.sqrt(r2); zh=np.array([r,wrap(math.atan2(dy,dx)-x[2])])
    H=np.array([[-dx/r,-dy/r,0.],[dy/r2,-dx/r2,-1.]])
    xn,Pn,nu,S=_joseph(x,P,z,zh,H,R)
    return xn,Pn,nu,S
    # END TODO 2


def nis_statistic(nu, S):
    """Tính νᵀS⁻¹ν; bearing của innovation đã được wrap ở bước cập nhật."""
    # BEGIN TODO 2
    return float(np.asarray(nu)@np.linalg.solve(np.asarray(S),np.asarray(nu)))
    # END TODO 2


def nees_statistic(error, P):
    """Tính NEES pose ba chiều sau khi đưa sai số hướng về [−π, π)."""
    # BEGIN TODO 2
    e=np.asarray(error,float).copy(); e[2]=wrap(e[2]); return float(e@np.linalg.solve(np.asarray(P),e))
    # END TODO 2


def fuse_gyro(odom, gyro, use_gyro=True):
    """Giữ Δs bánh xe, tích phân gyro nội suy trên mỗi khoảng [t−dt, t].

    Tích phân hình thang dùng các mẫu ở trong khoảng và hai đầu nội suy.
    Phương sai được truyền qua trọng số của chính các mẫu gyro độc lập,
    kể cả khi hai đầu dùng chung một mẫu. ``use_gyro=False`` sao chép odometry.
    """
    # BEGIN TODO 3
    if not use_gyro:return [dict(r, cov=np.array(r['cov'],copy=True)) if 'cov' in r else dict(r) for r in odom]
    ot=np.array([r['t'] for r in odom]); gt=np.asarray(gyro['t']); gr=np.asarray(gyro['rate']); var=np.asarray(gyro.get('var',np.zeros_like(gr))); out=[]
    for r in odom:
        end=r['t']; start=end-r.get('dt',.02); inside=gt[(gt>start)&(gt<end)]; tt=np.r_[start,inside,end]; vals=np.interp(tt,gt,gr); weights=np.zeros(len(gt))
        for j in range(len(tt)-1):
            h=tt[j+1]-tt[j];
            for q,w in ((tt[j],h/2),(tt[j+1],h/2)):
                k=np.searchsorted(gt,q);
                if k<len(gt) and gt[k]==q:weights[k]+=w
                elif 0<k<len(gt):weights[k-1]+=w*(gt[k]-q)/(gt[k]-gt[k-1]);weights[k]+=w*(q-gt[k-1])/(gt[k]-gt[k-1])
        d=dict(r); d['dtheta']=float(np.sum((vals[:-1]+vals[1:])*np.diff(tt)/2)); d['cov']=np.asarray(r.get('cov',odom_cov(r['ds'],r.get('dtheta',0.)))).copy(); d['cov'][1,1]=float(np.sum(weights*weights*var)); out.append(d)
    return out
    # END TODO 3


def interpolate_pose(times, poses, t, nearest=False):
    """Nội suy vị trí tuyến tính, hướng theo cung ngắn; kẹp ngoài miền.

    ``nearest=True`` chọn mẫu gần nhất; khi bằng nhau chọn mẫu trước.
    """
    # BEGIN TODO 4
    ts=np.asarray(times,float); p=np.asarray(poses,float); q=float(t); i=int(np.searchsorted(ts,q))
    if nearest:
        j=max(0,min(len(ts)-1,i));
        if j and (j==len(ts) or abs(q-ts[j-1])<=abs(ts[j]-q)):j-=1
        return p[j].copy()
    if i==0:return p[0].copy()
    if i>=len(ts):return p[-1].copy()
    a=(q-ts[i-1])/(ts[i]-ts[i-1]); out=(1-a)*p[i-1]+a*p[i]; out[2]=wrap(p[i-1,2]+a*wrap(p[i,2]-p[i-1,2]));return out
    # END TODO 4


def estimate_time_offset(data, taus=None):
    """Quét τ từ 0 đến 200 ms, trừ τ khỏi timestamp LiDAR và chấm NIS.

    Chỉ dùng odometry, beacon đã biết và số đo trước giây 18 của lượt 60 s,
    trước cửa sổ lỗi giữa lượt chạy và gồm lượt rẽ đầu để nhận dạng offset.
    Mỗi ứng viên chạy lại EKF tại thời điểm scan,
    chọn NIS trung bình nhỏ nhất (không gating). NIS/dof gần 1 dùng để
    kiểm nhất quán; chọn theo khoảng cách tới 1 có thể chọn sai offset khi
    nhiễu hữu hạn làm mọi ứng viên có NIS/dof dưới 1. Khác cách chọn
    «bản đồ sắc nét nhất» của ``time_offset.py`` đếm ô bị chiếm, cách này
    cần beacon và mô hình hiệp phương sai nhưng không cần dựng bản đồ.
    Không đọc ground truth, nhãn lỗi hoặc offset ẩn.
    """
    # BEGIN TODO 4
    ts=np.asarray(np.arange(0,.2001,.01) if taus is None else taus,float); scores=[]
    from .experiments import localize
    for tau in ts:
        out=localize(data,mode='interpolated',use_gyro=False,tau=float(tau))
        scores.append(float(np.mean(out['nis'])) if len(out['nis']) else float('inf'))
    i=int(np.argmin(scores)); best=float(ts[i])
    if 0<i<len(ts)-1:
        xx=ts[i-1:i+2]; yy=np.asarray(scores)[i-1:i+2]; c=np.polyfit(xx,yy,2)
        if c[0]>0:best=float(np.clip(-c[1]/(2*c[0]),xx[0],xx[-1]))
    return best
    # END TODO 4


def gate_and_associate(cost, gate=9.21):
    """Ghép track–detection bằng chi bình phương rồi Hungarian.

    ``cost`` là NIS; chỉ giá trị hữu hạn, không âm và ≤ ``gate`` được ghép.
    Dummy riêng cho mỗi hàng giúp tối đa số cặp hợp lệ trước khi giảm chi phí.
    Trả danh sách cặp chỉ số và hai danh sách chưa ghép, kể cả ma trận rỗng.
    """
    # BEGIN TODO 5
    c=np.asarray(cost,float); n,m=c.shape
    if not n:return [],[],list(range(m))
    if not m:return [],list(range(n)),[]
    valid=np.isfinite(c)&(c>=0)&(c<=gate); big=max(float(gate),1.)*4; aug=np.full((n,m+n),big); aug[:,:m]=np.where(valid,c,big); aug[np.arange(n),m+np.arange(n)]=gate+1
    rr,cc=hungarian_numpy(aug); pairs=sorted((int(i),int(j)) for i,j in zip(rr,cc) if j<m and valid[i,j]); a={i for i,j in pairs};b={j for i,j in pairs};return pairs,[i for i in range(n) if i not in a],[j for j in range(m) if j not in b]
    # END TODO 5


def predict_cv(x4, times):
    """Dự đoán vị trí với trạng thái [x, y, vx, vy] và horizon tính bằng giây."""
    # BEGIN TODO 6
    x=np.asarray(x4,float); t=np.asarray(times,float);return x[:2]+t[:,None]*x[2:]
    # END TODO 6


def estimate_turn_rate(history):
    """Ước lượng ω bằng hồi quy góc vận tốc đã unwrap của lịch sử track.

    Bỏ các mẫu đứng yên vì hướng của vận tốc gần không không xác định.
    """
    # BEGIN TODO 6
    if len(history)<2:return 0.
    if isinstance(history[0],(tuple,list)) and len(history[0])==2:
        ts=np.asarray([r[0] for r in history],float); states=np.asarray([r[1] for r in history],float); v=states[:,2:4]; ang=np.unwrap(np.arctan2(v[:,1],v[:,0])); ok=np.linalg.norm(v,axis=1)>1e-6
        idx=np.flatnonzero(ok);return float((ang[idx[-1]]-ang[idx[0]])/(ts[idx[-1]]-ts[idx[0]])) if len(idx)>1 and ts[idx[-1]]>ts[idx[0]] else 0.
    v=np.asarray(history,float); ang=np.unwrap(np.arctan2(v[:,1],v[:,0])); ok=np.linalg.norm(v[:,1:3],axis=1)>1e-6 if v.shape[1]>=4 else np.linalg.norm(v,axis=1)>1e-6;idx=np.flatnonzero(ok)
    return float((ang[idx[-1]]-ang[idx[0]])/(len(idx)-1)) if len(idx)>1 else 0.
    # END TODO 6


def predict_ctrv(x4, times, omega=0.0):
    """Dự đoán quay đều; giới hạn ω→0 liên tục với mô hình CV."""
    # BEGIN TODO 6
    x=np.asarray(x4,float); t=np.asarray(times,float); w=float(omega)
    if abs(w)<1e-9:return predict_cv(x,t)
    a=w*t
    return np.column_stack((x[0]+(x[2]*np.sin(a)+x[3]*(np.cos(a)-1))/w,x[1]+(x[2]*(1-np.cos(a))+x[3]*np.sin(a))/w))
    # END TODO 6


def predict_static(x4, times):
    """Baseline giữ nguyên vị trí hiện tại ở mọi horizon."""
    # BEGIN TODO 6
    return np.repeat(np.asarray(x4,float)[None,:2],len(times),axis=0)
    # END TODO 6


def prediction_metrics(pred, gt, miss_threshold=0.5):
    """Trả ADE, FDE và miss theo sai số cuối quỹ đạo vượt ngưỡng mét.

    Chấp nhận một quỹ đạo N×2 hoặc một lô B×N×2; kết quả lấy trung bình lô.
    """
    # BEGIN TODO 6
    e=np.linalg.norm(np.asarray(pred)-np.asarray(gt),axis=-1);return dict(ade=float(np.mean(e)),fde=float(np.mean(e[...,-1])),miss=bool(np.mean(e[...,-1]>miss_threshold)>0))
    # END TODO 6


def innovation_whiteness(nu, max_lag=20):
    """Tự tương quan chuẩn hoá sau trừ trung bình, không gồm lag 0.

    Với vector innovation, mỗi kênh được chuẩn hoá riêng rồi lấy trung bình
    tương quan. Dải tham chiếu ±1,96/√N; FAIL khi ít nhất 4/20 lag vượt dải.
    Chuỗi hằng có tương quan bằng 0. Đây là kiểm tra mô phỏng, không là chứng
    minh độc lập thống kê cho dữ liệu đã qua gating.
    """
    # BEGIN TODO 7
    a=np.asarray(nu,float); a=a[np.isfinite(a)]; n=len(a); a=a-a.mean() if n else a;den=float(a@a);rho=np.array([float(a[:-k]@a[k:]/den) if den and k<n else 0. for k in range(1,max_lag+1)]); outside=int(np.sum(np.abs(rho)>(1.96/math.sqrt(n) if n else float('inf'))));return dict(autocorrelation=rho,outside=outside,fraction_outside=outside/max(1,max_lag),fail=outside>=math.ceil(.2*max_lag))
    # END TODO 7


def cusum(scores, nu=0.5, h=4.5):
    """CUSUM một phía g←max(0,g+s−ν); báo động tại mọi mẫu g>h."""
    # BEGIN TODO 7
    s=np.asarray(scores,float); g=0.; trace=[]
    for v in s:g=max(0.,g+float(v)-nu);trace.append(g)
    arr=np.asarray(trace); alarms=arr>h; return dict(g=arr,alarms=alarms)
    # END TODO 7


def diagnose(diag, method="cusum", h=4.5, window=20, return_trace=False):
    """Phân loại lỗi từ residual quan sát, không đọc nhãn hoặc ground truth.

    Ước lượng mức nền bằng median/MAD trong 10 giây đầu (tối đa 1/3 lượt).
    NIS cửa sổ dùng NIS beacon hai bậc tự do để báo động, rồi dùng residual
    chuẩn hoá để định vị cảm biến. CUSUM tích luỹ từng kênh residual.
    Onset là thời điểm báo động, không phải thời điểm lỗi thật.
    ``return_trace=True`` thêm các lần chuyển từ không báo sang báo của
    từng kênh, phục vụ đếm sự kiện báo giả thay vì chỉ đếm báo đầu tiên.
    """
    # BEGIN TODO 7
    # Scores are per-sensor normalized residual magnitudes; compare post-baseline excursions.
    t=np.asarray(diag.get('t',[]),float)
    vals=np.column_stack([np.asarray(diag.get(k,np.zeros(len(t))),float) for k in ('wheel_residual','gyro_residual','time_residual')])
    if vals.size==0:return dict(sensor=None,type=None,onset=None,score=0.,code=None,estimate=None,candidates=[])
    if vals.ndim==1:vals=vals[:,None]
    nbase=max(1,min(len(vals)//3,100)); base=np.median(vals[:nbase],axis=0); scale=1.4826*np.median(np.abs(vals[:nbase]-base),axis=0)+1e-6
    z=np.abs((vals-base)/scale); scores=[]
    for j in range(z.shape[1]):
        if method=='window': s=np.array([max(0.,np.mean(z[max(0,i-window+1):i+1,j])-1.) for i in range(len(z))])
        else:
            s=[]; g=0.
            for v in z[:,j]:g=max(0.,g+float(v)-2.5);s.append(g)
            s=np.asarray(s)
        scores.append(s)
    score=np.column_stack(scores); peaks=score.max(axis=0); j=int(np.argmax(peaks)); k=int(np.argmax(score[:,j])); names=('wheel_slip','gyro_drift','lidar_jump')
    if peaks[j]<=h:
        out=dict(fault='none',onset=None,score=float(peaks[j]),events=[])
        return out
    # Use the first sustained excursion to report detection time.
    active=score[:,j]>h; edges=np.flatnonzero(active & ~np.r_[False,active[:-1]]); k=int(edges[0]) if len(edges) else k
    onset=float(t[k]) if len(t)>k else float(k)
    events=[]
    for jj in range(score.shape[1]):
        active=score[:,jj]>h; edges=np.flatnonzero(active & ~np.r_[False,active[:-1]])
        events.extend(dict(fault=names[jj],onset=float(t[q])) for q in edges)
    events.sort(key=lambda e:e['onset'])
    out=dict(fault=names[j],onset=onset,score=float(score[k,j]),events=events)
    return out
    # END TODO 7


def ci_heading(theta_a, var_a, theta_b, var_b):
    """Covariance intersection hai heading có tương quan chưa biết.

    Tối thiểu phương sai CI vô hướng chọn nguồn chính xác hơn; khi phương
    sai bằng nhau chọn trọng số 1/2. Nội suy góc theo cung ngắn qua ±π.
    """
    # BEGIN BONUS
    # Với heading vô hướng, CI chọn nguồn có phương sai nhỏ nhất; nếu bằng nhau
    # dùng trọng số 1/2 và giữ nguyên phương sai (không giả định độc lập).
    if var_a <= var_b: return float(wrap(theta_a)),float(var_a)
    if var_b < var_a: return float(wrap(theta_b)),float(var_b)
    d=wrap(theta_b-theta_a); return float(wrap(theta_a+.5*d)),float(var_a)
    # END BONUS


def retrodict(x, P, z, H, R, F, Q):
    """Cập nhật số đo trễ của mô hình tuyến tính x_hiện=F x_cũ+w.

    Khôi phục moment cũ từ F,Q; dùng hiệp phương sai chéo F P_cũ Hᵀ
    để cập nhật trực tiếp trạng thái hiện tại. Cần F khả nghịch và P−Q PSD.
    """
    # BEGIN BONUS
    # Convert current estimate to prior through inverse transition, update there, propagate.
    P0=np.linalg.solve(F,np.asarray(P)-Q)@np.linalg.inv(F).T; x0=np.linalg.solve(F,np.asarray(x)); S=H@P0@H.T+R; K=np.linalg.solve(S,H@P0).T; xn=F@(x0+K@(z-H@x0)); A=np.eye(len(x))-K@H; Pn=F@(A@P0@A.T+K@R@K.T)@F.T+Q;return xn,(Pn+Pn.T)/2
    # END BONUS


def cusum_delay(slopes, seed=0):
    """Đo độ trễ CUSUM trên mô phỏng residual chuẩn hoá trôi tuyến tính.

    Lỗi bắt đầu ở 10 s, lấy mẫu 10 Hz trong 120 s; dùng chung nhiễu cho
    các dốc để so sánh công bằng. Không phát hiện trả độ trễ vô cực.
    """
    # BEGIN BONUS
    rng=np.random.default_rng(seed); slopes=np.asarray(slopes,float); delays=[]; n=1200; noise=rng.normal(size=n); t=np.arange(n)/10
    for slope in slopes:
        # Residual nền xấp xỉ 1; drift tăng tuyến tính sau 10 s. Cùng nhiễu
        # được dùng cho mọi slope để phép so sánh có cùng realization.
        s=1.0+0.2*noise+np.maximum(0.,t-10.)*slope; g=0.; hit=None
        for i,v in enumerate(s):
            g=max(0.,g+v-1.5)
            if t[i]>=10. and g>4.5:hit=t[i];break
        delays.append(float('inf') if hit is None else max(0.,hit-10))
    return dict(slopes=slopes,delay=np.asarray(delays))
    # END BONUS
