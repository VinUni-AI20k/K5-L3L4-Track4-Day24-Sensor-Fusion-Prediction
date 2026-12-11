"""Day 24 · Nhánh AV · Phần bạn tự viết (TODO 1–8 và BONUS).

Mỗi TODO nằm giữa hai dòng ``# BEGIN TODO n`` / ``# END TODO n``. Chỉ sửa phần thân giữa hai dòng
đó; chữ ký hàm, docstring và tên hàm giữ nguyên vì ``scaffold.py``, ``experiments.py`` và bộ test gọi
đúng các tên này.

Quy ước dùng chung:

* trạng thái mục tiêu ``x4 = [x, y, vx, vy]`` trong hệ toạ độ thế giới (mô hình vận tốc không đổi, CV);
* tư thế xe ego ``ego = (ex, ey, eyaw, evx, evy)`` (vị trí, hướng, vận tốc trong hệ thế giới);
* radar đo ``[r, bearing, range_rate]``, camera đo ``[r, bearing]``; bearing đo so với hướng xe ego,
  dương ngược chiều kim đồng hồ, luôn gói về ``[-pi, pi)``;
* dự đoán quỹ đạo cho 12 thời điểm 0.5, 1.0, …, 6.0 s (``HORIZONS``).

Chỉ dùng NumPy (và các hàm tiện ích có sẵn trong ``avsim``).
"""
from __future__ import annotations

import copy
import math

import numpy as np

from avsim.assign import hungarian_numpy
from avsim.metrics import chi2_ppf

__all__ = [
    "HORIZONS", "wrap_angle",
    "cv_transition", "process_noise",
    "h_polar", "H_polar", "joseph_update",
    "nis_statistic", "nis_consistency", "innovation_whiteness",
    "gate_and_associate",
    "estimate_time_offset",
    "predict_cv", "estimate_turn_rate", "predict_ctrv",
    "predict_multimodal", "brier_min_fde",
    "diagnose",
    "ci_fuse", "oosm_reprocess", "cusum",
]

HORIZONS = np.arange(1, 13) * 0.5  # 0.5 … 6.0 s


def wrap_angle(a):
    """Gói góc (rad) về ``[-pi, pi)``; nhận số hoặc mảng."""
    return (np.asarray(a, float) + math.pi) % (2 * math.pi) - math.pi


# =============================================================================== TODO 1
def cv_transition(dt: float) -> np.ndarray:
    """Ma trận chuyển trạng thái F (4×4) của mô hình vận tốc không đổi sau bước ``dt`` giây.

    ``x_{k+1} = F x_k`` với ``x = [x, y, vx, vy]``.
    """
    # BEGIN TODO 1
    dt = float(dt)
    return np.array([[1., 0., dt, 0.], [0., 1., 0., dt], [0., 0., 1., 0.], [0., 0., 0., 1.]])
    # END TODO 1


def process_noise(dt: float, sigma_a: float) -> np.ndarray:
    """Nhiễu quá trình Q (4×4) của mô hình gia tốc trắng rời rạc.

    Gia tốc là nhiễu trắng độ lệch chuẩn ``sigma_a`` (m/s²) trên mỗi trục, giữ không đổi trong bước
    ``dt``. Với ``q = sigma_a²``: khối vị trí ``q dt⁴/4``, khối chéo vị trí–vận tốc ``q dt³/2``,
    khối vận tốc ``q dt²``; hai trục x, y độc lập. Q phải đối xứng và nửa xác định dương.
    """
    # BEGIN TODO 1
    dt, q = float(dt), float(sigma_a) ** 2
    b = q * np.array([[dt**4/4, dt**3/2], [dt**3/2, dt**2]])
    Q = np.zeros((4, 4))
    for i in (0, 1): Q[np.ix_([i, i+2], [i, i+2])] = b
    return Q
    # END TODO 1


# =============================================================================== TODO 2
def h_polar(x4, ego, m: int = 3) -> np.ndarray:
    """Phép đo dự đoán của radar (``m = 3``) hoặc camera (``m = 2``) cho trạng thái ``x4``.

    Returns:
        ``[r, bearing, range_rate][:m]`` với ``r`` khoảng cách ego–mục tiêu, ``bearing`` góc nhìn so với
        hướng xe ego (đã gói về ``[-pi, pi)``), ``range_rate`` vận tốc tương đối chiếu lên đường ngắm.
    """
    # BEGIN TODO 2
    x, y, vx, vy = np.asarray(x4, float); ex, ey, yaw, evx, evy = ego
    dx, dy = x-ex, y-ey; r2 = max(dx*dx+dy*dy, 1e-18); r = math.sqrt(r2)
    out = [r, float(wrap_angle(math.atan2(dy, dx)-yaw))]
    if m == 3: out.append(((vx-evx)*dx+(vy-evy)*dy)/r)
    return np.asarray(out[:m])
    # END TODO 2


def H_polar(x4, ego, m: int = 3) -> np.ndarray:
    """Jacobian ``∂h/∂x`` (m×4) của :func:`h_polar` tại ``x4`` (đạo hàm giải tích, không sai phân)."""
    # BEGIN TODO 2
    x, y, vx, vy = np.asarray(x4, float); ex, ey, yaw, evx, evy = ego
    dx, dy = x-ex, y-ey; r2 = max(dx*dx+dy*dy, 1e-18); r = math.sqrt(r2)
    H = np.zeros((m, 4)); H[0, :2] = [dx/r, dy/r]; H[1, :2] = [-dy/r2, dx/r2]
    if m == 3:
        a, b = vx-evx, vy-evy; dot = a*dx+b*dy
        H[2] = [-dot*dx/r**3+a/r, -dot*dy/r**3+b/r, dx/r, dy/r]
    return H
    # END TODO 2


def joseph_update(x, P, z, z_hat, H, R, angle_index=1):
    """Một bước cập nhật EKF dạng Joseph.

    Args:
        x: Trạng thái trước cập nhật ``(n,)``.
        P: Hiệp phương sai trước cập nhật ``(n, n)``.
        z: Phép đo ``(m,)``.
        z_hat: Phép đo dự đoán ``h(x)`` ``(m,)``.
        H: Jacobian ``(m, n)``.
        R: Hiệp phương sai nhiễu đo ``(m, m)``.
        angle_index: Chỉ số thành phần góc trong phép đo cần gói về ``[-pi, pi)`` (``None`` nếu không có).

    Returns:
        ``(x_new, P_new, nu, S)``: trạng thái và hiệp phương sai sau cập nhật, innovation ``nu = z − z_hat``
        (đã gói góc) và hiệp phương sai innovation ``S = H P Hᵀ + R``. ``P_new`` phải đối xứng.
    """
    # BEGIN TODO 2
    x, P, z, z_hat, H, R = map(lambda a: np.asarray(a, float), (x, P, z, z_hat, H, R))
    nu = z-z_hat
    if angle_index is not None: nu[angle_index] = wrap_angle(nu[angle_index])
    S = H@P@H.T+R; K = np.linalg.solve(S, H@P).T
    xn = x+K@nu; A = np.eye(len(x))-K@H
    Pn = A@P@A.T+K@R@K.T
    return xn, (Pn+Pn.T)*.5, nu, S
    # END TODO 2


# =============================================================================== TODO 3
def nis_statistic(nu, S) -> float:
    """Normalised innovation squared ``nuᵀ S⁻¹ nu`` (giải hệ, không nghịch đảo ma trận)."""
    # BEGIN TODO 3
    return float(np.asarray(nu) @ np.linalg.solve(np.asarray(S), np.asarray(nu)))
    # END TODO 3


def nis_consistency(nis, dof: int, alpha: float = 0.05) -> dict:
    """Kiểm tra một chuỗi NIS có phù hợp phân phối χ²(``dof``) không.

    Returns:
        dict ``mean`` (trung bình NIS), ``mean_per_dof`` (= mean/dof, kỳ vọng ≈ 1), ``lo``/``hi`` (biên
        hai phía mức ``alpha`` cho MỘT giá trị NIS, ví dụ dof = 2: [0.051, 7.378]), ``frac_inside`` (tỉ lệ
        giá trị nằm trong ``[lo, hi]``, kỳ vọng ≈ 1 − alpha) và ``n``. Bỏ qua giá trị NaN.
    """
    # BEGIN TODO 3
    vals = np.asarray(nis, float); vals = vals[np.isfinite(vals)]; lo, hi = chi2_ppf(alpha/2, dof), chi2_ppf(1-alpha/2, dof)
    mean = float(np.mean(vals)) if len(vals) else float('nan')
    return dict(mean=mean, mean_per_dof=mean/dof, lo=lo, hi=hi, frac_inside=float(np.mean((vals>=lo)&(vals<=hi))) if len(vals) else float('nan'), n=len(vals))
    # END TODO 3


def innovation_whiteness(nu, max_lag: int = 20) -> dict:
    """Kiểm tra innovation (chuẩn hoá, một chiều, theo thứ tự thời gian của MỘT track) có trắng không.

    Tự tương quan mẫu chuẩn hoá ``rho[k] = Σ e_t e_{t+k} / Σ e_t²`` (sau khi trừ trung bình) cho
    ``k = 1..max_lag``; với chuỗi trắng dài ``N``, mỗi ``rho[k]`` nằm trong ``±1.96/√N`` với xác suất ≈ 95 %.

    Returns:
        dict ``rho (max_lag,)``, ``bound``, ``n_outside`` (số lag vượt biên), ``white`` (``False`` khi
        ``n_outside >= 4`` trên 20 lag; tổng quát: ``n_outside >= ceil(0.2 · max_lag)``).
    """
    # BEGIN TODO 3
    a = np.asarray(nu, float).reshape(-1); a = a[np.isfinite(a)]; n=len(a); m=float(np.mean(a)) if n else 0.; a=a-m; den=float(a@a)
    rho=np.array([float(a[:-k]@a[k:]/den) if den>0 and k<n else 0. for k in range(1,max_lag+1)])
    bound=1.96/math.sqrt(n) if n else float('inf'); outside=int(np.sum(np.abs(rho)>bound))
    return dict(rho=rho,bound=bound,n_outside=outside,white=outside<math.ceil(.2*max_lag))
    # END TODO 3


# =============================================================================== TODO 4
def gate_and_associate(cost, gate: float):
    """Gating χ² rồi ghép tối ưu (Hungarian) giữa track và phép đo.

    Args:
        cost: ``(n_tracks, n_meas)`` khoảng cách Mahalanobis bình phương (có thể chứa ``inf``).
        gate: Ngưỡng chấp nhận, ví dụ ``chi2_ppf(0.99, m)`` (9.21 với m = 2, 11.34 với m = 3).

    Returns:
        ``(pairs, unmatched_tracks, unmatched_meas)``: ``pairs`` là list ``(i_track, j_meas)``, chỉ gồm cặp
        có ``cost <= gate``; một cặp bị loại vì gate thì cả hai phía đều thành "chưa ghép". Ma trận có thể
        không vuông hoặc rỗng. Dùng ``avsim.assign.hungarian_numpy`` (không cần SciPy).
    """
    # BEGIN TODO 4
    c=np.asarray(cost,float); n,m=c.shape
    if n==0:return [],[],list(range(m))
    if m==0:return [],list(range(n)),[]
    valid=np.isfinite(c)&(c>=0)&(c<=gate); big=max(float(gate),float(np.max(c[np.isfinite(c)])) if np.isfinite(c).any() else 1.)+1
    # private dummy columns ensure every row can remain unmatched
    aug=np.full((n,m+n), big*4); aug[:,:m]=np.where(valid,c,big*4); aug[np.arange(n),m+np.arange(n)]=big
    rr,cc=hungarian_numpy(aug); pairs=[(int(i),int(j)) for i,j in zip(rr,cc) if j<m and valid[i,j]]
    ti={i for i,j in pairs}; mj={j for i,j in pairs}
    return sorted(pairs),[i for i in range(n) if i not in ti],[j for j in range(m) if j not in mj]
    # END TODO 4


# =============================================================================== TODO 5
def estimate_time_offset(run, taus=None) -> dict:
    """Ước lượng độ trễ thêm ``tau`` (s) của một cảm biến bằng cách quét NIS.

    Args:
        run: Hàm ``run(tau) -> array`` trả về các giá trị NIS/dof của cảm biến cần kiểm tra (được giám sát
            thụ động, không kéo track) sau khi đã trừ ``tau`` khỏi time stamp của nó. ``scaffold.nis_scan_runner``
            tạo sẵn hàm này từ dữ liệu.
        taus: Các giá trị thử (s); mặc định 0, 0.05, …, 0.6.

    Returns:
        dict ``tau`` (ước lượng), ``taus`` và ``score`` (thống kê đã dùng cho từng ``tau``).

    Ý tưởng: dữ liệu cũ nhưng mang time stamp hiện tại làm mục tiêu trông như ở vị trí cũ, nên NIS lớn;
    trừ đúng ``tau`` thì innovation nhỏ nhất. Chọn ``tau`` cực tiểu hoá thống kê, rồi tinh chỉnh bằng
    parabol qua ba điểm quanh cực tiểu.
    """
    # BEGIN TODO 5
    ts=np.asarray(np.arange(0,.6001,.05) if taus is None else taus,float); scores=[]
    for tau in ts:
        a=np.asarray(run(float(tau)),float); a=a[np.isfinite(a)]; scores.append(float(np.mean(a)) if len(a) else float('inf'))
    scores=np.asarray(scores); i=int(np.argmin(scores)); best=float(ts[i])
    if 0<i<len(ts)-1:
        xx=ts[i-1:i+2]; yy=scores[i-1:i+2]
        if np.isfinite(yy).all():
            coef=np.polyfit(xx,yy,2)
            if coef[0]>0: best=float(np.clip(-coef[1]/(2*coef[0]),xx[0],xx[-1]))
    return dict(tau=best,taus=ts,score=scores)
    # END TODO 5


# =============================================================================== TODO 6
def predict_cv(x4, times=HORIZONS) -> np.ndarray:
    """Dự đoán vận tốc không đổi: vị trí ``(H, 2)`` tại các thời điểm ``times``."""
    # BEGIN TODO 6
    a=np.asarray(x4,float); t=np.asarray(times,float); return a[:2]+t[:,None]*a[2:]
    # END TODO 6


def estimate_turn_rate(vel_hist, dt: float, window: float = 1.0) -> float:
    """Tốc độ quay ω (rad/s) từ lịch sử vận tốc ``(n, 2)`` cách nhau ``dt`` giây.

    Lấy thay đổi hướng (đã gói góc) giữa mẫu cuối và mẫu cách đó ``window`` giây, chia cho thời gian.
    Trả 0 khi lịch sử quá ngắn hoặc một trong hai tốc độ < 1 m/s (hướng không xác định).
    """
    # BEGIN TODO 6
    v=np.asarray(vel_hist,float); k=int(round(window/dt));
    if k<1 or len(v)<=k or np.linalg.norm(v[-1])<1 or np.linalg.norm(v[-1-k])<1:return 0.
    return float(wrap_angle(math.atan2(v[-1,1],v[-1,0])-math.atan2(v[-1-k,1],v[-1-k,0]))/(k*dt))
    # END TODO 6


def predict_ctrv(x4, omega: float, tau: float = 3.0, times=HORIZONS) -> np.ndarray:
    """Dự đoán tốc độ quay và vận tốc không đổi (CTRV), ω giảm dần với hằng số thời gian ``tau``.

    Hướng ``yaw(t) = yaw0 + ω·tau·(1 − e^{−t/tau})`` (``tau = inf`` là CTRV sách giáo khoa), tốc độ giữ
    nguyên; tích phân số bước 0.05 s (điểm giữa). Với ω = 0 kết quả trùng :func:`predict_cv`.

    Returns:
        ``(H, 2)`` vị trí.
    """
    # BEGIN TODO 6
    x=np.asarray(x4,float); t=np.asarray(times,float); v=x[2:]; speed=np.linalg.norm(v); yaw=math.atan2(v[1],v[0]); out=[]
    for T in t:
        n=max(1,int(math.ceil(T/.025))); h=T/n; p=x[:2].copy()
        for j in range(n):
            q=(j+.5)*h; ang=yaw+(omega*q if math.isinf(tau) else omega*tau*(1-math.exp(-q/tau)))
            p+=speed*h*np.array([math.cos(ang),math.sin(ang)])
        out.append(p)
    return np.asarray(out)
    # END TODO 6


# =============================================================================== TODO 7
def predict_multimodal(x4, road, times=HORIZONS, t_change: float = 3.5, prior=(0.8, 0.1, 0.1),
                       v_lat: float = 0.6, sigma_vd: float = 0.4):
    """Ba mode bám làn: giữ làn, đổi sang làn trái, đổi sang làn phải.

    Chiếu ``x4`` lên đường (``road.project`` → ``s, d, ryaw``), tách vận tốc dọc ``vs`` và ngang ``vd``.
    Mỗi mode đi dọc đường với ``s + vs·t`` và dịch ngang theo đa thức bậc 5 (smoothstep
    ``u³(10 − 15u + 6u²)``, ``u = min(t/T, 1)``) từ ``d`` hiện tại tới tâm làn đích:

    * mode 0 giữ làn: tâm làn hiện tại, ``T = 2`` s;
    * mode 1 đổi trái (làn chỉ số lớn hơn, ``d`` dương hơn), ``T = t_change``;
    * mode 2 đổi phải, ``T = t_change``.

    Xác suất: ``prior`` nhân với hợp lý Gauss của ``vd`` (trung bình 0, ``+v_lat``, ``−v_lat``; độ lệch
    ``sigma_vd``), rồi chuẩn hoá. Làn không tồn tại có xác suất 0 (mode đó trùng mode giữ làn).

    Returns:
        ``(modes (3, H, 2), prob (3,))`` với ``prob.sum() == 1``.
    """
    # BEGIN TODO 7
    x=np.asarray(x4,float); t=np.asarray(times,float); s,d,yaw=road.project(x[0],x[1]); s=float(s); d=float(d); yaw=float(yaw)
    vs=x[2]*math.cos(yaw)+x[3]*math.sin(yaw); vd=-x[2]*math.sin(yaw)+x[3]*math.cos(yaw)
    lane=int(np.argmin([abs(d-float(road.lane_d(i))) for i in range(road.lanes)])); ds=[float(road.lane_d(i)) for i in range(road.lanes)]
    targets=[ds[lane], ds[min(lane+1,len(ds)-1)], ds[max(0,lane-1)]]
    out=np.zeros((3,len(t),2))
    for k,target in enumerate(targets):
        duration=2. if k==0 else t_change; u=np.clip(t/duration,0,1); smooth=u**3*(10-15*u+6*u*u); lateral=d+(target-d)*smooth
        for j,(sj,dj) in enumerate(zip(s+vs*t,lateral)):
            xx,yy,_=road.to_xy(sj,dj);out[k,j]=[xx,yy]
    p=np.asarray(prior,float); means=np.array([0.,v_lat,-v_lat]); ll=np.log(np.maximum(p,1e-300))-.5*((vd-means)/sigma_vd)**2
    for k in range(1,3):
        if targets[k]==targets[0]:ll[k]=-np.inf;out[k]=out[0]
    ll-=np.max(ll); prob=np.exp(ll);prob/=prob.sum();return out,prob
    # END TODO 7


def brier_min_fde(modes, prob, gt) -> dict:
    """minFDE và brier-minFDE của một dự đoán đa mode.

    Args:
        modes: ``(M, H, 2)``.
        prob: ``(M,)`` xác suất các mode.
        gt: ``(H, 2)`` quỹ đạo thật.

    Returns:
        dict ``min_fde`` (sai số điểm cuối nhỏ nhất qua các mode), ``best`` (chỉ số mode đó) và
        ``brier_min_fde = min_fde + (1 − p_best)²``. Đổi xác suất thì brier đổi, minFDE không đổi.
    """
    # BEGIN TODO 7
    m=np.asarray(modes,float); gt=np.asarray(gt,float); p=np.asarray(prob,float); err=np.linalg.norm(m[:,-1]-gt[-1],axis=1); best=int(np.argmin(err)); fde=float(err[best]);return dict(min_fde=fde,best=best,brier_min_fde=fde+(1-float(p[best]))**2)
    # END TODO 7


# =============================================================================== TODO 8
def diagnose(meas: dict, rows: dict) -> dict:
    """Tìm cảm biến lỗi, loại lỗi và thời điểm bắt đầu.

    Args:
        meas: Luồng đo (``t``, ``sensor`` …) từ ``Scenario.measurements()``.
        rows: Innovation "bỏ-một-cảm-biến" (leave-one-out) theo mã cảm biến 0/1/2, do
            ``scaffold.loo_innovations`` tạo: mỗi phần tử là dict ``t (n,)`` (đã sắp xếp), ``nu (n, m)``
            innovation thô, ``sd (n, m)`` độ lệch chuẩn dự đoán, ``g (n, m)`` đạo hàm theo thời gian của
            phép đo dự đoán (dữ liệu cũ ``tau`` giây ≈ ``z_hat + tau·g``), ``z_hat (n, m)``.

    Returns:
        dict ``sensor`` (``'lidar' | 'radar' | 'camera'``), ``type`` (``'bias' | 'latency' | 'dropout'``),
        ``onset`` (s), ``score`` (> 1 là có lỗi), ``code`` (0/1/2), ``estimate`` (bias: dict ``bias (3,)``
        + ``scale``; latency: ``tau`` giây; dropout: ``None``) và ``candidates`` (mọi giả thuyết vượt ngưỡng,
        điểm giảm dần).

    Gợi ý thuật toán:

    1. dropout: khoảng trống > 1 s giữa hai time stamp liên tiếp của một cảm biến;
    2. với từng cảm biến, chuẩn hoá ``nn = nu/sd`` và ``gn = g/sd``; với mỗi onset ứng viên ``i`` (dùng
       tổng tích luỹ ngược) tính thống kê GLR "bias" ``|Σ nn|²/n`` và "latency" ``(Σ gn·nn)²/Σ|gn|²``
       (chỉ khi ``tau = Σ gn·nn / Σ|gn|²`` nằm trong (0.1, 1) s); chia cho ngưỡng báo động giả để được
       ``score``; lấy giả thuyết điểm cao nhất.
    """
    # BEGIN TODO 8
    t=np.asarray(meas.get('t',[]),float); sens=np.asarray(meas.get('sensor',[]),int); names=('lidar','radar','camera'); cand=[]
    for code,name in enumerate(names):
        st=np.sort(t[sens==code]); gaps=np.diff(st)
        if len(gaps) and np.max(gaps)>1.0:
            j=int(np.argmax(gaps)); cand.append(dict(sensor=name,type='dropout',onset=float(st[j]),score=float(np.max(gaps)),code=code,estimate=None))
    for code,name in enumerate(names):
        row=rows.get(code,rows.get(name)) if isinstance(rows,dict) else None
        if not row: continue
        tt=np.asarray(row['t'],float); nn=np.asarray(row['nu'],float)/np.maximum(np.asarray(row['sd'],float),1e-9); gn=np.asarray(row['g'],float)/np.maximum(np.asarray(row['sd'],float),1e-9)
        for i in range(len(tt)):
            a=nn[i:]; g=gn[i:]; n=len(a)
            if n<8: continue
            bias=float(np.sum(a,axis=0)@np.sum(a,axis=0)/n); den=float(np.sum(g*g)); dot=float(np.sum(g*a)); tau=dot/den if den>1e-12 else 0.
            if bias>8: cand.append(dict(sensor=name,type='bias',onset=float(tt[i]),score=bias/8,code=code,estimate=dict(bias=np.mean(a,axis=0),scale=1.)))
            if .1<tau<1:
                score=(dot*dot/max(den,1e-12))/8
                if score>1:cand.append(dict(sensor=name,type='latency',onset=float(tt[i]),score=score,code=code,estimate=float(tau)))
    # A sustained missing stream is direct evidence and takes precedence over noisy residual fits.
    drops=[c for c in cand if c['type']=='dropout']
    if drops: cand=drops+ [c for c in cand if c['type']!='dropout']
    cand.sort(key=lambda x:(x['type']!='dropout',-x['score']))
    if not cand:return dict(sensor=None,type=None,onset=None,score=0.,code=None,estimate=None,candidates=[])
    c=cand[0]; return dict(sensor=c['sensor'],type=c['type'],onset=c['onset'],score=c['score'],code=c['code'],estimate=c['estimate'],candidates=cand)
    # END TODO 8


# =============================================================================== BONUS
def ci_fuse(xa, Pa, xb, Pb, n_grid: int = 101):
    """Covariance intersection (B1): hợp nhất hai ước lượng có tương quan chưa biết.

    ``P⁻¹ = ω Pa⁻¹ + (1 − ω) Pb⁻¹``, ``x = P (ω Pa⁻¹ xa + (1 − ω) Pb⁻¹ xb)``, chọn ``ω ∈ [0, 1]`` cực tiểu
    ``trace(P)`` (lưới ``n_grid`` điểm).

    Returns:
        ``(x, P, omega)``.
    """
    # BEGIN BONUS
    raise NotImplementedError("BONUS chưa làm")
    # END BONUS


def oosm_reprocess(history: list, scan: tuple):
    """Xử lý phép đo đến muộn (B2) bằng cách sắp xếp lại và chạy lại.

    Args:
        history: List các mục ``(t, sensor, z, ego, snapshot)`` đã xử lý, tăng dần theo ``t``;
            ``snapshot`` là bản sao tracker NGAY TRƯỚC khi xử lý mục đó.
        scan: ``(t, sensor, z, ego)`` của phép đo đến muộn (``t`` nhỏ hơn thời điểm hiện tại của tracker).

    Returns:
        ``(tracker, new_history)``: tracker sau khi đã chạy lại từ snapshot trước ``t`` với ``scan`` chèn
        đúng thứ tự, và lịch sử mới (snapshot được tạo lại cho các mục đã chạy lại). Dùng
        ``copy.deepcopy`` để sao tracker; mỗi mục chạy bằng ``tracker.predict(t)`` rồi
        ``tracker.update(sensor, t, z, ego)``.
    """
    # BEGIN BONUS
    raise NotImplementedError("BONUS chưa làm")
    # END BONUS


def cusum(s, nu: float = 1.5, h: float = 4.5):
    """CUSUM một phía (B3): ``g_k = max(0, g_{k-1} + s_k − nu)``, báo động khi ``g_k > h``.

    Args:
        s: Chuỗi thống kê (ví dụ NIS/dof theo thời gian).
        nu: Độ trôi cho phép (lớn hơn trung bình lúc bình thường, ≈ 1).
        h: Ngưỡng báo động (≈ 4–5).

    Returns:
        ``(g (n,), alarm_index)``; ``alarm_index`` là ``None`` nếu không báo động.
    """
    # BEGIN BONUS
    raise NotImplementedError("BONUS chưa làm")
    # END BONUS
