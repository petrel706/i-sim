"""Compare angle samples only within the shared simulation time interval."""
import csv
import math
import numpy as np


def reference(path, joint):
    with open(path, encoding="utf-8-sig", newline="") as f:
        rows = csv.DictReader(f)
        if not {"time_s","joint","q_rad"}.issubset(rows.fieldnames or []):
            raise ValueError("实测 CSV 需要 time_s、joint、q_rad 三列")
        pairs = [(float(r["time_s"]),float(r["q_rad"])) for r in rows if r["joint"]==joint]
    if len(pairs)<2:
        raise ValueError(f"缺少关节 {joint} 的有效实测数据，至少需要两个样本")
    a = np.array(pairs)
    if not np.isfinite(a).all() or np.any(np.diff(a[:,0])<=0):
        raise ValueError("实测时间须严格递增，所有值须为有限数")
    return a[:,0],np.degrees(a[:,1])


def metrics(samples, measured):
    times, positions = measured
    pairs = [(t,q) for t,q in samples if times[0]<=t<=times[-1]]
    if len(pairs)<2:
        return "共同时间窗内不足两个仿真样本，请继续运行或检查时间基准。"
    t,q = np.array(pairs).T
    e = q-np.interp(t,times,positions)
    return (f"共同时间窗   {t[0]:.3f} – {t[-1]:.3f} s      样本   {len(e)}      "
            f"位置 RMSE   {math.sqrt(np.mean(e**2)):.3f}°      最大绝对误差   {np.max(abs(e)):.3f}°")
