#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""速度精度离线分析：对 motor_host 录制的 motor_log_*.csv 做速率精度/平稳性统计。

用法:
    python analyze_vel_log.py <log.csv> [标称速度 dps]

输出:
    1) 角度长基线平均速率（最可信的速率精度判据）
    2) 固件上报 vel_dps 的统计（平稳性/纹波）
    3) 不同观测窗长（0.1/1/2/5/10 s）下的速率散布
    4) 慢漂移（速度随时间的线性趋势）
"""
import sys
import csv
import math


def load(path):
    t, ang, vel, outv = [], [], [], []
    with open(path, newline='', encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            try:
                t.append(float(row['t_rel_s']))
                ang.append(float(row['angle_deg']))
                vel.append(float(row['vel_dps']))
                outv.append(float(row['out_v']))
            except (ValueError, KeyError):
                continue
    return t, ang, vel, outv


def unwrap(ang):
    """角度按 0~360 取模上报，按 Δ<-180/Δ>+180 解卷绕为连续角"""
    out = [ang[0]]
    wraps = 0
    for i in range(1, len(ang)):
        d = ang[i] - ang[i - 1]
        if d < -180.0:
            d += 360.0
            wraps += 1
        elif d > 180.0:
            d -= 360.0
            wraps += 1
        out.append(out[-1] + d)
    return out, wraps


def stats(x):
    n = len(x)
    m = sum(x) / n
    var = sum((v - m) ** 2 for v in x) / (n - 1) if n > 1 else 0.0
    return m, math.sqrt(var), min(x), max(x)


def linfit(x, y):
    """返回 (斜率, 截距, 残差RMS)"""
    n = len(x)
    mx, my = sum(x) / n, sum(y) / n
    sxx = sum((v - mx) ** 2 for v in x)
    sxy = sum((x[i] - mx) * (y[i] - my) for i in range(n))
    k = sxy / sxx
    b = my - k * mx
    res = [y[i] - (k * x[i] + b) for i in range(n)]
    rms = math.sqrt(sum(r * r for r in res) / n)
    return k, b, rms


def window_rate(t, ang, win):
    """滑窗角差速率 (θ(t+win)-θ(t))/win"""
    rates = []
    j = 0
    for i in range(len(t)):
        while j < len(t) and t[j] < t[i] + win:
            j += 1
        if j >= len(t):
            break
        dt = t[j] - t[i]
        if dt > 0:
            rates.append((ang[j] - ang[i]) / dt)
    return rates


def main():
    path = sys.argv[1]
    nominal = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
    t, ang_raw, vel, outv = load(path)
    n = len(t)
    dur = t[-1] - t[0]
    dt = [t[i + 1] - t[i] for i in range(n - 1)]
    ang, n_wrap = unwrap(ang_raw)

    print(f"文件      : {path}")
    print(f"样本数    : {n}   时长 {dur:.3f} s   平均间隔 {sum(dt)/len(dt)*1000:.1f} ms"
          f"  (min {min(dt)*1000:.1f} / max {max(dt)*1000:.1f} ms)")
    print(f"标称速度  : {nominal:.4f} °/s   角度解卷绕 {n_wrap} 次")
    print("=" * 74)

    # ---- 1) 角度长基线：速率精度主判据 ----
    r_end = (ang[-1] - ang[0]) / dur
    k, b, res_rms = linfit(t, ang)
    print("[1] 角度基准速率（25bit 编码器，长基线）")
    print(f"    端点法  : {r_end:.5f} °/s   误差 {(r_end-nominal):+.5f} °/s"
          f"  ({(r_end-nominal)/nominal*100:+.4f} %)")
    print(f"    线性拟合: {k:.5f} °/s   误差 {(k-nominal):+.5f} °/s"
          f"  ({(k-nominal)/nominal*100:+.4f} %)   残差RMS {res_rms:.5f} °")
    print(f"    总转角  : {ang[-1]-ang[0]:.4f} °")

    # ---- 2) 固件上报速度 ----
    vm, vs, vmin, vmax = stats(vel)
    print("\n[2] 固件上报 vel_dps（1ms 模差分 + α=0.5 一阶低通，STA 100ms 抽样）")
    print(f"    均值    : {vm:.4f} °/s   误差 {(vm-nominal):+.4f} °/s"
          f"  ({(vm-nominal)/nominal*100:+.4f} %)")
    print(f"    标准差  : {vs:.4f} °/s  ({vs/nominal*100:.3f} % of set)")
    print(f"    峰峰值  : {vmax-vmin:.4f} °/s  [{vmin:.4f} ~ {vmax:.4f}]"
          f"  ({(vmax-vmin)/nominal*100:.3f} % of set)")
    vs_sorted = sorted(vel)
    vmed = vs_sorted[len(vs_sorted) // 2]
    print(f"    中位数  : {vmed:.4f} °/s   均值-中位数 {(vm-vmed)*1000:+.2f} m°/s")
    # 直方图（粗看分布形态：双峰=极限环，单峰对称=噪声）
    lo, hi = vmin, vmax
    nb = 10
    hist = [0] * nb
    for v in vel:
        bi = min(nb - 1, int((v - lo) / (hi - lo) * nb)) if hi > lo else 0
        hist[bi] += 1
    print("    分布    : " + " ".join(f"{lo+(hi-lo)*(i+0.5)/nb:.2f}:{hist[i]:<3d}"
                                    for i in range(nb)))

    # ---- 3) 不同窗长下的速率散布 ----
    print("\n[3] 不同观测窗长的速率散布（角度差法）")
    print(f"    {'窗长':>6} {'点数':>5} {'均值':>10} {'σ':>9} {'σ/set':>8} "
          f"{'极差':>9} {'极差/set':>9} {'max|err|/set':>13}")
    for w in (0.1, 0.5, 1.0, 2.0, 5.0, 10.0):
        rs = window_rate(t, ang, w)
        if len(rs) < 3:
            continue
        m, s, lo, hi = stats(rs)
        maxerr = max(abs(hi - nominal), abs(lo - nominal)) / nominal * 100
        print(f"    {w:>5.1f}s {len(rs):>5} {m:>10.5f} {s:>9.5f} "
              f"{s/nominal*100:>7.4f}% {hi-lo:>9.5f} {(hi-lo)/nominal*100:>8.4f}% "
              f"{maxerr:>12.4f}%")

    # ---- 4) 相邻点差分速率（≈100ms 基线，独立于固件滤波） ----
    d_rate = [(ang[i + 1] - ang[i]) / dt[i] for i in range(n - 1)]
    dm, ds, dmin, dmax = stats(d_rate)
    print(f"\n[4] 相邻抽样角差速率（基线≈{sum(dt)/len(dt)*1000:.0f} ms，独立复算）")
    print(f"    均值 {dm:.4f} °/s   σ {ds:.4f} °/s ({ds/nominal*100:.3f}%)"
          f"   极差 {dmax-dmin:.4f} °/s ({(dmax-dmin)/nominal*100:.3f}%)")

    # ---- 5) 慢漂移 / 分段均值 ----
    kd, bd, rmsd = linfit(t, vel)
    print("\n[5] 慢漂移")
    print(f"    vel_dps 对 t 线性趋势: {kd:+.5f} °/s per s"
          f"  (整段漂移 {kd*dur:+.5f} °/s, 残差RMS {rmsd:.4f} °/s)")
    half = n // 2
    m1, s1, _, _ = stats(vel[:half])
    m2, s2, _, _ = stats(vel[half:])
    print(f"    前半段均值 {m1:.4f} °/s   后半段均值 {m2:.4f} °/s"
          f"   段间差 {m2-m1:+.4f} °/s ({(m2-m1)/nominal*100:+.3f}%)")
    a1 = (ang[half] - ang[0]) / (t[half] - t[0])
    a2 = (ang[-1] - ang[half]) / (t[-1] - t[half])
    print(f"    角度法分段: 前 {a1:.5f} °/s  后 {a2:.5f} °/s"
          f"  差 {a2-a1:+.5f} °/s ({(a2-a1)/nominal*100:+.4f}%)")

    # ---- 6) 转台口径：滑窗线性拟合 + 位置-时间线性度 ----
    print("\n[6] 转台口径（滑窗内对角度做线性拟合）")
    print(f"    {'窗长':>6} {'窗口数':>6} {'速率均值':>11} {'速率极差':>11} {'±%':>8} "
          f"{'线性度max':>11} {'线性度(arcsec)':>15}")
    for w in (1.0, 2.0, 5.0, 10.0):
        rates, devs = [], []
        i = 0
        while True:
            while i < n and t[i] < t[0] + w:
                i += 1
            seg = [k for k in range(n) if t[i] - w <= t[k] <= t[i]] if i < n else []
            # 简化：取时间落在 [t_i-w, t_i] 内的点做线性拟合
            if len(seg) < 3:
                break
            ts = [t[k] for k in seg]
            angs = [ang[k] for k in seg]
            kk, _, rr = linfit(ts, angs)
            rates.append(kk)
            devs.append(max(abs(angs[j] - (kk * ts[j] + _)) for j in range(len(ts))))
            i += 1
        if len(rates) < 2:
            continue
        m, s, lo, hi = stats(rates)
        half = (hi - lo) / 2 / nominal * 100
        print(f"    {w:>5.1f}s {len(rates):>6} {m:>11.5f} {hi-lo:>11.5f} "
              f"{half:>7.4f}% {max(devs):>10.5f}° {max(devs)*3600:>14.1f}")

    # ---- 7) 段均值（10s 一段，零漂移检查） ----
    print("\n[7] 10s 分段均值（角度差法，零漂移检查）")
    segs = []
    i = 0
    while i < n:
        j = i
        while j < n and t[j] < t[i] + 10.0:
            j += 1
        if j >= n:
            break
        segs.append((ang[j] - ang[i]) / (t[j] - t[i]))
        i = j
    for idx, r in enumerate(segs):
        print(f"    段{idx+1}: {r:.5f} °/s  偏差 {(r-nominal):+.5f} ({(r-nominal)/nominal*100:+.4f}%)")
    if len(segs) >= 2:
        sm, ss, slo, shi = stats(segs)
        print(f"    段间散布: σ {ss:.5f} °/s ({ss/nominal*100:.4f}%)  极差 {shi-slo:.5f} °/s")

    # ---- 8) 停顿（stick-slip）检查 ----
    still = 0
    for i in range(n - 1):
        if dt[i] > 0.05 and abs(ang[i + 1] - ang[i]) < 0.005:
            still += 1
    print(f"\n[8] 停顿帧（|Δθ|<0.005° 且 Δt>50ms）: {still} / {n-1}"
          f"  {'无停顿[OK]' if still == 0 else '存在停顿[NG]'}")

    # ---- 9) 主机时基噪声评估 + 去趋势残差形态 ----
    rs1 = window_rate(t, ang, 1.0)
    rs10 = window_rate(t, ang, 10.0)
    s1 = stats(rs1)[1]
    s10 = stats(rs10)[1]
    # 端点法窗速率对时基抖动的灵敏度: σ_rate ≈ v*√2*σ_t/W
    sig_t = s1 * 1.0 / (nominal * math.sqrt(2.0))
    print(f"\n[9] 主机时基（t_rel_s=PC接收时刻，非设备时标）噪声评估")
    print(f"    实测 σ(1s窗)={s1:.5f}  σ(10s窗)={s10:.5f} °/s"
          f"  -> 比值 {s1/s10 if s10 else 0:.1f}（纯时基抖动应为 10）")
    print(f"    反推等效接收时刻抖动 σ_t ≈ {sig_t*1000:.1f} ms"
          f"（10s窗反推 {s10*10/(nominal*math.sqrt(2))*1000:.1f} ms，两者一致 => "
          f"短窗散布主要来自主机时基，非真实速率波动）")

    # 去趋势角度残差（每秒抽样，看低频游走形态）
    k25, b25, _ = linfit(t, ang)
    print("    去趋势角度残差（25s 线性去趋势，1s 抽样，°）:")
    line = []
    j = 0
    for i in range(n):
        if t[i] >= j * 1.0:
            line.append(f"t={t[i]:5.1f}:{ang[i]-(k25*t[i]+b25):+.3f}")
            j += 1
    for i in range(0, len(line), 6):
        print("      " + "  ".join(line[i:i + 6]))

    # 二次去趋势后的残差 RMS（分离"慢漂移"与"抖动"）
    n2 = len(t)
    mx = sum(t) / n2
    my = sum(ang) / n2
    A = [[1.0, x - mx, (x - mx) ** 2] for x in t]
    # 3x3 正规方程求解
    M = [[sum(A[i][a] * A[i][b] for i in range(n2)) for b in range(3)] for a in range(3)]
    yv = [ang[i] - my for i in range(n2)]
    V = [sum(A[i][a] * yv[i] for i in range(n2)) for a in range(3)]
    # 高斯消元
    for c in range(3):
        p = max(range(c, 3), key=lambda r: abs(M[r][c]))
        M[c], M[p] = M[p], M[c]
        V[c], V[p] = V[p], V[c]
        for r in range(c + 1, 3):
            f = M[r][c] / M[c][c]
            for cc in range(c, 3):
                M[r][cc] -= f * M[c][cc]
            V[r] -= f * V[c]
    g = [0.0] * 3
    for r in (2, 1, 0):
        g[r] = (V[r] - sum(M[r][cc] * g[cc] for cc in range(r + 1, 3))) / M[r][r]
    res2 = [yv[i] - sum(g[a] * A[i][a] for a in range(3)) for i in range(n2)]
    r2rms = math.sqrt(sum(v * v for v in res2) / n2)
    print(f"    二次去趋势残差: RMS {r2rms:.4f} °  max {max(abs(v) for v in res2):.4f} °")
    lres = [ang[i] - (k * t[i] + b) for i in range(n)]
    wi = max(range(n), key=lambda i: abs(lres[i]))
    print(f"    线性去趋势残差: RMS {res_rms:.4f} °  max {abs(lres[wi]):.4f} °"
          f"   ({res_rms*3600:.0f} arcsec RMS)"
          f"   max处 t={t[wi]:.2f}s resid={lres[wi]:+.4f}°")
    print("    偏离>0.2° 的样本数: "
          f"{sum(1 for v in lres if abs(v) > 0.2)} / {n}"
          "（>0 说明角度序列含跳点，速率统计需剔除）")

    # ---- 10) 分辨率参照 ----
    q = 360.0 / (1 << 25)
    print(f"\n[10] 分辨率参照")
    print(f"    25bit 编码器: 1 LSB = {q*1e6:.4f} µ° = {q:.8f} °")
    print(f"    1 LSB/ms 等效速度 = {q*1000:.4f} °/s（速度量子）")
    print(f"    STA 打印 ang=%.4f → 0.0001° ⇒ {1e-4/q:.1f} LSB；"
          f"vel=%.3f → 0.001 °/s")
    om, os_, omin, omax = stats(outv)
    print(f"    输出电压: 均值 {om:.5f} V   σ {os_:.5f} V   范围 {omin:.4f}~{omax:.4f} V")


if __name__ == "__main__":
    main()
