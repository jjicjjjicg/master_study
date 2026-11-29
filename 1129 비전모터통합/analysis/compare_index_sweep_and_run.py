import sys, numpy as np, pandas as pd, warnings; warnings.simplefilter("ignore")
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
out = sys.argv[1]
fig, ax = plt.subplots(3, 2, figsize=(17, 12))
for col, name in enumerate(("run_20261129_041339", "run_20261129_041835")):
    d = pd.read_csv(f"run_logs/{name}.csv", encoding="utf-8-sig", low_memory=False)
    t = d["unix_time_s"].to_numpy(); tt = t - t[0]
    v = sum(pd.to_numeric(d[f"vis_H1_index_{j}_rel"], errors="coerce") for j in ("MCP", "PIP", "DIP")).to_numpy()
    est = sum(pd.to_numeric(d[f"vis_H1_index_{j}_est"], errors="coerce") for j in ("MCP", "PIP", "DIP")).to_numpy() > 0
    vt = pd.to_numeric(d["vis_unix_time_s"], errors="coerce").to_numpy()
    # shift vision to its frame time (+40 ms camera latency guess is not applied)
    ok = np.isfinite(v) & np.isfinite(vt)
    va = np.interp(t, vt[ok], v[ok]); va = pd.Series(va).rolling(5, center=True, min_periods=1).median().to_numpy()
    fe, ee = d["G2_I_flex_encoder_deg"].to_numpy(), d["G2_I_ext_encoder_deg"].to_numpy()
    fN, eN = d["G2_I_flex_applied_cmd_N"].to_numpy(), d["G2_I_ext_applied_cmd_N"].to_numpy()
    curl = d["G2_I_curl"].to_numpy(); mot = d["G2_I_motion"].astype(str).to_numpy()
    a = ax[0, col]; a.plot(tt, va, "k", lw=0.8, label="vision total [deg]"); a2 = a.twinx()
    a2.plot(tt, fe, "b", lw=0.7, label="FLEX enc"); a2.plot(tt, ee, "r", lw=0.7, label="EXT enc"); a2.legend(fontsize=7, loc="upper right")
    a.set_title(f"{name}: modes {d['mode'].value_counts().to_dict()}"); a.legend(fontsize=7, loc="upper left"); a.set_xlabel("s")
    a = ax[1, col]; a.plot(tt, fN, "b", lw=0.7, label="FLEX N"); a.plot(tt, eN, "r", lw=0.7, label="EXT N"); a.legend(fontsize=7)
    a3 = a.twinx(); a3.plot(tt, curl, "g", lw=0.8); a3.set_ylabel("curl (map)", color="g"); a.set_xlabel("s")
    a = ax[2, col]
    sc = a.scatter(fe, va, c=fN - eN, s=3, cmap="coolwarm", vmin=-4, vmax=4); plt.colorbar(sc, ax=a, label="FLEX N - EXT N")
    a.set_xlabel("FLEX encoder [deg]"); a.set_ylabel("vision total [deg]")
    m = np.isfinite(va) & np.isfinite(fe) & ~est
    print(name, "n", m.sum(), "vision range %.0f..%.0f" % (np.nanpercentile(va, 2), np.nanpercentile(va, 98)), "est share %.2f" % est.mean())
    for lab, x in (("FLEX enc", fe), ("EXT enc", ee), ("curl", curl)):
        if np.nanstd(x[m]) < 1e-6: continue
        k, b = np.polyfit(x[m], va[m], 1); r = va[m] - (k * x[m] + b)
        print(f"   vision vs {lab:9s}: R2 {1 - r.var() / va[m].var():.3f}  resid sd {r.std():.1f} deg  p95 {np.percentile(np.abs(r), 95):.1f} deg  slope {k:.3f}")
    # tension dependence: residual of vision~FLEX enc vs net tension
    k, b = np.polyfit(fe[m], va[m], 1); r = va - (k * fe + b)
    for lo, hi in ((-9, -1), (-1, -0.2), (-0.2, 0.2), (0.2, 1), (1, 2.5), (2.5, 9)):
        s_ = m & ((fN - eN) >= lo) & ((fN - eN) < hi)
        if s_.sum() > 50: print(f"   net tension {lo:5.1f}..{hi:4.1f} N: n {s_.sum():5d}  mean vision-minus-fit {np.mean(r[s_]):+6.1f} deg")
    if col == 1:
        # curl vs normalised vision
        vn = (va - np.nanpercentile(va[m], 2)) / (np.nanpercentile(va[m], 98) - np.nanpercentile(va[m], 2))
        e = curl - vn; print("   curl(map) minus vision(0-1): mean %+.3f  sd %.3f  p95|.| %.3f" % (np.nanmean(e[m]), np.nanstd(e[m]), np.nanpercentile(np.abs(e[m]), 95)))
        for mo in ("flexing", "extending", "idle"):
            s_ = m & (mot == mo)
            if s_.sum() > 50: print(f"   {mo:9s}: n {s_.sum():5d} curl-vision mean {np.nanmean(e[s_]):+.3f} sd {np.nanstd(e[s_]):.3f}")
fig.tight_layout(); fig.savefig(out, dpi=75)
