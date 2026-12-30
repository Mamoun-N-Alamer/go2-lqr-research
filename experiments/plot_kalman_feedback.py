"""Prepare matched measured controller figures and optional headless Python exports.

No simulation or gain changes. Inputs are previously saved local run directories.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

MODES = ("dlqi_exact", "dlqi_estimated")
CASES = {
    "nominal": ("unloaded_clean", "unloaded_static", "unloaded_left_30N", "unloaded_forward_30N"),
    "payload": ("center_2kg_static", "center_5kg_static", "rear_5kg_static", "center_5kg_left_30N"),
}
LABELS = ("Exact DLQI", "Estimated DLQI")
COLORS = ("#265a9b", "#d56624")
DT = .002
METRICS = ("observer_post_z_rmse_mm", "observer_post_pitch_rmse_deg",
           "observer_post_raw_pitch_rmse_deg", "late_abs_height_mm")


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def latest(root, pattern):
    paths = sorted(root.glob(pattern))
    require(bool(paths), f"No {pattern} under {root}; run the study first")
    return paths[-1]


def rows(path):
    with path.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def index(items, key):
    result = {}
    for item in items:
        k = tuple(item[c] for c in key)
        require(k not in result, f"Duplicate row {k}")
        result[k] = item
    return result


def number(row, key):
    value = float(row[key])
    require(np.isfinite(value), f"Nonfinite {key}: {row.get('name', '')}")
    return value


def flag(value):
    return str(value).lower() in ("true", "1")


def save(path, fields, data):
    with path.open("x", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(fields)
        writer.writerows(data)


def trace(path, fields, first):
    raw = rows(path)
    a = np.array([[number(r, k) for k in fields] for r in raw])
    require(a.shape == (7000, len(fields)), f"Incomplete trace: {path}")
    require(np.allclose(a[:, 0], first + np.arange(7000)*DT, atol=1e-7, rtol=0),
            f"Unexpected sample grid: {path}")
    return a


def load_stage(folder, stage):
    p = json.loads((folder/"provenance.json").read_text())
    require(p["dt_s"] == DT and p["delay_ms"] == 0 and p["observation_s"] == 12
            and p["nominal_heading"] == 0 and p["seed"] == 42,
            f"Different protocol: {folder}")
    require(set(p["modes"]) == set(MODES), f"Different modes: {folder}")
    require({c["name"] for c in p["cases"]} == set(CASES[stage]), f"Wrong cases: {folder}")
    expected = {(c, m) for c in CASES[stage] for m in MODES}
    data = index(rows(folder/"summary.csv"), ("name", "controller"))
    require(set(data) == expected, f"Missing or extra stage rows: {folder}")
    for (c, m), r in data.items():
        require(r["stage"] == stage and flag(r["completed"])
                and abs(number(r, "observed_time_s")-12) < 1e-7
                and number(r, "observer_post_samples") == 6000,
                f"Partial or invalid run: {c}/{m}")
        require(flag(r["standing_again"]), f"Standing screen failed: {c}/{m}")
        for key in METRICS:
            require(number(r, key) >= 0, f"Invalid metric: {c}/{m}/{key}")
    if stage == "nominal":
        gate = json.loads((folder/"nominal_gate.json").read_text())
        require(gate["evaluated"] and gate["passed"], "Nominal gate did not pass")
    return p, data


def prepare(nominal, payload, old, historical, output):
    pn, n = load_stage(nominal, "nominal")
    pp, p = load_stage(payload, "payload")
    for k in ("model_sha256", "dt_s", "seed", "modes", "Kx", "Ki", "measurement_std",
              "process_std", "initial_std", "scene", "input_proxy", "allocation",
              "repo_full_commit", "vendor_full_commit", "scene_sha256", "robot_xml_sha256"):
        require(pn.get(k) == pp.get(k), f"Different study provenance: {k}")
    all_rows = n | p
    # Validate selected data before creating the output directory.
    observer = {}
    for case in ("unloaded_static", "rear_5kg_static"):
        a = trace((nominal if case.startswith("unloaded") else payload)/
                  f"{case}__dlqi_estimated"/"observer.csv",
                  ("sim_time_s", "true_dz", "estimate_dz", "true_pitch",
                   "measured_pitch", "estimate_pitch"), 0.)
        a[:, 1:3] *= 1000
        a[:, 3:] = np.degrees(a[:, 3:])
        observer[case] = a
    response = {}
    for case, folder in (("unloaded_left_30N", nominal), ("center_5kg_left_30N", payload)):
        for m in MODES:
            a = trace(folder/f"{case}__{m}"/"response.csv",
                      ("time_s", "roll_deg", "height_error_mm"), -2+DT)
            response[case, m] = a
    # Compare original controllers only within their original historical protocol.
    h = index(rows(historical), ("name", "controller"))
    early = []
    for m, name in (("pd+gravity", "Joint PD+g"), ("lqr", "LQR V1")):
        r = h["nominal_left_10ms", m]
        require(flag(r["completed"]) and number(r, "force_N")==60
                and number(r, "delay_ms")==10 and number(r, "payload_kg")==0,
                "Original comparison does not match protocol")
        early.append(("original", name, number(r, "peak_deg")))
    middle = []
    if old is not None:
        h = index(rows(old), ("name", "controller"))
        for m, name in (("v3", "LQR V3"), ("v3_integral", "V3 + I"), ("dlqi", "DLQI")):
            r = h["center_static", m]
            require(flag(r["completed"]) and number(r, "force_N")==0
                    and number(r, "delay_ms")==0 and number(r, "payload_kg")==5
                    and number(r, "payload_x_m")==0 and number(r, "observed_time_s")==12,
                    "Previous DLQI comparison does not match protocol")
            middle.append(("integral", name, abs(number(r, "final_height_error_mm"))))
    recent = [("estimated", label, number(p["center_5kg_static", mode], "late_abs_height_mm"))
              for mode, label in zip(MODES, LABELS)]
    output.mkdir(parents=True, exist_ok=False)
    d = output/"plot_data"
    d.mkdir()
    for c, a in observer.items():
        save(d/f"observer_{c}.csv", ("time_s", "true_z_mm", "estimated_z_mm",
                                   "true_pitch_deg", "measured_pitch_deg", "estimated_pitch_deg"), a)
    for (c, m), a in response.items():
        save(d/f"response_{c}__{m}.csv", ("time_s", "roll_deg", "height_error_mm"), a)
    save(d/"metrics.csv", ("case", "mode", *METRICS),
         ((c, m, *(number(r,k) for k in METRICS)) for (c,m),r in all_rows.items()))
    save(d/"progression.csv", ("study", "controller", "value"), early+middle+recent)
    (output/"figure_sources.json").write_text(json.dumps({
        "nominal": str(nominal), "payload": str(payload), "historical": str(historical),
        "previous_dlqi": str(old) if old else None, "protocol": pn,
        "notes": ["Observer is pre-step body-point displacement; response is post-step base height.",
                  "RMSE: entire 12 s after settling. Late height: final 2 s mean absolute base-height error.",
                  "Progression panels use different protocols and metrics, not an overall ranking.",
                  "Simulation only; allocator still uses simulator geometry and contact truth."]}, indent=2)+"\n")
    print(f"Prepared {output}")


def render(output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.grid": True, "grid.alpha": .22, "figure.dpi": 120,
                         "pdf.fonttype": 42})
    d = output/"plot_data"
    dest = output/"python"
    dest.mkdir(exist_ok=False)
    def read(name):
        return np.genfromtxt(d/name, delimiter=",", names=True)
    def savefig(fig, stem):
        fig.savefig(dest/f"{stem}.png", dpi=300, bbox_inches="tight")
        fig.savefig(dest/f"{stem}.pdf", bbox_inches="tight")
        plt.close(fig)
    fig, axs = plt.subplots(2, 1, figsize=(9, 6), layout="constrained")
    for ax, c, title in zip(axs, ("unloaded_static", "rear_5kg_static"),
                            ("Unloaded, no push", "Rear 5 kg, no push")):
        a = read(f"observer_{c}.csv")
        ax.plot(a["time_s"], a["true_z_mm"], color=COLORS[0], label="True")
        ax.plot(a["time_s"], a["estimated_z_mm"], "--", color=COLORS[1], label="Kalman")
        ax.axvline(2, ls=":", color=".4")
        ax.set(title=title, ylabel="Body-point Δz (mm)", xlabel="Simulation time (s)", xlim=(0,14))
        ax.legend(loc="best")
    fig.suptitle("Height estimation | estimated-body DLQI")
    savefig(fig, "01_height_estimation")

    a = read("observer_rear_5kg_static.csv")
    fig, axs = plt.subplots(2, 1, figsize=(9, 6), layout="constrained")
    t = a["time_s"]
    axs[0].plot(t,a["measured_pitch_deg"], color=".65", lw=.7, label="Raw IMU")
    axs[0].plot(t,a["true_pitch_deg"], color=COLORS[0], label="True")
    axs[0].plot(t,a["estimated_pitch_deg"], "--", color=COLORS[1], label="Kalman")
    axs[0].set(ylabel="Pitch (deg)", xlim=(0,14), title="Pitch from nominal level")
    axs[0].legend()
    for key, label, color in (("measured_pitch_deg","Raw − true",".65"),
                              ("estimated_pitch_deg","Kalman − true",COLORS[1])):
        axs[1].plot(t, a[key]-a["true_pitch_deg"], label=label, color=color, lw=.8)
    axs[1].set(xlim=(2,14), xlabel="Simulation time (s)", ylabel="Pitch error (deg)", title="Post-settling estimation residual")
    axs[1].legend()
    fig.suptitle("Pitch estimation | rear 5 kg, no push")
    savefig(fig, "02_pitch_estimation")

    fig, axs = plt.subplots(2,2, figsize=(10,6), layout="constrained")
    for j,(c,title) in enumerate(zip(("unloaded_left_30N","center_5kg_left_30N"),
                                      ("Unloaded","Centered 5 kg"))):
        for m,label,color,style in zip(MODES,LABELS,COLORS,("-","--")):
            a = read(f"response_{c}__{m}.csv")
            for i,(key,ylabel,limits) in enumerate((
                ("roll_deg","Roll from level (deg)",(-.25,1.5)),
                ("height_error_mm","Base-height error (mm)",(-2,12)))):
                ax=axs[i,j]
                ax.plot(a["time_s"],a[key],style,color=color,label=label)
                ax.set(xlim=limits, ylabel=ylabel, xlabel="Time from push onset (s)",title=title)
        for ax in axs[:,j]:
            ax.axvspan(0,.1,color=".4",alpha=.12)
            ax.axhline(0,ls=":",color=".4")
    axs[0,0].legend()
    fig.suptitle("Matched DLQI response | 30 N left push, 0 ms delay")
    savefig(fig,"03_matched_dlqi_response")

    data=index(rows(d/"metrics.csv"),("case","mode"))
    fig, axs=plt.subplots(1,2,figsize=(11,4.8),layout="constrained")
    for key,label,color in (("observer_post_z_rmse_mm","Body-point RMSE (12 s)",COLORS[0]),
                            ("late_abs_height_mm","Base-height MAE (last 2 s)",COLORS[1])):
        axs[0].plot([0,2,5],[number(data[c,MODES[1]],key) for c in
                    ("unloaded_static","center_2kg_static","center_5kg_static")],"o-",label=label,color=color)
    axs[0].set(xlabel="Centered payload (kg)",ylabel="Error (mm)",title="Estimated DLQI, no push",xticks=[0,2,5])
    axs[0].legend(fontsize=9)
    x=np.arange(4)
    for i,(m,label,color) in enumerate(zip(MODES,LABELS,COLORS)):
        axs[1].bar(x+(i-.5)*.36,[number(data[c,m],"late_abs_height_mm") for c in CASES["payload"]],
                   .36,label=label,color=color)
    axs[1].set(xticks=x,xticklabels=["Center\n2 kg","Center\n5 kg","Rear\n5 kg","Center 5 kg\n+ push"],
               ylabel="Base-height MAE (mm)",title="Final 2 s, matched loads")
    axs[1].legend(fontsize=9)
    fig.suptitle("Payload sensitivity | zero command delay")
    savefig(fig,"04_payload_rmse_tracking")

    r=rows(d/"progression.csv")
    specs=[("original","60 N left, unloaded\n10 ms delay","Peak relative tilt (deg)"),
           ("integral","5 kg centered, no push\n0 ms delay, 12 s","Absolute final height error (mm)"),
           ("estimated","5 kg centered, no push\n0 ms delay, 12 s","Base-height MAE, last 2 s (mm)")]
    specs=[s for s in specs if any(v["study"]==s[0] for v in r)]
    fig,axs=plt.subplots(1,len(specs),figsize=(4.2*len(specs),4.7),layout="constrained",squeeze=False)
    for ax,(group,title,ylabel) in zip(axs[0],specs):
        chosen=[v for v in r if v["study"]==group]
        vals=[number(v,"value") for v in chosen]
        bars=ax.bar([v["controller"] for v in chosen],vals,color=[COLORS[i%2] for i in range(len(chosen))])
        ax.bar_label(bars,fmt="%.3g",padding=3)
        ax.set(title=title,ylabel=ylabel,ylim=(0,max(vals)*1.2+1e-9))
        ax.tick_params(axis="x",rotation=12)
    fig.suptitle("Research progression | separate experiments, not a common ranking")
    savefig(fig,"05_research_progression")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results-dir",type=Path,default=Path("results"))
    parser.add_argument("--nominal",type=Path)
    parser.add_argument("--payload",type=Path)
    parser.add_argument("--previous-dlqi",type=Path,help="Optional previous MuJoCo summary.csv")
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--prepare-only",action="store_true",help="Write MATLAB input without Matplotlib")
    args=parser.parse_args()
    try:
        n=args.nominal or latest(args.results_dir,"kalman_feedback_nominal_*")
        p=args.payload or latest(args.results_dir,"kalman_feedback_payload_*")
        prior=sorted(args.results_dir.glob("lqi_kalman_*/mujoco/summary.csv"))
        old=args.previous_dlqi or (prior[-1] if prior else None)
        if old is None:
            print("Previous DLQI summary absent: progression figure will have two panels.")
        historical=Path(__file__).resolve().parent/"results/mamoun/robustness_full.csv"
        prepare(n,p,old,historical,args.output)
        if not args.prepare_only:
            render(args.output)
            print(f"Python PDF and PNG: {args.output/'python'}")
    except (ValueError, KeyError, OSError) as error:
        parser.exit(1,f"Figure preparation failed: {error}\n")


if __name__=="__main__":
    main()
