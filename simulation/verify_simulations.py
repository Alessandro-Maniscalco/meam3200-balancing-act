from pathlib import Path
import csv
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "simulation/results"
MEDIA = ROOT / "media"
P = json.loads((RESULTS / "parameters.json").read_text())
NAMES = ("fast", "low_overshoot", "balanced")
CONDITIONS = ("clean", "perturbation", "noise", "angle60")
LABELS = {"fast":"Fast", "low_overshoot":"Low overshoot", "balanced":"Balanced"}
COLORS = {"fast":"#a74b24", "low_overshoot":"#146b68", "balanced":"#494e9d"}
plt.rcParams.update({"font.family":"DejaVu Sans", "font.size":9, "axes.spines.top":False, "axes.spines.right":False})

def load(name):
    return np.genfromtxt(RESULTS / (name + ".csv"), delimiter=",", names=True)

def reconstruct(x, gains, p, baseline=0):
    # Independent scalar loop, using the same exported disturbance samples.
    theta, omega = float(x["theta_rad"][0]), float(x["omega_rad_s"][0])
    dt = float(x["time_s"][1])
    integral = prev = 0.
    out = np.empty((len(x), 3))
    for k, row in enumerate(x):
        e = -theta - float(row["noise_rad"])
        integral += (prev + e) * dt / 2
        derivative = (e - prev) / dt if k else 0.
        raw = baseline + np.dot(gains, [e, integral, derivative])
        u = np.clip(raw, 0, 3.2)
        out[k] = theta, omega, u
        accel = (p["c0"]*np.cos(theta) + p["kg"]*np.sin(theta) - p["b"]*omega +
                 p["KL"]*u + p["L"]*row["force_N"]) / p["I"]
        theta, omega = theta + dt*omega, omega + dt*accel
        if abs(theta) > np.deg2rad(75) and theta*omega > 0:
            omega *= -.6
        prev = e
    native = np.column_stack([x["theta_rad"], x["omega_rad_s"], x["current_A"]])
    return float(np.max(np.abs(out - native)))

def statistics(x):
    t = x["time_s"]
    angle = np.rad2deg(x["theta_rad"])
    tail = t >= 25
    bad = np.flatnonzero(abs(angle) > 1.)
    enter = float(t[bad[-1]+1]) if len(bad) and bad[-1]+1<len(t) else 0. if len(bad)==0 else None
    return dict(peak_deg=float(np.max(abs(angle))), rms_deg=float(np.sqrt(np.mean(angle**2))),
                tail_mean_deg=float(np.mean(angle[tail])), tail_rms_deg=float(np.sqrt(np.mean(angle[tail]**2))),
                enter_stay_1deg_s=enter, saturation_pct=100*float(np.mean(x["saturated"])),
                current_rms_A=float(np.sqrt(np.mean(x["current_A"]**2))),
                pulse_count=int(np.count_nonzero((x["force_N"][1:]!=0)&(x["force_N"][:-1]==0))+(x["force_N"][0]!=0)),
                impacts=int(np.sum(x["collision"])))

def run():
    gains = list(csv.DictReader((RESULTS/"pid_gains.csv").open()))
    summary, errors = {}, {}
    data = {}
    for name, row in zip(NAMES, gains):
        assert row["set"] == name
        gp = [float(row[key]) for key in ("Kp","Ki","Kd")]
        for condition in CONDITIONS:
            case = name + "_" + condition
            x = load(case)
            assert len(x) == 3001 and all(np.all(np.isfinite(x[k])) for k in x.dtype.names)
            assert np.all((0 <= x["current_A"]) & (x["current_A"] <= 3.2))
            for key in ("noise_rad","force_N"):
                if name != "fast": assert np.array_equal(x[key], data["fast",condition][key])
            err = reconstruct(x, gp, P["simulation"])
            assert err < 1e-8, (case, err)
            data[name, condition] = x
            summary[case], errors[case] = statistics(x), err
    h = load("hardware_model")
    gp = list(np.genfromtxt(RESULTS/"hardware_current_gains.csv", delimiter=",",skip_header=1))
    errors["hardware_model"] = reconstruct(h,gp,P["hardware"],P["hardware"]["ieq"])
    assert errors["hardware_model"] < 1e-8
    summary["hardware_model"] = statistics(h)
    (RESULTS/"analysis.json").write_text(json.dumps({"metrics":summary,"max_replay_difference":errors},indent=2)+"\n")

    singles = MEDIA / "nine_runs"
    singles.mkdir(exist_ok=True)
    titles = ("Clean","Force disturbance only","Angle sensor noise only")
    for name in NAMES:
        fig, ax = plt.subplots(3, 3, figsize=(11,6.7), sharex=True, layout="constrained")
        for col, condition in enumerate(CONDITIONS[:3]):
            x = data[name,condition]; t=x["time_s"]; tlim=30
            for i, (field, scale, unit) in enumerate([("theta_rad",180/np.pi,"Angle (deg)"),("omega_rad_s",1,"Rate (rad/s)"),("current_A",1,"Current (A)")]):
                a=ax[i,col]
                a.plot(t,scale*x[field],color=COLORS[name],lw=.85)
                a.grid(alpha=.24)
                a.set_xlim(0,tlim)
                if i==0:
                    a.axhline(0,ls="--",lw=.75,color="#333")
                    a.set_title(titles[col],fontweight="bold")
                if i==2:
                    a.axhline(3.2,ls=":",lw=.75,color="#333")
                    a.set_ylim(-.10,3.40); a.set_xlabel("Time (s)")
                force=x["force_N"]
                if condition=="perturbation":
                    for start,end in intervals(force!=0):
                        a.axvspan(t[start],t[end],color="#d98f38",alpha=.13,lw=0)
                if col==0: a.set_ylabel(unit)
        for col, condition in enumerate(CONDITIONS[:3]):
            x = data[name,condition]
            t=x["time_s"]
            single,axes=plt.subplots(3,1,figsize=(8,6),sharex=True,layout="constrained")
            for ax,key,scale,label in zip(axes,["theta_rad","omega_rad_s","current_A"],[180/np.pi,1,1],
                        ["Angle (deg)","Angular velocity (rad/s)","Current (A)"]):
                ax.plot(t,scale*x[key],color=COLORS[name],lw=1)
                ax.set(ylabel=label,xlim=(0,30)); ax.grid(alpha=.22)
                for start,end in intervals(x["force_N"]!=0):
                    ax.axvspan(t[start],t[end],color="#d98f38",alpha=.13,lw=0)
            axes[0].axhline(0,ls="--",color="#333",lw=.8,label="Target")
            axes[0].legend(loc="best")
            axes[2].axhline(3.2,ls=":",color="#333",lw=.8,label="Current ceiling")
            axes[2].set(xlabel="Time (s)",ylim=(-.10,3.4)); axes[2].legend(loc="best")
            single.suptitle(LABELS[name]+" PID | "+titles[col],fontweight="bold")
            single.savefig(singles/(name+"_"+condition+".png"),dpi=160)
            plt.close(single)
        fig.suptitle(LABELS[name]+" PID  |  30 s nonlinear simulations",fontsize=16,fontweight="bold")
        fig.savefig(MEDIA/(name+"_three_conditions.png"),dpi=200)
        plt.close(fig)

    fig,ax=plt.subplots(2,2,figsize=(10,5.9),layout="constrained")
    for j,condition in enumerate(("clean","angle60")):
        for name in NAMES:
            x=data[name,condition]; t=x["time_s"]
            ax[0,j].plot(t,np.rad2deg(x["theta_rad"]),label=LABELS[name],color=COLORS[name])
            ax[1,j].plot(t,x["current_A"],color=COLORS[name],lw=.9)
        ax[0,j].axhline(0,ls="--",c=".4",lw=.75)
        ax[0,j].set_title("Horizontal start" if j==0 else "Start at +60°")
        ax[0,j].set_ylabel("Angle (deg)")
        ax[1,j].set_ylabel("Current (A)"); ax[1,j].set_xlabel("Time (s)")
        for a in ax[:,j]:
            a.grid(alpha=.25); a.set_xlim(0,12)
    ax[0,0].legend(loc="lower right")
    fig.savefig(MEDIA/"initial_angle_comparison.png",dpi=200);plt.close(fig)
    fig,ax=plt.subplots(3,1,figsize=(8,5.9),sharex=True,layout="constrained")
    for a,key,scale,label in zip(ax,["theta_rad","omega_rad_s","current_A"],[180/np.pi,1,1],["Angle (deg)","Rate (rad/s)","Current (A)"]):
        a.plot(h["time_s"],scale*h[key],lw=1.3,color="#146b68")
        a.set_ylabel(label);a.grid(alpha=.25);a.set_xlim(0,14)
    ax[-1].set_xlabel("Time (s)")
    ax[0].set_title("Hardware-parameter prediction | starts at +5°",fontweight="bold")
    fig.savefig(MEDIA/"hardware_prediction.png",dpi=190);plt.close(fig)

def intervals(mask):
    edges=np.flatnonzero(np.diff(np.r_[False,mask,False]))
    return [(a,min(b,len(mask)-1)) for a,b in zip(edges[::2],edges[1::2])]

if __name__=="__main__":
    run()
