import csv, collections, os, statistics as st
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
H = os.path.dirname(__file__)
d = collections.defaultdict(list)
for r in csv.DictReader(open(f"{H}/../results/wordlength.csv")):
    d[(r["track"], float(r["speed"]), int(r["q"]))].append(r)
qs = sorted({k[2] for k in d if k[2]}, reverse=True)
fig, ax = plt.subplots(1, 2, figsize=(10, 4))
for (tr, sp), c in zip([("stadium", 1.0), ("stadium", 3.0), ("wavy", 1.0), ("wavy", 3.0)], ["#2a6f97", "#61a5c2", "#c0392b", "#e67e73"]):
    succ = [100 * sum(int(x["success"]) for x in d[(tr, sp, q)]) / len(d[(tr, sp, q)]) for q in qs]
    rms = [st.mean(float(x["rms_cm"]) for x in d[(tr, sp, q)] if x["success"] == "1") if any(x["success"] == "1" for x in d[(tr, sp, q)]) else float("nan") for q in qs]
    ax[0].plot(qs, succ, "o-", color=c, label=f"{tr} x{sp:g}")
    ax[1].plot(qs, rms, "o-", color=c)
    fl = st.mean(float(x["rms_cm"]) for x in d[(tr, sp, 0)]); ax[1].axhline(fl, color=c, ls=":", lw=1)
for a in ax: a.invert_xaxis(); a.set_xlabel("fractional bits q (dotted = float)")
ax[0].set_ylabel("successful laps (% of 30)"); ax[0].legend(fontsize=8)
ax[1].set_ylabel("cross-track RMS on successful laps (cm)")
ax[0].set_title("Lap success vs word length"); ax[1].set_title("Tracking error vs word length")
plt.tight_layout(); os.makedirs(f"{H}/../figures", exist_ok=True); plt.savefig(f"{H}/../figures/fig_wordlength.png", dpi=160)
