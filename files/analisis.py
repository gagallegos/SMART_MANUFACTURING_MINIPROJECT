"""Analisis completo (Python). Uso: python analisis.py   (junto a movimientos3.csv y corriente2.csv)
Salida: figuras3/*.png y metricas.json. Split cronologico: entrena 5+13 dic, prueba 14 dic."""
import os, json, numpy as np, pandas as pd, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from sklearn.neighbors import KNeighborsClassifier
from sklearn.linear_model import LogisticRegression
from sklearn.tree import DecisionTreeClassifier
from sklearn.ensemble import RandomForestClassifier
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.metrics import confusion_matrix, precision_recall_fscore_support, roc_auc_score
J = ["base", "hombro", "codo", "muneca", "giro", "pinza"]; V_RIESGO = 3.9
os.makedirs("figuras3", exist_ok=True)
plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": .25, "figure.dpi": 150})
BL, OR, GR = "#0072B2", "#D55E00", "#6b7280"

# ---------- 1. datos ----------
raw = pd.read_csv("movimientos3.csv"); raw["ses"] = raw.fecha.str[:10]
for j in J: raw["d_" + j] = (raw["fin_" + j] - raw["ini_" + j]).abs()
raw["grados"] = raw[["d_" + j for j in J]].sum(axis=1)
raw["nserv"] = (raw[["d_" + j for j in J]] > 0).sum(axis=1)
raw["h90g"] = np.where((raw.fin_hombro - 90).abs() < (raw.ini_hombro - 90).abs(), raw.d_hombro, 0)
raw["per"] = raw.per_base                                    # ms por grado (identico en los 6 servos)
d = raw[(raw.dur_ms >= 50) & (raw.grados > 0)].copy()        # fuera: lecturas de reposo y ida y vuelta
d["y"] = (d.vmin_V < V_RIESGO).astype(int)                   # etiqueta: la fuente se hunde
M = {"filas_csv": len(raw), "usables": len(d), "reposo_descartadas": int((raw.dur_ms < 50).sum()),
     "por_sesion": d.groupby("ses").size().to_dict(), "eventos_riesgo": int(d.y.sum()),
     "riesgo_por_nserv": d.groupby("nserv").y.agg(["sum", "count"]).rename(columns={"sum": "riesgo", "count": "n"}).to_dict("index")}
tr, te = d[d.ses < "2026-12-14"], d[d.ses == "2026-12-14"]
M["train_n"], M["test_n"], M["train_riesgo"], M["test_riesgo"] = len(tr), len(te), int(tr.y.sum()), int(te.y.sum())

# ---------- 2. clasificacion: la fuente se hunde? ----------
F2, F3 = ["nserv", "h90g"], ["nserv", "h90g", "grados"]
modelos = {
 "Baseline: nunca alerta": None,
 "Baseline: energia (E_pred > p90)": "energia",
 "Logistic regression": (make_pipeline(StandardScaler(), LogisticRegression(class_weight="balanced")), F3),
 "Decision tree (depth 3)": (DecisionTreeClassifier(max_depth=3, class_weight="balanced", random_state=0), F3),
 "Random forest": (RandomForestClassifier(200, max_depth=4, class_weight="balanced", random_state=0), F3),
 "KNN k=5 [servos, hombro->90]": (make_pipeline(StandardScaler(), KNeighborsClassifier(5)), F2),
 "KNN k=5 [servos, hombro->90, grados]": (make_pipeline(StandardScaler(), KNeighborsClassifier(5)), F3)}

def evalua(nm, spec, A, B):
    if spec is None: p = np.zeros(len(B), int); s = p.astype(float)
    elif spec == "energia":
        a, c = np.polyfit(A.grados, A.energia_J, 1); e = a * B.grados + c; s = e.values; p = (e > A.energia_J.quantile(.9)).astype(int).values
    else:
        m, F = spec; m.fit(A[F], A.y); p = m.predict(B[F]); s = m.predict_proba(B[F])[:, 1]
    tn, fp, fn, tp = confusion_matrix(B.y, p, labels=[0, 1]).ravel()
    pr, rc, f1, _ = precision_recall_fscore_support(B.y, p, average="binary", zero_division=0)
    auc = roc_auc_score(B.y, s) if len(set(s)) > 1 else float("nan")
    return dict(TP=int(tp), FP=int(fp), FN=int(fn), TN=int(tn), acc=(tp + tn) / len(B), precision=pr, recall=rc, f1=f1, auc=auc), p

res = {}
for nm, spec in modelos.items():
    r, _ = evalua(nm, spec, tr, te)
    folds = [evalua(nm, spec, d[d.ses != s], d[d.ses == s])[0]["f1"] for s in sorted(d.ses.unique())]   # leave-one-session-out
    r["f1_loso_mean"] = float(np.mean(folds)); res[nm] = r
M["clasificacion_test_14dic"] = res

# ---------- 3. regresion ----------
def reg(cols):
    A = np.c_[tr[cols].values, np.ones(len(tr))]; b = np.linalg.lstsq(A, tr.energia_J.values, rcond=None)[0]
    p = np.c_[te[cols].values, np.ones(len(te))] @ b; y = te.energia_J.values
    return b, dict(MAE=float(np.abs(y - p).mean()), RMSE=float(np.sqrt(((y - p) ** 2).mean())), R2=float(1 - ((y - p) ** 2).sum() / ((y - y.mean()) ** 2).sum()))
b1, r1 = reg(["grados"]); b2, r2 = reg(["grados", "nserv"])
y = te.energia_J.values; mu = tr.energia_J.mean()
M["regresion_E_test_14dic"] = {"E=a*grados+c": {"coef": b1.tolist(), **r1}, "E=a*grados+b*nserv+c": {"coef": b2.tolist(), **r2},
    "baseline_media": {"MAE": float(np.abs(y - mu).mean()), "RMSE": float(np.sqrt(((y - mu) ** 2).mean()))}}
M["J_por_grado_mediana_por_nserv"] = (d.energia_J / d.grados).groupby(d.nserv).median().round(3).to_dict()
M["velocidad_ms_por_grado"] = d.groupby("per").size().to_dict()
json.dump(M, open("metricas.json", "w"), indent=1, default=float)

# ---------- 4. figuras ----------
fig, ax = plt.subplots(figsize=(6.5, 4)); g = d.groupby("nserv").y.agg(["mean", "count"])
ax.bar(g.index.astype(str), g["mean"] * 100, color=BL); [ax.text(i, v * 100 + 2, f"n={n}", ha="center", fontsize=9) for i, (v, n) in enumerate(zip(g["mean"], g["count"]))]
ax.set_xlabel("Servos moviéndose a la vez"); ax.set_ylabel(f"% de movimientos con vmin < {V_RIESGO} V"); ax.set_ylim(0, 112)
ax.set_title("Mover varios servos a la vez hunde la fuente", loc="left", fontsize=11); fig.tight_layout(); fig.savefig("figuras3/01_riesgo_por_nserv.png"); plt.close()

fig, ax = plt.subplots(figsize=(6.5, 4)); col = {1: GR, 2: OR}
for k, s in d.groupby(d.nserv.clip(upper=3)): ax.scatter(s.pico_mA, s.vmin_V, s=22, alpha=.8, edgecolors="white", linewidths=.5, c={1: GR, 2: OR, 3: BL}[k], label={1: "1 servo", 2: "2 servos", 3: "3+ servos"}[k])
ax.axhline(V_RIESGO, ls="--", c="#b91c1c", lw=1); ax.set_xlabel("Pico de corriente (mA)"); ax.set_ylabel("Voltaje mínimo (V)"); ax.legend(frameon=False)
ax.set_title(f"Caída de la fuente vs pico (r = {d.vmin_V.corr(d.pico_mA):.2f})", loc="left", fontsize=11); fig.tight_layout(); fig.savefig("figuras3/02_vmin_vs_pico.png"); plt.close()

fig, ax = plt.subplots(figsize=(6.5, 4))
for s_, c_ in zip(sorted(d.ses.unique()), [BL, OR, "#009E73"]): q = d[d.ses == s_]; ax.scatter(q.grados, q.energia_J, s=20, alpha=.75, c=c_, label=s_)
x = np.linspace(0, d.grados.max(), 50); ax.plot(x, b1[0] * x + b1[1], c="k", lw=2, label=f"E = {b1[0]:.4f}·deg + {b1[1]:.2f}")
ax.set_xlabel("Total degrees moved"); ax.set_ylabel("Energy per movement (J)"); ax.legend(frameon=False, fontsize=9); fig.tight_layout(); fig.savefig("figuras3/03_energia_vs_grados.png"); plt.close()

nm = "KNN k=5 [servos, hombro->90, grados]"; r, p = evalua(nm, modelos[nm], tr, te)
fig, axs = plt.subplots(1, 2, figsize=(8, 3.6))
for ax, (n_, pp) in zip(axs, [(nm, p), ("Baseline: energy rule (E_pred > p90)", evalua("x", "energia", tr, te)[1])]):
    cm = confusion_matrix(te.y, pp, labels=[0, 1]); ax.imshow(cm, cmap="Blues", vmin=0, vmax=cm.max() * 1.3); ax.grid(False)
    for (i, j), v in np.ndenumerate(cm): ax.text(j, i, v, ha="center", va="center", fontsize=14, color="white" if v > cm.max() * .6 else "black")
    ax.set_xticks([0, 1], ["pred: ok", "pred: risk"]); ax.set_yticks([0, 1], ["real: ok", "real: risk"]); ax.set_title(n_.replace("->", "→").replace("servos, hombro→90, grados", "servos, shoulder→90°, degrees"), fontsize=9)
fig.suptitle(f"Test: 14 Dec (n={len(te)}, {int(te.y.sum())} real sag events)", fontsize=10); fig.tight_layout(); fig.savefig("figuras3/04_confusion.png"); plt.close()

fig, ax = plt.subplots(figsize=(8, 4)); names = [k for k in res if not k.startswith("Baseline: nunca")]; xs = np.arange(len(names))
for off, key, c_ in [(-.2, "recall", OR), (0, "precision", BL), (.2, "f1", "#009E73")]: ax.bar(xs + off, [res[k][key] for k in names], .2, label=key, color=c_)
ax.set_xticks(xs, [k.replace("->", "→").replace(" [", "\n[") for k in names], rotation=0, fontsize=7); ax.set_ylim(0, 1.05); ax.legend(frameon=False, ncol=3)
ax.set_title("Held-out test (14 Dec)", loc="left", fontsize=11); fig.tight_layout(); fig.savefig("figuras3/05_modelos.png"); plt.close()

c = pd.read_csv("corriente2.csv", header=None, names=["t", "a", "b", "V"]); c["t"] = pd.to_datetime(c.t); c["s"] = (c.t - c.t.min()).dt.total_seconds() + np.arange(len(c)) * 1e-6
c["s"] = np.linspace(0, (c.t.max() - c.t.min()).total_seconds(), len(c))     # muestras equiespaciadas dentro de la ventana
fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 4.4), sharex=True)
a1.plot(c.s, c.b, c=BL, lw=.8); a1.set_ylabel("Current (mA)"); a2.plot(c.s, c.V, c=OR, lw=.8); a2.axhline(V_RIESGO, ls="--", c="#b91c1c", lw=1); a2.set_ylabel("Supply (V)"); a2.set_xlabel("Samples spread over the 347 s log window · 14 Dec 08:32–08:38")
fig.tight_layout(); fig.savefig("figuras3/06_serie_corriente.png"); plt.close()

print(json.dumps({k: M[k] for k in ["filas_csv", "usables", "por_sesion", "eventos_riesgo", "riesgo_por_nserv", "train_n", "test_n", "train_riesgo", "test_riesgo"]}, indent=1, default=float))
print(pd.DataFrame(res).T.round(2).to_string()); print(json.dumps(M["regresion_E_test_14dic"], indent=1)); print(M["J_por_grado_mediana_por_nserv"])

# ---------- 5. frontera de decision del KNN final (h90g = 0) ----------
knn = make_pipeline(StandardScaler(), KNeighborsClassifier(5)).fit(d[F3], d.y)
gx, ny = np.linspace(0, 450, 451), np.arange(1, 7)
P = np.array([[knn.predict_proba(pd.DataFrame([[n, 0, g]], columns=F3))[0, 1] for g in gx] for n in ny])
fig, ax = plt.subplots(figsize=(6.2, 3.0)); im = ax.imshow(P, origin="lower", aspect="auto", extent=[0, 450, .5, 6.5], cmap="Blues", vmin=0, vmax=1)
s = d[d.h90g == 0]; ax.scatter(s.grados[s.y == 0], s.nserv[s.y == 0] + np.random.default_rng(0).uniform(-.15, .15, (s.y == 0).sum()), s=10, c="white", edgecolors=GR, linewidths=.6, label="ok")
ax.scatter(s.grados[s.y == 1], s.nserv[s.y == 1] + np.random.default_rng(1).uniform(-.15, .15, (s.y == 1).sum()), s=12, c=OR, label="Vmin < 3.9 V")
ax.set_xlabel("Total degrees moved"); ax.set_ylabel("Servos moving at once"); ax.set_yticks(ny); ax.grid(False); ax.legend(frameon=True, fontsize=8, loc="lower right")
fig.colorbar(im, label="KNN P(sag)", pad=.02); fig.tight_layout(); fig.savefig("figuras3/07_frontera_knn.png", dpi=200); plt.close()
print("missing values:", int(raw.isna().sum().sum()))
