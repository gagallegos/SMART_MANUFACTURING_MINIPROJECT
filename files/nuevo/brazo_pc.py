#!/usr/bin/env python3
"""PC: modelo de energia + decision + comando MQTT + ACK -> CSV.

  pip install paho-mqtt pandas numpy matplotlib scikit-learn
  python brazo_pc.py --sin-regla --n 5      # baseline: siempre "directo"
  python brazo_pc.py --n 5 --dash           # con regla + grafica en vivo
  python brazo_pc.py --gestos               # puente: Node-RED (rob_arm/ai) -> KNN -> ESP32
  python brazo_pc.py --broker 192.168.1.50 --prefijo equipo7/brazo   # cualquier broker (host o host:puerto)
  Tambien: variables de entorno BROKER y PREFIJO. El MISMO broker y prefijo van en ESP32, Node-RED y dashboard.
Pon movimientos3.csv junto a este archivo (entrena E = a*grados + c).
"""
import argparse, csv, json, os, queue, re, threading, time
from collections import deque
import numpy as np, pandas as pd
import paho.mqtt.client as mqtt
from sklearn.neighbors import KNeighborsClassifier
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler

BROKER = os.environ.get("BROKER", "192.168.0.164")   # host[:puerto]; --broker lo cambia. Publico: NO mandes secretos
PREFIJO = os.environ.get("PREFIJO", "robarm/brazo01")   # unico por equipo; --prefijo lo cambia
J = ["base", "hombro", "codo", "muneca", "giro", "pinza"]
V_RIESGO = 3.9                               # vmin < 3.9 V = fuente en apuros
P_ALERTA = 0.5                               # umbral con el que se midio el F1 de las diapositivas (0.4 daba mas falsas alarmas: F1 0.89)

# Misma secuencia para "sin regla" y "con regla". AJUSTA los angulos a tu brazo.
# Columnas: [base, hombro, codo, muneca, giro, pinza]
SEQ = [[30, 75, 90, 90, 90, 90],     # base a 30 + hombro a 75
       [90, 90, 90, 90, 90, 90],     # regresan
       [150, 100, 30, 90, 90, 90],   # base a 150 + hombro a 100 + codo a 30
       [90, 90, 90, 90, 90, 90],     # regresan
       [90, 90, 90, 170, 150, 130],  # muneca a 170 + giro a 150 + pinza a 130
       [90, 90, 90, 90, 90, 90]]


def cargar_modelo(archivo="movimientos3.csv"):
    d = pd.read_csv(archivo)
    d = d[d.dur_ms >= 50]
    g = sum((d[f"fin_{j}"] - d[f"ini_{j}"]).abs() for j in J)
    a, c = np.polyfit(g[g > 0], d.energia_J[g > 0], 1)
    return a, c


def features(ini, fin):
    """x = [servos que se mueven, grados del hombro hacia 90, grados totales]; y grados totales."""
    mov = [abs(f - i) for i, f in zip(ini, fin)]
    return [sum(m > 0 for m in mov), mov[1] if abs(fin[1] - 90) < abs(ini[1] - 90) else 0, sum(mov)], sum(mov)


def cargar_knn(archivo="movimientos3.csv", k=5):
    """IA: KNN que aprende de movimientos3.csv si un movimiento hunde la fuente (vmin < 3.9 V)."""
    d = pd.read_csv(archivo)
    d = d[d.dur_ms >= 50]
    X, y, vm = [], [], []
    for _, r in d.iterrows():
        x, g = features([r[f"ini_{j}"] for j in J], [r[f"fin_{j}"] for j in J])
        if g > 0:
            X.append(x); y.append(int(r.vmin_V < V_RIESGO)); vm.append(float(r.vmin_V))
    return make_pipeline(StandardScaler(), KNeighborsClassifier(k)).fit(X, y), np.array(X), y, vm


def decidir(ini, fin, knn, regla=True):
    """-> dict con modo ("seguro"/"directo"), p_riesgo y los k vecinos que justifican la decision."""
    m, X, y, vm = knn
    x, grados = features(ini, fin)
    p = float(m.predict_proba([x])[0][1])
    dist, idx = m[-1].kneighbors(m[0].transform([x]))
    vec = [{"nserv": int(X[i][0]), "h90g": int(X[i][1]), "grados": int(X[i][2]), "vmin": vm[i], "riesgo": y[i],
            "dist": round(float(dd), 2)} for dd, i in zip(dist[0], idx[0])]
    riesgo = p >= P_ALERTA
    return {"modo": "seguro" if riesgo and regla else "directo", "riesgo": riesgo, "p_riesgo": round(p, 2),
            "grados": grados, "nserv": x[0], "h90g": x[1], "vecinos": vec}


tel = deque(maxlen=600)          # (t, mA, V) para la grafica en vivo
acks = {}                        # seq_id -> dict del ACK
evento = threading.Event()


def on_message(cl, _, msg):
    p = json.loads(msg.payload)
    if msg.topic.endswith("/tel"):
        tel.append((time.time(), p["mA"], p["V"]))
    elif msg.topic.endswith("/ack"):
        acks[p["seq"]] = p
        evento.set()


def un_movimiento(cl, destino, pos, seq, knn, ac, regla, caso):
    """KNN decide el modo, manda el cmd y espera el ACK. -> (fila, nueva_pos); None si no hay nada que mover."""
    a, c = ac
    dec = decidir(pos, destino, knn, regla)
    modo, riesgo, grados, nserv = dec["modo"], dec["riesgo"], dec["grados"], dec["nserv"]
    if grados == 0:
        return None
    cl.publish(f"{PREFIJO}/dec", json.dumps({**dec, "seq": seq, "caso": caso,
               "E_pred": round(a * grados + c, 2), "destino": destino}))
    evento.clear()
    t0 = time.time()
    cmd = {"seq": seq, "destino": destino, "modo": modo, "riesgo": bool(riesgo)}
    cl.publish(f"{PREFIJO}/cmd", json.dumps(cmd), qos=1)
    if not evento.wait(60) or seq not in acks:
        raise TimeoutError(f"seq {seq}: SIN ACK")
    k = acks[seq]
    fila = {"fecha": time.strftime("%Y-%m-%d %H:%M:%S"), "caso": caso, "seq": seq, "latencia_s": round(time.time() - t0, 2),
            "modo_pedido": modo, "modo_aplicado": k["modo"], "riesgo_pred": int(riesgo), "p_riesgo": dec["p_riesgo"],
            "grados": grados, "nserv": nserv, "E_pred_J": round(a * grados + c, 3),
            **{x: k[x] for x in ["energia_J", "pico_mA", "prom_mA", "vmin_V", "dur_ms"]},
            **{f"fin_{j}": v for j, v in zip(J, k["fin"])}, "parado": int(k.get("parado", False))}
    return fila, k["fin"]                         # posicion = la que el ESP32 dice que aplico


def preparar(args):
    ac, knn = cargar_modelo(), cargar_knn()
    print(f"Modelo: E = {ac[0]:.4f}*grados + {ac[1]:.3f}  |  KNN k=5 sobre [nserv, hombro->90, grados]")
    caso = "sin_regla" if args.sin_regla else "con_regla"
    return ac, knn, caso, f"corrida_{caso}_{time.strftime('%Y%m%d_%H%M%S')}.csv"


def resumen(filas, caso, out):
    if not filas:
        return
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=filas[0]); w.writeheader(); w.writerows(filas)
    r = pd.DataFrame(filas)
    print(f"\n{caso}: E_total={r.energia_J.sum():.2f} J  pico_max={r.pico_mA.max():.0f} mA  "
          f"vmin={r.vmin_V.min():.2f} V  mov con vmin<{V_RIESGO}: {(r.vmin_V < V_RIESGO).sum()}/{len(r)}"
          f"  dur_total={r.dur_ms.sum()/1000:.1f} s\nGuardado: {out}")


def secuencia(cl, args):
    ac, knn, caso, out = preparar(args)
    pos, seq, filas = [90] * 6, 0, []
    for _ in range(args.n):
        for destino in SEQ:
            try:
                r = un_movimiento(cl, destino, pos, seq + 1, knn, ac, not args.sin_regla, caso)
            except TimeoutError as e:
                print(e, "- me detengo"); break
            if r is None:
                continue
            seq += 1; fila, pos = r; filas.append(fila); print(fila)
    resumen(filas, caso, out)


# Rangos por servo = los del firmware (columnas en el orden de J)
RANGO = {"base": (0, 180), "hombro": (20, 150), "codo": (0, 180), "muneca": (10, 180), "giro": (0, 180), "pinza": (20, 150)}
COL = {j: i for i, j in enumerate(J)}
cola = queue.Queue()             # comandos de gestos pendientes (se ejecutan de uno en uno)
ENTRADA = "rob_arm/ai"           # Node-RED publica aqui los gestos que deben pasar por el KNN


def parse_cmd(txt, pos):
    """'codo45,hombro100' -> 6 angulos partiendo de pos. Desconocido o fuera de rango: se ignora (igual que Node-RED)."""
    d = list(pos)
    for t in txt.replace(" ", "").split(","):
        m = re.fullmatch(r"([a-z]+)(-?\d+)", t)
        if m and m[1] in RANGO and RANGO[m[1]][0] <= int(m[2]) <= RANGO[m[1]][1]:
            d[COL[m[1]]] = int(m[2])
    return d


def gestos(cl, args):
    """Puente: lo que Node-RED publica en rob_arm/control pasa por el KNN y va al ESP32. 'paro' corta el movimiento."""
    ac, knn, caso, out = preparar(args)

    def on_local(_, __, msg):
        txt = msg.payload.decode(errors="ignore").strip().strip('"').lower()
        if "paro" in txt.replace(" ", "").split(","):
            while not cola.empty():
                cola.get_nowait()
            cl.publish("rob_arm/control", "paro", qos=1)      # el firmware congela los servos donde esten
            cl.publish(f"{PREFIJO}/stop", "1", qos=1)
            print("PARO")
        elif msg.topic == ENTRADA:
            cola.put(txt)                                     # (rob_arm/control solo se escucha para el paro)

    cl.message_callback_add(ENTRADA, on_local); cl.message_callback_add("rob_arm/control", on_local)
    cl.subscribe([(ENTRADA, 0), ("rob_arm/control", 0)])
    evento.clear()                                    # home inicial en modo seguro: asi la PC sabe donde esta el brazo
    cl.publish(f"{PREFIJO}/cmd", json.dumps({"seq": 0, "destino": [90] * 6, "modo": "seguro"}), qos=1)
    if not evento.wait(60) or 0 not in acks:
        print("El ESP32 no contesto (WiFi/MQTT/prefijo?)"); return
    pos, seq, filas = acks[0]["fin"], 0, []
    print(f"Brazo en {pos}. Escuchando {ENTRADA} en {BROKER} (Ctrl+C para salir)")
    try:
        while True:
            try:
                txt = cola.get(timeout=1)
            except queue.Empty:
                continue
            try:
                r = un_movimiento(cl, parse_cmd(txt, pos), pos, seq + 1, knn, ac, not args.sin_regla, caso)
            except TimeoutError as e:
                print(e); continue
            if r is None:
                print(f"{txt!r}: ya estaba ahi"); continue
            seq += 1; fila, pos = r; fila["gesto"] = txt; filas.append(fila)
            print(f"{txt} -> {fila['modo_aplicado']}  p_riesgo={fila['p_riesgo']}  vmin={fila['vmin_V']:.2f} V"
                  + ("  [PARADO]" if fila["parado"] else ""))
    except KeyboardInterrupt:
        pass
    resumen(filas, caso, out)


def dashboard():
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True)
    def draw(_):
        if not tel: return
        t, i, v = zip(*tel); t = [x - t[-1] for x in t]
        ax1.clear(); ax1.plot(t, i); ax1.set_ylabel("mA")
        ax2.clear(); ax2.plot(t, v); ax2.axhline(V_RIESGO, ls="--", c="r"); ax2.set_ylabel("V"); ax2.set_xlabel("s")
    FuncAnimation(fig, draw, interval=300, cache_frame_data=False); plt.show()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sin-regla", action="store_true")
    ap.add_argument("--n", type=int, default=3, help="repeticiones de la secuencia")
    ap.add_argument("--dash", action="store_true")
    ap.add_argument("--gestos", action="store_true", help="puente desde Node-RED (rob_arm/ai)")
    ap.add_argument("--broker", default=BROKER, help="host o host:puerto del broker (el mismo que usa el ESP32)")
    ap.add_argument("--prefijo", default=PREFIJO)
    ap.add_argument("--entrada", default=ENTRADA, help="topico de gestos para el KNN")
    args = ap.parse_args()
    BROKER, PREFIJO, ENTRADA = args.broker, args.prefijo, args.entrada
    host, _, port = BROKER.partition(":")
    cl = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    cl.on_message = on_message
    cl.connect(host, int(port or 1883)); cl.subscribe([(f"{PREFIJO}/tel", 0), (f"{PREFIJO}/ack", 1)])
    cl.loop_start()
    run = gestos if args.gestos else secuencia
    if args.dash:
        threading.Thread(target=run, args=(cl, args), daemon=True).start(); dashboard()
    else:
        run(cl, args)
