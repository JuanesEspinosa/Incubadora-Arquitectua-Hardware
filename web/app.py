import json
import threading
import time

import serial
import serial.tools.list_ports
from flask import Flask, Response, render_template, request

SERIAL_PORT = "/dev/ttyUSB0"
BAUD_RATE   = 115200

MODES = {
    "gallina":  {"nombre": "Gallina",  "tempMin": 37.2, "tempMax": 37.5, "humedad": 55, "dias": 21},
    "pato":     {"nombre": "Pato",     "tempMin": 37.5, "tempMax": 37.8, "humedad": 58, "dias": 28},
    "codorniz": {"nombre": "Codorniz", "tempMin": 37.5, "tempMax": 37.8, "humedad": 50, "dias": 17},
    "pavo":     {"nombre": "Pavo",     "tempMin": 37.2, "tempMax": 37.5, "humedad": 55, "dias": 28},
    "ganso":    {"nombre": "Ganso",    "tempMin": 37.0, "tempMax": 37.5, "humedad": 60, "dias": 30},
    "avestruz": {"nombre": "Avestruz", "tempMin": 36.5, "tempMax": 36.7, "humedad": 38, "dias": 42},
}

app = Flask(__name__)

state = {
    "connected":  False,
    "t1": None, "h1": None,
    "t2": None, "h2": None,
    "tp": None, "hp": None,
    "corriente":  None,
    "potencia":   None,
    "bombillo":   None,
    "dimLevel":   100,
    "fanSpeed":   0,
    "rpm1":       None,
    "rpm2":       None,
    "updated":    None,
    "activeMode": None,
    "targetTemp": None,
}
state_lock = threading.Lock()
serial_ref = [None]


def _parse_line(line: str):
    line = line.strip()

    if line.startswith("D:"):
        parts = line[2:].split(",")
        if len(parts) != 6:
            return
        keys    = ["t1", "h1", "t2", "h2", "tp", "hp"]
        updates = {}
        for k, v in zip(keys, parts):
            try:
                updates[k] = round(float(v.strip()), 1)
            except ValueError:
                updates[k] = None
        with state_lock:
            state.update(updates)
            state["updated"] = time.time()

    elif line.startswith("F:"):
        parts = line[2:].split(",")
        if len(parts) != 2:
            return
        with state_lock:
            try:
                state["rpm1"] = int(parts[0].strip())
            except ValueError:
                state["rpm1"] = None
            try:
                state["rpm2"] = int(parts[1].strip())
            except ValueError:
                state["rpm2"] = None
            state["updated"] = time.time()

    elif line.startswith("E:"):
        parts = line[2:].split(",")
        if len(parts) != 3:
            return
        with state_lock:
            try:
                state["corriente"] = round(float(parts[0].strip()), 2)
            except ValueError:
                state["corriente"] = None
            try:
                state["potencia"] = round(float(parts[1].strip()), 1)
            except ValueError:
                state["potencia"] = None
            state["bombillo"] = parts[2].strip()
            state["updated"]  = time.time()


def _serial_loop():
    while True:
        try:
            print(f"[SERIAL] Abriendo {SERIAL_PORT} a {BAUD_RATE}...")
            ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=2)
            serial_ref[0] = ser
            with state_lock:
                state["connected"] = True
            print("[SERIAL] Conectado.")

            while True:
                raw = ser.readline()
                if not raw:
                    continue
                _parse_line(raw.decode("utf-8", errors="ignore"))

        except Exception as e:
            print(f"[SERIAL] Error: {e}")
        finally:
            with state_lock:
                state["connected"] = False
            if serial_ref[0]:
                try:
                    serial_ref[0].close()
                except Exception:
                    pass
            serial_ref[0] = None

        time.sleep(5)


def _control_loop():
    """
    Controlador PID por bandas, optimizado para cuarto caluroso.
    Bombillo = actuador fino (PID con integral que halla el equilibrio).
    Ventilador = actuador de disipacion, sube proporcionalmente con el calor.
    """
    DIM_MIN = 5
    DIM_MAX = 90
    FAN_CIRC = 30          # circulacion base constante
    FAN_MAX_BANDA = 70     # techo del ventilador en banda agresiva
    FAN_EMERGENCIA = 100

    # Ganancias PID — punto de partida, ajustar en campo
    KP = 12.0
    KI = 0.08
    KD = 40.0
    DT = 20.0

    integral = 0.0
    prev_error = None
    last_mode = None
    fan_set = None

    while True:
        time.sleep(DT)

        with state_lock:
            mode = state["activeMode"]
            target = state["targetTemp"]
            current = state["tp"]
            current_dim = state["dimLevel"]

        # Sin modo activo → resetear controlador
        if mode is None:
            integral = 0.0
            prev_error = None
            last_mode = None
            continue

        if current is None or target is None:
            continue

        # Al (re)activar un modo: limpiar estado y fijar ventilador
        if mode != last_mode:
            integral = 0.0
            prev_error = None
            last_mode = mode
            fan_set = FAN_CIRC
            with state_lock:
                state["fanSpeed"] = FAN_CIRC
            ser = serial_ref[0]
            if ser and ser.is_open:
                try:
                    ser.write(f"FAN:{FAN_CIRC}\n".encode())
                except Exception:
                    pass

        error = target - current   # error>0 → frio, subir bombillo
        abs_err = abs(error)

        # ── Derivada sobre la medicion (frena la inercia termica) ──
        if prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - prev_error) / DT
        prev_error = error

        # ── PID: nivel ABSOLUTO del bombillo ──
        output = (KP * error) + (KI * integral) + (KD * derivative)
        new_dim_unclamped = output
        new_dim = max(DIM_MIN, min(DIM_MAX, output))

        # Anti-windup: solo acumular si no estamos saturados empujando mas
        sat_high = new_dim_unclamped > DIM_MAX
        sat_low = new_dim_unclamped < DIM_MIN
        if not (sat_high and error > 0) and not (sat_low and error < 0):
            integral += error * DT
            integral = max(-2000.0, min(2000.0, integral))
            # recalcular con integral fresca
            output = (KP * error) + (KI * integral) + (KD * derivative)
            new_dim = max(DIM_MIN, min(DIM_MAX, output))

        new_dim = int(round(new_dim))

        # ── Logica de bandas para el VENTILADOR ──
        # error<0 = hace calor (objetivo por debajo de la temp actual)
        if abs_err <= 0.2:
            # Banda muerta: estamos en el objetivo
            new_fan = FAN_CIRC
        elif error >= 0:
            # Hace frio: el bombillo se encarga, ventilador en circulacion
            new_fan = FAN_CIRC
        elif abs_err <= 1.0:
            # Banda fina con calor leve: empieza a ayudar un poco
            new_fan = FAN_CIRC + int((abs_err / 1.0) * 15)   # 30→45
        elif abs_err <= 2.5:
            # Banda agresiva: ventilador sube proporcional al exceso
            extra = (abs_err - 1.0) / 1.5                    # 0→1
            new_fan = 45 + int(extra * (FAN_MAX_BANDA - 45)) # 45→70
        else:
            # Emergencia: demasiado calor
            new_fan = FAN_EMERGENCIA

        new_fan = max(FAN_CIRC, min(100, new_fan))

        with state_lock:
            state["dimLevel"] = new_dim
            state["fanSpeed"] = new_fan

        ser = serial_ref[0]
        if ser and ser.is_open:
            try:
                if new_dim != current_dim:
                    ser.write(f"DIM:{new_dim}\n".encode())
                if new_fan != fan_set:
                    ser.write(f"FAN:{new_fan}\n".encode())
                    fan_set = new_fan
            except Exception:
                pass


# ─── Rutas Flask ─────────────────────────────────────────────

@app.route("/")
def index():
    return render_template("index.html")


@app.route("/data")
def data_snapshot():
    with state_lock:
        return json.dumps(state)


@app.route("/modes")
def get_modes():
    return json.dumps(MODES)


@app.route("/mode", methods=["POST"])
def set_mode():
    body     = request.get_json(silent=True) or {}
    mode_key = body.get("mode", "").strip()

    if mode_key in ("", "manual"):
        with state_lock:
            state["activeMode"] = None
            state["targetTemp"] = None
        return json.dumps({"ok": True})

    if mode_key == "custom":
        try:
            temp = round(float(body.get("temp", 0)), 1)
        except (ValueError, TypeError):
            return json.dumps({"ok": False, "error": "temperatura invalida"}), 400
        if not (35.0 <= temp <= 55.0):
            return json.dumps({"ok": False, "error": "temperatura fuera de rango (35-55)"}), 400
        with state_lock:
            state["activeMode"] = "custom"
            state["targetTemp"] = temp
        return json.dumps({"ok": True, "targetTemp": temp})

    if mode_key not in MODES:
        return json.dumps({"ok": False, "error": "modo invalido"}), 400

    m      = MODES[mode_key]
    target = round((m["tempMin"] + m["tempMax"]) / 2, 2)
    with state_lock:
        state["activeMode"] = mode_key
        state["targetTemp"] = target
    return json.dumps({"ok": True, "targetTemp": target})


@app.route("/cmd", methods=["POST"])
def cmd():
    body    = request.get_json(silent=True) or {}
    command = body.get("cmd", "").strip()

    valid = False
    if command in ("0", "1"):
        valid = True
        with state_lock:
            state["dimLevel"] = 100 if command == "1" else 0
    elif command.startswith("DIM:"):
        try:
            pct   = int(command[4:])
            valid = 0 <= pct <= 100
            if valid:
                with state_lock:
                    state["dimLevel"] = pct
        except ValueError:
            pass
    elif command.startswith("FAN:"):
        try:
            pct   = int(command[4:])
            valid = 0 <= pct <= 100
            if valid:
                with state_lock:
                    state["fanSpeed"] = pct
        except ValueError:
            pass

    if not valid:
        return json.dumps({"ok": False, "error": "cmd invalido"}), 400

    ser = serial_ref[0]
    if ser is None or not ser.is_open:
        return json.dumps({"ok": False, "error": "sin conexion serial"}), 503
    ser.write((command + "\n").encode())
    return json.dumps({"ok": True})


@app.route("/events")
def events():
    def stream():
        while True:
            with state_lock:
                payload = json.dumps(state)
            yield f"data: {payload}\n\n"
            time.sleep(2)
    return Response(
        stream(),
        mimetype="text/event-stream",
        headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
    )


if __name__ == "__main__":
    threading.Thread(target=_serial_loop,  daemon=True).start()
    threading.Thread(target=_control_loop, daemon=True).start()
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)
