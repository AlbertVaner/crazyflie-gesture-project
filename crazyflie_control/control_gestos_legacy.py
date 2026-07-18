import json
import time
import threading
from datetime import datetime

import numpy as np
import matplotlib.pyplot as plt
import paho.mqtt.client as mqtt

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie


# -------------------------------------------------------
# CONFIGURACIÓN CRAZYFLIE / MOCAP
# -------------------------------------------------------
URI = "radio://0/80/2M/E7E7E7E7E4"

MQTT_TOPIC = "mocap/drone3"
MQTT_BROKER = "192.168.50.200"
PORT = 1880


# -------------------------------------------------------
# CONFIGURACIÓN DE VUELO
# -------------------------------------------------------
HOVER_HEIGHT = 0.45        # Altura relativa de vuelo [m]
TAKEOFF_TIME = 3.0
LAND_TIME = 3.0

TRAJ_SCALE = 0.80          # Tamaño total aproximado de la trayectoria [m]
POINT_DT = 0.25
GO_TO_DURATION = 0.40

START_HOVER_TIME = 1.0
END_HOVER_TIME = 1.0


# -------------------------------------------------------
# VARIABLES GLOBALES
# -------------------------------------------------------
mocap_pose = {
    "x": None,
    "y": None,
    "z": None
}

cf_global = None
last_ts = None
stop_mqtt_event = threading.Event()

# Datos reales para graficar
time_data = []
x_data = []
y_data = []
z_data = []
t0_log = None


# -------------------------------------------------------
# CALLBACK MQTT
# -------------------------------------------------------
def on_message(client, userdata, msg):
    global mocap_pose, cf_global, last_ts
    global t0_log, time_data, x_data, y_data, z_data

    try:
        data = json.loads(msg.payload.decode())

        pos = data["payload"]["pose"]["position"]
        ts_str = data.get("ts", None)

        if ts_str is not None:
            msg_time = datetime.fromisoformat(ts_str.replace("Z", "+00:00"))

            if last_ts is not None and msg_time <= last_ts:
                return

            last_ts = msg_time

        x = float(pos["x"])
        y = float(pos["y"])
        z = float(pos["z"])

        mocap_pose["x"] = x
        mocap_pose["y"] = y
        mocap_pose["z"] = z

        # Mandar posición externa al EKF del Crazyflie
        if cf_global is not None:
            cf_global.extpos.send_extpos(x, y, z)

        # Guardar trayectoria real
        if t0_log is not None:
            time_data.append(time.time() - t0_log)
            x_data.append(x)
            y_data.append(y)
            z_data.append(z)

    except Exception as e:
        print("Error en MQTT:", e)
        print("Mensaje recibido:", msg.payload.decode())


# -------------------------------------------------------
# MQTT
# -------------------------------------------------------
def start_mqtt():
    client = mqtt.Client()
    client.on_message = on_message

    client.connect(MQTT_BROKER, PORT, 60)
    client.subscribe(MQTT_TOPIC)

    print(f"MQTT conectado. Escuchando tópico: {MQTT_TOPIC}")

    while not stop_mqtt_event.is_set():
        client.loop(timeout=0.1)

    client.disconnect()
    print("MQTT desconectado.")


# -------------------------------------------------------
# ESPERAR MOCAP
# -------------------------------------------------------
def wait_for_mocap_position(timeout=10.0):
    print("Esperando posición inicial del MoCap...")

    start = time.time()

    while time.time() - start < timeout:
        if (
            mocap_pose["x"] is not None and
            mocap_pose["y"] is not None and
            mocap_pose["z"] is not None
        ):
            print(
                "Posición inicial detectada: "
                f"x={mocap_pose['x']:.3f}, "
                f"y={mocap_pose['y']:.3f}, "
                f"z={mocap_pose['z']:.3f}"
            )
            return True

        time.sleep(0.05)

    print("ERROR: No llegó posición válida del MoCap.")
    return False


# -------------------------------------------------------
# CONFIGURAR CRAZYFLIE
# -------------------------------------------------------
def setup_crazyflie_for_mocap(cf):
    print("Configurando Crazyflie para MoCap...")

    cf.param.set_value("stabilizer.controller", "1")     # PID
    cf.param.set_value("stabilizer.estimator", "2")      # EKF
    cf.param.set_value("commander.enHighLevel", "1")     # High level commander

    time.sleep(0.5)

    print("Reiniciando estimador Kalman...")
    cf.param.set_value("kalman.resetEstimation", "1")
    time.sleep(0.1)
    cf.param.set_value("kalman.resetEstimation", "0")

    time.sleep(3.0)
    print("Estimador listo.")


# -------------------------------------------------------
# SPLINE CATMULL-ROM PARA SUAVIZAR WAYPOINTS
# -------------------------------------------------------
def catmull_rom_spline(points, samples_per_segment=12):
    points = np.array(points, dtype=float)
    smooth_points = []

    # Duplicar extremos para que la curva inicie y termine bien
    extended = np.vstack([points[0], points, points[-1]])

    for i in range(1, len(extended) - 2):
        p0 = extended[i - 1]
        p1 = extended[i]
        p2 = extended[i + 1]
        p3 = extended[i + 2]

        for j in range(samples_per_segment):
            t = j / samples_per_segment
            t2 = t * t
            t3 = t2 * t

            point = 0.5 * (
                (2 * p1)
                + (-p0 + p2) * t
                + (2*p0 - 5*p1 + 4*p2 - p3) * t2
                + (-p0 + 3*p1 - 3*p2 + p3) * t3
            )

            smooth_points.append(point)

    smooth_points.append(points[-1])
    return np.array(smooth_points)


# -------------------------------------------------------
# CREAR TRAYECTORIA PARECIDA A LA IMAGEN
# -------------------------------------------------------
def generate_image_like_trajectory(scale=0.8):
    """
    Trayectoria relativa al punto inicial.
    Eje X: izquierda/derecha de la imagen.
    Eje Y: arriba/abajo de la imagen en el plano horizontal del Robotat.
    Z se controla aparte como altura.
    """

    # Waypoints normalizados, forma tipo "lóbulo derecho + curva izquierda"
    waypoints = [
        [-0.35, -0.20],
        [-0.42,  0.05],
        [-0.40,  0.28],
        [-0.25,  0.38],
        [-0.08,  0.22],
        [ 0.18,  0.30],
        [ 0.45,  0.28],
        [ 0.58,  0.12],
        [ 0.50, -0.05],
        [ 0.25, -0.13],
        [-0.02, -0.16],
        [-0.03, -0.35],
        [-0.15, -0.48],
        [-0.32, -0.42],
        [-0.35, -0.20],
    ]

    waypoints = np.array(waypoints) * scale
    smooth = catmull_rom_spline(waypoints, samples_per_segment=10)

    return smooth


# -------------------------------------------------------
# VUELO DE TRAYECTORIA
# -------------------------------------------------------
def fly_trajectory(cf):
    global t0_log

    commander = cf.high_level_commander

    if not wait_for_mocap_position(timeout=10.0):
        print("No se despega porque no hay datos de MoCap.")
        return

    x0 = mocap_pose["x"]
    y0 = mocap_pose["y"]
    z0 = mocap_pose["z"]

    target_z = z0 + HOVER_HEIGHT

    print("Alimentando EKF con MoCap antes del despegue...")
    time.sleep(2.0)

    print("Iniciando registro...")
    t0_log = time.time()

    try:
        print(f"Despegando a {HOVER_HEIGHT:.2f} m...")
        commander.takeoff(HOVER_HEIGHT, TAKEOFF_TIME)
        time.sleep(TAKEOFF_TIME + 0.5)

        print("Hover inicial...")
        time.sleep(START_HOVER_TIME)

        trajectory = generate_image_like_trajectory(scale=TRAJ_SCALE)

        print(f"Siguiendo trayectoria con {len(trajectory)} puntos...")

        for i, point in enumerate(trajectory):
            xr = point[0]
            yr = point[1]

            x_cmd = x0 + xr
            y_cmd = y0 + yr
            z_cmd = target_z

            commander.go_to(
                x_cmd,
                y_cmd,
                z_cmd,
                0.0,
                GO_TO_DURATION,
                relative=False
            )

            print(
                f"Punto {i+1:03d}/{len(trajectory)} | "
                f"x_cmd={x_cmd:.3f}, "
                f"y_cmd={y_cmd:.3f}, "
                f"z_cmd={z_cmd:.3f} | "
                f"MoCap x={mocap_pose['x']:.3f}, "
                f"y={mocap_pose['y']:.3f}, "
                f"z={mocap_pose['z']:.3f}"
            )

            time.sleep(POINT_DT)

        print("Hover final...")
        time.sleep(END_HOVER_TIME)

        print("Aterrizando...")
        commander.land(0.0, LAND_TIME)
        time.sleep(LAND_TIME + 1.0)

        commander.stop()
        print("Vuelo terminado.")

    except Exception as e:
        print("ERROR durante el vuelo:", e)
        print("Intentando aterrizar por seguridad...")

        try:
            commander.land(0.0, LAND_TIME)
            time.sleep(LAND_TIME + 1.0)
            commander.stop()
        except Exception as e2:
            print("No se pudo aterrizar:", e2)


# -------------------------------------------------------
# GRAFICAR RESULTADOS
# -------------------------------------------------------
def plot_results():
    if len(time_data) < 2:
        print("No hay suficientes datos para graficar.")
        return

    # Trayectoria deseada relativa
    desired = generate_image_like_trajectory(scale=TRAJ_SCALE)

    # Convertir trayectoria deseada a absoluta usando el primer punto real
    x_start = x_data[0]
    y_start = y_data[0]

    xd = x_start + desired[:, 0]
    yd = y_start + desired[:, 1]

    # Gráfica X-Y
    plt.figure(figsize=(8, 6))
    plt.plot(xd, yd, "--", label="Trayectoria deseada aproximada")
    plt.plot(x_data, y_data, label="Trayectoria real MoCap")
    plt.scatter(x_data[0], y_data[0], marker="o", s=70, label="Inicio")
    plt.scatter(x_data[-1], y_data[-1], marker="x", s=90, label="Final")
    plt.xlabel("X [m]")
    plt.ylabel("Y [m]")
    plt.title("Trayectoria en plano X-Y")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()

    # Gráfica 3D
    fig = plt.figure(figsize=(8, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(x_data, y_data, z_data, label="Trayectoria real 3D")
    ax.scatter(x_data[0], y_data[0], z_data[0], marker="o", s=60, label="Inicio")
    ax.scatter(x_data[-1], y_data[-1], z_data[-1], marker="x", s=80, label="Final")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_zlabel("Z [m]")
    ax.set_title("Trayectoria 3D medida por MoCap")
    ax.grid(True)
    ax.legend()

    # Posición vs tiempo
    plt.figure(figsize=(10, 5))
    plt.plot(time_data, x_data, label="X [m]")
    plt.plot(time_data, y_data, label="Y [m]")
    plt.plot(time_data, z_data, label="Z [m]")
    plt.xlabel("Tiempo [s]")
    plt.ylabel("Posición [m]")
    plt.title("Posición vs tiempo")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()

    plt.show()


# -------------------------------------------------------
# MAIN
# -------------------------------------------------------
def main():
    global cf_global

    cflib.crtp.init_drivers()

    mqtt_thread = threading.Thread(target=start_mqtt, daemon=True)
    mqtt_thread.start()

    time.sleep(1.0)

    print("Conectando al Crazyflie...")

    try:
        with SyncCrazyflie(URI, cf=Crazyflie(rw_cache="./cache")) as scf:
            cf_global = scf.cf
            print("Conectado correctamente.")

            setup_crazyflie_for_mocap(cf_global)
            fly_trajectory(cf_global)

    except Exception as e:
        print("Error general con Crazyflie:", e)

    finally:
        cf_global = None
        stop_mqtt_event.set()
        mqtt_thread.join(timeout=1.0)

        print("Desconectado del Crazyflie.")
        plot_results()


if __name__ == "__main__":
    main()