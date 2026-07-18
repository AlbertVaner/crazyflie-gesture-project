import json
import time
import threading
from datetime import datetime

import paho.mqtt.client as mqtt
import matplotlib.pyplot as plt

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie


# -------------------------------------------------------
# CONFIGURACIÓN GENERAL
# -------------------------------------------------------
URI = "radio://0/80/2M/E7E7E7E7E4"

MQTT_TOPIC = "mocap/drone3"
MQTT_BROKER = "192.168.50.200"
PORT = 1880

# Para primera prueba recomiendo 0.4 m
HOVER_HEIGHT = 0.8      # altura relativa sobre la posición inicial [m]
TAKEOFF_TIME = 4.0      # tiempo de despegue [s]
HOVER_TIME = 15.0        # tiempo en hover [s]
LAND_TIME = 4.0         # tiempo de aterrizaje [s]

PRINT_DT = 0.2          # cada cuánto imprimir posición [s]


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

# Datos para gráfica
time_data = []
x_data = []
y_data = []
z_data = []

t0_log = None


# -------------------------------------------------------
# CALLBACK MQTT: RECIBE MOCAP Y LO MANDA AL EKF
# -------------------------------------------------------
def on_message(client, userdata, msg):
    global mocap_pose, cf_global, last_ts
    global t0_log, time_data, x_data, y_data, z_data

    try:
        data = json.loads(msg.payload.decode())

        pos = data["payload"]["pose"]["position"]
        ts_str = data.get("ts", None)

        # Evitar mensajes viejos si el mensaje trae timestamp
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

        # Enviar posición externa al EKF del Crazyflie
        if cf_global is not None:
            cf_global.extpos.send_extpos(x, y, z)

        # Guardar datos para graficar
        if t0_log is not None:
            t = time.time() - t0_log
            time_data.append(t)
            x_data.append(x)
            y_data.append(y)
            z_data.append(z)

    except Exception as e:
        print("Error en MQTT:", e)
        print("Mensaje recibido:", msg.payload.decode())


# -------------------------------------------------------
# INICIAR MQTT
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
# ESPERAR POSICIÓN VÁLIDA DEL MOCAP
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
# CONFIGURAR CRAZYFLIE PARA USAR MOCAP
# -------------------------------------------------------
def setup_crazyflie_for_mocap(cf):
    print("Configurando Crazyflie...")

    # PID y EKF
    cf.param.set_value("stabilizer.controller", "1")
    cf.param.set_value("stabilizer.estimator", "2")

    # Habilitar High Level Commander
    cf.param.set_value("commander.enHighLevel", "1")

    time.sleep(0.5)

    print("Reiniciando estimador Kalman...")
    cf.param.set_value("kalman.resetEstimation", "1")
    time.sleep(0.1)
    cf.param.set_value("kalman.resetEstimation", "0")

    # Dar tiempo a que el EKF se alimente con MoCap
    time.sleep(3.0)

    print("Estimador Kalman reiniciado.")


# -------------------------------------------------------
# VUELO: TAKEOFF -> HOVER 5s -> LAND
# -------------------------------------------------------
def fly_hover_5s(cf):
    global t0_log

    commander = cf.high_level_commander

    if not wait_for_mocap_position(timeout=10.0):
        print("No se despega porque no hay datos de MoCap.")
        return

    # Posición inicial medida por MoCap
    x0 = mocap_pose["x"]
    y0 = mocap_pose["y"]
    z0 = mocap_pose["z"]

    # Altura objetivo absoluta en marco MoCap
    target_z = z0 + HOVER_HEIGHT

    print("Alimentando EKF con MoCap antes del despegue...")
    time.sleep(2.0)

    print("Iniciando registro de trayectoria...")
    t0_log = time.time()

    try:
        print(f"Despegando a {HOVER_HEIGHT:.2f} m sobre la posición inicial...")
        commander.takeoff(HOVER_HEIGHT, TAKEOFF_TIME)
        time.sleep(TAKEOFF_TIME + 0.5)

        print(f"Manteniendo hover durante {HOVER_TIME:.1f} s...")

        start_hover = time.time()
        last_print = 0.0

        while time.time() - start_hover < HOVER_TIME:
            now = time.time()

            # Mantener posición absoluta inicial en X/Y y altura objetivo en Z
            commander.go_to(
                x0,
                y0,
                target_z,
                0.0,
                0.2,
                relative=False
            )

            if now - last_print >= PRINT_DT:
                print(
                    f"t={now - start_hover:05.2f}s | "
                    f"x={mocap_pose['x']:.3f}, "
                    f"y={mocap_pose['y']:.3f}, "
                    f"z={mocap_pose['z']:.3f}"
                )
                last_print = now

            time.sleep(0.05)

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
            print("No se pudo aterrizar con High Level Commander:", e2)


# -------------------------------------------------------
# GRAFICAR MOVIMIENTO
# -------------------------------------------------------
def plot_trajectory():
    if len(time_data) < 2:
        print("No hay suficientes datos para graficar.")
        return

    # Gráfica 3D
    fig = plt.figure(figsize=(8, 6))
    ax = fig.add_subplot(111, projection="3d")

    ax.plot(x_data, y_data, z_data, label="Trayectoria real MoCap")
    ax.scatter(x_data[0], y_data[0], z_data[0], marker="o", s=60, label="Inicio")
    ax.scatter(x_data[-1], y_data[-1], z_data[-1], marker="x", s=80, label="Final")

    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_zlabel("Z [m]")
    ax.set_title("Movimiento 3D del Crazyflie medido por MoCap")
    ax.legend()
    ax.grid(True)

    # Trayectoria XY
    plt.figure(figsize=(7, 6))
    plt.plot(x_data, y_data, label="Trayectoria X-Y")
    plt.scatter(x_data[0], y_data[0], marker="o", s=60, label="Inicio")
    plt.scatter(x_data[-1], y_data[-1], marker="x", s=80, label="Final")
    plt.xlabel("X [m]")
    plt.ylabel("Y [m]")
    plt.title("Movimiento del Crazyflie en plano X-Y")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()

    # Posición vs tiempo
    plt.figure(figsize=(10, 5))
    plt.plot(time_data, x_data, label="X [m]")
    plt.plot(time_data, y_data, label="Y [m]")
    plt.plot(time_data, z_data, label="Z [m]")
    plt.xlabel("Tiempo [s]")
    plt.ylabel("Posición [m]")
    plt.title("Posición del Crazyflie vs tiempo")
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
            fly_hover_5s(cf_global)

    except Exception as e:
        print("Error general con Crazyflie:", e)

    finally:
        cf_global = None
        stop_mqtt_event.set()
        mqtt_thread.join(timeout=1.0)

        print("Desconectado del Crazyflie.")
        plot_trajectory()


if __name__ == "__main__":
    main()