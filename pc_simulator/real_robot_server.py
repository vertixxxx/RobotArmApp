import socket
import json
import time
from pymycobot import MyCobot320

# 1. Conectare la robotul real prin USB
COM_PORT = "COM8"      # Schimbă cu portul tău din Device Manager (ex. COM4, COM5)
BAUD_RATE = 115200     # Viteza standard pentru myCobot 320 M5
SPEED = 25             # Viteză mică și sigură pentru teste (1..100)

print(f"Ma conectez la myCobot 320 pe {COM_PORT}...")
mc = MyCobot320(COM_PORT, BAUD_RATE)
time.sleep(1.0)

# Verifică dacă robotul răspunde
print("Coordonate curente (mm, deg):", mc.get_coords())
print("Unghiuri curente (deg):", mc.get_angles())

# 2. Server UDP (identic cu simulatorul, ascultă comenzile de la Samsung S21)
UDP_IP = "0.0.0.0"
UDP_PORT = 5005
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))
sock.setblocking(False)

print(f"Server robot real pornit! Ascult pe UDP port {UDP_PORT}...")

last_gripper = None
last_send_time = 0.0
SEND_INTERVAL = 0.15  # Trimite comenzi max. de ~6-7 ori/sec ca să nu supraîncărci portul serial

while True:
    latest_cmd = None
    last_addr = None

    # Preia doar cel mai nou pachet primit de la telefon (fără întârziere în coadă)
    try:
        while True:
            data, addr = sock.recvfrom(1024)
            latest_cmd = json.loads(data.decode("utf-8"))
            last_addr = addr
    except BlockingIOError:
        pass

    now = time.time()
    if latest_cmd and (now - last_send_time >= SEND_INTERVAL):
        last_send_time = now

        # Clește (0 = deschis, 1 = închis)
        gripper = int(latest_cmd.get("gripper", 0))
        if gripper != last_gripper:
            # 0 = open, 1 = close pentru Adaptive Gripper pe myCobot
            mc.set_gripper_state(gripper, 50)
            last_gripper = gripper

        mode = latest_cmd.get("control_mode", "cartesian")

        if mode == "base_rotate" and "base_angle" in latest_cmd:
            # Rotește DOAR articulația 1 (baza)
            base_deg = max(-165.0, min(165.0, float(latest_cmd["base_angle"])))
            mc.send_angle(1, base_deg, SPEED)

        elif "x" in latest_cmd and "y" in latest_cmd and "z" in latest_cmd:
            # Mișcare liniară carteziană (mode=1 = Linear Mode pe robotul real)
            coords = [
                float(latest_cmd["x"]),
                float(latest_cmd["y"]),
                float(latest_cmd["z"]),
                float(latest_cmd.get("rx", 180.0)),
                float(latest_cmd.get("ry", 0.0)),
                float(latest_cmd.get("rz", 0.0)),
            ]
            mc.send_coords(coords, SPEED, mode=1)

        # Trimite status OK înapoi către aplicația Android
        if last_addr:
            try:
                sock.sendto(json.dumps({"warning": "NONE"}).encode("utf-8"), last_addr)
            except OSError:
                pass

    time.sleep(0.02)