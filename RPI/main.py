import time
import serial
from serial.tools import list_ports

from read_APDS9960 import APDS9960
from read_AS5600 import AS5600

VEX_VID = 0x2888
BAUD = 115200

# Bus number -> which sensors are on it. Edit to match your wiring.
AS_PORTS = [1, 3, 4]
APDS_PORTS = [1, 3, 4]


def find_vex_ports():
    return sorted(p.device for p in list_ports.comports() if p.vid == VEX_VID)


def connect_vex(baud=BAUD, port_index=1, retry_delay=1.0, timeout=1.0):
    while True:
        ports = find_vex_ports()
        if len(ports) > port_index:
            try:
                ser = serial.Serial(ports[port_index], baud, timeout=timeout)
                print(f"Connected to {ports[port_index]}")
                return ser
            except serial.SerialException as e:
                print(f"Found {ports[port_index]} but couldn't open it: {e}")
        else:
            print("Waiting for VEX brain...")
        time.sleep(retry_delay)


def build_line(pods, colors):
    parts = []
    for pod in pods:
        parts.append(f"{pod.angle()}")
    for color in colors:
        data = color.read_all()
        # skip this for now
        # TODO: add sensors
        # parts.append(" ".join(f"{k} {v}" for k, v in data.items()))
    return " ".join(parts)

def build_line_pods(pods):
    parts = []
    for pod in pods:
        parts.append(f"{pod.angle()}")
    return " ".join(parts)
 

def main():
    pods = [AS5600(port=p) for p in AS_PORTS]
    # colors = [APDS9960(port=p) for p in APDS_PORTS]
    ser = connect_vex()
    time.sleep(2)

    try:
        while True:
            try:
                # line = build_line(pods, colors)
                # TODO
                line = build_line_pods(pods)
            except (OSError, TimeoutError) as e:
                print(f"Sensor read failed: {e}")
                time.sleep(0.1)
                continue

            try:
                ser.write((line + "\n").encode("utf-8"))
                print(f"sent: {line}")

                response = ser.readline().decode("utf-8", errors="replace").strip()
            except (serial.SerialException, OSError):
                print("Connection lost, reconnecting...")
                ser.close()
                ser = connect_vex()
                continue

            if response == "BYE":
                break
    finally:
        ser.close()
        #for c in colors:
            #c.close()
        for p in pods:
            p.close()


if __name__ == "__main__":
    main()
