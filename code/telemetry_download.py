"""
telemetry_download.py: copies the GPS log off the ESP32 onto your laptop.

Plug the logger ESP32 into your laptop with USB and close the Arduino
Serial Monitor first (only one program can use the port at a time).

Run:   python telemetry_download.py COM5          (Windows)
       python telemetry_download.py /dev/cu.usbserial-0001   (Mac)
Needs: pyserial  (pip install pyserial)
Makes: telemetry.csv in this folder.
"""

import sys
import time

import serial
from serial.tools import list_ports


def pick_port():
    if len(sys.argv) > 1:
        return sys.argv[1]
    ports = list(list_ports.comports())
    if not ports:
        sys.exit("No serial ports found. Is the ESP32 plugged in?")
    print("Ports found:")
    for p in ports:
        print("  ", p.device, "-", p.description)
    print("Using", ports[0].device, "(pass a port name to pick another)")
    return ports[0].device


def main():
    port = pick_port()
    with serial.Serial(port, 115200, timeout=2) as ser:
        time.sleep(2)            # opening the port resets the ESP32, give it time to boot
        ser.reset_input_buffer()
        ser.write(b"d\n")

        lines = []
        started = False
        deadline = time.time() + 120
        while time.time() < deadline:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if line.startswith("ms,utc"):
                started = True
            if not started:
                continue
            if line == "END":
                break
            lines.append(line)

    if not lines:
        sys.exit("Got no data. Check the port name and that the logger has a fix.")
    with open("telemetry.csv", "w", newline="") as f:
        f.write("\n".join(lines) + "\n")
    print(f"Saved {len(lines) - 1} rows to telemetry.csv")


if __name__ == "__main__":
    main()
