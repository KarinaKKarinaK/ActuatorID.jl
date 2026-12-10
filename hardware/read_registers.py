"""Read the settings of Feetech STS servos, without moving or changing anything.

    python hardware/read_registers.py 1 2 3 4 5 6
    python hardware/read_registers.py --port /dev/cu.usbmodem5C931490431 1 2 3 4 5 6

Prints the controller gains, limits and state each servo reports. Needs `pyserial`.
"""

import glob
import sys

import serial

from log_feetech import READ, packet, reply

FIELDS = [  # name, address, bytes
    ("firmware", 0, 2), ("model", 3, 2), ("min angle", 9, 2), ("max angle", 11, 2), ("max temperature", 13, 1),
    ("max voltage", 14, 1), ("min voltage", 15, 1), ("max torque", 16, 2), ("P", 21, 1), ("D", 22, 1), ("I", 23, 1),
    ("start force", 24, 2), ("deadband cw", 26, 1), ("deadband ccw", 27, 1), ("protection current", 28, 2),
    ("offset", 31, 2), ("mode", 33, 1), ("protective torque", 34, 1), ("protection time", 35, 1),
    ("overload torque", 36, 1), ("acceleration", 41, 1), ("goal time", 44, 2), ("goal speed", 46, 2),
    ("torque limit", 48, 2), ("position", 56, 2), ("voltage x10", 62, 1), ("temperature", 63, 1),
]

arguments = sys.argv[1:]
found = glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
name = arguments[arguments.index("--port") + 1] if "--port" in arguments else found[0]
port = serial.Serial(name, 1_000_000, timeout=0.05)
servos = [int(a) for a in arguments if a.isdigit()]
print(f"Servos on {name}\n")
print("| Register | " + " | ".join(f"servo {s}" for s in servos) + " |")
print("|---|" + "---|" * len(servos))
for name, address, size in FIELDS:
    cells = []
    for servo in servos:
        port.reset_input_buffer()
        port.write(packet(servo, READ, bytes([address, size])))
        data = reply(port, servo, size)
        cells.append("no answer" if data is None else str(int.from_bytes(data, "little")))
    print(f"| {name} | " + " | ".join(cells) + " |")
