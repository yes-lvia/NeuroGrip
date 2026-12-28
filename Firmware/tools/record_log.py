"""NeuroGrip - records on the PC the data sent by the board over the UART.

Usage: python record_log.py                       lists the available serial ports
       python record_log.py PORT visit1.txt       records until Ctrl+C is pressed
       (PORT is for example COM5 on Windows, /dev/cu.usbmodem1103 on macOS)

Requires pyserial. Only one program at a time can use the port: close any serial terminal first.
"""
import sys
import serial
from serial.tools import list_ports

BAUD_RATE = 115200                              # Same value as USART2

if len(sys.argv) != 3:
    print("Available ports:")
    for port in list_ports.comports():
        print("  ", port.device, "-", port.description)
    sys.exit("Usage: python record_log.py PORT FILE")

n_rows = 0                                      # Data rows received
with serial.Serial(sys.argv[1], BAUD_RATE, timeout=1) as uart, open(sys.argv[2], "w") as log:
    print("Recording: press Ctrl+C to stop")
    try:
        while True:
            line = uart.readline().decode("ascii", errors="replace").strip()
            if not line:                        # Timeout or empty line
                continue
            log.write(line + "\n")
            if line[0].isdigit():
                n_rows += 1
            else:
                print(line)                     # Events, results and faults are also shown on the screen
    except KeyboardInterrupt:
        print("Saved", n_rows, "data rows in", sys.argv[2])
