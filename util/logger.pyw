import csv
import logging
import logging.handlers
import os
import queue
import re
import threading
from datetime import datetime

import serial
from dotenv import load_dotenv
from serial.tools import list_ports

# --- CONFIGURATION ---
script_dir = os.path.dirname(os.path.abspath(__file__))
load_dotenv(os.path.join(script_dir, ".env"))

SERIAL_PORT = os.getenv("SERIAL_PORT")  # found automatically if not set
BAUD_RATE = int(os.getenv("BAUD_RATE", 115200))
LOG_DIRECTORY = os.getenv("LOG_DIRECTORY", "//home/data")
HEADER = ["Timestamp", "Temperature", "Humidity", "CO2"]
RETRY_SECONDS = 60
USB_ID = (0x303A, 0x1001)  # built-in USB port of Espressif chips

# Dash also prints boot messages and SDK logs on the same port
MEASUREMENT = re.compile(r"(-?\d+\.\d+),(\d+\.\d+),(\d+)")

# There is no console, so problems go to logger.log next to this script
log = logging.getLogger("dash")
log.setLevel(logging.INFO)
_handler = logging.handlers.RotatingFileHandler(
    os.path.join(script_dir, "logger.log"),
    maxBytes=100_000,
    backupCount=1,
    encoding="utf-8",
    delay=True,
)
_handler.setFormatter(logging.Formatter("%(asctime)s %(levelname)s %(message)s"))
log.addHandler(_handler)

data_queue = queue.Queue()  # (time received, line)
stop_event = threading.Event()


def parse_measurement(line):
    """Returns the three values as text, or None for any other line."""
    match = MEASUREMENT.fullmatch(line)
    # Dash prints zeros until it has 15 minutes of data
    if match is None or all(float(value) == 0 for value in match.groups()):
        return None
    return list(match.groups())


def find_port():
    if SERIAL_PORT:
        return SERIAL_PORT
    found = [p.device for p in list_ports.comports() if (p.vid, p.pid) == USB_ID]
    if not found:
        raise OSError("Dash not found")
    if len(found) > 1:
        raise OSError(f"Set SERIAL_PORT in .env to one of {', '.join(found)}")
    return found[0]


def open_port():
    port = serial.Serial()
    port.port = find_port()
    port.baudrate = BAUD_RATE
    port.timeout = None  # block without using the CPU until data arrives
    # Changes on these lines can reset the ESP32-C3. Keep both off.
    port.dtr = False
    port.rts = False
    port.open()
    return port


def read_serial_data():
    """Thread 1: puts received lines in the queue and reconnects on errors."""
    last_error = None
    while not stop_event.is_set():
        try:
            with open_port() as port:
                log.info("Connected to %s", port.port)
                last_error = None
                while not stop_event.is_set():
                    line = port.readline()
                    if line:
                        text = line.decode("utf-8", errors="replace").strip()
                        data_queue.put((datetime.now(), text))
                    else:
                        # The driver returned without data. Do not spin.
                        stop_event.wait(0.1)
        except Exception as e:
            if str(e) != last_error:  # once per problem, not on every retry
                last_error = str(e)
                log.error("Serial port: %s", e)
            stop_event.wait(RETRY_SECONDS)


def save_pending(pending):
    """Appends the rows to the monthly files and removes them from pending.

    Rows that could not be written stay in pending."""
    os.makedirs(LOG_DIRECTORY, exist_ok=True)
    while pending:
        received, values = pending[0]
        path = os.path.join(LOG_DIRECTORY, received.strftime("%Y%m.csv"))
        with open(path, mode="a", newline="") as f:
            writer = csv.writer(f)
            if f.tell() == 0:
                writer.writerow(HEADER)
            writer.writerow([received.strftime("%Y-%m-%d %H:%M:%S")] + values)
        pending.pop(0)


def write_to_csv():
    """Thread 2: saves measurements. Keeps them in memory while the file cannot
    be written, for example while it is open in Excel."""
    pending = []
    last_error = None
    while not stop_event.is_set():
        try:
            received, line = data_queue.get(timeout=RETRY_SECONDS if pending else None)
            values = parse_measurement(line)
            if values is None:
                continue
            pending.append((received, values))
        except queue.Empty:
            pass  # time to retry

        try:
            save_pending(pending)
            if last_error is not None:
                log.info("Saving works again")
                last_error = None
        except Exception as e:
            if str(e) != last_error:
                last_error = str(e)
                log.error("Cannot save, will retry: %s", e)


if __name__ == "__main__":
    # Daemon threads end together with the main thread
    threading.Thread(target=read_serial_data, daemon=True).start()
    threading.Thread(target=write_to_csv, daemon=True).start()

    try:
        while not stop_event.is_set():
            stop_event.wait(timeout=3600)
    except KeyboardInterrupt:
        stop_event.set()
