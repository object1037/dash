"""Run with: python3 util/test_logger.py (needs neither pyserial nor dotenv)"""

import importlib.util
import os
import sys
import tempfile
import threading
import types
import unittest
from datetime import datetime
from importlib.machinery import SourceFileLoader
from unittest import mock

sys.dont_write_bytecode = True
list_ports = types.SimpleNamespace(comports=lambda: [])
sys.modules["serial"] = types.SimpleNamespace(Serial=None)
sys.modules["serial.tools"] = types.SimpleNamespace(list_ports=list_ports)
sys.modules["dotenv"] = types.SimpleNamespace(load_dotenv=lambda path: None)

path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logger.pyw")
loader = SourceFileLoader("dash_logger", path)
logger = importlib.util.module_from_spec(
    importlib.util.spec_from_loader("dash_logger", loader)
)
loader.exec_module(logger)
logger.log.handlers = []
logger.log.propagate = False

HEADER = "Timestamp,Temperature,Humidity,CO2\n"


class ParseTest(unittest.TestCase):
    def test_accepts_a_measurement(self):
        self.assertEqual(
            logger.parse_measurement("-1.50,57.10,823"), ["-1.50", "57.10", "823"]
        )

    def test_rejects_everything_else(self):
        for line in (
            "",
            "0.00,0.00,0",
            "22.5,abc,foo",
            "22.70,57.10,823W (123) chip: x",
            "nan,1.00,2",
            "22.70,57.10",
            "PAIRING MT:XXXX 12345678901",
        ):
            self.assertIsNone(logger.parse_measurement(line), line)


class SaveTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = os.path.join(tmp.name, "data")
        patcher = mock.patch.object(logger, "LOG_DIRECTORY", self.dir)
        patcher.start()
        self.addCleanup(patcher.stop)

    def read(self, name):
        with open(os.path.join(self.dir, name)) as f:
            return f.read()

    def test_rows_go_to_the_month_they_were_received_in(self):
        pending = [
            (datetime(2026, 1, 31, 23, 59, 0), ["20.00", "50.00", "800"]),
            (datetime(2026, 2, 1, 0, 14, 0), ["21.00", "51.00", "801"]),
        ]
        logger.save_pending(pending)
        self.assertEqual(pending, [])
        self.assertEqual(
            self.read("202601.csv"), HEADER + "2026-01-31 23:59:00,20.00,50.00,800\n"
        )
        self.assertEqual(
            self.read("202602.csv"), HEADER + "2026-02-01 00:14:00,21.00,51.00,801\n"
        )

    def test_failed_rows_are_kept_and_saved_later(self):
        pending = [(datetime(2026, 1, 1), ["20.00", "50.00", "800"])]
        with mock.patch("builtins.open", side_effect=PermissionError):
            with self.assertRaises(PermissionError):
                logger.save_pending(pending)
        self.assertEqual(len(pending), 1)
        pending.append((datetime(2026, 1, 1, 0, 15), ["21.00", "51.00", "801"]))
        logger.save_pending(pending)
        self.assertEqual(
            self.read("202601.csv"),
            HEADER
            + "2026-01-01 00:00:00,20.00,50.00,800\n"
            + "2026-01-01 00:15:00,21.00,51.00,801\n",
        )


def usb(device, vid, pid):
    return types.SimpleNamespace(device=device, vid=vid, pid=pid)


class FindPortTest(unittest.TestCase):
    OTHER = [usb("COM1", None, None), usb("COM4", 0x0403, 0x6001)]

    def find(self, ports, setting=None):
        with mock.patch.object(logger, "SERIAL_PORT", setting), mock.patch.object(
            list_ports, "comports", lambda: ports
        ):
            return logger.find_port()

    def test_finds_dash_among_other_ports(self):
        self.assertEqual(self.find(self.OTHER + [usb("COM7", 0x303A, 0x1001)]), "COM7")

    def test_setting_wins(self):
        self.assertEqual(self.find([usb("COM7", 0x303A, 0x1001)], "COM9"), "COM9")

    def test_fails_when_missing_or_ambiguous(self):
        with self.assertRaisesRegex(OSError, "not found"):
            self.find(self.OTHER)
        with self.assertRaisesRegex(OSError, "COM7, COM8"):
            self.find([usb("COM7", 0x303A, 0x1001), usb("COM8", 0x303A, 0x1001)])


class FakeSerial:
    """Returns the given lines, then fails like an unplugged device."""

    opened = []
    lines = []

    def __init__(self):
        self.dtr = self.rts = True

    def open(self):
        FakeSerial.opened.append((self.dtr, self.rts))

    def close(self):
        pass

    __enter__ = lambda self: self
    __exit__ = lambda self, *args: self.close()

    def readline(self):
        if FakeSerial.lines:
            return FakeSerial.lines.pop(0)
        raise OSError("unplugged")


class ReaderTest(unittest.TestCase):
    def test_bad_bytes_do_not_reconnect_and_read_errors_wait(self):
        FakeSerial.opened = []
        FakeSerial.lines = [b"\xff\xfe\n", b"22.70,57.10,823\r\n"]
        with mock.patch.object(logger.serial, "Serial", FakeSerial), mock.patch.object(
            logger, "SERIAL_PORT", "COM7"
        ):
            reader = threading.Thread(target=logger.read_serial_data, daemon=True)
            reader.start()
            _, line = logger.data_queue.get(timeout=2)
            while line != "22.70,57.10,823":
                _, line = logger.data_queue.get(timeout=2)
            reader.join(timeout=0.3)
            opened = list(FakeSerial.opened)
            logger.stop_event.set()
            reader.join(timeout=2)
        self.assertFalse(reader.is_alive())
        # Opened once, without touching the lines that can reset the device
        self.assertEqual(opened, [(False, False)])


if __name__ == "__main__":
    unittest.main()
