#!/usr/bin/env python3
"""Standalone G1 EV3 Forklift Motor Lab Agent (Python 3.5 compatible).

Controls and inspects all 4 G1 forklift motors individually over Bluetooth PAN
JSON-lines TCP:
  - A: MediumMotor (Lift carriage — crank & link, non-self-locking)
  - B: LargeMotor  (Left drive wheel)
  - C: LargeMotor  (Right drive wheel)
  - D: MediumMotor (Gripper jaws — dual 24T gears)

Features per-motor exact relative angle jogs, hold-to-run with watchdog,
automatic stall cutoff, selectable hold/brake/coast stop modes, and 4 Hz
encoder/speed/stall telemetry.
"""

import argparse
import json
import os
import select
import socket
import sys
import time

try:
    import fcntl
except ImportError:
    fcntl = None

from ev3dev2.motor import (
    LargeMotor,
    MediumMotor,
    OUTPUT_A,
    OUTPUT_B,
    OUTPUT_C,
    OUTPUT_D,
)

try:
    from ev3dev2.sensor import INPUT_1, INPUT_2, INPUT_3, INPUT_4, Sensor
    from ev3dev2.sensor.lego import ColorSensor, GyroSensor
except ImportError:
    INPUT_1 = "in1"
    INPUT_2 = "in2"
    INPUT_3 = "in3"
    INPUT_4 = "in4"
    Sensor = None
    ColorSensor = None
    GyroSensor = None

try:
    from ev3dev2.port import LegoPort
except ImportError:
    LegoPort = None

try:
    from smbus import SMBus
except ImportError:
    try:
        from smbus2 import SMBus
    except ImportError:
        SMBus = None

try:
    from ev3dev2.sound import Sound
except ImportError:
    Sound = None


PROTOCOL_VERSION = 1
DEFAULT_PC_HOST = "192.168.0.2"
DEFAULT_PORT = 50009
LOOP_TICK = 0.02  # 50 Hz control loop
DEFAULT_TELEMETRY_INTERVAL = 0.25
STALL_GRACE_SEC = 0.18  # Ignore initial startup inertia before checking stall
SOFT_START_SEC = 0.20   # Gentle acceleration ramp to prevent front-wheel slip
DEFAULT_SYNC_KP = 0.30  # Closed-loop B/C encoder sync proportional gain
TICKS_PER_TURN_DEGREE = 2.30

VALID_PORTS = ("A", "B", "C", "D")
VALID_STOP_ACTIONS = ("hold", "brake", "coast")
VALID_DRIVE_ACTIONS = ("forward", "backward", "turn_left", "turn_right")

INPUT_PORT_MAP = {
    1: INPUT_1,
    2: INPUT_2,
    3: INPUT_3,
    4: INPUT_4,
}
DEFAULT_COLOR_PORT = 1
DEFAULT_GYRO_PORT = 2
DEFAULT_CAM_PORT = 3

COLOR_NAMES = {
    0: "No Color",
    1: "Black",
    2: "Blue",
    3: "Green",
    4: "Yellow",
    5: "Red",
    6: "White",
    7: "Brown",
}

NXTCAM_DEFAULT_ADDR = 0x01
NXTCAM_CMD_REG = 0x41
NXTCAM_COUNT_REG = 0x42
NXTCAM_DATA_REG = 0x43
NXTCAM_COMMANDS = {
    "sort_size": 0x41,    # 'A'
    "object_mode": 0x42,  # 'B'
    "disable": 0x44,      # 'D'
    "enable": 0x45,       # 'E'
    "line_mode": 0x4C,    # 'L'
    "sort_color": 0x55,   # 'U'
    "no_sort": 0x58,      # 'X'
}
I2C_SLAVE_IOCTL = 0x0703

PORT_SPECS = (
    ("A", OUTPUT_A, MediumMotor, "lift", "hold"),
    ("B", OUTPUT_B, LargeMotor, "left_drive", "brake"),
    ("C", OUTPUT_C, LargeMotor, "right_drive", "brake"),
    ("D", OUTPUT_D, MediumMotor, "gripper", "hold"),
)

PHYS_OUTPUT_MAP = {
    "outA": OUTPUT_A,
    "outB": OUTPUT_B,
    "outC": OUTPUT_C,
    "outD": OUTPUT_D,
}
ORDERED_PHYS_PORTS = ("outA", "outB", "outC", "outD")


def _clean_ascii(byte_list):
    chars = []
    for b in byte_list:
        if 32 <= int(b) <= 126:
            chars.append(chr(int(b)))
        elif int(b) == 0:
            break
    return "".join(chars).strip()


class _RawLinuxI2C(object):
    """Minimal Python 3.5 fallback for /dev/i2c-N when python3-smbus is absent."""

    def __init__(self, bus_num):
        self.fd = os.open("/dev/i2c-{}".format(int(bus_num)), os.O_RDWR)
        self._addr = None

    def _set_addr(self, addr):
        if self._addr != addr:
            fcntl.ioctl(self.fd, I2C_SLAVE_IOCTL, addr)
            self._addr = addr

    def write_byte_data(self, addr, reg, val):
        self._set_addr(addr)
        os.write(self.fd, bytes([reg & 0xFF, val & 0xFF]))

    def read_byte_data(self, addr, reg):
        self._set_addr(addr)
        os.write(self.fd, bytes([reg & 0xFF]))
        data = os.read(self.fd, 1)
        if not data:
            raise OSError("Empty I2C read")
        return data[0]

    def read_i2c_block_data(self, addr, reg, length):
        self._set_addr(addr)
        os.write(self.fd, bytes([reg & 0xFF]))
        data = os.read(self.fd, length)
        return list(data)

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None


class NXTCamV5(object):
    """Driver for Mindsensors NXTCam-v5 on ev3dev-stretch (other-i2c SMBus + ms-nxtcam5 fallback)."""

    def __init__(self, port_num=DEFAULT_CAM_PORT, addr=NXTCAM_DEFAULT_ADDR):
        self.port_num = int(port_num)
        self.port_name = "in{}".format(self.port_num)
        self.addr = int(addr)
        self.bus_num = None
        self.bus = None
        self.ev3_sensor = None
        self.backend = None
        self.connected = False
        self.vendor = ""
        self.device_id = ""
        self.firmware = ""
        self.tracking = False
        self.mode = "object"
        self.last_error = None
        self.connect()

    def _resolve_bus_num(self):
        symlink = "/dev/i2c-in{}".format(self.port_num)
        try:
            if os.path.exists(symlink):
                real = os.path.realpath(symlink)
                if "i2c-" in real:
                    return int(real.rsplit("-", 1)[1])
        except Exception:
            pass
        return self.port_num + 2

    def _open_bus(self, bus_num):
        if SMBus is not None:
            return SMBus(bus_num)
        return _RawLinuxI2C(bus_num)

    def _find_ms_sysfs_dir(self):
        base = "/sys/class/lego-sensor"
        if not os.path.isdir(base):
            return None
        target_prefix = "ev3-ports:in{}".format(self.port_num)
        for name in sorted(os.listdir(base)):
            sdir = os.path.join(base, name)
            try:
                with open(os.path.join(sdir, "address"), "r") as f:
                    addr = f.read().strip()
                with open(os.path.join(sdir, "driver_name"), "r") as f:
                    drv = f.read().strip()
                if drv == "ms-nxtcam5" and (addr.startswith(target_prefix) or ("in{}".format(self.port_num) in addr)):
                    return sdir
            except Exception:
                continue
        return None

    def _connect_ms_driver(self):
        sdir = self._find_ms_sysfs_dir()
        port_addr = INPUT_PORT_MAP.get(self.port_num, self.port_name)
        if sdir is None:
            try:
                if LegoPort is not None:
                    lp = LegoPort(port_addr)
                    if getattr(lp, "mode", None) not in ("auto", "nxt-i2c"):
                        lp.mode = "auto"
                    for _ in range(10):
                        time.sleep(0.12)
                        sdir = self._find_ms_sysfs_dir()
                        if sdir is not None:
                            break
                    if sdir is None:
                        lp.mode = "nxt-i2c"
                        time.sleep(0.35)
                        try:
                            lp.set_device = "ms-nxtcam5 0x01"
                            time.sleep(0.25)
                        except Exception:
                            pass
                        sdir = self._find_ms_sysfs_dir()
            except Exception:
                pass
        if sdir is None and Sensor is None:
            return False

        self.sysfs_dir = sdir
        self.direct_path = os.path.join(sdir, "direct") if sdir else None
        if Sensor is not None:
            try:
                self.ev3_sensor = Sensor(port_addr, driver_name="ms-nxtcam5")
            except Exception:
                self.ev3_sensor = None

        if self.ev3_sensor is None and (not self.direct_path or not os.path.exists(self.direct_path)):
            return False

        # Probe firmware/vendor/device via direct file if available
        if self.direct_path and os.path.exists(self.direct_path):
            try:
                with open(self.direct_path, "rb", buffering=0) as f:
                    f.seek(0x00)
                    self.firmware = _clean_ascii(list(f.read(8)))
                    f.seek(0x08)
                    self.vendor = _clean_ascii(list(f.read(8)))
                    f.seek(0x10)
                    self.device_id = _clean_ascii(list(f.read(8)))
            except Exception:
                pass
        if not self.vendor:
            self.vendor = "mndsnsrs"
        if not self.device_id:
            self.device_id = "NXTcam5"

        if self.ev3_sensor is not None:
            try:
                self.ev3_sensor.command = "TRACK-OBJ"
            except Exception:
                pass
            try:
                self.ev3_sensor.mode = "TRACK"
            except Exception:
                pass

        self.backend = "ms-nxtcam5"
        self.connected = True
        self.tracking = True
        self.mode = "object"
        self.last_error = None
        print(
            "NXTCam-v5 ready via ms-nxtcam5 on {}: {} {} {}".format(
                self.port_name, self.vendor, self.device_id, self.firmware
            ),
            flush=True,
        )
        return True

    def connect(self):
        self.close()
        self.connected = False
        self.backend = None
        self.sysfs_dir = None
        self.direct_path = None
        self.last_error = None

        # Prefer native ev3dev ms-nxtcam5 kernel driver (reads all 8 blobs via sysfs/direct)
        if self._connect_ms_driver():
            return True

        try:
            if LegoPort is not None:
                port_addr = INPUT_PORT_MAP.get(self.port_num, self.port_name)
                lp = LegoPort(port_addr)
                if getattr(lp, "mode", None) != "other-i2c":
                    lp.mode = "other-i2c"
                    time.sleep(0.35)
            self.bus_num = self._resolve_bus_num()
            self.bus = self._open_bus(self.bus_num)

            # Probe standard Mindsensors I2C header (0x00 version, 0x08 vendor, 0x10 device)
            try:
                self.firmware = _clean_ascii(self.bus.read_i2c_block_data(self.addr, 0x00, 8))
                self.vendor = _clean_ascii(self.bus.read_i2c_block_data(self.addr, 0x08, 8))
                self.device_id = _clean_ascii(self.bus.read_i2c_block_data(self.addr, 0x10, 8))
            except Exception as probe_err:
                self.last_error = "I2C probe failed on bus {} addr 0x{:02x}: {}".format(
                    self.bus_num, self.addr, probe_err
                )
                self.close()
                return False

            # Configure Object Tracking + Sort by Size + Enable Tracking
            self.bus.write_byte_data(self.addr, NXTCAM_CMD_REG, NXTCAM_COMMANDS["object_mode"])
            time.sleep(0.05)
            self.bus.write_byte_data(self.addr, NXTCAM_CMD_REG, NXTCAM_COMMANDS["sort_size"])
            time.sleep(0.05)
            self.bus.write_byte_data(self.addr, NXTCAM_CMD_REG, NXTCAM_COMMANDS["enable"])
            time.sleep(0.05)

            self.connected = True
            self.backend = "other-i2c"
            self.tracking = True
            self.mode = "object"
            print(
                "NXTCam-v5 ready on {} (i2c-{} 0x{:02x}): {} {} {}".format(
                    self.port_name, self.bus_num, self.addr, self.vendor, self.device_id, self.firmware
                ),
                flush=True,
            )
            return True
        except Exception as err:
            self.last_error = str(err)
            self.close()
            print("NXTCam-v5 ({}) unavailable: {}".format(self.port_name, self.last_error), flush=True)
            return False

    def close(self):
        self.ev3_sensor = None
        self.sysfs_dir = None
        self.direct_path = None
        if self.bus is not None:
            try:
                self.bus.close()
            except Exception:
                pass
            self.bus = None

    def send_command(self, cmd_name):
        name = str(cmd_name).strip().lower()
        if name == "reconnect":
            ok = self.connect()
            if not ok:
                raise RuntimeError(self.last_error or "NXTCam-v5 reconnect failed")
            return {"command": name, "ok": True, "backend": self.backend}
        if name not in NXTCAM_COMMANDS:
            raise ValueError("Unknown NXTCam command: {}".format(cmd_name))
        if not self.connected:
            if not self.connect():
                raise RuntimeError(self.last_error or "NXTCam-v5 not connected")
        if self.backend == "ms-nxtcam5":
            ms_map = {"object_mode": "TRACK-OBJ", "line_mode": "TRACK-LINE"}
            if self.ev3_sensor is not None and name in ms_map:
                self.ev3_sensor.command = ms_map[name]
            elif self.direct_path and os.path.exists(self.direct_path):
                try:
                    with open(self.direct_path, "r+b", buffering=0) as f:
                        f.seek(NXTCAM_CMD_REG)
                        f.write(bytes([NXTCAM_COMMANDS[name]]))
                except Exception:
                    pass
            if name == "enable":
                self.tracking = True
            elif name == "disable":
                self.tracking = False
            elif name == "object_mode":
                self.mode = "object"
            elif name == "line_mode":
                self.mode = "line"
            return {"command": name, "ok": True, "backend": self.backend}
        code = NXTCAM_COMMANDS[name]
        self.bus.write_byte_data(self.addr, NXTCAM_CMD_REG, code)
        time.sleep(0.03)
        if name == "enable":
            self.tracking = True
        elif name == "disable":
            self.tracking = False
        elif name == "object_mode":
            self.mode = "object"
        elif name == "line_mode":
            self.mode = "line"
        return {"command": name, "code": code, "ok": True, "backend": self.backend}

    def _build_blob(self, color_id, x1, y1, x2, y2):
        if x2 < x1:
            x1, x2 = x2, x1
        if y2 < y1:
            y1, y2 = y2, y1
        w = x2 - x1
        h = y2 - y1
        return {
            "color": int(color_id),
            "x1": int(x1),
            "y1": int(y1),
            "x2": int(x2),
            "y2": int(y2),
            "cx": round((x1 + x2) / 2.0, 1),
            "cy": round((y1 + y2) / 2.0, 1),
            "w": int(w),
            "h": int(h),
            "area": int(w * h),
        }

    def snapshot(self):
        base = {
            "port": self.port_name,
            "connected": self.connected,
            "backend": self.backend,
            "i2c_bus": self.bus_num,
            "i2c_addr": "0x{:02x}".format(self.addr),
            "vendor": self.vendor,
            "device_id": self.device_id,
            "firmware": self.firmware,
            "tracking": self.tracking,
            "mode": self.mode,
            "count": 0,
            "blobs": [],
            "error": self.last_error,
        }
        if not self.connected:
            return base
        if self.backend == "ms-nxtcam5":
            if not self.tracking:
                return base
            if self.direct_path and os.path.exists(self.direct_path):
                try:
                    with open(self.direct_path, "rb", buffering=0) as f:
                        f.seek(NXTCAM_COUNT_REG)
                        cnt_b = f.read(1)
                        raw_count = int(cnt_b[0]) if cnt_b else 0
                        if 0 <= raw_count <= 8:
                            blobs = []
                            for idx in range(raw_count):
                                f.seek(NXTCAM_DATA_REG + (idx * 5))
                                row = list(f.read(5))
                                if len(row) == 5:
                                    blobs.append(self._build_blob(row[0], row[1], row[2], row[3], row[4]))
                            base["count"] = len(blobs)
                            base["blobs"] = blobs
                            base["error"] = None
                            self.last_error = None
                            return base
                except Exception as err:
                    self.last_error = str(err)
            if self.ev3_sensor is not None:
                try:
                    cnt = int(self.ev3_sensor.value(0))
                    blobs = []
                    if cnt > 0:
                        blobs.append(self._build_blob(
                            self.ev3_sensor.value(1),
                            self.ev3_sensor.value(2),
                            self.ev3_sensor.value(3),
                            self.ev3_sensor.value(4),
                            self.ev3_sensor.value(5),
                        ))
                    base["count"] = cnt
                    base["blobs"] = blobs
                    base["error"] = None
                    return base
                except Exception as err:
                    self.last_error = str(err)
                    base["error"] = self.last_error
                    return base
            base["error"] = self.last_error
            return base
        if self.bus is None:
            return base
        try:
            raw_count = int(self.bus.read_byte_data(self.addr, NXTCAM_COUNT_REG))
            if raw_count < 0 or raw_count > 8:
                base["error"] = "Invalid object count: {}".format(raw_count)
                return base
            blobs = []
            for idx in range(raw_count):
                reg = NXTCAM_DATA_REG + (idx * 5)
                row = self.bus.read_i2c_block_data(self.addr, reg, 5)
                if len(row) < 5:
                    continue
                blobs.append(self._build_blob(row[0], row[1], row[2], row[3], row[4]))
            base["count"] = len(blobs)
            base["blobs"] = blobs
            base["error"] = None
            self.last_error = None
            return base
        except Exception as err:
            self.last_error = str(err)
            base["error"] = self.last_error
            return base


def clamp_speed(value):
    num = float(value)
    if num > 100.0:
        return 100.0
    if num < -100.0:
        return -100.0
    return num


def send_json(sock, payload):
    data = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
    sock.sendall(data)


class ForkliftHardware(object):
    """Wraps all 4 G1 forklift motors (auto-detecting Large/Medium ports) + live sensors."""

    def __init__(self, gyro_port=DEFAULT_GYRO_PORT, cam_port=DEFAULT_CAM_PORT, color_port=DEFAULT_COLOR_PORT):
        self.motors = {}
        self.roles = {}
        self.default_stops = {}
        self.phys_motors = {}
        self.phys_types = {}
        self.role_to_phys = {}

        for key, out_port, _motor_cls, role, default_stop in PORT_SPECS:
            self.roles[key] = role
            self.default_stops[key] = default_stop

        # Scan physical EV3 output ports so swapped cables (e.g. A/D=Large, B/C=Medium) work seamlessly
        detected_drivers = self._scan_motor_drivers()
        for phys_name in ORDERED_PHYS_PORTS:
            out_port = PHYS_OUTPUT_MAP[phys_name]
            drv = detected_drivers.get(phys_name)
            m = None
            mtype = None
            candidates = []
            if drv == "lego-ev3-l-motor":
                candidates = [("large", LargeMotor)]
            elif drv == "lego-ev3-m-motor":
                candidates = [("medium", MediumMotor)]
            else:
                candidates = [("large", LargeMotor), ("medium", MediumMotor)]
            for tname, cls in candidates:
                try:
                    m = cls(out_port)
                    m.stop(stop_action="brake")
                    mtype = tname
                    break
                except Exception:
                    m = None
            self.phys_motors[phys_name] = m
            self.phys_types[phys_name] = mtype
            if m is not None:
                print("Detected {} motor on {}".format(mtype, phys_name), flush=True)

        # Auto-assign logical roles: B/C = Large drive wheels, A/D = Medium lift & gripper
        large_ports = [p for p in ORDERED_PHYS_PORTS if self.phys_types.get(p) == "large"]
        medium_ports = [p for p in ORDERED_PHYS_PORTS if self.phys_types.get(p) == "medium"]
        remaining = [p for p in ORDERED_PHYS_PORTS if p not in large_ports and p not in medium_ports]

        def pick(pool, fallback_pool, preferred):
            if preferred in pool:
                pool.remove(preferred)
                return preferred
            if pool:
                return pool.pop(0)
            if preferred in fallback_pool:
                fallback_pool.remove(preferred)
                return preferred
            if fallback_pool:
                return fallback_pool.pop(0)
            return preferred

        # Preserve standard CAD mapping (A=lift, B=left, C=right, D=gripper) when hardware matches it;
        # otherwise auto-map Large motors to drive (B/C) and Medium motors to lift/gripper (A/D).
        self.role_to_phys = {
            "A": pick(medium_ports, remaining, "outA"),
            "B": pick(large_ports, remaining, "outB"),
            "C": pick(large_ports, remaining, "outC"),
            "D": pick(medium_ports, remaining, "outD"),
        }
        self._apply_role_map()
        print("Motor role map: {}".format(self.role_to_phys), flush=True)

        # Auto-detect sensor ports across in1..in4 (Color=in1, Gyro=in2, NXTCam-v5=in3 by default)
        detected_sensors = self._scan_sensor_drivers()
        self.color_port = detected_sensors.get("lego-ev3-color", int(color_port))
        self.gyro_port = detected_sensors.get("lego-ev3-gyro", int(gyro_port))
        self.cam_port = detected_sensors.get("ms-nxtcam5", int(cam_port))
        self.color_sensor = None
        self.gyro = None
        self.gyro_offset = 0
        self.nxtcam = None

        if ColorSensor is not None:
            try:
                cs = ColorSensor(INPUT_PORT_MAP.get(self.color_port, "in{}".format(self.color_port)))
                try:
                    cs.mode = "COL-COLOR"
                except Exception:
                    pass
                self.color_sensor = cs
                print("Color sensor ready on in{}".format(self.color_port), flush=True)
            except Exception as err:
                print("Color sensor (in{}) unavailable: {}".format(self.color_port, err), flush=True)

        if GyroSensor is not None:
            try:
                g = GyroSensor(INPUT_PORT_MAP.get(self.gyro_port, "in{}".format(self.gyro_port)))
                try:
                    g.mode = "GYRO-G&A"
                except Exception:
                    pass
                self.gyro = g
                print("Gyro sensor ready on in{}".format(self.gyro_port), flush=True)
            except Exception as err:
                print("Gyro sensor (in{}) unavailable: {}".format(self.gyro_port, err), flush=True)

        if self.cam_port not in (self.gyro_port, self.color_port):
            self.nxtcam = NXTCamV5(port_num=self.cam_port)
        else:
            self.nxtcam = None
            print("NXTCam-v5 skipped (port in{} is in use by another sensor)".format(self.cam_port), flush=True)

        try:
            self.sound = Sound() if Sound is not None else None
        except Exception:
            self.sound = None

    def _scan_sensor_drivers(self):
        found = {}
        base = "/sys/class/lego-sensor"
        if not os.path.isdir(base):
            return found
        for name in sorted(os.listdir(base)):
            sdir = os.path.join(base, name)
            try:
                with open(os.path.join(sdir, "address"), "r") as f:
                    addr = f.read().strip()
                with open(os.path.join(sdir, "driver_name"), "r") as f:
                    drv = f.read().strip()
                for pnum in (1, 2, 3, 4):
                    if "in{}".format(pnum) in addr:
                        found[drv] = pnum
                        break
            except Exception:
                continue
        return found

    def _scan_motor_drivers(self):
        found = {}
        base = "/sys/class/tacho-motor"
        if not os.path.isdir(base):
            return found
        for name in os.listdir(base):
            mdir = os.path.join(base, name)
            try:
                with open(os.path.join(mdir, "address"), "r") as f:
                    addr = f.read().strip()
                with open(os.path.join(mdir, "driver_name"), "r") as f:
                    drv = f.read().strip()
                for phys in ORDERED_PHYS_PORTS:
                    if addr.endswith(phys):
                        found[phys] = drv
                        break
            except Exception:
                continue
        return found

    def _apply_role_map(self):
        for key in VALID_PORTS:
            phys = self.role_to_phys.get(key, "out" + key)
            m = self.phys_motors.get(phys)
            self.motors[key] = m
            if m is not None:
                try:
                    m.stop_action = self.default_stops[key]
                except Exception:
                    pass

    def motor_map_snapshot(self):
        return dict(self.role_to_phys)

    def set_motor_map(self, swap_drive=False, swap_mech=False, explicit_map=None):
        self.stop_all(stop_action="brake")
        new_map = dict(self.role_to_phys)
        if isinstance(explicit_map, dict):
            for k, v in explicit_map.items():
                lk = str(k).strip().upper()
                pv = str(v).strip()
                if not pv.startswith("out") and pv.upper() in VALID_PORTS:
                    pv = "out" + pv.upper()
                if lk in VALID_PORTS and pv in PHYS_OUTPUT_MAP:
                    new_map[lk] = pv
        if swap_drive:
            new_map["B"], new_map["C"] = new_map["C"], new_map["B"]
        if swap_mech:
            new_map["A"], new_map["D"] = new_map["D"], new_map["A"]
        self.role_to_phys = new_map
        self._apply_role_map()
        print("Updated motor role map: {}".format(self.role_to_phys), flush=True)
        return self.motor_map_snapshot()

    def get_motor(self, port):
        key = str(port).strip().upper()
        if key not in VALID_PORTS:
            raise ValueError("Invalid motor port: {}".format(port))
        m = self.motors.get(key)
        if m is None:
            raise RuntimeError("Motor {} is not connected".format(key))
        return key, m

    def stop_motor(self, port, stop_action=None):
        key, m = self.get_motor(port)
        action = stop_action if stop_action in VALID_STOP_ACTIONS else self.default_stops[key]
        m.stop(stop_action=action)

    def stop_all(self, stop_action="brake"):
        action = stop_action if stop_action in VALID_STOP_ACTIONS else "brake"
        for key in VALID_PORTS:
            m = self.motors.get(key)
            if m is not None:
                try:
                    m.stop(stop_action=action)
                except Exception:
                    pass

    def release_motor(self, port):
        if str(port).strip().lower() == "all":
            self.stop_all(stop_action="coast")
            return
        _, m = self.get_motor(port)
        m.stop(stop_action="coast")

    def reset_encoder(self, port):
        if str(port).strip().lower() == "all":
            for key in VALID_PORTS:
                m = self.motors.get(key)
                if m is not None:
                    m.position = 0
            return
        _, m = self.get_motor(port)
        m.position = 0

    def start_continuous(self, port, speed):
        _, m = self.get_motor(port)
        m.on(clamp_speed(speed))

    def is_stalled(self, port):
        _, m = self.get_motor(port)
        try:
            return bool(getattr(m, "is_stalled", False))
        except Exception:
            return False

    def motor_snapshot(self, port):
        m = self.motors.get(port)
        phys = self.role_to_phys.get(port, "out" + port)
        mtype = self.phys_types.get(phys)
        if m is None:
            return {
                "port": phys,
                "role": self.roles[port],
                "motor_type": mtype,
                "connected": False,
                "pos": 0,
                "speed": 0,
                "stalled": False,
            }
        try:
            stalled = bool(getattr(m, "is_stalled", False))
        except Exception:
            stalled = False
        return {
            "port": phys,
            "role": self.roles[port],
            "motor_type": mtype,
            "connected": True,
            "pos": int(m.position),
            "speed": int(m.speed),
            "stalled": stalled,
            "count_per_rot": int(getattr(m, "count_per_rot", 360)),
        }

    def all_snapshots(self):
        return {key: self.motor_snapshot(key) for key in VALID_PORTS}

    def gyro_snapshot(self):
        port_lbl = "in{}".format(self.gyro_port)
        if self.gyro is None:
            return {"port": port_lbl, "connected": False, "angle": 0, "raw_angle": 0, "rate": 0}
        try:
            angle, rate = self.gyro.angle_and_rate
            raw_a = int(angle)
            return {
                "port": port_lbl,
                "connected": True,
                "angle": raw_a - self.gyro_offset,
                "raw_angle": raw_a,
                "rate": int(rate),
            }
        except Exception as err:
            return {
                "port": port_lbl,
                "connected": False,
                "angle": 0,
                "raw_angle": 0,
                "rate": 0,
                "error": str(err),
            }

    def reset_gyro(self, hard=False):
        if self.gyro is None:
            raise RuntimeError("Gyro sensor on in{} is not connected".format(self.gyro_port))
        if hard:
            try:
                self.gyro.reset()
            except Exception:
                try:
                    self.gyro.mode = "GYRO-CAL"
                    time.sleep(0.1)
                except Exception:
                    pass
            try:
                self.gyro.mode = "GYRO-G&A"
            except Exception:
                pass
            self.gyro_offset = 0
        else:
            angle, _ = self.gyro.angle_and_rate
            self.gyro_offset = int(angle)
        return self.gyro_snapshot()

    def nxtcam_snapshot(self):
        if self.nxtcam is None:
            return {
                "port": "in{}".format(self.cam_port),
                "connected": False,
                "count": 0,
                "blobs": [],
                "error": "Not initialized",
            }
        return self.nxtcam.snapshot()

    def nxtcam_command(self, command):
        if self.nxtcam is None:
            raise RuntimeError("NXTCam-v5 not initialized")
        return self.nxtcam.send_command(command)

    def color_snapshot(self):
        port_lbl = "in{}".format(self.color_port)
        if self.color_sensor is None:
            return {"port": port_lbl, "connected": False, "color_id": 0, "color_name": "Offline"}
        try:
            cid = int(self.color_sensor.color)
            return {
                "port": port_lbl,
                "connected": True,
                "color_id": cid,
                "color_name": COLOR_NAMES.get(cid, "Unknown ({})".format(cid)),
            }
        except Exception as err:
            return {
                "port": port_lbl,
                "connected": False,
                "color_id": 0,
                "color_name": "Error",
                "error": str(err),
            }

    def all_sensor_snapshots(self):
        return {
            "color": self.color_snapshot(),
            "gyro": self.gyro_snapshot(),
            "nxtcam": self.nxtcam_snapshot(),
        }

    def close(self):
        if self.nxtcam is not None:
            self.nxtcam.close()

    def beep(self, freq=650, duration_ms=110):
        if self.sound is not None:
            try:
                self.sound.play_tone(int(freq), float(duration_ms) / 1000.0)
            except Exception:
                pass


class ForkliftAgent(object):
    """Non-blocking JSON-lines session handler for 4-motor forklift inspection."""

    def __init__(self, sock, hw):
        self.sock = sock
        self.hw = hw
        # Active per-motor tasks keyed by port ("A"|"B"|"C"|"D")
        self.active_runs = {}
        self.active_jogs = {}
        self.active_drive = None
        self.ticks_per_turn_degree = TICKS_PER_TURN_DEGREE
        self.left_ratio = 1.0
        self.right_ratio = 1.0
        self.encoder_sync = True
        self.soft_start = True
        self.sync_kp = DEFAULT_SYNC_KP
        self.telemetry_enabled = True
        self.telemetry_interval = DEFAULT_TELEMETRY_INTERVAL
        self.next_telemetry = time.monotonic() + self.telemetry_interval
        self.running = True
        self._recv_buf = b""

    def send(self, payload):
        payload["ts"] = round(time.monotonic(), 3)
        send_json(self.sock, payload)

    def _drive_config_dict(self):
        return {
            "left_ratio": round(self.left_ratio, 3),
            "right_ratio": round(self.right_ratio, 3),
            "encoder_sync": self.encoder_sync,
            "soft_start": self.soft_start,
            "sync_kp": round(self.sync_kp, 3),
        }

    def _sensor_snapshots(self):
        fn = getattr(self.hw, "all_sensor_snapshots", None)
        if fn is None:
            return {}
        try:
            return fn()
        except Exception as err:
            return {"error": str(err)}

    def _motor_map(self):
        fn = getattr(self.hw, "motor_map_snapshot", None)
        if fn is None:
            return {"A": "outA", "B": "outB", "C": "outC", "D": "outD"}
        return fn()

    def send_hello(self):
        self.send({
            "type": "hello",
            "protocol": PROTOCOL_VERSION,
            "device": "ev3_forklift_lab",
            "motors": self.hw.all_snapshots(),
            "motor_map": self._motor_map(),
            "sensors": self._sensor_snapshots(),
            "drive_config": self._drive_config_dict(),
        })

    def _finish_jog(self, port, reason):
        job = self.active_jogs.pop(port, None)
        if job is None:
            return
        self.hw.stop_motor(port, stop_action=job["stop_action"])
        snap = self.hw.motor_snapshot(port)
        self.send({
            "type": "jog_done",
            "id": job["id"],
            "port": port,
            "reason": reason,
            "start_pos": job["start_pos"],
            "end_pos": snap["pos"],
            "moved_deg": snap["pos"] - job["start_pos"],
            "stop_action": job["stop_action"],
        })

    def _cancel_port(self, port, stop_action=None, reason="stopped"):
        if port in self.active_jogs:
            self._finish_jog(port, reason)
            return
        run_job = self.active_runs.pop(port, None)
        if run_job is not None:
            self.hw.stop_motor(port, stop_action=stop_action or run_job["stop_action"])
        else:
            if self.hw.motors.get(port) is not None:
                self.hw.stop_motor(port, stop_action=stop_action)

    def _finish_drive(self, reason):
        job = self.active_drive
        if job is None:
            return
        self.active_drive = None
        for p in ("B", "C"):
            if self.hw.motors.get(p) is not None:
                self.hw.stop_motor(p, stop_action="brake")
        self.send({
            "type": "done",
            "id": job["id"],
            "action": job["action"],
            "reason": reason,
            "motors": self.hw.all_snapshots(),
        })

    def _stop_all(self, stop_action="brake"):
        if self.active_drive is not None:
            self._finish_drive("stopped")
        for port in list(self.active_jogs.keys()):
            self._finish_jog(port, "stopped")
        self.active_runs.clear()
        self.hw.stop_all(stop_action=stop_action)

    def _state_label(self):
        if self.active_drive is not None or self.active_jogs or self.active_runs:
            return "running"
        return "idle"

    def handle_message(self, msg):
        msg_type = msg.get("type")
        msg_id = msg.get("id")

        if msg_type == "ping":
            self.send({"type": "pong", "id": msg_id})
            return

        if msg_type == "get_info":
            self.send({
                "type": "info",
                "id": msg_id,
                "ok": True,
                "state": self._state_label(),
                "motors": self.hw.all_snapshots(),
                "motor_map": self._motor_map(),
                "sensors": self._sensor_snapshots(),
                "drive_config": self._drive_config_dict(),
            })
            return

        if msg_type == "set_motor_map":
            fn = getattr(self.hw, "set_motor_map", None)
            if fn is None:
                self.send({"type": "error", "id": msg_id, "error": "Motor remapping not supported"})
                return
            try:
                self._stop_all(stop_action="brake")
                new_map = fn(
                    swap_drive=bool(msg.get("swap_drive", False)),
                    swap_mech=bool(msg.get("swap_mech", False)),
                    explicit_map=msg.get("map"),
                )
                self.send({
                    "type": "ack",
                    "id": msg_id,
                    "ok": True,
                    "motor_map": new_map,
                    "motors": self.hw.all_snapshots(),
                })
            except Exception as err:
                self.send({"type": "error", "id": msg_id, "error": str(err)})
            return

        if msg_type == "reset_gyro":
            try:
                hard = bool(msg.get("hard", False))
                gyro_snap = self.hw.reset_gyro(hard=hard)
                self.send({
                    "type": "ack",
                    "id": msg_id,
                    "ok": True,
                    "gyro": gyro_snap,
                    "sensors": self._sensor_snapshots(),
                })
            except Exception as err:
                self.send({"type": "error", "id": msg_id, "error": str(err)})
            return

        if msg_type == "nxtcam_cmd":
            try:
                cmd = msg.get("command", "")
                res = self.hw.nxtcam_command(cmd)
                self.send({
                    "type": "ack",
                    "id": msg_id,
                    "ok": True,
                    "result": res,
                    "sensors": self._sensor_snapshots(),
                })
            except Exception as err:
                self.send({"type": "error", "id": msg_id, "error": str(err)})
            return

        if msg_type == "set_drive_config":
            if "left_ratio" in msg:
                self.left_ratio = max(0.5, min(1.5, float(msg["left_ratio"])))
            if "right_ratio" in msg:
                self.right_ratio = max(0.5, min(1.5, float(msg["right_ratio"])))
            if "encoder_sync" in msg:
                self.encoder_sync = bool(msg["encoder_sync"])
            if "soft_start" in msg:
                self.soft_start = bool(msg["soft_start"])
            if "sync_kp" in msg:
                self.sync_kp = max(0.0, min(1.5, float(msg["sync_kp"])))
            self.send({
                "type": "ack",
                "id": msg_id,
                "ok": True,
                "drive_config": self._drive_config_dict(),
            })
            return

        if msg_type == "stop":
            port = msg.get("port")
            stop_action = msg.get("stop_action")
            if port and str(port).strip().lower() == "drive":
                if self.active_drive is not None:
                    self._finish_drive("stopped")
                for p in ("B", "C"):
                    self.active_runs.pop(p, None)
                    if self.hw.motors.get(p) is not None:
                        self.hw.stop_motor(p, stop_action=stop_action or "brake")
            elif port and str(port).strip().lower() != "all":
                key = str(port).strip().upper()
                if key not in VALID_PORTS:
                    self.send({"type": "error", "id": msg_id, "error": "Invalid port: {}".format(port)})
                    return
                if key in ("B", "C") and self.active_drive is not None:
                    self._finish_drive("stopped")
                self._cancel_port(key, stop_action=stop_action, reason="stopped")
            else:
                self._stop_all(stop_action=stop_action or "brake")
            self.send({
                "type": "ack",
                "id": msg_id,
                "ok": True,
                "state": self._state_label(),
                "motors": self.hw.all_snapshots(),
            })
            return

        if msg_type == "motor_release":
            port = msg.get("port", "all")
            try:
                if str(port).strip().lower() == "all":
                    for p in list(self.active_jogs.keys()):
                        self._finish_jog(p, "released")
                    self.active_runs.clear()
                    self.hw.release_motor("all")
                else:
                    key, _ = self.hw.get_motor(port)
                    self.active_jogs.pop(key, None)
                    self.active_runs.pop(key, None)
                    self.hw.release_motor(key)
                self.send({
                    "type": "ack",
                    "id": msg_id,
                    "ok": True,
                    "motors": self.hw.all_snapshots(),
                })
            except Exception as err:
                self.send({"type": "error", "id": msg_id, "error": str(err)})
            return

        if msg_type == "reset_encoders":
            port = msg.get("port", "all")
            try:
                self.hw.reset_encoder(port)
                for key in ("B", "C"):
                    if str(port).upper() in (key, "ALL") and key in self.active_runs:
                        self.active_runs[key].pop("forward_origin", None)
                self.send({
                    "type": "ack",
                    "id": msg_id,
                    "ok": True,
                    "motors": self.hw.all_snapshots(),
                })
            except Exception as err:
                self.send({"type": "error", "id": msg_id, "error": str(err)})
            return

        if msg_type == "motor_jog":
            self._start_jog(msg)
            return

        if msg_type == "motor_run":
            self._start_run(msg)
            return

        if msg_type == "drive":
            if self.active_drive is not None:
                self._finish_drive("preempted")
            left = clamp_speed(msg.get("left", 0))
            right = clamp_speed(msg.get("right", 0))
            timeout = max(0.1, min(3.0, float(msg.get("timeout", 0.35))))
            now = time.monotonic()
            sync_forward = left > 0.0 and left == right and self.encoder_sync and self.sync_kp > 0.0
            if left != 0.0 and left == right:
                left = clamp_speed(left * self.left_ratio)
                right = clamp_speed(right * self.right_ratio)
            forward_origin = None
            if sync_forward and all(self.hw.motors.get(port) is not None for port in ("B", "C")):
                pos_b = int(self.hw.motors["B"].position)
                pos_c = int(self.hw.motors["C"].position)
                run_b = self.active_runs.get("B", {})
                run_c = self.active_runs.get("C", {})
                ratios = (self.left_ratio, self.right_ratio)
                origin = run_b.get("forward_origin")
                if (origin is not None and origin is run_c.get("forward_origin")
                        and origin[2] == ratios and now < min(run_b["deadline"], run_c["deadline"])):
                    forward_origin = origin
                    correction = self._encoder_correction(pos_b - origin[0], pos_c - origin[1], 1.0)
                    # A correction must not stop or reverse either wheel on a forward hold.
                    limit = min(left, right) / 2.0
                    correction = max(-limit, min(limit, correction))
                    left = clamp_speed(left - correction)
                    right = clamp_speed(right + correction)
                else:
                    forward_origin = (pos_b, pos_c, ratios)
            for p, spd in (("B", left), ("C", right)):
                if self.hw.motors.get(p) is None:
                    continue
                if p in self.active_jogs:
                    self._finish_jog(p, "preempted")
                if spd == 0.0:
                    self.active_runs.pop(p, None)
                    self.hw.stop_motor(p, stop_action="brake")
                else:
                    self.hw.start_continuous(p, spd)
                    self.active_runs[p] = {
                        "started_at": now,
                        "deadline": now + timeout,
                        "stop_action": "brake",
                        "stall_protect": False,
                        "forward_origin": forward_origin,
                    }
            self.send({"type": "ack", "id": msg_id, "ok": True, "state": self._state_label()})
            return

        if msg_type == "drive_action":
            self._start_drive_action(msg)
            return

        if msg_type == "beep":
            self.hw.beep(msg.get("freq", 650), msg.get("duration_ms", 110))
            self.send({"type": "ack", "id": msg_id, "ok": True})
            return

        if msg_type == "quit":
            self._stop_all(stop_action="coast")
            self.send({"type": "ack", "id": msg_id, "ok": True, "state": "quitting"})
            self.running = False
            return

        self.send({"type": "error", "id": msg_id, "error": "Unknown message type: {}".format(msg_type)})

    def _start_drive_action(self, msg):
        msg_id = msg.get("id")
        action = str(msg.get("action", "")).strip().lower()
        if action not in VALID_DRIVE_ACTIONS:
            self.send({"type": "error", "id": msg_id, "error": "Invalid drive action: {}".format(action)})
            return
        if self.hw.motors.get("B") is None or self.hw.motors.get("C") is None:
            self.send({"type": "error", "id": msg_id, "error": "Drive motors B and C must both be connected"})
            return

        speed = max(5.0, min(65.0, abs(float(msg.get("speed", 25.0)))))
        if action == "forward":
            left_s, right_s = speed, speed
        elif action == "backward":
            left_s, right_s = -speed, -speed
        elif action == "turn_right":
            left_s, right_s = speed, -speed
        else:
            left_s, right_s = -speed, speed

        if self.active_drive is not None:
            self._finish_drive("preempted")
        for p in ("B", "C"):
            if p in self.active_jogs:
                self._finish_jog(p, "preempted")
            self.active_runs.pop(p, None)

        duration = msg.get("duration")
        rotations = msg.get("rotations")
        turn_degrees = msg.get("turn_degrees")

        target_ticks = None
        if rotations is not None:
            cpr = float(getattr(self.hw.motors["B"], "count_per_rot", 360))
            target_ticks = abs(float(rotations)) * cpr
        elif turn_degrees is not None:
            target_ticks = abs(float(turn_degrees)) * self.ticks_per_turn_degree

        now = time.monotonic()
        if duration is not None:
            end_time = now + max(0.05, min(20.0, float(duration)))
        elif target_ticks is not None:
            end_time = now + 15.0
        else:
            end_time = now + 1.0

        start_b = int(self.hw.motors["B"].position)
        start_c = int(self.hw.motors["C"].position)
        is_straight = action in ("forward", "backward")
        base_left = clamp_speed(left_s * self.left_ratio) if is_straight else left_s
        base_right = clamp_speed(right_s * self.right_ratio) if is_straight else right_s
        self.active_drive = {
            "id": msg_id,
            "action": action,
            "is_straight": is_straight,
            "direction": 1.0 if action == "forward" else (-1.0 if action == "backward" else 0.0),
            "base_left": base_left,
            "base_right": base_right,
            "start_b": start_b,
            "start_c": start_c,
            "started_at": now,
            "target_ticks": target_ticks,
            "end_time": end_time,
            "has_explicit_duration": duration is not None,
        }
        init_scale = 0.45 if self.soft_start else 1.0
        self.hw.start_continuous("B", base_left * init_scale)
        self.hw.start_continuous("C", base_right * init_scale)
        self.send({"type": "ack", "id": msg_id, "ok": True, "action": action, "state": self._state_label()})

    def _start_jog(self, msg):
        msg_id = msg.get("id")
        try:
            port, m = self.hw.get_motor(msg.get("port"))
        except Exception as err:
            self.send({"type": "error", "id": msg_id, "error": str(err)})
            return

        degrees = float(msg.get("degrees", 15.0))
        if abs(degrees) < 1.0:
            self.send({"type": "error", "id": msg_id, "error": "degrees must be non-zero"})
            return
        degrees = max(-720.0, min(720.0, degrees))
        speed_mag = max(5.0, min(60.0, abs(float(msg.get("speed", 15.0)))))
        signed_speed = speed_mag if degrees > 0 else -speed_mag
        stop_action = msg.get("stop_action")
        if stop_action not in VALID_STOP_ACTIONS:
            stop_action = self.hw.default_stops[port]
        stall_protect = bool(msg.get("stall_protect", True))

        if port in self.active_jogs:
            self._finish_jog(port, "preempted")
        self.active_runs.pop(port, None)

        now = time.monotonic()
        start_pos = int(m.position)
        self.active_jogs[port] = {
            "id": msg_id,
            "start_pos": start_pos,
            "target_delta": abs(degrees),
            "stop_action": stop_action,
            "stall_protect": stall_protect,
            "started_at": now,
            "deadline": now + 8.0,  # Hard safety cap
        }
        self.hw.start_continuous(port, signed_speed)
        self.send({
            "type": "ack",
            "id": msg_id,
            "ok": True,
            "port": port,
            "start_pos": start_pos,
            "state": self._state_label(),
        })

    def _start_run(self, msg):
        msg_id = msg.get("id")
        try:
            port, _ = self.hw.get_motor(msg.get("port"))
        except Exception as err:
            self.send({"type": "error", "id": msg_id, "error": str(err)})
            return

        speed = max(-60.0, min(60.0, float(msg.get("speed", 0.0))))
        timeout = max(0.1, min(2.0, float(msg.get("timeout", 0.35))))
        stop_action = msg.get("stop_action")
        if stop_action not in VALID_STOP_ACTIONS:
            stop_action = self.hw.default_stops[port]
        stall_protect = bool(msg.get("stall_protect", True))

        if port in self.active_jogs:
            self._finish_jog(port, "preempted")

        now = time.monotonic()
        if speed == 0.0:
            self.active_runs.pop(port, None)
            self.hw.stop_motor(port, stop_action=stop_action)
        else:
            existing = self.active_runs.get(port)
            started_at = existing["started_at"] if existing is not None else now
            self.hw.start_continuous(port, speed)
            self.active_runs[port] = {
                "started_at": started_at,
                "deadline": now + timeout,
                "stop_action": stop_action,
                "stall_protect": stall_protect,
            }
        self.send({"type": "ack", "id": msg_id, "ok": True, "port": port, "state": self._state_label()})

    def _encoder_correction(self, delta_b, delta_c, direction):
        ratio = self.left_ratio / max(self.right_ratio, 0.1)
        error = (delta_b - delta_c * ratio) * direction
        return max(-10.0, min(10.0, self.sync_kp * error))

    def tick(self):
        now = time.monotonic()

        # Monitor active hold-to-run motors
        for port in list(self.active_runs.keys()):
            job = self.active_runs[port]
            if job["stall_protect"] and (now - job["started_at"] >= STALL_GRACE_SEC):
                if self.hw.is_stalled(port):
                    self.active_runs.pop(port, None)
                    self.hw.stop_motor(port, stop_action=job["stop_action"])
                    self.send({
                        "type": "event",
                        "event": "stall_stop",
                        "port": port,
                        "pos": self.hw.motor_snapshot(port)["pos"],
                    })
                    continue
            if now >= job["deadline"]:
                self.active_runs.pop(port, None)
                self.hw.stop_motor(port, stop_action=job["stop_action"])

        # Monitor active discrete drive action (B+C) with soft-start & closed-loop encoder sync
        if self.active_drive is not None:
            drv = self.active_drive
            pos_b = int(self.hw.motors["B"].position)
            pos_c = int(self.hw.motors["C"].position)
            delta_b = pos_b - drv["start_b"]
            delta_c = pos_c - drv["start_c"]

            if drv["target_ticks"] is not None:
                moved = (abs(delta_b) + abs(delta_c)) / 2.0
                if moved >= drv["target_ticks"]:
                    self._finish_drive("completed")
            if self.active_drive is not None and now >= drv["end_time"]:
                reason = "completed" if (drv["has_explicit_duration"] or drv["target_ticks"] is None) else "timeout"
                self._finish_drive(reason)
            if self.active_drive is not None:
                elapsed = now - drv["started_at"]
                ramp = 1.0
                if self.soft_start and elapsed < SOFT_START_SEC:
                    ramp = 0.45 + 0.55 * (elapsed / SOFT_START_SEC)
                cmd_l = drv["base_left"] * ramp
                cmd_r = drv["base_right"] * ramp
                if drv["is_straight"] and self.encoder_sync and self.sync_kp > 0.0:
                    # Target: delta_b / left_ratio == delta_c / right_ratio
                    corr = self._encoder_correction(delta_b, delta_c, drv["direction"])
                    cmd_l = clamp_speed(cmd_l - corr * drv["direction"])
                    cmd_r = clamp_speed(cmd_r + corr * drv["direction"])
                self.hw.start_continuous("B", cmd_l)
                self.hw.start_continuous("C", cmd_r)

        # Monitor active relative angle jogs
        for port in list(self.active_jogs.keys()):
            job = self.active_jogs[port]
            snap = self.hw.motor_snapshot(port)
            moved = abs(snap["pos"] - job["start_pos"])
            if moved >= job["target_delta"]:
                self._finish_jog(port, "completed")
                continue
            if job["stall_protect"] and (now - job["started_at"] >= STALL_GRACE_SEC):
                if snap["stalled"]:
                    self._finish_jog(port, "stalled")
                    continue
            if now >= job["deadline"]:
                self._finish_jog(port, "timeout")
                continue

        # Periodic 4-motor + sensor telemetry
        if self.telemetry_enabled and now >= self.next_telemetry:
            self.next_telemetry = now + self.telemetry_interval
            self.send({
                "type": "telemetry",
                "state": self._state_label(),
                "motors": self.hw.all_snapshots(),
                "sensors": self._sensor_snapshots(),
            })

    def run(self):
        self.sock.setblocking(False)
        self.send_hello()
        while self.running:
            readable, _, _ = select.select([self.sock], [], [], LOOP_TICK)
            if readable:
                try:
                    chunk = self.sock.recv(4096)
                except BlockingIOError:
                    chunk = b""
                if not chunk:
                    break
                self._recv_buf += chunk
                while b"\n" in self._recv_buf:
                    raw_line, self._recv_buf = self._recv_buf.split(b"\n", 1)
                    raw_line = raw_line.strip()
                    if not raw_line:
                        continue
                    try:
                        msg = json.loads(raw_line.decode("utf-8"))
                        if not isinstance(msg, dict):
                            raise ValueError("Expected JSON object")
                    except ValueError as err:
                        self.send({"type": "error", "id": None, "error": "Bad JSON: {}".format(err)})
                        continue
                    self.handle_message(msg)
            self.tick()


def parse_args():
    parser = argparse.ArgumentParser(description="Standalone G1 EV3 Forklift Motor Lab Agent")
    parser.add_argument("--host", default=DEFAULT_PC_HOST, help="PC server IP")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="PC server TCP port")
    parser.add_argument("--color-port", type=int, default=DEFAULT_COLOR_PORT, help="EV3 input port for Color (default 1)")
    parser.add_argument("--gyro-port", type=int, default=DEFAULT_GYRO_PORT, help="EV3 input port for Gyro (default 2)")
    parser.add_argument("--cam-port", type=int, default=DEFAULT_CAM_PORT, help="EV3 input port for NXTCam-v5 (default 3)")
    return parser.parse_args()


def main():
    args = parse_args()
    print(
        "Initializing G1 Forklift motors (A-D) & sensors (Color=in{}, Gyro=in{}, Cam=in{})...".format(
            args.color_port, args.gyro_port, args.cam_port
        ),
        flush=True,
    )
    hw = ForkliftHardware(gyro_port=args.gyro_port, cam_port=args.cam_port, color_port=args.color_port)
    print("Connecting to {}:{}...".format(args.host, args.port), flush=True)
    try:
        sock = socket.create_connection((args.host, args.port), timeout=10)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            agent = ForkliftAgent(sock, hw)
            print("Connected! Waiting for JSON motor & sensor lab commands.", flush=True)
            agent.run()
        finally:
            sock.close()
    finally:
        hw.stop_all(stop_action="coast")
        hw.close()
        print("Forklift agent stopped cleanly.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyboardInterrupt) as error:
        print("Forklift agent exited: {}".format(error), flush=True)
        sys.exit(1)
