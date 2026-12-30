"""Pickup controller for the sensor-enabled Forklift Lab agent (EV3 Python 3.5)."""
import time
import uuid
import json
import queue
import select
import socket
import threading
from collections import deque
from concurrent.futures import ThreadPoolExecutor


# Calibration for this build. Distances are wheel encoder degrees, not cm.
# Recheck X and the two image thresholds if the camera or jaws move.
GRIPPER_X = 119.5  # IN3 pickup line projected into IN2: X 118.5 to 120.5
MOUNT_GYRO_SIGN = 1  # right pivot B+10 C-10 measured +4 deg; recheck if IN4 moves
NEAR_PIVOT_SPEED = 48  # deg/s, same as the proven coarse pivot
NEAR_PIVOT_MS = 230
MIN_CENTER_FRAMES = 2
MIN_NEAR_Y = 120
MIN_NEAR_AREA = 900
MIN_BOTTOM_Y = 155  # near the lower edge of the 160-row NXTCam frame
MIN_STRIP_PREV_Y = 110  # reject an unrelated strip after a distant target
FINAL_SPEED = 52  # deg/s, below centered tracking speed (60)
CAMERA_COLOR = 32
TARGET_NAME = "Orange"
COLOR_PORT = "in3"  # checked against the detected sensor on every sample
EXPECTED_COLOR = 5   # this orange cube reads Red on the EV3 color sensor
BACKGROUND_IDS = (1,)  # Black, including tape
CONFIRM_SAMPLES = 3  # consecutive target samples including the braking sample
WRONG_SAMPLES = 2
CONFIRM_SECONDS = 0.65
# Compatibility budgets for old clients without the sensor-stop flag.
APPROACH_TICKS = 270
APPROACH_SECONDS = 10.0
FINAL_TICKS = 350  # supervised floor run, about 171 mm with 56 mm wheels
FINAL_SECONDS = None  # supervised floor run: no elapsed-time cutoff
PICK_CENTER = 6
PICK_RELEASE = 8
CENTER_TOLERANCE = 15
RELEASE_TOLERANCE = 20  # only after verified centering and a forward command
LOCK_GAP = 0.4


PHASES = {
    "armed": "TRACK_AND_ALIGN", "seek": "TRACK_AND_ALIGN", "align": "TRACK_AND_ALIGN",
    "final": "FINAL_STRAIGHT_APPROACH", "confirm": "COLOR_DETECTED",
    "stationary": "FULL_STOP", "closing": "CLOSE_GRIPPER"
}


def validate_calibration():
    if not (0 < CENTER_TOLERANCE <= RELEASE_TOLERANCE <= 28 and 25 <= GRIPPER_X <= 215
            and MIN_CENTER_FRAMES >= 2 and 80 <= MIN_NEAR_Y <= 159 and MIN_NEAR_AREA >= 400
            and MIN_NEAR_Y <= MIN_BOTTOM_Y <= 159 and 80 <= MIN_STRIP_PREV_Y <= MIN_NEAR_Y
            and 8 < FINAL_SPEED < 60 and FINAL_SECONDS is None and 0 < FINAL_TICKS <= 350
            and 2 <= CONFIRM_SAMPLES <= 8 and 2 <= WRONG_SAMPLES <= 4
            and 0 < CONFIRM_SECONDS <= 0.65 and COLOR_PORT in ("in1", "in2", "in3", "in4")
            and EXPECTED_COLOR in range(2, 8) and EXPECTED_COLOR not in BACKGROUND_IDS
            and 1 in BACKGROUND_IDS and all(v in range(1, 8) for v in BACKGROUND_IDS)):
        raise ValueError("Check pickup calibration")


def check_camera(cam):
    if (not cam.get("connected") or cam.get("error") or not cam.get("tracking")
            or cam.get("port") != "in2" or cam.get("mode") != "object"):
        raise ValueError("IN2 unavailable")
    if not isinstance(cam.get("count"), int) or not 0 <= cam["count"] <= 8 or not isinstance(cam.get("blobs"), list) or len(cam["blobs"]) < cam["count"]:
        raise ValueError("Incomplete camera data")


def horizon_patch(b):
    # Wide reflection seen along the tabletop boundary even without a cube.
    return b["cy"] <= 87 and b["w"] >= 65 and b["w"] >= 1.5*b["h"]


class AmbiguousTarget(ValueError):
    pass


def orange(cam, track=None):
    check_camera(cam)
    candidates = []
    for b in cam.get("blobs", [])[:cam["count"]]:
        if b["color"] != CAMERA_COLOR or horizon_patch(b):
            continue
        x, y = b["cx"], b["cy"]
        w, h = b["w"], b["h"]
        # Keep a previously confirmed cube across small horizon jitter.
        follow = (track and track.get("continuous") and track.get("hits", 0) >= 2
                  and track.get("last_x") is not None and abs(x-track["last_x"]) <= 12
                  and abs(y-track["last_y"]) <= 8 and track["last_y"] <= 88)
        if ((76 if follow else 80) <= y <= 159 and 0 < b["x1"] < b["x2"] < 239 and
                400 <= w*h <= 11520 and 0.45*h <= w <= 2.2*h):
            candidates.append((x, y, w*h, y+h/2.0))
    if not candidates:
        return None
    x, y, area, bottom = candidates[0]
    if any(abs(a-x) > 12 or abs(b-y) > 12 for a, b, size, edge in candidates):
        # Follow only a unique match to the confirmed cube, never the largest patch.
        near = [(a, b, size, edge) for a, b, size, edge in candidates if track and track["hits"] >= 2
                and abs(a-track["last_x"]) <= 18 and abs(b-track["last_y"]) <= 18]
        if len(near) != 1:
            raise AmbiguousTarget("Multiple orange targets")
        x, y, area, bottom = near[0]
    if track and track["last_x"] is not None and abs(x-track["last_x"]) > 24:
        # Permit an overshoot candidate only during a measured pivot. The
        # controller must stop and confirm it again before reversing.
        side = track.get("pivot_side", 0)
        crossing = (track.get("continuous") and track.get("phase") == "align"
                    and "pivot_pos" in track and len(candidates) == 1
                    and side*(track["last_x"]-GRIPPER_X) > 0
                    and side*(x-GRIPPER_X) < -PICK_CENTER
                    and abs(x-GRIPPER_X) <= 24 and abs(x-track["last_x"]) <= 38
                    and abs(y-track["last_y"]) <= 10
                    and 0.6*track["last_area"] <= area <= 1.6*track["last_area"]
                    and side*(track["prev"]["B"]-track["pivot_pos"]["B"]) >= 3
                    and side*(track["pivot_pos"]["C"]-track["prev"]["C"]) >= 3)
        # A delayed camera can report a large step after a real pivot.
        # Accept only a unique, geometrically consistent observation moving
        # toward center, with corroborating signed wheel travel.
        measured = (track.get("continuous") and track.get("phase") == "align"
                    and "visual_pos" in track and len(candidates)==1
                    and side*(track["last_x"]-x)>0 and abs(x-GRIPPER_X)<abs(track["last_x"]-GRIPPER_X)
                    and abs(y-track["last_y"]) <= 10
                    and 0.65*track["last_area"] <= area <= 1.55*track["last_area"]
                    and abs(x-track["last_x"]) <= min(46, 2.5*min(
                        side*(track["prev"]["B"]-track["visual_pos"]["B"]),
                        side*(track["visual_pos"]["C"]-track["prev"]["C"]))+5))
        if not (crossing or measured):
            raise AmbiguousTarget("Target jumped")
    if abs(x-GRIPPER_X) > 95:
        raise ValueError("Center the cube first")
    if track is not None:
        track.update(last_y=y, last_area=area, last_bottom=bottom, target_color=CAMERA_COLOR)
    return x


def check_exit(cam, tolerance=RELEASE_TOLERANCE):
    strip = False
    # A clipped bottom edge may complete a recent lock, never start one.
    for b in cam["blobs"][:cam["count"]]:
        if b["color"] != CAMERA_COLOR or b["cy"] < 80 or horizon_patch(b):
            continue
        w, h = b["w"], b["h"]
        bottom = b["cy"] + h/2.0 >= 157
        offset = abs(b["cx"]-GRIPPER_X)
        if bottom and 24 <= w <= 100 and 4 <= h <= 30 and w*h >= 180:
            strip = True
            if offset > tolerance:
                raise ValueError("Orange off axis")
        elif offset > 28 and w*h >= 400 and 0 < b["x1"] < b["x2"] < 239:
            raise ValueError("Orange off axis")
    return strip


class PickupMixin(object):
    """Motion is local, bounded and leased. A new button press gets a new token."""
    job = None
    note = "Ready"
    previous_runs = ()
    gyro_sign = MOUNT_GYRO_SIGN
    idle_target = None
    idle_cam = None
    last_result = None

    def pickup_display(self, j):
        if not j:
            return self.last_result or dict(state="IDLE", jaw="Idle", stop_reason=None)
        state = PHASES[j["phase"]]
        error = None if j["last_x"] is None else j["last_x"]-GRIPPER_X
        return dict(state=state, steps=list(j["steps"]), target_color=j.get("target_color"), error_px=error,
                    aligned=bool(j.get("locked")), near=bool(j.get("near")),
                    travel_deg=j.get("travel", [0, 0]), matches=j.get("matches", 0),
                    jaw="Closing" if state == "CLOSE_GRIPPER" else "Idle",
                    stop_reason=j.get("stop_reason"))

    camera_pool = None
    link_down = None
    send_lock = None

    def send(self, payload):
        if self.send_lock is None:
            return super().send(payload)
        with self.send_lock:
            return super().send(payload)

    def receive_hold(self, line, received):
        # Only the first hold starts tracking in the main loop. Later numbered
        # holds can maintain an existing lease during slow telemetry reads.
        j = self.job
        if not j or j["phase"] == "armed":
            return False
        try:
            msg = json.loads(line.decode("utf-8"))
        except ValueError:
            return False
        if not isinstance(msg, dict):
            return False
        if msg.get("type") in ("stop","quit","motor_release"):
            j["cancel_pending"] = True
        if (msg.get("type") != "pickup_hold" or msg.get("token") != j["token"]
                or type(msg.get("seq")) is not int or msg["seq"] < 1 or j.get("cancel_pending")):
            return False
        now = time.monotonic()
        if now >= min(j["lease"],j["end"],received+0.45):
            return False
        ignored = msg["seq"] <= j.get("hold_seq",0)
        if not ignored:
            self.renew(j,received,msg["seq"])
            j["dispatch_ms"] = max(j.get("dispatch_ms",0),int(1000*(now-received)))
        self.send(dict(type="ack",id=msg.get("id"),ok=True,token=j["token"],ignored=ignored))
        return True

    @staticmethod
    def renew(j, received, seq):
        gap = received-j.get("last_hold",received)
        j.update(last_hold=received, max_hold=max(gap,j.get("max_hold",0)),
                 holds=j.get("holds",0)+1, lease=received+0.45)
        if seq is not None:
            j["hold_seq"] = seq

    def receive_packets(self, inbox, down):
        # The reader never issues a motor command or starts a job.
        buf = b""
        try:
            while not down.is_set():
                if not select.select([self.sock], [], [], 0.05)[0]:
                    continue
                try:
                    chunk = self.sock.recv(4096)
                except BlockingIOError:
                    continue
                if not chunk:
                    return
                received = time.monotonic()
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    if line.strip() and not self.receive_hold(line,received):
                        inbox.put_nowait((received, line))
                if len(buf) > 65536:
                    return
        except (OSError, queue.Full):
            pass
        finally:
            down.set()

    def serve_packets(self):
        self.send_lock = threading.Lock()
        self.sock.setblocking(False)
        if self.sock.family == socket.AF_INET:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.send_hello()
        inbox = queue.Queue(32)
        down = self.link_down = threading.Event()
        reader = threading.Thread(target=self.receive_packets, args=(inbox, down), daemon=True)
        reader.start()
        try:
            while self.running and not down.is_set():
                for i in range(32):
                    try:
                        received, line = inbox.get(timeout=0 if i else 0.02)
                    except queue.Empty:
                        break
                    if down.is_set():
                        return
                    try:
                        msg = json.loads(line.decode("utf-8"))
                        if not isinstance(msg, dict):
                            raise ValueError("Expected JSON object")
                    except ValueError as err:
                        self.send(dict(type="error", id=None, error="Bad JSON: {}".format(err)))
                        continue
                    self.handle_message(msg, received)
                    if not self.running:
                        return
                if not down.is_set():
                    self.tick()
        finally:
            down.set()

    def run(self):
        # One reader only. No motor access from the worker.
        with ThreadPoolExecutor(max_workers=1) as pool:
            self.camera_pool = pool
            try:
                return self.serve_packets()
            finally:
                if self.job:
                    self.finish_pickup("Agent disconnected")
                self.camera_pool = None

    def camera_health(self, j, now):
        # Steering has ended. Check health asynchronously, never queue reads.
        if self.camera_pool is None:
            check_camera(self.hw.nxtcam_snapshot())
            return
        pending = j.get("camera_read")
        if pending is not None:
            if now-j["read_started"] > 0.55:
                raise ValueError("IN2 read timeout")
            if pending.done():
                cam, elapsed = pending.result()[:2]
                check_camera(cam)
                j.update(frame=cam, frame_at=now, camera_read=None,
                         max_read=max(j.get("max_read", 0), elapsed))
        if j.get("camera_read") is None and now >= j.get("poll_at", 0):
            j.update(read_started=now, poll_at=now+0.2,
                     camera_read=self.camera_pool.submit(self.read_frame))

    def completed_nudge(self, j, wheels, now):
        # A timed pivot has already ended. Require actual signed travel on
        # both wheels, not just an elapsed timer or a brake command.
        if (j["phase"] != "align" or j["moved"] or not j["continuous"]
                or now < j.get("step_until",float("inf"))
                or any(w["speed"] for w in wheels)):
            return False
        side = j["pivot_side"]
        origin = j["turn_origin"]
        db = side*(j["prev"]["B"]-origin["B"])
        dc = side*(origin["C"]-j["prev"]["C"])
        # One encoder can spring back a single count on braking. Require
        # observed signed motion of BOTH wheels and net motion of the pair.
        peaks = j["turn_peaks"]
        return (min(peaks)>=1 and max(peaks)<=8 and min(db,dc)>=0 and db+dc>=2
                and abs(db-dc)<=4 and peaks[0]-db<=1 and peaks[1]-dc<=1)

    def tracking_frame(self, j, now, wheels):
        # Do not block socket servicing on the first I2C transaction either.
        # Only new frames may authorize movement.
        pending = j.get("camera_read")
        if pending is None:
            if self.camera_pool is not None and j["continuous"]:
                j.update(read_started=time.monotonic(), camera_read=self.camera_pool.submit(self.read_frame))
                return None
            cam, elapsed, captured = self.read_frame()
        else:
            parked = not j.get("moved") and "pivot_start" not in j and not any(j["distance"].values())
            now = time.monotonic()
            if not pending.done():
                resting = parked or self.completed_nudge(j,wheels,now)
                if now-j["read_started"] > (0.75 if resting else LOCK_GAP):
                    raise ValueError("IN2 read timeout")
                return None
            cam, elapsed, captured = pending.result()
            check_camera(cam)
            # Scheduling delay is not sensor latency. A parked robot can
            # discard stale frames and reacquire, never steer from them.
            now = time.monotonic()
            if now-captured > LOCK_GAP or elapsed > LOCK_GAP:
                # A finished, stationary pivot is different from a moving
                # approach. Discard the late result and verify the same cube
                # twice at rest, keeping the original turn and lease limits.
                if (not j.get("recheck") and not j.get("uncertain") and not j.get("missing")
                        and now-j["read_started"] <= 0.75 and self.completed_nudge(j,wheels,now)):
                    self.brake_wheels()
                    j.setdefault("settling",now)
                    j.update(recheck=(now,j["last_x"],j["last_y"],j["last_area"]),
                             refreshed=j.get("refreshed",0)+1)
                elif not parked or now-j["started"] >= 1.5:
                    raise ValueError("IN2 stale while tracking")
                j.pop("close_frame",None)
                j.update(hits=0, centered=0, locked=False, read_started=now,
                         camera_read=self.camera_pool.submit(self.read_frame))
                self.note = "Waiting for fresh IN2 frame"
                return None
        check_camera(cam)
        if elapsed > LOCK_GAP:
            raise ValueError("IN2 slow while tracking")
        j.update(frame=cam, frame_at=captured, max_read=max(j.get("max_read", 0), elapsed))
        if self.camera_pool is not None:
            j.update(read_started=time.monotonic(), camera_read=self.camera_pool.submit(self.read_frame))
        return cam

    def read_frame(self):
        start = time.monotonic()
        cam = self.hw.nxtcam_snapshot()
        captured = time.monotonic()
        return cam, captured-start, captured

    def _state_label(self):
        return "running" if self.job else super()._state_label()

    def _sensor_snapshots(self, samples=None):
        # Share the current tick's frame; a second I2C scan blocks heartbeat handling.
        j = self.job
        warming = j and j["continuous"] and "frame" not in j and self.camera_pool is not None
        if warming or (j and hasattr(self.hw, "gyro_snapshot") and "frame" in j):
            # Telemetry is a consumer of this tick's inputs. Never start a
            # second blocking I2C scan while driving or confirming a grip.
            samples = samples or {}
            data = dict(nxtcam=j.get("frame") or self.idle_cam or dict(connected=False,port="in2"),
                        color=samples.get("color") or self.hw.color_snapshot(),
                        gyro=samples.get("gyro") or self.hw.gyro_snapshot())
        else:
            snapshot = getattr(super(), "_sensor_snapshots", None)
            data = snapshot() if snapshot else self.hw.all_sensor_snapshots()
        if not j:
            self.idle_cam = data.get("nxtcam")
        x = None
        try:
            x = None if warming else orange(data.get("nxtcam") or {})
            hint = "{} X {}".format(TARGET_NAME, x) if x is not None else "Waiting for orange in lower half"
        except (ValueError, KeyError, TypeError) as err:
            hint = str(err)
        stable = False
        if j is None and x is not None:
            now = time.monotonic()
            old = self.idle_target
            stable = bool(old and 0.08 <= now-old[0] <= 0.8 and abs(x-old[1]) <= 10)
            self.idle_target = (now,x)
            if not stable:
                hint = "Verifying stable orange target"
        else:
            self.idle_target = None
        data["pickup"] = dict(active=bool(j), stable=stable, tolerance=PICK_CENTER,
                              gyro_sign=self.gyro_sign, note=self.note, target_x=x, hint=hint,
                              recent=() if j else self.previous_runs, target_name=TARGET_NAME,
                              camera_id=CAMERA_COLOR, expected_id=EXPECTED_COLOR,
                              background=list(BACKGROUND_IDS), sensor_port=COLOR_PORT,
                              center=GRIPPER_X, confirm_samples=CONFIRM_SAMPLES,
                              heartbeat_ms=450, sensor_stop=True, final_limit=FINAL_TICKS if j and not j["continuous"] else None,
                              final_timeout=FINAL_SECONDS,
                              final_speed=FINAL_SPEED, **self.pickup_display(j))
        return data

    def wheel_pair(self, j, speeds, ms):
        if j.get("cancel_pending"):
            return self.finish_pickup("Stop requested")
        if self.link_down is not None and self.link_down.is_set():
            return self.finish_pickup("Agent disconnected")
        # Renew before the previous timed command expires. The kernel still
        # brakes both wheels independently of the network or process.
        now = time.monotonic()
        ms = min(ms, int(1000*(min(j["lease"], j["end"])-now)))
        if ms < 20:
            self.brake_wheels()
            return False
        # Reuse the current kernel timer while it has ample margin.
        # Sensor, encoder, heartbeat and stop checks still run on every tick.
        if (j["continuous"] and j.get("last_speeds") == speeds
                and j.get("pulse_end",0)-now > 0.19 and ms >= 200):
            return True
        j["last_speeds"] = speeds
        j["last_ms"] = ms
        if now > j.get("pulse_end", now):
            j["gap_ms"] = max(j.get("gap_ms",0),int((now-j["pulse_end"])*1000))
            j["gaps"] += 1
            if j["phase"] == "final":
                j["final_gaps"] = j.get("final_gaps", 0)+1
        j["pulse_end"] = now+ms/1000.0
        for p, speed in zip("BC", speeds):
            self.hw.motors[p].run_timed(speed_sp=speed, time_sp=ms, stop_action="brake")
        return True

    def brake_wheels(self):
        if self.job:
            self.job.pop("last_speeds", None)
            self.job.pop("pulse_end", None)
            self.job.pop("forward_check", None)
        for port in "BC":
            self.hw.stop_motor(port, "brake")

    def finish_pickup(self, note, hold=False):
        j, self.job = self.job, None
        if j:
            note += " | " + j["phase"]
            if j["phase"] == "align" and "pivot_start" in j:
                note += " | X {} to {}, B/C {}/{} deg, {:.2f}s".format(
                    j["first_x"], j["last_x"], j["distance"]["B"], j["distance"]["C"],
                    time.monotonic()-j["pivot_start"])
            if "origins" in j:
                note += " | final B/C {} / {} deg".format(*j.get("travel", [0, 0]))
        self.note = note
        if j:
            self.brake_wheels()
            if j["phase"] == "closing":
                self.hw.stop_motor("D", "hold" if hold else "brake")

            result = self.pickup_display(j)
            result.update(state="COMPLETED" if hold else "STOPPED", stop_reason=note,
                          jaw="Closed - holding" if hold else ("Interrupted" if j["phase"] == "closing" else "Idle"))
            result["steps"].append(result["state"])
            self.last_result = result
            if j.get("trace") and self.camera_pool is not None:
                try:
                    print("Pickup trace " + json.dumps(dict(reason=note, samples=list(j["trace"])),
                                                       separators=(",",":")), flush=True)
                except (IOError, ValueError):
                    pass
            self.previous_runs = (dict(reason=note, gaps=j["gaps"], distance=j["distance"],
                                       floor=j["floor"], continuous=j["continuous"], handoff_s=j.get("handoff"),
                                       last_x=j["last_x"], last_y=j.get("last_y"),
                                       gap_ms=j.get("gap_ms",0), max_tick_ms=j.get("max_tick_ms",0),
                                       reversals=j.get("reversals",0),
                                       holds=j.get("holds",0),
                                       dispatch_ms=j.get("dispatch_ms",0),
                                       refreshed=j.get("refreshed",0), nudges=j.get("nudges",0),
                                       max_hold_ms=int(1000*j.get("max_hold",0)),
                                       last_hold_age_ms=int(1000*(time.monotonic()-j.get("last_hold",j["started"]))),
                                       colors=j.get("colors",{}), gyro_sign=self.gyro_sign,
                                       drift=j.get("drift"), area=j.get("last_area"), bottom=j.get("last_bottom"),
                                       loss=j.get("loss"),
                                       elapsed_s=round(time.monotonic()-j["started"], 2),
                                       final_gaps=j.get("final_gaps", 0),
                                       max_camera_ms=int(j.get("max_read", 0)*1000)),) + self.previous_runs[:3]
            # Wheels and jaws are already stopped. Drain before idle polling or
            # reconnect can access the same I2C device.
            pending = j.get("camera_read")
            if pending is not None:
                pending.exception()

    def read_color(self):
        c = self.hw.color_snapshot()
        if self.tick_samples is not None:
            self.tick_samples["color"] = c
        if not c.get("connected") or c.get("error") or c.get("port") != COLOR_PORT:
            raise ValueError("Color sensor unavailable on " + COLOR_PORT)
        value = c.get("color_id")
        if type(value) is not int or not 0 <= value <= 7:
            raise ValueError("Invalid color sensor data")
        return value

    def arm_pickup(self, angle, floor=False, continuous=False):
        if self._state_label() != "idle" or angle not in (15, 30, 45, 60):
            raise ValueError("Busy or invalid angle")
        motors = self.hw.all_snapshots()
        for p, phys in zip("ABCD", ("outB", "outA", "outD", "outC")):
            m = motors[p]
            if not m["connected"] or m["port"] != phys or m["speed"] or m["stalled"]:
                raise ValueError("Check motor mapping and stop all motors")
        validate_calibration()
        if self.read_color() not in BACKGROUND_IDS:
            raise ValueError("Start over calibrated background on " + COLOR_PORT)
        now = time.monotonic()
        # Older tabs do not carry the explicit clear-floor acknowledgement.
        # Keep their original 6 s and 270 degree combined budget.
        if continuous and not floor:
            raise ValueError("Clear floor required")
        cap = float("inf") if continuous else APPROACH_TICKS
        self.job = dict(floor=floor, continuous=continuous, started=now,
                        steps=["TRACK_AND_ALIGN"], caps=dict(B=cap, C=cap),
                        token=uuid.uuid4().hex, phase="armed", gaps=0, lease=now+0.5,
                        end=float("inf") if continuous else now+(APPROACH_SECONDS if floor else 6), distance={"B": 0, "C": 0},
                        prev={p: motors[p]["pos"] for p in "BC"}, angle=angle, next_check=0,
                        last_x=None, last_seen=now, moved=False, hits=0, centered=0)
        self.idle_target = None
        self.note = "Starting tracking"

    def expired(self, j, now):
        if now >= j["lease"]:
            return "Heartbeat expired"
        if now >= j["end"]:
            return {"align": "Approach time limit", "seek": "Approach time limit",
                    "final": "Straight time limit"}.get(j["phase"], "Phase time limit")
        return None

    def handle_message(self, msg, received=None):
        kind = msg.get("type")
        if kind in ("pickup_arm", "pickup_hold"):
            try:
                if kind == "pickup_arm":
                    self.arm_pickup(msg.get("angle"), msg.get("clear_floor") is True,
                                    msg.get("sensor_stop") is True)
                else:
                    j = self.job
                    now = time.monotonic()
                    if not j or msg.get("token") != j["token"]:
                        raise ValueError("Expired hold")
                    if received is not None:
                        # A busy tick may defer dispatch. Never grant extra time
                        # for that delay, or revive an already stale packet.
                        j["dispatch_ms"] = max(j.get("dispatch_ms",0), int(1000*(now-received)))
                        if now >= received + 0.45 or now >= j["end"]:
                            self.finish_pickup(self.expired(j, now) or "Heartbeat expired")
                            raise ValueError(self.note)
                        now = received
                    if now >= min(j["lease"], j["end"]):
                        self.finish_pickup(self.expired(j, now))
                        raise ValueError(self.note)
                    # Ignore delayed duplicates without renewing their lease.
                    seq = msg.get("seq")
                    if seq is not None or "hold_seq" in j:
                        if type(seq) is not int or seq < 1:
                            raise ValueError("Invalid heartbeat sequence")
                        if seq <= j.get("hold_seq",0):
                            self.send(dict(type="ack", id=msg.get("id"), ok=True, token=j["token"], ignored=True))
                            return
                    self.renew(j,now,seq)
                    if j["phase"] == "armed":
                        j["phase"] = "seek"
                        j["last_seen"] = now
                self.send(dict(type="ack", id=msg.get("id"), ok=True, token=self.job["token"]))
            except Exception as err:
                self.send(dict(type="error", id=msg.get("id"), error=str(err)))
            return
        if self.job and kind not in ("ping", "get_info"):
            self.finish_pickup("Stop requested" if kind == "stop" else "Cancelled by " + str(kind))
            if kind not in ("stop", "quit", "motor_release"):
                self.send(dict(type="error", id=msg.get("id"), error="Pickup cancelled. Retry manually."))
                return
        super().handle_message(msg)

    tick_samples = None

    def tick(self):
        if self.job:
            self.tick_samples = {}
            try:
                self.pickup_tick(time.monotonic())
                if self.job:
                    step = PHASES[self.job["phase"]]
                    if step not in self.job["steps"]:
                        self.job["steps"].append(step)
                    # Reuse live B/C, IN3 and IN4 snapshots only within this
                    # tick. The base agent still handles all manual controls.
                    now = time.monotonic()
                    if (self.telemetry_enabled and now >= self.next_telemetry
                            and "wheels" in self.tick_samples and self.job["continuous"]):
                        motors = dict(zip("BC", self.tick_samples["wheels"]))
                        for p in "AD":
                            motors[p] = self.hw.motor_snapshot(p)
                        self.next_telemetry = now + self.telemetry_interval
                        self.send(dict(type="telemetry", state=self._state_label(), motors=motors,
                                       sensors=self._sensor_snapshots(self.tick_samples)))
            except Exception as err:
                self.finish_pickup("Stopped: " + str(err))
            finally:
                self.tick_samples = None
        super().tick()

    def heading(self, pivot=False):
        gyro = self.hw.gyro_snapshot()
        if self.tick_samples is not None:
            self.tick_samples["gyro"] = gyro
        if not gyro.get("connected") or gyro.get("error") or gyro.get("port") != "in4":
            raise ValueError("Gyro unavailable")
        rate = abs(gyro["rate"])
        if rate > (32 if pivot else 22):
            raise ValueError("Gyro rate {} deg/s".format(rate))
        if pivot:
            return gyro["raw_angle"], rate
        return gyro["raw_angle"]

    def check_final(self, j, wheels, now):
        travel = [m["pos"] - origin for m, origin in zip(wheels, j["origins"])]
        if now >= j["final_end"]:
            raise ValueError("Final time limit")
        if max(travel) >= j["final_limit"]:
            raise ValueError("Final distance limit")
        if min(travel) < -2 or abs(travel[0]-travel[1]) > 9:
            raise ValueError("Wheel mismatch")
        j["drift"] = self.heading()-j["heading"]
        if abs(j["drift"]) >= 4:
            raise ValueError("Heading drift")
        # Detect a pair of stuck wheels even if the driver misses the stall.
        # Only forward encoder progress resets this guard, never a heartbeat.
        if j["floor"] and j["phase"] == "final":
            if min(travel) >= j["progress_deg"]+2:
                j.update(progress_deg=min(travel), progress_time=now)
            elif now-j["progress_time"] >= 1.0:
                raise ValueError("No forward encoder progress")
        return travel

    def final_step(self, j, travel, wheels):
        # Calibrated mounting direction, cross-checked on verified pivots.
        bias = 0
        if j["continuous"] and self.gyro_sign:
            bias = max(-6, min(6, 2*self.gyro_sign*j.get("drift", 0)))
        correction = max(-8, min(8, 2*(travel[0]-travel[1]+bias)))
        speeds = (FINAL_SPEED-correction, FINAL_SPEED+correction)
        # Decide both commands before dispatch. Never send a one-wheel pulse.
        limits = []
        for p, speed, distance, wheel in zip("BC", speeds, travel, wheels):
            total = j["distance"][p]
            limits.append(((j["final_limit"]-distance)/speed, "Final distance limit"))
            limits.append(((j["caps"][p]-total)/speed, "Straight travel limit" if j["floor"] else "Total distance limit"))
        now = time.monotonic()
        limits.append((j["final_end"]-now, "Final time limit"))
        limits.append((j["lease"]-now, "Heartbeat"))
        remaining, reason = min(limits)
        # Cover a slow telemetry tick, always bounded by the current heartbeat.
        ms = min(380 if j["continuous"] else 280 if j["floor"] else 230, int(remaining*1000))
        if ms < 20:
            if reason == "Heartbeat" and remaining > 0:
                self.brake_wheels()
                self.note = "Final - waiting for heartbeat"
                return
            return self.finish_pickup(reason)
        if not self.wheel_pair(j, speeds, ms):
            return
        self.note = "Straight to {} | {} deg".format(COLOR_PORT, max(travel))

    def pivot(self, j, x, now, wheels):
        offset = x-GRIPPER_X
        direction = 1 if offset > 0 else -1
        heading, rate = self.heading(pivot=True)
        now = time.monotonic()
        if "pivot_start" not in j:
            j.update(pivot_pos=dict(j["prev"]), visual_pos=dict(j["prev"]), first_x=x, pivot_start=now, pivot_heading=heading, pivot_side=direction,
                     best=abs(offset), progress_at=now, pivot_base=dict(j["distance"]))
        # Watch for an unproductive turn, without discarding real progress.
        # Only a new best confirmed by both encoders renews the window.
        # Direction changes do not reset cumulative wheel or gyro limits.
        window = j.get("turn_progress",j["pivot_start"])
        if now-window >= 2.5:
            return self.finish_pickup("Turn time limit")
        if abs(heading-j["pivot_heading"]) >= 30:
            return self.finish_pickup("Turn angle limit")
        left, right = [j["distance"][p]-j["pivot_base"][p] for p in "BC"]
        if abs(left-right) > 9:
            return self.finish_pickup("Turn wheel mismatch")
        if direction != j["pivot_side"]:
            if not j["continuous"] or abs(offset) > 24:
                return self.finish_pickup("Turn overshot or target moving away")
            # No reversing a spinning wheel. Require the new side to be
            # stable across distinct camera reads with both wheels stopped.
            self.brake_wheels()
            previous = j.get("cross_x")
            j["cross_x"] = x
            j["locked"] = False
            if (previous is None or abs(x-previous) > 5 or rate > 5
                    or any(w["speed"] for w in wheels)):
                self.note = "Braking to verify center crossing | X {}".format(x)
                return
            for key in ("step_origin","step_deg","settling","step_until"):
                j.pop(key,None)
            j.update(pivot_side=direction, visual_pos=dict(j["prev"]), best=abs(offset), progress_at=now, nudges=0,
                     reversals=j.get("reversals",0)+1)
        j.pop("cross_x", None)
        if abs(offset) > j["best"]+8:
            return self.finish_pickup("Turn overshot or target moving away")
        # Small visual improvements count only with fresh signed motion
        # from both wheels since the previous best, never from jitter alone.
        db = direction*(j["prev"]["B"]-j["visual_pos"]["B"])
        dc = direction*(j["visual_pos"]["C"]-j["prev"]["C"])
        turning = j["continuous"] and min(db, dc) >= 3 and abs(db-dc) <= 7
        if abs(offset) <= j["best"]-(2 if turning else 3):
            if turning and abs(offset) <= j.get("turn_best",abs(j["first_x"]-GRIPPER_X))-3:
                j.update(turn_progress=now, turn_best=abs(offset))
                window = now
            j.update(best=abs(offset), progress_at=now, visual_pos=dict(j["prev"]), nudges=0)
        # Allow an extra camera update while both encoders show a balanced turn.
        progressed = min(left, right) >= 3 and abs(left-right) <= 7
        small_step = (j["continuous"] and abs(offset) <= 16 and
                      1 <= min(db,dc) and max(db,dc) <= 7 and abs(db-dc) <= 3)
        # At the bottom edge one small pulse may only take up backlash.
        # Use fresh post-brake observations to evaluate it. Never refresh the
        # overall turn deadline, or allow a third pulse on an unchanged image.
        close_turn = j["continuous"] and j.get("near") and abs(offset)<=16
        if j.get("nudges",0) >= 2:
            if j["frame_at"] < j["step_until"]+0.38:
                self.note = "Checking second correction"
                return
            return self.finish_pickup("No visual progress")
        retry = close_turn and j.get("nudges")==1 and self.completed_nudge(j,wheels,now)
        if not retry and now-j["progress_at"] >= (1.25 if small_step else 1.15 if progressed else 0.8):
            return self.finish_pickup("No visual progress")
        speed = 48 if abs(offset) > 35 else 42
        if close_turn:
            speed = NEAR_PIVOT_SPEED
        elif j["continuous"] and abs(offset) <= 24:
            speed = 26 if abs(offset) <= 12 else 30
        if rate > 18:
            speed = max(min(30, speed), speed - int(1.5*(rate-18)))
        # Reduce the faster wheel only. Longer overlapping pulses avoid brake gaps.
        correction = min(12, 2*abs(left-right))
        speeds = (speed-correction if left > right else speed,
                  speed-correction if right > left else speed)
        remaining = min(j["lease"], j["end"], window+2.5)-time.monotonic()
        ms = min(220 if abs(offset) > 35 else 190, int(remaining*1000),
                 int((90-max(left, right))*1000/speed))
        if j["continuous"]:
            # Cover camera acquisition plus the next control tick when far
            # from center. Limit near-center motion by the remaining error.
            # On the floor a 98 ms start from rest produced only 2/1 degrees.
            # Allow one 4-5 degree nudge. Encoder and lease caps still apply.
            pulse = 320 if abs(offset)>24 else (200 if abs(offset)>16 else 165)
            if close_turn:
                pulse = NEAR_PIVOT_MS
            ms = min(pulse, int(remaining*1000), int((90-max(left,right))*1000/speed))
        if j["continuous"]:
            # Observed 81 px / 52 wheel degrees, with several stale frames.
            # Bound the outstanding angle instead of repeatedly commanding
            # a full pivot against the same delayed camera measurement.
            origin = j.setdefault("step_origin",dict(j["distance"]))
            # A timed 30 deg/s pulse produced net 0/2 degrees on the floor.
            # Reserve two counts for startup only on short bottom-edge turns.
            budget = min(11,2+0.60*abs(offset)) if close_turn else min(18,max(4,0.46*abs(offset)))
            step = j.setdefault("step_deg",budget)
            used = max(j["distance"][p]-origin[p] for p in "BC")
            left_ms = int(1000*(step-used)/speed)
            # A delayed camera frame must never restart a timed pivot.
            if "settling" not in j and now < j.get("step_until",0) and left_ms >= 35:
                if j["step_until"]-now <= ms/1000.0:
                    return
                # The image now calls for a shorter turn. Brake early.
                j["step_until"]=now
            if left_ms < 35 or "settling" in j or now >= j.get("step_until",float("inf")):
                if "settling" not in j or any(w["speed"] for w in wheels):
                    self.brake_wheels()
                    j.setdefault("settling",now)
                if now-j["settling"] < 0.38 or rate>5 or any(w["speed"] for w in wheels):
                    self.note = "Aligning - waiting for settled image"
                    return
                if close_turn and j.get("nudges")==1 and not retry:
                    return self.finish_pickup("Unconfirmed turn motion")
                j.pop("settling",None)
                j.pop("step_until",None)
                j["step_origin"]=dict(j["distance"])
                j["step_deg"]=budget
                left_ms=int(1000*j["step_deg"]/speed)
            ms=min(ms,left_ms)
        if not j["continuous"]:
            ms = min(ms, int((APPROACH_TICKS-max(j["distance"].values()))*1000/speed))
        if ms < 20:
            if j["lease"] < min(j["end"], window+2.5) and j["lease"]-time.monotonic() < 0.02:
                self.brake_wheels()
                self.note = "Align - waiting for heartbeat"
                return
            if max(left, right) >= 90:
                return self.finish_pickup("Turn distance limit")
            return self.finish_pickup("Turn deadline or heartbeat")
        if not self.wheel_pair(j, (direction*speeds[0], -direction*speeds[1]), ms):
            return
        if j["continuous"]:
            j["step_until"]=j["pulse_end"]
            j.update(turn_origin=dict(j["prev"]), turn_peaks=[0,0])
            if close_turn:
                j["nudges"]=j.get("nudges",0)+1
        self.note = "Aligning {} | X {} -> {}".format("right" if direction > 0 else "left", x, GRIPPER_X)

    def confirm_grip(self, j, wheels, now):
        # Once a target sample brakes the wheels there is no path back to driving.
        if now >= j["confirm_end"]:
            return self.finish_pickup("Stop or color confirmation timed out")
        j["matches"] += 1
        positions = tuple(m["pos"] for m in wheels)
        if any(m["speed"] != 0 for m in wheels):
            j.update(phase="confirm", stopped_at=None)
            return
        if j.get("stopped_at") != positions:
            j.update(phase="stationary", stopped_at=positions)
            self.note = "Full stop - verifying encoders and color"
            return
        if j["matches"] < CONFIRM_SAMPLES:
            return
        if abs(self.heading()-j["heading"]) >= 4:
            return self.finish_pickup("Heading drift before grip")
        jaw = self.hw.motor_snapshot("D")
        if not jaw["connected"] or jaw["speed"] or jaw["stalled"]:
            return self.finish_pickup("Check jaws")
        now = time.monotonic()
        if now >= min(j["lease"], j["end"], j["confirm_end"], j["final_end"]):
            return self.finish_pickup("Expired before grip")
        # Transition before dispatch so an exception cannot repeat the command.
        if j.get("cancel_pending"):
            return self.finish_pickup("Stop requested")
        if self.link_down is not None and self.link_down.is_set():
            return self.finish_pickup("Agent disconnected")
        j.update(phase="closing", origin=jaw["pos"], close_end=now+1.2)
        self.note = "Closing D"
        self.hw.motors["D"].run_to_rel_pos(position_sp=-j["angle"], speed_sp=110, stop_action="hold")

    def pickup_tick(self, now):
        j = self.job
        if now >= min(j["lease"], j["end"]):
            return self.finish_pickup(self.expired(j, now))
        if j["phase"] == "armed" or now < j["next_check"]:
            return
        j["max_tick_ms"] = max(j.get("max_tick_ms",0),int(1000*(now-j.get("last_tick",now))))
        j["last_tick"] = now
        j["next_check"] = now + 0.045
        if j["phase"] == "closing":
            self.read_color()  # disconnect/error guard during closure
            for p in "BC":
                wheel = self.hw.motor_snapshot(p)
                if not wheel["connected"] or wheel["stalled"] or wheel["speed"]:
                    return self.finish_pickup("Drive moved or failed during grip")
            jaw = self.hw.motor_snapshot("D")
            if not jaw["connected"] or jaw["stalled"]:
                return self.finish_pickup("Jaw stall - check grip")
            if now >= j["close_end"] or jaw["pos"] > j["origin"] + 2:
                return self.finish_pickup("Check jaw travel")
            if not jaw["speed"] and j["origin"] - jaw["pos"] >= j["angle"]-1:
                return self.finish_pickup("Close completed", True)
            return

        wheels = [self.hw.motor_snapshot(p) for p in "BC"]
        if self.tick_samples is not None:
            self.tick_samples["wheels"] = wheels
        if j["continuous"]:
            j.setdefault("trace",deque(maxlen=320)).append([
                int(1000*(now-j["started"])),j["phase"],j["last_x"],j.get("last_y"),
                [w["pos"] for w in wheels],[w["speed"] for w in wheels],
                j.get("last_speeds"),j.get("last_ms"),int((j.get("pulse_end",now)-now)*1000),
                int(1000*(j["lease"]-now)),j.get("drift")])
        if "origins" in j:
            j["travel"] = [w["pos"]-o for w, o in zip(wheels, j["origins"])]
        for p, m in zip("BC", wheels):
            # Count both directions, including the reversing wheel during alignment.
            j["distance"][p] += abs(m["pos"]-j["prev"][p])
            j["prev"][p] = m["pos"]
            if not m["connected"] or m["stalled"]:
                return self.finish_pickup(("Drive stall " if m["stalled"] else "Drive disconnected ") + p)
            if j["distance"][p] >= j["caps"][p]:
                label = "Straight travel" if "origins" in j and j["floor"] else "Approach distance"
                return self.finish_pickup(label + " limit " + p)
        if j["phase"] == "align" and "step_until" in j:
            side, origin = j["pivot_side"], j["turn_origin"]
            peaks = j["turn_peaks"]
            peaks[0] = max(peaks[0],side*(j["prev"]["B"]-origin["B"]))
            peaks[1] = max(peaks[1],side*(origin["C"]-j["prev"]["C"]))
        final = j["phase"] == "final"
        color = self.read_color()
        if j.get("trace"):
            j["trace"][-1].append(color)
        counts = j.setdefault("colors", {})
        counts[str(color)] = counts.get(str(color),0)+1
        if j["phase"] in ("confirm", "stationary"):
            if color != j["expected"]:
                return self.finish_pickup("Target color not sustained")
            self.check_final(j, wheels, now)
            pending = j.get("camera_read")
            if pending is not None:
                if not pending.done():
                    if now >= j["confirm_end"]:
                        self.finish_pickup("Sensor check timeout")
                    return
                check_camera(pending.result()[0])
                j["camera_read"] = None
            return self.confirm_grip(j, wheels, now)
        if color == EXPECTED_COLOR:
            self.brake_wheels()
            if not final or color != j.get("expected"):
                return self.finish_pickup("Target color before verified final approach")
            self.check_final(j, wheels, now)
            j.update(phase="confirm", matches=1, confirm_end=min(now+CONFIRM_SECONDS, j["final_end"]),
                     stop_reason="Expected color detected", end=now+2.0)
            self.note = "Braking - checking target color"
            return
        if color not in BACKGROUND_IDS:
            # No Color (0) and unexpected colors cannot trigger closure.
            # Brake on the first suspect sample and reject persistent readings.
            self.brake_wheels()
            j["wrong"] = j.get("wrong", 0)+1
            if j["wrong"] >= WRONG_SAMPLES:
                return self.finish_pickup("Unexpected or missing color: {}".format(color))
            self.note = "Checking color {}".format(color)
            return
        j["wrong"] = 0
        travel = self.check_final(j, wheels, now) if final else None
        if now < j.get("next_frame", 0):
            return
        # A 100 ms cadence rounded up to two or three 45 ms checks plus I/O.
        # Keep renewal on the next control check, sharing camera reads with telemetry.
        j["next_frame"] = now + 0.045
        if final:
            self.camera_health(j, now)
            return self.final_step(j, travel, wheels)
        if (j["phase"]=="align" and "pivot_start" in j and
                now-j.get("turn_progress",j["pivot_start"]) >= 2.5):
            return self.finish_pickup("Turn time limit")
        cam = self.tracking_frame(j, now, wheels)
        if cam is None:
            return
        now = time.monotonic()
        expired = self.expired(j, now)
        if expired:
            return self.finish_pickup(expired)
        try:
            target = orange(cam, j)
        except AmbiguousTarget as err:
            # A transient jump is not a new target or a disappearance.
            # Never issue another pulse until the original target returns.
            age = now-j["last_seen"]
            j.pop("cross_x", None)
            j["uncertain"] = True
            j.pop("close_frame", None)
            self.note = "Verifying orange | " + str(err)
            if age >= 0.20:
                self.brake_wheels()
                j.update(hits=0, centered=0, locked=False)
            # A jump during pivot may be transient. Wait at rest for the
            # original candidate, without resetting turn or approach budgets.
            wait = 0.95 if j["phase"] == "align" else 0.6
            if age >= (1.5 if j["last_x"] is None else wait):
                self.finish_pickup(str(err))
            return
        if target is None:
            j.pop("cross_x", None)
            age = now-j["last_seen"]
            if not j.get("missing"):
                j.update(missing=True, loss=dict(age=round(age,3), aligned=bool(j.get("locked")),
                         near=bool(j.get("near")), uncertain=bool(j.get("uncertain"))))
            if j["moved"] and j.get("locked") and not j.get("uncertain") and age <= LOCK_GAP:
                # The forward command already required two centered readings.
                # Hand off directly without braking or waiting for a third.
                strip = check_exit(cam, PICK_RELEASE if j["continuous"] else RELEASE_TOLERANCE)
                clipped = strip and j["last_y"] >= MIN_STRIP_PREV_Y and j["last_area"] >= MIN_NEAR_AREA
                if not (clipped or j.get("near")):
                    self.brake_wheels()
                    # Stay braked but allow a fresh matching bottom fragment
                    # within the original lock window to confirm the exit.
                    j.update(hits=0, centered=0, locked=(j["last_y"] >= MIN_STRIP_PREV_Y
                             and j["last_area"] >= MIN_NEAR_AREA))
                    self.note = "Lost before near zone - stopped"
                    return
                # Time the straight section from the handoff, after the last I2C read.
                now = time.monotonic()
                # Grant only the straight allowance, never unused approach travel.
                if j["floor"] and not j["continuous"]:
                    j["caps"] = {p: j["distance"][p]+FINAL_TICKS for p in "BC"}
                # Never extend legacy runs without floor acknowledgement.
                duration = float("inf") if j["floor"] else 4.0
                j["final_limit"] = float("inf") if j["continuous"] else (FINAL_TICKS if j["floor"] else 180)
                j.update(phase="final", expected=EXPECTED_COLOR, near=True,
                         handoff=now-j["started"], origins=[m["pos"] for m in wheels],
                         heading=self.heading(), final_end=now+duration,
                         end=now+duration, travel=[0, 0], progress_deg=0, progress_time=now)
                return self.final_step(j, j["travel"], wheels)
            self.brake_wheels()
            j.update(hits=0, centered=0, locked=False)
            j.pop("close_frame", None)
            if j["last_x"] is None:
                self.note = "Waiting for visible orange cube"
                if age > 1.5:
                    self.finish_pickup("No orange cube at start")
            else:
                self.note = "Braked - waiting for the same orange cube"
                if age > (0.95 if j["phase"] == "align" else 0.6):
                    evidence = j.get("loss", {})
                    why = ("Ambiguous target" if evidence.get("uncertain") else
                           "Stale camera lock" if evidence.get("age", 0) > LOCK_GAP else
                           "Lost before near zone" if evidence.get("aligned") else "Lost before alignment")
                    self.finish_pickup("{}, X {}".format(why, j["last_x"]))
            return
        if j.get("recheck"):
            since, old_x, old_y, old_area = j["recheck"]
            if (now-since > 0.95 or any(w["speed"] for w in wheels)
                    or abs(target-old_x)>18 or abs(j["last_y"]-old_y)>12
                    or not 0.6*old_area <= j["last_area"] <= 1.6*old_area):
                return self.finish_pickup("IN2 target changed while stopped")
            if j["hits"] and now-j["last_seen"] <= LOCK_GAP:
                j.pop("recheck")
        if j.get("missing"):
            # A reappearing full candidate requires fresh centering evidence.
            j.update(locked=False, centered=0, hits=0)
        x = target
        center_tol = PICK_CENTER if j["continuous"] else CENTER_TOLERANCE
        release_tol = PICK_RELEASE if j["continuous"] else RELEASE_TOLERANCE
        centered = abs(x-GRIPPER_X) <= center_tol
        # A shrinking bottom fragment can pass orange() even when its area
        # is below MIN_NEAR_AREA. Never let it establish proximity on its own.
        previous = j.get("close_frame")
        fragment = (previous and j.get("locked") and centered and
                    now-previous[0] <= LOCK_GAP and abs(x-previous[1]) <= 18 and
                    j["last_y"] >= max(MIN_NEAR_Y, previous[2]) and
                    j["last_bottom"] >= 157 and j["last_area"] < MIN_NEAR_AREA)
        j["near"] = bool(fragment) or (j["last_y"] >= MIN_NEAR_Y and j["last_area"] >= MIN_NEAR_AREA
                     and j["last_bottom"] >= MIN_BOTTOM_Y)
        if not fragment:
            j.pop("close_frame", None)
        if now-j["last_seen"] > LOCK_GAP:
            j.update(locked=False, hits=0, centered=0)
        j["uncertain"] = False
        if abs(x-GRIPPER_X) > release_tol:
            j["locked"] = False
        j["centered"] = (j["centered"]+1 if now-j["last_seen"] <= LOCK_GAP else 1) if centered else 0
        j.update(last_x=x, last_seen=now, hits=j["hits"]+1, missing=False)
        if j["moved"] and abs(x-GRIPPER_X) > (release_tol if j["continuous"] else 28):
            # Reacquire a visible displaced cube from rest, within the same budget.
            self.brake_wheels()
            j.update(phase="align", moved=False, hits=1, centered=0, nudges=0)
            j.pop("pivot_start", None)
            for key in ("step_origin","step_deg","settling","step_until","center_wait"):
                j.pop(key,None)
            j.pop("turn_progress",None)
            j.pop("turn_best",None)
            j.pop("cross_x", None)
            j["reversals"] = 0
            self.note = "Re-centering | X {}".format(x)
            return
        if not j["moved"]:
            if not centered:
                j.pop("center_wait",None)
                j["phase"] = "align"
                if j["hits"] >= 2:
                    return self.pivot(j, x, now, wheels)
            elif j["phase"] == "align" or j["centered"] < MIN_CENTER_FRAMES:
                self.brake_wheels()
                j.pop("cross_x", None)
                if j["continuous"] and "pivot_pos" in j:
                    j.setdefault("center_wait",now)
                if j["centered"] < MIN_CENTER_FRAMES or any(m["speed"] for m in wheels) or (
                        "center_wait" in j and now-j["center_wait"]<0.38):
                    self.note = "Verifying center | X {}".format(x)
                    return
                if j["continuous"] and "pivot_pos" in j:
                    side = 1 if j["first_x"] > GRIPPER_X else -1
                    left = side*(j["prev"]["B"]-j["pivot_pos"]["B"])
                    right = side*(j["pivot_pos"]["C"]-j["prev"]["C"])
                    delta = self.heading()-j["pivot_heading"]
                    if (min(left,right) >= 5 and abs(left-right) <= 9
                            and 2 <= abs(delta) < 30 and side*(j["first_x"]-x) >= 6):
                        sign = side if delta > 0 else -side
                        if self.gyro_sign and sign != self.gyro_sign:
                            self.gyro_sign = 0
                            return self.finish_pickup("Gyro direction inconsistent")
                        self.gyro_sign = sign
                    j.pop("pivot_pos",None)
                j["phase"] = "seek"
        if j["hits"] < 2:
            self.note = "Confirming orange"
            return
        # Use kernel-timed pulses so a blocked sensor read cannot leave the drive on.
        remaining = min(j["lease"], j["end"]) - time.monotonic()
        if remaining < 0.02:
            self.brake_wheels()
            self.note = "Approach - waiting for heartbeat or phase end"
            return
        turn = max(-35, min(35, int((x-GRIPPER_X)*0.85)))
        base = 60 if centered or j.get("locked") else (75 if abs(x-GRIPPER_X) <= 28 else 50)
        speeds = (base+turn, base-turn)
        for p, speed, wheel in zip("BC", speeds, wheels):
            left = j["caps"][p]-j["distance"][p]
            remaining = min(remaining, left/speed)
        ms = min(320 if j["continuous"] else 250, int(remaining*1000))
        if ms < 20:
            return self.finish_pickup("Total distance limit")
        # Monitor actual progress on each wheel during camera-guided driving.
        # A brake or pivot starts a fresh check, not a fresh pickup.
        if j["continuous"]:
            check = j.setdefault("forward_check", {})
            for p, wheel in zip("BC", wheels):
                pos, since = check.setdefault(p, (wheel["pos"], now))
                if wheel["pos"] >= pos+2:
                    check[p] = (wheel["pos"], now)
                elif now-since >= 1.0:
                    return self.finish_pickup("No forward encoder progress " + p)
        if not self.wheel_pair(j, speeds, ms):
            return
        # Keep the confirmed lock through small edge jitter, but never
        # acquire a lock from an off-axis fragment or after a single reading.
        if j["centered"] >= MIN_CENTER_FRAMES:
            j["locked"] = True
        if j.get("locked") and centered and j["near"] and not fragment:
            j["close_frame"] = (now, x, j["last_y"])
        j["moved"] = True
        self.note = "Tracking orange | X {} | {} deg".format(x, max(j["distance"].values()))


if __name__ == "__main__":
    import ev3_forklift_lab as lab
    if not hasattr(lab.ForkliftHardware, "nxtcam_snapshot"):
        raise RuntimeError("Requires the sensor-enabled EV3 agent")
    class PickupAgent(PickupMixin, lab.ForkliftAgent):
        pass
    lab.ForkliftAgent = PickupAgent
    lab.main()
