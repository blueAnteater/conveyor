"""Simulated robot (and conveyor part) for the CODESYS pick cell, over Modbus TCP.

Usage:
    python robot.py <plc-ip> [--robodk] [--port 502] [--fault-rate 0.1] [--seed N]

    --robodk   move a FANUC robot in RoboDK (start RoboDK first) instead of
               using random pick times

Register map:
    HR0  robot -> PLC  bit0 RobotReady  bit1 PickComplete  bit2 RobotFault  bit3 Heartbeat
    HR1  sim   -> PLC  bit0 PartSensor  (simulation only: a real sensor is wired to the PLC)
    IR0  PLC -> robot  bit0 PartReady   bit1 StartCycle    bit2 FaultReset
                       bit3 Conveyor    bit4 PLC heartbeat
    IR1  PLC -> robot  part count

Heartbeats:
    The robot toggles HR0 bit3 every exchange; the PLC faults if it stops changing.
    The PLC toggles IR0 bit4; if it stops for PLC_LOST seconds the robot aborts any
    pick and waits. If the connection drops, the script keeps retrying.

Robot states:
    READY     RobotReady=1. Waits for PartReady and StartCycle.
    PICKING   Moves to the part, grips it, lifts it clear. May fault before gripping.
    COMPLETE  Part lifted clear, PickComplete=1. Waits for StartCycle to drop.
    PLACING   Places the part and returns home (the conveyor may already run).
    FAULTED   RobotFault=1, robot stopped. Waits for FaultReset.
    HOMING    Returns home after a fault or abort, then READY.
"""
import argparse
import random
import time

from pymodbus.client import ModbusTcpClient

SCAN = 0.1               # seconds between Modbus exchanges
PART_TRAVEL = 4.0        # seconds of conveyor running for a part to reach the sensor
PICK_TIME = (1.0, 4.0)   # timed robot: random pick duration range, seconds
FAULT_DELAY = (0.2, 1.0) # a simulated fault happens this long after the pick starts
PLC_LOST = 2.0           # seconds without a PLC heartbeat change before the robot stops
RETRY = 1.0              # seconds between reconnect attempts

PLC_BITS = ["PartReady", "StartCycle", "FaultReset", "Conveyor"]


def bit(word, n):
    return bool(word >> n & 1)


def describe(ir0):
    return ", ".join(n for i, n in enumerate(PLC_BITS) if bit(ir0, i)) or "(none)"


class TimedMotion:
    """No 3D model: a pick just takes a random time."""

    gripped = False

    def start_pick(self):
        self.done_at = time.monotonic() + random.uniform(*PICK_TIME)

    def pick_clear(self):
        return time.monotonic() >= self.done_at

    def start_place(self):
        pass

    def place_done(self):
        return True

    def stop(self):
        pass

    def go_home(self):
        pass

    def idle(self):
        return True

    def conveyor(self, fraction):
        pass

    def sensor(self, on):
        pass


class Cell:
    def __init__(self, motion, fault_rate):
        self.motion = motion
        self.fault_rate = fault_rate
        self.state = "READY"
        self.travel = 0.0          # how far the next part has moved
        self.part_sensor = False
        self.fault_at = None
        self.heartbeat = False
        self.plc_beat = None       # last PLC heartbeat value seen
        self.plc_beat_at = 0.0     # when it last changed
        self.plc_ok = False

    def log(self, msg):
        print(f"{time.strftime('%H:%M:%S')}  {msg}", flush=True)

    def go(self, state, why):
        self.log(f"{self.state:8s} -> {state:8s}  {why}")
        self.state = state

    def abort(self, why):
        self.motion.stop()
        self.motion.go_home()
        self.go("HOMING", f"{why}: aborted, part left on conveyor")

    def set_sensor(self, on):
        self.part_sensor = on
        self.motion.sensor(on)

    def step(self, ir0, dt, now):
        part_ready = bit(ir0, 0)
        start_cycle = bit(ir0, 1)
        fault_reset = bit(ir0, 2)
        conveyor = bit(ir0, 3)
        plc_beat = bit(ir0, 4)

        # PLC heartbeat: if it stops changing, the PLC program is not running.
        if plc_beat != self.plc_beat:
            self.plc_beat, self.plc_beat_at = plc_beat, now
        plc_ok = now - self.plc_beat_at < PLC_LOST
        if plc_ok != self.plc_ok:
            self.log("PLC heartbeat OK" if plc_ok else "PLC heartbeat LOST: holding")
            self.plc_ok = plc_ok
        if not plc_ok:
            if self.state == "PICKING":
                self.abort("PLC lost mid-pick")
            part_ready = start_cycle = fault_reset = conveyor = False

        # Conveyor: a part travels while the belt runs and stops at the sensor.
        if conveyor and not self.part_sensor:
            self.travel += dt
            self.motion.conveyor(self.travel / PART_TRAVEL)
            if self.travel >= PART_TRAVEL:
                self.set_sensor(True)
                self.log("part arrived at sensor")

        # Robot.
        if self.state == "READY":
            if part_ready and start_cycle:
                self.fault_at = None
                if random.random() < self.fault_rate:
                    self.fault_at = now + random.uniform(*FAULT_DELAY)
                self.motion.start_pick()
                self.go("PICKING", "start cycle")

        elif self.state == "PICKING":
            if not start_cycle:
                self.abort("StartCycle dropped mid-pick")
            elif self.fault_at is not None and now >= self.fault_at and not self.motion.gripped:
                self.motion.stop()
                self.go("FAULTED", "simulated gripper fault")
            elif self.motion.pick_clear():
                self.set_sensor(False)     # robot took the part
                self.travel = 0.0          # next part starts upstream
                self.go("COMPLETE", "part picked and clear of conveyor")

        elif self.state == "COMPLETE":
            if not start_cycle:
                self.motion.start_place()
                self.go("PLACING", "PLC acknowledged pick")

        elif self.state == "PLACING":
            if self.motion.place_done():
                self.go("READY", "part placed, robot home")

        elif self.state == "FAULTED":
            if fault_reset:
                self.motion.go_home()
                self.go("HOMING", "fault reset by PLC")

        elif self.state == "HOMING":
            if self.motion.idle():
                self.go("READY", "robot home")

        self.heartbeat = not self.heartbeat
        hr0 = ((self.state == "READY" and plc_ok) << 0
               | (self.state == "COMPLETE") << 1
               | (self.state == "FAULTED") << 2
               | self.heartbeat << 3)
        hr1 = int(self.part_sensor)
        return hr0, hr1


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("host")
    p.add_argument("--port", type=int, default=502)
    p.add_argument("--robodk", action="store_true", help="drive the robot in RoboDK")
    p.add_argument("--fault-rate", type=float, default=0.1, help="chance a pick faults (0-1)")
    p.add_argument("--seed", type=int, help="repeatable random sequence")
    args = p.parse_args()
    if args.seed is not None:
        random.seed(args.seed)

    if args.robodk:
        from robodk_cell import RoboDKMotion
        motion = RoboDKMotion()
    else:
        motion = TimedMotion()

    client = ModbusTcpClient(args.host, port=args.port, timeout=2, retries=0)
    cell = Cell(motion, args.fault_rate)
    cell.log(f"robot sim for {args.host}:{args.port}, fault rate {args.fault_rate:.0%}"
             f"{', RoboDK' if args.robodk else ''}")
    linked = False
    last_count = last_signals = None
    last = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            dt, last = now - last, now
            try:
                if not client.connected and not client.connect():
                    raise ConnectionError("connect failed")
                ir = client.read_input_registers(0, count=2)
                if ir.isError():
                    raise ConnectionError(f"read failed: {ir}")
                ir0, count = ir.registers
            except Exception as e:   # network errors: keep retrying
                if linked:
                    cell.log(f"LINK LOST ({e}); retrying every {RETRY:.0f} s")
                    linked = False
                client.close()
                time.sleep(RETRY)
                continue

            hr0, hr1 = cell.step(ir0, dt, now)

            try:
                wr = client.write_registers(0, [hr0, hr1])
                if wr.isError():
                    raise ConnectionError(f"write failed: {wr}")
            except Exception as e:
                if linked:
                    cell.log(f"LINK LOST ({e}); retrying every {RETRY:.0f} s")
                    linked = False
                client.close()
                continue

            if not linked:
                cell.log("link up")
                linked = True
            if ir0 & 0b1111 != last_signals:
                cell.log(f"  PLC signals: {describe(ir0)}")
                last_signals = ir0 & 0b1111
            if count != last_count:
                cell.log(f"PLC part count = {count}")
                last_count = count
            time.sleep(SCAN)
    except KeyboardInterrupt:
        cell.log("stopping: clearing robot signals")
    finally:
        if client.connected:
            client.write_registers(0, [0, 0])
        client.close()


if __name__ == "__main__":
    main()
