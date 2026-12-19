#!/usr/bin/env python3
"""
Virtual air cargo conveyor line for a home SCADA lab.

Five conveyor sections in a row, each 8 positions ("slots") long:

    S1 Induction -> S2 Scanner -> S3 Scale -> S4 X-ray -> S5 Build-up

Pieces of cargo (each with an AWB number and a weight) arrive at the
induction, ride along the line and are taken off at the build-up station.
On the way:
  - the scanner at the end of S2 reads the AWB barcode (good read / no-read)
  - the scale at the end of S3 weighs the piece
  - the X-ray at the end of S4 clears it or rejects it (rejected pieces
    are diverted off the line)
  - random jams stop a section until the operator resets them
  - an E-stop stops the whole line

Like tank_sim.py --standalone, this script plays both the field equipment
and the PLC, and serves everything over Modbus TCP so Ignition can read it.

    python conveyor_sim.py              # Modbus TCP server on port 5021

Every piece is also written to scan_log.csv (time, piece, AWB, weight,
read result, X-ray result), ready for a later database lab.

Register map (zero-based Modbus addresses; Ignition paths add 1)
------------------------------------------------------------------
Coils (status, written by the simulator)
  0  LineRunning        1  EStopActive        2  AnyAlarm
  Section n (n = 1..5), base = n * 10:
  base+0 MotorRun   base+1 PhotoEye (piece at end)   base+2 Jam   base+3 Blocked

Holding registers - line status (written by the simulator)
  0 PiecesInducted   1 GoodReads   2 NoReads   3 XrayRejects
  4 PiecesDelivered  5 ThroughputPerHour        6 LastWeight (kg x10)
  7 PiecesOnLine     8 LastPieceNo              9 LastReadOk (1/0)
Holding registers - per section, base = n * 10:
  base+0 PieceCount   base+1 JamCount   base+2 Slots (bit 0..7 = slot occupied)
  base+3 RejectSlots  (bit 0..7 = slot holds an X-ray rejected piece; only
         S4 can have them: X-ray at the start of S4, divert at its end)
  base+4 NoReadSlots  (bit 0..7 = slot holds a piece the scanner could not read;
         only S3..S5 can have them: the scanner is at the end of S2)

Holding registers - HMI commands (written by Ignition)
  100 CmdStart (write 1)   101 CmdStop (write 1)   103 CmdReset (write 1)
  102 EStop (1 = pressed, 0 = released)
  104 ArrivalRate  pieces/hour   (default 600)
  105 JamRate      jams/hour     (default 20)
  106 BuildupRate  pieces/hour   (default 650)

Holding registers - scan record handshake (one finished piece at a time)
  200 RecordSeq      increments for each new record (1..32767, 0 = none yet)
  201 PieceNo
  202 AwbPrefix      airline prefix, e.g. 98 for "098" (0 = no-read)
  203 AwbSerialHi    first 4 digits of the 8-digit AWB serial
  204 AwbSerialLo    last 4 digits of the 8-digit AWB serial
  205 Weight         kg x10
  206 ReadOk         1 = barcode read, 0 = no-read
  207 XrayResult     1 = clear, 2 = reject
  208 Outcome        1 = delivered at build-up, 2 = rejected at X-ray
  209 QueueLength    finished pieces still waiting to be published
  210 RecordAck      written by Ignition = RecordSeq once the record is stored
The simulator publishes the next record only after RecordAck equals RecordSeq,
so no piece is lost even if Ignition is slow or restarts. If no acknowledgement
arrives within --retry seconds (default 10), the same piece is published again
under a new RecordSeq, so a failed database insert is retried automatically.

Requires: pip install "pymodbus==3.9.2"
"""

import argparse
import asyncio
import csv
import logging
import os
import random
import sys
import time
from collections import deque
from datetime import datetime

from pymodbus.datastore import (
    ModbusSequentialDataBlock,
    ModbusServerContext,
    ModbusSlaveContext,
)
from pymodbus.server import StartAsyncTcpServer

SECTION_NAMES = ["Induction", "Scanner", "Scale", "X-ray", "Build-up"]
SLOTS = 8                       # positions per section
N_SECTIONS = len(SECTION_NAMES)

# Coils
CO_LINE_RUNNING, CO_ESTOP, CO_ANY_ALARM = 0, 1, 2
# Holding registers
HR_INDUCTED, HR_GOOD, HR_NOREAD, HR_REJECT, HR_DELIVERED = 0, 1, 2, 3, 4
HR_THROUGHPUT, HR_LAST_WEIGHT, HR_ON_LINE, HR_LAST_PIECE, HR_LAST_READ = 5, 6, 7, 8, 9
HR_CMD_START, HR_CMD_STOP, HR_ESTOP, HR_CMD_RESET = 100, 101, 102, 103
HR_ARRIVAL_RATE, HR_JAM_RATE, HR_BUILDUP_RATE = 104, 105, 106

HR_REC_SEQ, HR_REC_ACK, HR_REC_QUEUE = 200, 210, 209

DEFAULT_ARRIVAL = 600
DEFAULT_JAM = 20
DEFAULT_BUILDUP = 650

GOOD_READ_PCT = 95              # scanner
XRAY_REJECT_PCT = 3             # X-ray

AIRLINE_PREFIXES = ["098", "176", "618", "157", "020", "235"]

FC_COILS, FC_HOLDING = 1, 3


def new_awb() -> str:
    """AWB = 3-digit airline prefix + 7-digit serial + check digit (serial mod 7)."""
    serial = random.randint(0, 9_999_999)
    return f"{random.choice(AIRLINE_PREFIXES)}-{serial:07d}{serial % 7}"


class Piece:
    counter = 0

    def __init__(self):
        Piece.counter = Piece.counter % 32767 + 1
        self.no = Piece.counter
        self.awb = new_awb()                 # e.g. "098-12345675"
        self.weight = round(random.uniform(5, 120), 1)
        self.read_ok = None
        self.xray = None


class Line:
    def __init__(self, log_path: str):
        # sections[s][i] = Piece or None; i = 0 is the entry end, SLOTS-1 the exit end
        self.sections = [[None] * SLOTS for _ in range(N_SECTIONS)]
        self.jam = [False] * N_SECTIONS
        self.jam_count = [0] * N_SECTIONS
        self.blocked = [False] * N_SECTIONS
        self.running = True
        self.estop = False
        self.inducted = self.good = self.noread = self.rejects = self.delivered = 0
        self.last_weight = 0.0
        self.last_piece = 0
        self.last_read_ok = 0
        self.deliveries = deque()           # timestamps for throughput
        self.records = deque()              # finished pieces waiting for Ignition
        self.next_arrival = time.monotonic() + 2
        self.next_pickup = time.monotonic() + 3
        self.log_path = log_path
        new_file = not os.path.exists(log_path)
        self.log = open(log_path, "a", newline="")
        self.writer = csv.writer(self.log)
        if new_file:
            self.writer.writerow(["time", "piece", "awb", "weight_kg", "read_ok", "xray"])

    # ---------------------------------------------------------------- events
    def log_piece(self, p: Piece) -> None:
        self.records.append(p)
        self.writer.writerow([datetime.now().isoformat(timespec="seconds"), p.no, p.awb,
                              p.weight, int(bool(p.read_ok)), p.xray])
        self.log.flush()

    def on_leave(self, s: int, p: Piece) -> bool:
        """Station work done as a piece leaves section s. False = piece removed."""
        if s == 1:                                   # scanner
            p.read_ok = random.randint(1, 100) <= GOOD_READ_PCT
            if p.read_ok:
                self.good += 1
            else:
                self.noread += 1
            self.last_piece, self.last_read_ok = p.no, int(p.read_ok)
        elif s == 2:                                 # scale, then into the X-ray
            self.last_weight = p.weight
            # X-ray scans the piece as it enters S4; a rejected piece rides
            # along S4 marked "reject" and is diverted at the end of S4
            p.xray = "reject" if random.randint(1, 100) <= XRAY_REJECT_PCT else "clear"
        elif s == 3:                                 # divert at the end of S4
            if p.xray == "reject":
                self.rejects += 1
                self.log_piece(p)
                return False
        return True

    # ------------------------------------------------------------------ scan
    def step(self, dt: float, cmds: dict) -> None:
        now = time.monotonic()

        # Operator commands
        self.estop = cmds["estop"] != 0
        if cmds["reset"]:
            self.jam = [False] * N_SECTIONS
        if cmds["stop"] or self.estop:
            self.running = False
        if cmds["start"] and not self.estop:
            self.running = True

        # Random jams (only while moving)
        if self.running and cmds["jam_rate"] > 0:
            if random.random() < cmds["jam_rate"] / 3600.0 * dt:
                s = random.randrange(N_SECTIONS)
                if any(self.sections[s]) and not self.jam[s]:
                    self.jam[s] = True
                    self.jam_count[s] += 1

        moving = [self.running and not self.jam[s] for s in range(N_SECTIONS)]

        # Pick-up at the end of build-up (operator removes pieces)
        last = self.sections[-1]
        if moving[-1] and last[-1] is not None and now >= self.next_pickup:
            p = last[-1]
            last[-1] = None
            self.delivered += 1
            self.deliveries.append(now)
            self.log_piece(p)
            rate = max(cmds["buildup_rate"], 1)
            self.next_pickup = now + random.expovariate(rate / 3600.0)

        # Move pieces one slot, from the exit end backwards
        self.blocked = [False] * N_SECTIONS
        for s in reversed(range(N_SECTIONS)):
            sec = self.sections[s]
            if not moving[s]:
                continue
            # piece at the exit end -> next section
            if sec[-1] is not None and s < N_SECTIONS - 1:
                nxt = self.sections[s + 1]
                if nxt[0] is None:
                    p = sec[-1]
                    sec[-1] = None
                    if self.on_leave(s, p):
                        nxt[0] = p
                else:
                    self.blocked[s] = True
            elif sec[-1] is not None and s == N_SECTIONS - 1:
                self.blocked[s] = True          # waiting for pick-up
            for i in range(SLOTS - 2, -1, -1):
                if sec[i] is not None and sec[i + 1] is None:
                    sec[i + 1], sec[i] = sec[i], None

        # New arrivals at the induction
        if moving[0] and now >= self.next_arrival and cmds["arrival_rate"] > 0:
            if self.sections[0][0] is None:
                self.sections[0][0] = Piece()
                self.inducted += 1
            self.next_arrival = now + random.expovariate(cmds["arrival_rate"] / 3600.0)

        # Throughput over the last 5 minutes, scaled to an hour
        while self.deliveries and now - self.deliveries[0] > 300:
            self.deliveries.popleft()
        self.throughput = len(self.deliveries) * 12
        self.moving = moving

    # --------------------------------------------------------------- outputs
    def coils(self) -> list:
        c = [False] * 60
        c[CO_LINE_RUNNING] = self.running
        c[CO_ESTOP] = self.estop
        c[CO_ANY_ALARM] = self.estop or any(self.jam)
        for s in range(N_SECTIONS):
            b = (s + 1) * 10
            c[b] = self.moving[s]
            c[b + 1] = self.sections[s][-1] is not None
            c[b + 2] = self.jam[s]
            c[b + 3] = self.blocked[s]
        return c

    def registers(self) -> list:
        r = [0] * 60
        r[HR_INDUCTED:HR_LAST_READ + 1] = [
            self.inducted % 32768, self.good % 32768, self.noread % 32768,
            self.rejects % 32768, self.delivered % 32768, self.throughput,
            int(round(self.last_weight * 10)),
            sum(p is not None for sec in self.sections for p in sec),
            self.last_piece, self.last_read_ok,
        ]
        for s in range(N_SECTIONS):
            b = (s + 1) * 10
            sec = self.sections[s]
            r[b] = sum(p is not None for p in sec)
            r[b + 1] = self.jam_count[s] % 32768
            r[b + 2] = sum(1 << i for i, p in enumerate(sec) if p is not None)
            r[b + 3] = sum(1 << i for i, p in enumerate(sec)
                           if p is not None and p.xray == "reject")
            r[b + 4] = sum(1 << i for i, p in enumerate(sec)
                           if p is not None and p.read_ok is False)
        return r

    def status_line(self) -> str:
        parts = []
        for s in range(N_SECTIONS):
            cells = "".join(("R" if p.xray == "reject" else "N" if p.read_ok is False else "#") if p else "."
                            for p in self.sections[s])
            flag = "J" if self.jam[s] else ("B" if self.blocked[s] else " ")
            parts.append(f"{cells}{flag}")
        state = "E-STOP" if self.estop else ("RUN " if self.running else "STOP")
        return (f"\r{state} |" + "|".join(parts) + f"| in {self.inducted} out {self.delivered} "
                f"rej {self.rejects} noread {self.noread} queue {len(self.records)}   ")


def record_registers(seq: int, p: Piece) -> list:
    """HR 200..208 for one finished piece."""
    prefix, serial = p.awb.split("-")
    read_ok = 1 if p.read_ok else 0
    reject = p.xray == "reject"
    return [
        seq, p.no,
        int(prefix) if read_ok else 0,           # no-read: SCADA doesn't know the AWB
        int(serial[:4]) if read_ok else 0,
        int(serial[4:]) if read_ok else 0,
        int(round(p.weight * 10)),
        read_ok,
        2 if reject else 1,
        2 if reject else 1,
    ]


async def main_async(args) -> None:
    line = Line(args.log)
    device = ModbusSlaveContext(
        co=ModbusSequentialDataBlock(0, [0] * 200),
        di=ModbusSequentialDataBlock(0, [0] * 100),
        hr=ModbusSequentialDataBlock(0, [0] * 300),
        ir=ModbusSequentialDataBlock(0, [0] * 100),
    )
    context = ModbusServerContext(slaves=device, single=True)
    dev = context[0]
    dev.setValues(FC_HOLDING, HR_ARRIVAL_RATE, [DEFAULT_ARRIVAL, DEFAULT_JAM, DEFAULT_BUILDUP])

    pub = {"seq": 0, "piece": None, "t": 0.0}   # record handshake state

    def publish(piece):
        pub["seq"] = pub["seq"] % 32767 + 1
        pub["piece"], pub["t"] = piece, time.monotonic()
        dev.setValues(FC_HOLDING, HR_REC_SEQ, record_registers(pub["seq"], piece))

    def publish_records():
        ack = dev.getValues(FC_HOLDING, HR_REC_ACK, 1)[0]
        if pub["piece"] is not None and ack == pub["seq"]:
            pub["piece"] = None                       # Ignition stored it
        if pub["piece"] is None and line.records:
            publish(line.records.popleft())
        elif pub["piece"] is not None and time.monotonic() - pub["t"] > args.retry:
            # no acknowledgement (e.g. the database insert failed):
            # publish the same piece again under a new RecordSeq so the
            # Value Changed script runs once more
            publish(pub["piece"])
        dev.setValues(FC_HOLDING, HR_REC_QUEUE, [min(len(line.records), 32767)])

    async def loop():
        while True:
            start, stop, estop, reset, arr, jam, bup = dev.getValues(FC_HOLDING, HR_CMD_START, 7)
            line.step(args.cycle, dict(start=start, stop=stop, estop=estop, reset=reset,
                                       arrival_rate=arr, jam_rate=jam, buildup_rate=bup))
            # momentary commands go back to 0 (E-stop stays as the operator left it)
            dev.setValues(FC_HOLDING, HR_CMD_START, [0, 0])
            dev.setValues(FC_HOLDING, HR_CMD_RESET, [0])
            dev.setValues(FC_COILS, 0, line.coils())
            dev.setValues(FC_HOLDING, 0, line.registers())
            publish_records()
            sys.stdout.write(line.status_line())
            sys.stdout.flush()
            await asyncio.sleep(args.cycle)

    print(f"Conveyor simulator: Modbus TCP server on {args.bind}:{args.port}, "
          f"logging pieces to {args.log} (Ctrl+C to stop)")
    print("Legend per section: # piece  R X-ray reject  N no-read  . empty   J jam  B blocked")
    task = asyncio.create_task(loop())
    try:
        await StartAsyncTcpServer(context=context, address=(args.bind, args.port))
    finally:
        task.cancel()
        line.log.close()


def main() -> None:
    p = argparse.ArgumentParser(description="Virtual air cargo conveyor line for a SCADA home lab")
    p.add_argument("--bind", default="0.0.0.0", help="listen address")
    p.add_argument("--port", type=int, default=5021, help="Modbus TCP port (default 5021)")
    p.add_argument("--cycle", type=float, default=0.5, help="scan time in seconds")
    p.add_argument("--log", default="scan_log.csv", help="CSV file for piece records")
    p.add_argument("--retry", type=float, default=10.0,
                   help="seconds to wait for RecordAck before publishing the record again")
    args = p.parse_args()
    logging.basicConfig(level=logging.WARNING)
    try:
        asyncio.run(main_async(args))
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
