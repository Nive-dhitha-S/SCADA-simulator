# Air Cargo Conveyor Lab

A second Ignition lab, built the same way as the tank: a Python simulator plays the
conveyor line and its PLC, and Ignition reads it over Modbus TCP.

```
 S1 Induction -> S2 Scanner -> S3 Scale -> S4 X-ray -> S5 Build-up
   (pieces in)   (AWB read)   (weight)   (clear/reject)  (pieces out)
```

Each section is 8 positions long. Pieces arrive at random, each with an AWB number
and a weight. Random jams stop a section until the operator resets them, and
upstream sections back up behind a jam, just like a real line.

| File | What it is |
|---|---|
| `conveyor_sim.py` | The simulated line, Modbus TCP server on port **5021** |
| `conveyor_tags.json` | 55 Ignition tags (Line + 5 section folders), ready to import |
| `scan_log.csv` | Created when the simulator runs: one row per piece (AWB, weight, read, X-ray) |

The tank simulator uses port 5020 and the conveyor 5021, so both can run at the same time.

## 1. Run the simulator

Uses the same Python and pymodbus as the tank lab.

```
python conveyor_sim.py
```

The console shows the line live, one block per section:

```
RUN |#..##... |...#..#. |....##.. |######## |###.#.#. | in 25 out 4 rej 1 noread 0
```

`#` = piece, `.` = empty, `J` after a section = jammed, `B` = blocked (can't pass its piece on).

## 2. Connect Ignition

1. Gateway → **Connections → Devices → Connections → Create Device Connection +** → **Modbus TCP**.
2. Name `Conveyor`, Hostname `127.0.0.1`, Port `5021`. Wait for **Connected**.
3. Designer → Tag Browser → **⋮ → Import Tags** → `conveyor_tags.json`.
   You get a `Conveyor` folder with `Line`, `S1_Induction` … `S5_Buildup`.

## 3. Tag map

Ignition paths are 1-based (Modbus address + 1).

### Line (`[default]Conveyor/Line/...`)

| Tag | Ignition path | Type | Meaning |
|---|---|---|---|
| LineRunning | `[Conveyor]C1` | Boolean | Line running |
| EStopActive | `[Conveyor]C2` | Boolean | E-stop pressed |
| AnyAlarm | `[Conveyor]C3` | Boolean | E-stop or any jam |
| PiecesInducted | `[Conveyor]HR1` | Integer | Pieces entered |
| GoodReads / NoReads | `HR2` / `HR3` | Integer | Scanner results |
| XrayRejects | `HR4` | Integer | Rejected at X-ray |
| PiecesDelivered | `HR5` | Integer | Taken off at build-up |
| ThroughputPerHour | `HR6` | Integer | Last 5 min, scaled to an hour |
| LastWeightKg | `HR7` | Double | Last weight (scaled ÷10) |
| PiecesOnLine | `HR8` | Integer | Pieces on the line now |
| LastPieceNo / LastReadOk | `HR9` / `HR10` | Integer | Last scan |
| **CmdStart** | `HR101` | Integer | Write 1 to start |
| **CmdStop** | `HR102` | Integer | Write 1 to stop |
| **EStop** | `HR103` | Integer | 1 = pressed, 0 = released |
| **CmdReset** | `HR104` | Integer | Write 1 to clear jams |
| ArrivalRate | `HR105` | Integer | Pieces/hour arriving (default 600) |
| JamRate | `HR106` | Integer | Jams/hour (default 20; 0 = none) |
| BuildupRate | `HR107` | Integer | Pieces/hour picked up (default 650) |

### Each section (`[default]Conveyor/S1_Induction/...`, section n = 1…5)

| Tag | Ignition path | Type | Meaning |
|---|---|---|---|
| MotorRun | `C(n×10+1)` | Boolean | Motor running |
| PhotoEye | `C(n×10+2)` | Boolean | Piece at section exit |
| Jam | `C(n×10+3)` | Boolean | Section jammed |
| Blocked | `C(n×10+4)` | Boolean | Piece at exit can't move on |
| PieceCount | `HR(n×10+1)` | Integer | Pieces on the section |
| JamCount | `HR(n×10+2)` | Integer | Jams since start |
| Slots | `HR(n×10+3)` | Integer | Bit 0…7 = position occupied (bit 0 = entry) |

Example: S3 Scale is n = 3 → MotorRun `C31`, Jam `C33`, Slots `HR33`.

## 4. Behaviour

- **Start / Stop**: momentary commands; the simulator sets them back to 0.
- **E-stop**: stays pressed until released (write 0), then the line needs **Start** again.
  On a real line the E-stop is a hardwired safety circuit; SCADA only shows it.
- **Jams**: a random section with pieces on it jams and stops. Upstream sections fill up
  and show **Blocked**. **Reset** clears all jams.
- **Scanner** (end of S2): 95 % good reads. **X-ray** (end of S4): 3 % rejects, removed from the line.
- **Build-up** (end of S5): an operator takes pieces off at `BuildupRate`. Set it lower than
  `ArrivalRate` to see the whole line back up.

## 5. Screen ideas (Perspective)

Build a view `ConveyorOverview`, laid out left to right like the real line:

1. **Section bars**: one Label or rectangle per section, background colour from an expression:
   ```
   if({[default]Conveyor/S1_Induction/Jam}, "#D32F2F",
     if({[default]Conveyor/S1_Induction/Blocked}, "#F9A825",
       if({[default]Conveyor/S1_Induction/MotorRun}, "#2E7D32", "#9E9E9E")))
   ```
   red = jam, amber = blocked, green = running, grey = stopped.
2. **Moving pieces**: 8 small boxes per section; box i's `meta.visible` bound to
   ```
   getBit({[default]Conveyor/S1_Induction/Slots}, 0) = 1
   ```
   (0 for the first box, up to 7). Copy one section's 8 boxes and change the tag path.
3. **Buttons**: Start, Stop, Reset with `system.tag.writeBlocking` like the tank, and an
   E-Stop button that writes 1 plus a Release button that writes 0.
4. **KPI labels**: inducted, delivered, throughput, no-reads, rejects, last weight.

Later steps: a **UDT** "ConveyorSection" so the five sections share one template,
**alarms** on each `Jam` tag, and logging `scan_log.csv` data into a database table.
