# Logging guide: everything into AdvantageScope

The test bench writes **one log file per robot boot** (`FRC_<date>_<time>.wpilog`). You don't have to turn
anything on: it starts by itself when the robot code starts (test bench mode).

---

## 1. What is in the log

| In AdvantageScope's sidebar | What it is |
|---|---|
| `NT:/SmartDashboard/TestBench/<mechanism>/...` | Every live value of every mechanism (below) |
| `NT:/SmartDashboard/TestBench/<mechanism>/Motors/<Leader 17>/...` | **Every motor separately**: Connected, Position, Speed RPM, Applied Volts, Supply Volts, Stator A, Supply A, Temp C, CPU Temp C, Faults, Sticky Faults, Firmware |
| `NT:/SmartDashboard/TestBench/<mechanism>/ClosedLoop/...` | What the motor is **trying** to do: Control Mode, **Setpoint**, **Error**, Output V. Plot Setpoint against the real value to tune |
| `NT:/SmartDashboard/TestBench/<mechanism>/Results/<test>/...` | Every number of every test + Verdict + Note |
| `NT:/SmartDashboard/TestBench/Robot/...` | Battery V, Browned Out, Mode, Loop Time ms, roboRIO CPU temp / current, **CAN bus health** (utilization %, errors) for the roboRIO bus and the CANivore |
| `NT:/Preferences/...` | Every tunable. **Every change you make in Elastic is in the log**, with its time |
| `messages` | **Events**, one line each (list below) |
| `console` | Everything printed to the console (same as the Driver Station console / RioLog). Robot only, not in simulation |
| `DS:enabled`, `DS:autonomous`, `DS:joystick0/...` | Enable/disable, mode, **every controller button and axis** (joystick0 = tester, joystick1 = driver) |
| `/Metadata/...` | Facts about this run (list below) |

### Events in `messages`
| Tag | When | Example |
|---|---|---|
| `[LOG]` | logging started, log folder | `[LOG] Test bench logging started. Log folder: /u/logs` |
| `[MODE]` | disabled / teleop / auto / test | `[MODE] TELEOP ENABLED` |
| `[SELECT]` | controller switched mechanism (LB/RB or dropdown) | `[SELECT] Controller now controls: Feeder` |
| `[CMD]` | a command started / ended / was cancelled | `[CMD] START  Run Forward  (Intake Rollers)` |
| `[TUNE]` | **any tunable changed** (old → new), gains re-sent | `[TUNE] Intake Rollers/TargetRPM: 1800 -> 2200   (code: 1800)` |
| `[TEST]` | test started / finished with verdict + all numbers | `[TEST] New Arm \| Step Response: PASS - Rise 0.41 s ...` |
| `[FAULT]` | safety cut-off, E-stop, fault cleared | `[FAULT] Intake Rollers STOPPED: STALL (62 A for 1.0 s)` |
| `[CAN]` | motor connected / disconnected, new motor sticky fault | `[CAN] New Arm Leader 2 on 'rio' CONNECTED, firmware 26.3.0.0` |
| `[MARK]` | you pressed **Mark Event** in Elastic | use it to mark "piece inserted here" |

### Metadata (`/Metadata/...`)
`GitSHA`, `GitBranch`, `GitUncommittedChanges` (true = deployed code that was not committed!),
`BuildDate`, `BuildUser`, `WPILibVersion`, `JavaVersion`, `TeamNumber`, `RoboRIOSerial`, `RobotMode`,
`MechanismList`, and `Mechanisms/<name>`: the **full config** of each mechanism (CAN IDs, bus, followers,
gear ratio, inversion, brake, limits, gains, range, Motion Magic...).

So every log says exactly **which code** and **which settings** produced it.

---

## 2. Where the log file is saved

| Situation | Folder on the roboRIO |
|---|---|
| **USB stick plugged into the roboRIO** (recommended) | `/u/logs` |
| No USB stick | `/home/lvuser/logs` (small; old logs get deleted automatically when space runs low) |

Elastic shows the folder in use at `TestBench/Logging/Log Folder`.

**Use a USB stick** (FAT32 formatted). Plug it in **before** turning the robot on.

The file gets its real date/time name once the Driver Station connects.

---

## 3. Getting the log into AdvantageScope

AdvantageScope is installed with WPILib (WPILib start menu folder → **AdvantageScope**).

### Option A: download from the robot over Wi-Fi/USB (easiest)
1. Laptop connected to the robot.
2. AdvantageScope → **File → Download Logs...** The first time, it asks for the robot address:
   enter your **team number** (or `10.TE.AM.2` / `172.22.11.2` over USB).
   - Logs on a USB stick: in **App → Preferences** (on Windows: **Help → Preferences**) set
     **roboRIO Log Folder** to `/u/logs`. Otherwise leave it at `/home/lvuser/logs`.
3. Select the newest file → **Download**. It opens by itself.

### Option B: from the USB stick
Take the stick out of the robot, put it in the laptop, **File → Open Log(s)...** → `logs/FRC_....wpilog`.

### Option C: live, while the robot runs (no file needed)
**File → Connect to Robot**. Everything updates live. Great while tuning, but the file is still the
complete record.

### Add the Driver Station's own log (optional)
The DS saves its own logs (battery, CPU, packet loss, brownouts) in
`C:\Users\Public\Documents\FRC\Log Files\DSLogs` (`.dslog` + `.dsevents`). Open them in AdvantageScope too,
**selecting several files in the Open dialog** to view them together with the robot log.

### CTRE hoot log (optional, every motor signal at full speed)
In Elastic: **TestBench/Logging/CTRE Hoot Start** → test → **CTRE Hoot Stop**. This writes a `.hoot` file
(same folder) with every Phoenix signal at full rate, useful for very fast events.
- Open it in AdvantageScope. If your version cannot, convert it with **Phoenix Tuner X → Log Extractor**.
- Some signals may need a Phoenix Pro license to be exported.
- Everything listed in section 1 is in the normal `.wpilog` anyway.

---

## 4. Finding things in AdvantageScope

- **The sidebar** (left) is the tree of everything in the log.
- **Search box** at the top of the sidebar: type `Intake Rollers`, `Stator`, `TargetRPM`, `Faults`...
- **Timeline** (top): click to put the cursor at a time; scroll to zoom; drag to pan.
  Enabled periods are shaded.
- **New tab**: the **+** button at the top. Each tab is one view (graph, table, console...).
- AdvantageScope remembers your tabs. To share them with the team: **File → Export Layout...**,
  and the others use **File → Import Layout...**.

---

## 5. The views to build (once, then save the layout)

### Tab "Roller tuning": **Line Graph**
Drag the fields from the sidebar onto the graph's axes:

| Where | Fields (`NT:/SmartDashboard/TestBench/Intake Rollers/...`) |
|---|---|
| **Left axis** | `ClosedLoop/Setpoint (RPM)`, `Speed RPM`, `Motors/Follower 61/Speed RPM` |
| **Right axis** | `Stator A`, `Applied Volts`, `Supply A` |
| **Discrete** (bottom strip) | `Running`, `Fault` |

What to look for:
- **Speed vs Setpoint:** settles under it → kV too low; over it → too high.
- **Leader vs follower speed:** they should overlap. If they don't, the follower isn't following.
- **Current spikes:** game piece in, or a jam.

### Tab "Position tuning": **Line Graph**
| Where | Fields (`.../TestBench/New Arm/...`) |
|---|---|
| **Left axis** | `ClosedLoop/Setpoint (deg)` (the Motion Magic profile), `Position (deg)`, `Target (deg)` |
| **Right axis** | `ClosedLoop/Error (deg)`, `Applied Volts`, `Stator A` |
| **Discrete** | `Running`, `At Target` |

What to look for:
- **Position lags Setpoint on the way:** kV / kA too low, or Cruise is higher than the motor can do.
- **Overshoot at the end:** kP too high, or add kD.
- **Stops short:** kS / kG too low.
- **Applied Volts stuck at MaxVolts:** the motor is saturated, so the profile is too fast.

### Tab "Motor health": **Line Graph**
| Where | Fields |
|---|---|
| **Left axis** | each mechanism's `Max Temp C`, `Motors/<id>/Temp C` |
| **Right axis** | `Robot/Battery V`, `Motors/<id>/Supply Volts` |
| **Discrete** | `Robot/Browned Out`, `Motors/<id>/Connected`, `Motors/<id>/Faults` |

### Tab "Robot health": **Line Graph**
`Robot/CAN rio/Utilization %`, `Robot/CAN CAN2/Utilization %`, `Robot/Loop Time ms`,
`Robot/roboRIO CPU Temp C`; discrete: `Robot/Mode`.
- CAN utilization above ~70%, or growing error counts → CAN wiring / termination problem.
- Loop time well above 20 ms → the code is overloaded.

### Tab "Events": **Console**
Drag **`messages`** onto it. Use the **filter box** to show only `[TEST]`, `[TUNE]`, `[FAULT]`, `[CAN]`...
Clicking a line moves the timeline cursor there, so every other tab jumps to that moment.
Make a second Console tab with **`console`** for the full console output.

### Tab "Test results": **Table**
Drag the folder `TestBench/<mechanism>/Results` onto it. You get every test's numbers in one table
at the cursor time.

### Tab "Distribution": **Statistics**
Drag `Stator A` (or `Temp C`) onto it. A histogram of a whole soak test, e.g. "how much of the time was it
above 40 A?".

### Tab "Controller": **Joysticks**
Pick `joystick0` (tester). Replays every button / trigger press, synchronised with the graphs.

### Tab "Run info": **Metadata**
Shows the `/Metadata` values: commit, branch, build time and every mechanism's config.
(If this tab looks empty in your AdvantageScope version, the same values are in the sidebar under
`Metadata`.)

---

## 6. Giving data to the mechanical team

- **File → Export Data...** → **CSV**. Choose the fields (or a whole folder, e.g. `TestBench/Intake Rollers`)
  and the time range. Opens in Excel / Google Sheets.
- **Screenshots** of the "Roller tuning" / "Position tuning" graph tabs with the test highlighted on the
  timeline.
- The `[TEST]` lines from the Events tab: one line per test with every number. Paste them into the test sheet.

---

## 7. A good logging routine for a test session

1. USB stick in the roboRIO, then power on.
2. Check Elastic: `TestBench/Logging/Log Folder` = `/u/logs`.
3. Before each test, press **Mark Event**, and say out loud / write down what you're doing.
4. Run the tests. Change values live; every change is logged.
5. At the end: **disable**, wait 2–3 seconds (so the file is written), then download or pull the stick.
6. Rename the file to something meaningful, e.g. `2026-12-01_new-arm_step-response.wpilog`, and keep it.
