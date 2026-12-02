# Motor validation (QC) station

Tests **one bare motor at a time** on the bench (Kraken X60, Kraken X44, Falcon 500, Minion, any TalonFX)
and decides whether it is fit to give to mechanical:

| Overall result | Meaning |
|---|---|
| **READY TO MOUNT** | every check passed |
| **CHECK** | works, but something is worth a look (read the warnings) before mounting |
| **REJECT** | do not mount (broken, dragging, wrong firmware, faults...) |
| **INCOMPLETE** | the run was stopped: run it again |

Each run writes a **text report** and adds **one row to `summary.csv`**, so you have a record of every motor.

---

## 1. Turning it on

`src/main/java/frc/robot/Constants.java`:
```java
public static final boolean kMotorValidationMode = true;   // true = QC station, false = competition robot
```
Deploy. **Set it back to `false` before driving the robot.**

All the code is in `src/main/java/frc/robot/motorvalidation/`:

| File | What it is |
|---|---|
| `MotorValidationContainer.java` | Elastic buttons, controller, live readings, safety, logging |
| `ValidationSteps.java` | **The 12 QC steps and all pass/fail limits** |
| `ValidationStep.java` | Shared part of every step (timing, verdict, skip if a critical step failed) |
| `ValidationReport.java` | Overall verdict, text report, CSV row |
| `MotorUnderTest.java` | The motor: what we read from it and how we drive it |
| `Tunable.java` | A setting you can change from Elastic |

---

## 2. Bench setup (safety first)

1. **Clamp the motor down firmly.** It spins up to ~5000 RPM and kicks when it starts and stops.
2. **Nothing on the shaft.** No pulley, gear, or anything that can fly off. Optional: a piece of tape as a
   flag so you can see it turn.
3. Power through the **PDH with a breaker** (40 A), like on the robot. A **fully charged battery** (12.5 V+):
   a weak battery makes the speed results wrong (step 1 warns below 11.5 V).
4. CAN: the motor on the roboRIO CAN bus (or the CANivore, see below), properly terminated.
5. In **Phoenix Tuner X**, note the motor's **CAN ID** (or give it one). Close Tuner X before testing.

---

## 3. Elastic setup (once)

Under **Preferences → MotorValidation**:

| Entry | Set to |
|---|---|
| `CAN ID` | the motor's CAN ID |
| `CAN Bus` | `rio` (or your CANivore's name, e.g. `CAN2`) |
| `Motor Label` | a name you'll recognise, e.g. `Kraken #7` or the sticker / serial number. Used for the report file name |

Under **SmartDashboard → MotorValidation**:

| Entry | Widget |
|---|---|
| `Expected Motor` | **ComboBox Chooser**: pick the model you think it is (or "Any") |
| `Run Full Validation` | **Command** |
| `STOP` | **Command** |
| `Identify (wiggle shaft)` | **Command** |
| `Overall` | **Large Text Display** (the final verdict) |
| `Now Running` | **Text Display** |
| `Live/Speed RPM`, `Live/Stator A`, `Live/Motor Temp C` | **Graph** |
| `Live/Motor`, `Live/Connected`, `Live/Faults` | Text Display / Boolean Box |
| `Results/01 ...` to `Results/12 ...` | **Text Display**, one per step (verdict + reason) |
| `Report File` | Text Display (where the report was saved) |

All settings and pass/fail limits are under **Preferences → MotorValidation → Settings / Limits**.

---

## 4. Testing a motor

1. Set `CAN ID` (+ `Motor Label`) in Elastic. The station switches to that motor by itself.
2. `Live/Connected` should be green, and `Live/Motor` shows e.g. `CAN 5 'rio' - Kraken X60, fw 26.3.0.0`.
3. Optional: **Identify (wiggle shaft)**. The motor under test wiggles, so you know you have the right one.
4. **Enable** (Teleop) in the Driver Station.
5. **Run Full Validation**, or press **A** on controller port 0. It takes about **4–5 minutes**
   (3 of those are the endurance run; set `Settings/EnduranceMinutes` to 0 to skip it for a quick check).
6. Watch `Now Running` and the `Results/...` lines fill in.
7. Read **`Overall`**, and the `Results` lines for anything that is not PASS.
8. Next motor: change `CAN ID` / `Motor Label`, run again.

**Stop at any time:** **STOP** button, **B** on the controller, or **disable** the robot. The motor goes to coast
immediately.

**Automatic safety stop** (any time a test is running): motor over 75 °C, shaft not turning with high current
(something blocking it), or motor stops answering on CAN.

Single steps can be re-run from `MotorValidation/Single Steps/...`. They update the Results but do not write
a report file.

---

## 5. The 12 checks

Steps 1–2 are **critical**: if they fail, the rest is skipped (no point testing a motor that isn't there or
can't turn).

| # | Step | What it checks | Fails / warns when | What it means for mechanical |
|---|---|---|---|---|
| 1 | **Identity + Health** | answers on CAN; detected model; firmware; Pro license; battery; temp sensor; active faults; **fault history** | not found · wrong model · firmware not this season's (`ExpectedFirmwareYear`) · battery < 10.5 V · hardware fault · history of over-temp / hardware faults (warn) | Is this the motor we think, is it FRC-ready (season firmware), has it been abused before? |
| 2 | **Encoder + Direction** | +2 V turns it forward, −2 V backward; encoder position and velocity agree | doesn't turn · wrong direction · encoder disagrees > 15% | Basic function: windings, commutation, sensor |
| 3 | **Free Speed + Current** | speed at 10 V vs **the motor's own spec**; current with no load; forward vs reverse; smoothness | < 80% of spec (fail) / < 90% (warn) · free current > 5 A (fail) / > 3 A (warn) · direction differs > 5% · speed ripple > 3% | Dragging bearing, rubbing rotor, bent shaft, damaged motor |
| 4 | **Speed Ramp (kS, kV)** | volts vs speed from 1.5 V to 10 V: friction (kS), kV vs spec, straight line | kS > 0.35 V · kV > 10% off spec · R² < 0.995 | Friction; magnet / winding problems. **kS and kV are good starting gains** |
| 5 | **Spin-up Time** | time from stop to 90% speed | > 0.5 s, or never | Drag / weak motor |
| 6 | **Coast-down** | spin up, let go: how long it keeps spinning | stops in < 1 s (warn) | Bearing friction. **Compare with a known-good motor of the same model** and adjust `CoastDownWarnS` |
| 7 | **Brake Stop** | brake mode stops it | > 0.5 s (warn), > 5 s (fail) | Brake mode works |
| 8 | **Current Limit** | sets a 20 A limit and accelerates hard: current must stay at the limit; supply voltage drop | current > limit + 20% (fail) · voltage drop > 0.8 V (warn) | Firmware current limiting works · bad power wires / connectors / breaker |
| 9 | **Velocity Control** | closed-loop speed at half speed | error > 3% (warn) / > 9% (fail) | Speed control is accurate |
| 10 | **Position Control** | 0 → 10 → 0 rotations, three times | doesn't settle in 3 s · error > 0.2 rot (fail) | Encoder + position control are accurate and repeatable |
| 11 | **Endurance + Thermal** | runs 3 min at 8 V: temperature rise, speed drift, CAN dropouts | rise > 20 °C (warn) / > 35 °C (fail) · drift > 3% · any CAN dropout (fail) | Overheats with no load = internal friction / winding fault · loose CAN connector |
| 12 | **Fault Review** | every fault that happened during the whole run | hardware / over-temp (fail) · undervoltage, brownout, **reboot during test** (warn) | Power wiring problems show up here (current-limit faults from step 8 are expected and ignored) |

"FRC compatible" in practice means: it's a supported motor, it's on the **current season's firmware**
(step 1), it responds correctly on CAN, and it meets its own spec (steps 2–12).

**The limits are starting values.** After testing a few known-good motors, adjust them under
`Preferences → MotorValidation → Limits` so they match what good motors on your bench really do.

---

## 6. The report

Saved on the roboRIO (on the **USB stick** if one is plugged in, else the roboRIO's own storage):

| File | Content |
|---|---|
| `motor_reports/<label>_<date>_<time>.txt` | Full report: identity, every step's verdict and every number |
| `motor_reports/summary.csv` | **One row per motor tested**: date, label, CAN ID, model, firmware, result, free speed %, kS, kV. Opens in Excel |

`MotorValidation/Report File` in Elastic shows the exact path.

Getting the files to the laptop: **easiest is the Elastic "QC Files" tab**. Click in the top box,
press Ctrl+A, Ctrl+C, paste into Windows PowerShell, press Enter (password: just press Enter again).
The command, with the laptop on the roboRIO's USB port:
```
scp -r lvuser@172.22.11.2:/home/lvuser/motor_reports $HOME\Downloads\
```
Other ways:
- **USB stick:** take it out of the roboRIO and open `motor_reports/` on the laptop.
- **Over the network:** connect with WinSCP or FileZilla (SFTP) to `roboRIO-TEAM-frc.local`,
  user `lvuser`, no password, folder `/home/lvuser/motor_reports`.
- Everything is also in the robot **log** (`.wpilog`, AdvantageScope): `[STEP]` and `[REPORT]` lines in
  `messages`, and all live values under `MotorValidation/...`.

Example:
```
MOTOR VALIDATION REPORT
Motor label     : Kraken #7
Detected model  : Kraken X60
Firmware        : 26.3.0.0
OVERALL: READY TO MOUNT - all checks passed

 1. 01 Identity + Health         PASS     Kraken X60, firmware 26.3.0.0, healthy
 3. 03 Free Speed + Current      PASS     5028 RPM = 99% of spec, 1.4 A free, smooth
 4. 04 Speed Ramp (kS, kV)       PASS     kS 0.120 V, kV 0.1193 V/rps (+1.0% vs spec)
 ...
```

---

## 7. Trying it on a laptop (simulation)

**WPILib: Simulate Robot Code** runs the whole procedure against a simulated Kraken X60. It's useful to learn
the buttons. Two things only happen in simulation: Coast-down always warns (the simulator can't model a freely
coasting motor), and there is no real temperature rise.
