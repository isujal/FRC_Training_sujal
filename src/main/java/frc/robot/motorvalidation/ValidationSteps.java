package frc.robot.motorvalidation;

import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.motorvalidation.ValidationReport.Verdict;

import java.util.List;
import java.util.function.Supplier;

/**
 * The QC procedure: 12 steps, run in this order by "Run Full Validation".
 *
 * <pre>
 *  #  Step                    Checks                                                          Critical
 *  1  Identity + Health       answers on CAN, model, season firmware, battery, temp sensor,      yes
 *                             hardware faults, fault history
 *  2  Encoder + Direction     + volts turns it +, - volts turns it -, encoder counts agree       yes
 *  3  Free Speed + Current    speed vs the motor's own spec, free current (drag), forward vs
 *                             reverse symmetry, smoothness (bearing / shaft)
 *  4  Speed Ramp (kS, kV)     friction voltage, volts-per-speed vs spec, linearity
 *  5  Spin-up Time            time to 90% speed (drag, weak motor)
 *  6  Coast-down              how long it spins on its own (bearing friction)
 *  7  Brake Stop              brake mode really stops it
 *  8  Current Limit           firmware current limit holds; power-wiring voltage drop
 *  9  Velocity Control        closed-loop speed is accurate
 * 10  Position Control        closed-loop position is accurate and repeatable (encoder)
 * 11  Endurance + Thermal     runs N minutes: temperature rise, speed drift, CAN dropouts
 * 12  Fault Review            any fault that happened during the whole run
 * </pre>
 *
 * Every setting / limit is in Elastic under Preferences/MotorValidation/Settings/... and .../Limits/...
 * The motor must be CLAMPED DOWN with NOTHING on the shaft (it spins up to ~5000 RPM).
 */
final class ValidationSteps {

    /** A step that can be built for a given motor. */
    interface StepFactory {
        ValidationStep create(MotorUnderTest m);
    }

    record NamedStep(String name, StepFactory factory) {}

    private final ValidationReport report;
    private final Subsystem lock;
    private final Supplier<String> expectedModel;

    // ── Settings ──
    private final Tunable testVolts = new Tunable("Settings/TestVolts", 10.0);
    private final Tunable maxVolts = new Tunable("Settings/MaxVolts", 12.0);
    private final Tunable statorLimitA = new Tunable("Settings/StatorLimitA", 60.0);
    private final Tunable supplyLimitA = new Tunable("Settings/SupplyLimitA", 40.0);
    private final Tunable expectedFirmwareMajor = new Tunable("Settings/ExpectedFirmwareYear (26 = 2026)", 26.0);
    private final Tunable currentLimitTestA = new Tunable("Settings/CurrentLimitTestA", 20.0);
    private final Tunable enduranceMinutes = new Tunable("Settings/EnduranceMinutes (0 = skip)", 3.0);
    private final Tunable enduranceVolts = new Tunable("Settings/EnduranceVolts", 8.0);

    // ── Pass / fail limits ──
    private final Tunable batteryWarnV = new Tunable("Limits/BatteryWarnV", 11.5);
    private final Tunable batteryFailV = new Tunable("Limits/BatteryFailV", 10.5);
    private final Tunable freeSpeedWarnPct = new Tunable("Limits/FreeSpeedWarnPct", 90.0);
    private final Tunable freeSpeedFailPct = new Tunable("Limits/FreeSpeedFailPct", 80.0);
    private final Tunable freeCurrentWarnA = new Tunable("Limits/FreeCurrentWarnA", 3.0);
    private final Tunable freeCurrentFailA = new Tunable("Limits/FreeCurrentFailA", 5.0);
    private final Tunable symmetryWarnPct = new Tunable("Limits/SymmetryWarnPct", 5.0);
    private final Tunable rippleWarnPct = new Tunable("Limits/SpeedRippleWarnPct", 3.0);
    private final Tunable ksWarnV = new Tunable("Limits/KsWarnV", 0.35);
    private final Tunable kvWarnPct = new Tunable("Limits/KvVsSpecWarnPct", 10.0);
    private final Tunable linearityMinR2 = new Tunable("Limits/LinearityMinR2", 0.995);
    private final Tunable spinUpWarnS = new Tunable("Limits/SpinUpWarnS", 0.5);
    private final Tunable coastDownWarnS = new Tunable("Limits/CoastDownWarnS", 1.0);
    private final Tunable brakeStopWarnS = new Tunable("Limits/BrakeStopWarnS", 0.5);
    private final Tunable currentLimitTolPct = new Tunable("Limits/CurrentLimitTolPct", 20.0);
    private final Tunable wiringDropWarnV = new Tunable("Limits/WiringDropWarnV", 0.8);
    private final Tunable velocityErrWarnPct = new Tunable("Limits/VelocityErrWarnPct", 3.0);
    private final Tunable positionErrWarnRot = new Tunable("Limits/PositionErrWarnRot", 0.05);
    private final Tunable tempRiseWarnC = new Tunable("Limits/TempRiseWarnC", 20.0);
    private final Tunable tempRiseFailC = new Tunable("Limits/TempRiseFailC", 35.0);
    private final Tunable speedDriftWarnPct = new Tunable("Limits/SpeedDriftWarnPct", 3.0);

    ValidationSteps(ValidationReport report, Subsystem lock, Supplier<String> expectedModel) {
        this.report = report;
        this.lock = lock;
        this.expectedModel = expectedModel;
    }

    /** All steps, in the order a full validation runs them. */
    List<NamedStep> all() {
        return List.of(
            new NamedStep("01 Identity + Health", this::identity),
            new NamedStep("02 Encoder + Direction", this::encoderDirection),
            new NamedStep("03 Free Speed + Current", this::freeSpeed),
            new NamedStep("04 Speed Ramp (kS, kV)", this::speedRamp),
            new NamedStep("05 Spin-up Time", this::spinUp),
            new NamedStep("06 Coast-down", this::coastDown),
            new NamedStep("07 Brake Stop", this::brakeStop),
            new NamedStep("08 Current Limit", this::currentLimit),
            new NamedStep("09 Velocity Control", this::velocityControl),
            new NamedStep("10 Position Control", this::positionControl),
            new NamedStep("11 Endurance + Thermal", this::endurance),
            new NamedStep("12 Fault Review", this::faultReview));
    }

    private void openLoop(MotorUnderTest m) {
        m.configureOpenLoop(maxVolts.get(), statorLimitA.get(), supplyLimitA.get());
    }

    private double testV() {
        return Math.min(testVolts.get(), maxVolts.get());
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 1. Is it there, is it what we think, is its firmware right, is it healthy?
    private ValidationStep identity(MotorUnderTest m) {
        return new ValidationStep("01 Identity + Health", true, m, report, lock) {
            @Override protected void start() {
                openLoop(m);
                m.coast();
            }

            @Override protected boolean loop(double t) {
                // Give the device time to answer, and all its status signals time to arrive.
                return (t > 1.0 && m.isConnected() && !m.firmware().equals("unknown")) || t > 3.0;
            }

            @Override protected Verdict evaluate() {
                if (!m.isConnected()) {
                    fail("no motor answered on CAN ID " + m.canId + " bus '" + m.canBus
                            + "'. Check the ID in Phoenix Tuner X, CAN wiring and power");
                    return judged("");
                }
                text("Detected model", m.model());
                text("Firmware", m.firmware());
                text("Phoenix Pro", m.isProLicensed() ? "licensed" : "not licensed");
                number("Spec free speed at 12 V", m.specFreeRpm(12.0), "RPM");
                number("Spec stall current", m.stallCurrentA(), "A");
                number("Supply voltage", m.supplyVolts(), "V");
                number("Motor temp", m.tempC(), "C");
                number("CPU temp", m.cpuTempC(), "C");

                String expected = expectedModel.get();
                if (!expected.startsWith("Any") && !expected.equals(m.model())) {
                    fail("expected a " + expected + " but the controller reports a " + m.model());
                }
                if (m.model().equals("Unknown")) warn("motor model not detected");
                int fw = m.firmwareMajor(), want = (int) expectedFirmwareMajor.get();
                if (fw != want) {
                    fail("firmware " + m.firmware() + " is not the 20" + want
                            + " season firmware. Update it with Phoenix Tuner X");
                }
                if (m.supplyVolts() < batteryFailV.get()) {
                    fail(String.format("supply %.1f V: battery too low for valid results", m.supplyVolts()));
                } else if (m.supplyVolts() < batteryWarnV.get()) {
                    warn(String.format("supply %.1f V: charge the battery for accurate results", m.supplyVolts()));
                }
                if (m.tempC() < 5 || m.tempC() > 45) {
                    warn(String.format("start temperature %.0f C is unusual: sensor fault, or still hot", m.tempC()));
                }
                for (MotorUnderTest.Fault f : m.faultList()) {
                    if (f.hardFail() && f.active().getValueAsDouble() != 0) fail("active fault: " + f.name());
                }
                // Fault HISTORY (since the last clear): tells you what happened to this motor before.
                String history = m.faults(true);
                text("Fault history (sticky)", history);
                for (MotorUnderTest.Fault f : m.faultList()) {
                    if (f.hardFail() && f.sticky().getValueAsDouble() != 0) {
                        warn("has a history of " + f.name() + " - ask where this motor has been");
                    }
                }
                m.clearStickyFaults(); // so step 12 only sees faults that happen during THIS test
                return judged(m.model() + ", firmware " + m.firmware() + ", healthy");
            }
        };
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 2. Does it turn both ways, and does the encoder see it correctly?
    private ValidationStep encoderDirection(MotorUnderTest m) {
        return new ValidationStep("02 Encoder + Direction", true, m, report, lock) {
            static final double V = 2.0;
            double phaseStart, startPos, integrated, lastT;
            double fwdTurns, fwdRps, revTurns, revRps, fwdIntegrated, revIntegrated;
            int phase; // 0 = forward, 1 = pause, 2 = reverse

            @Override protected void start() {
                openLoop(m);
                phase = 0; phaseStart = 0; lastT = 0; integrated = 0;
                startPos = m.positionRot();
            }

            @Override protected boolean loop(double t) {
                double dt = t - lastT;
                lastT = t;
                double inPhase = t - phaseStart;
                switch (phase) {
                    case 0 -> {
                        m.volts(V);
                        integrated += m.rps() * dt;
                        if (inPhase > 1.0) {
                            fwdTurns = m.positionRot() - startPos; fwdRps = m.rps(); fwdIntegrated = integrated;
                            phase = 1; phaseStart = t;
                        }
                    }
                    case 1 -> {
                        m.brake();
                        if (inPhase > 0.7) { phase = 2; phaseStart = t; startPos = m.positionRot(); integrated = 0; }
                    }
                    default -> {
                        m.volts(-V);
                        integrated += m.rps() * dt;
                        if (inPhase > 1.0) {
                            revTurns = m.positionRot() - startPos; revRps = m.rps(); revIntegrated = integrated;
                            return true;
                        }
                    }
                }
                return false;
            }

            @Override protected Verdict evaluate() {
                number("Turns at +2 V (1 s)", fwdTurns, "rot");
                number("Speed at +2 V", fwdRps * 60, "RPM");
                number("Turns at -2 V (1 s)", revTurns, "rot");
                number("Speed at -2 V", revRps * 60, "RPM");
                if (Math.abs(fwdTurns) < 0.5 && Math.abs(revTurns) < 0.5) {
                    fail("motor did not turn at 2 V: shaft blocked, or motor / phase damaged");
                } else {
                    if (fwdTurns <= 0 || fwdRps <= 0) fail("+ volts did not turn it forward: commutation / sensor fault");
                    if (revTurns >= 0 || revRps >= 0) fail("- volts did not turn it backward: commutation / sensor fault");
                }
                // Encoder self-consistency: position change vs velocity added up over time.
                double errF = Math.abs(fwdIntegrated - fwdTurns) / Math.max(0.5, Math.abs(fwdTurns)) * 100;
                double errR = Math.abs(revIntegrated - revTurns) / Math.max(0.5, Math.abs(revTurns)) * 100;
                number("Encoder consistency error", Math.max(errF, errR), "%");
                if (Math.max(errF, errR) > 15) warn("encoder position and velocity disagree: possible sensor fault");
                return judged("turns both ways, encoder consistent");
            }
        };
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 3. The big one: free speed vs spec, free current, symmetry, smoothness.
    private ValidationStep freeSpeed(MotorUnderTest m) {
        return new ValidationStep("03 Free Speed + Current", false, m, report, lock) {
            final Stats rpm = new Stats(), supplyA = new Stats(), statorA = new Stats(), volts = new Stats();
            double fwdRpm, fwdStd, fwdSupplyA, fwdStatorA, fwdVolts, revRpm;
            double phaseStart;
            int phase; // 0 = forward, 1 = stop, 2 = reverse

            @Override protected void start() {
                openLoop(m);
                phase = 0; phaseStart = 0;
                rpm.reset(); supplyA.reset(); statorA.reset(); volts.reset();
            }

            @Override protected boolean loop(double t) {
                double inPhase = t - phaseStart;
                if (phase == 1) {
                    m.brake();
                    if (inPhase > 1.5) { phase = 2; phaseStart = t; rpm.reset(); }
                    return false;
                }
                m.volts(phase == 0 ? testV() : -testV());
                if (inPhase > 1.5) { // measure after it has reached speed
                    rpm.add(m.rpm()); supplyA.add(m.supplyA()); statorA.add(m.statorA()); volts.add(m.appliedVolts());
                }
                if (inPhase > 3.0) {
                    if (phase == 0) {
                        fwdRpm = rpm.mean(); fwdStd = rpm.std(); fwdSupplyA = Math.abs(supplyA.mean());
                        fwdStatorA = Math.abs(statorA.mean()); fwdVolts = volts.mean();
                        phase = 1; phaseStart = t;
                    } else {
                        revRpm = rpm.mean();
                        return true;
                    }
                }
                return false;
            }

            @Override protected Verdict evaluate() {
                double spec = m.specFreeRpm(Math.abs(fwdVolts));
                double pct = spec > 0 ? fwdRpm / spec * 100 : Double.NaN;
                double sym = fwdRpm != 0 ? Math.abs(fwdRpm - Math.abs(revRpm)) / Math.abs(fwdRpm) * 100 : Double.NaN;
                double ripple = fwdRpm != 0 ? fwdStd / Math.abs(fwdRpm) * 100 : Double.NaN;
                report.freeRpmAtTestVolts = fwdRpm;
                number("Applied volts", fwdVolts, "V");
                number("Speed forward", fwdRpm, "RPM");
                number("Speed reverse", revRpm, "RPM");
                number("Spec speed at these volts", spec, "RPM");
                number("Speed % of spec", pct, "%");
                number("Free supply current", fwdSupplyA, "A");
                number("Free stator current", fwdStatorA, "A");
                number("Direction symmetry", sym, "%");
                number("Speed ripple", ripple, "%");
                if (pct < freeSpeedFailPct.get()) fail(String.format("only %.0f%% of spec free speed: damaged / dragging", pct));
                else if (pct < freeSpeedWarnPct.get()) warn(String.format("%.0f%% of spec free speed: some drag", pct));
                if (fwdSupplyA > freeCurrentFailA.get()) fail(String.format("%.1f A with no load: bearing drag / rubbing rotor", fwdSupplyA));
                else if (fwdSupplyA > freeCurrentWarnA.get()) warn(String.format("%.1f A with no load is high", fwdSupplyA));
                if (sym > symmetryWarnPct.get()) warn(String.format("forward and reverse speed differ by %.1f%%", sym));
                if (ripple > rippleWarnPct.get()) warn(String.format("speed ripple %.1f%%: bent shaft / bad bearing / loose rotor", ripple));
                return judged(String.format("%.0f RPM = %.0f%% of spec, %.1f A free, smooth", fwdRpm, pct, fwdSupplyA));
            }
        };
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 4. Volts vs speed: friction (kS), kV vs spec, and how straight the line is.
    private ValidationStep speedRamp(MotorUnderTest m) {
        return new ValidationStep("04 Speed Ramp (kS, kV)", false, m, report, lock) {
            static final double STEP = 1.5, HOLD = 1.0;
            final Stats v = new Stats(), w = new Stats();
            double volts, stepStart, sx, sy, sxx, sxy, syy;
            int n;

            @Override protected void start() {
                openLoop(m);
                volts = STEP; stepStart = 0;
                sx = sy = sxx = sxy = syy = 0; n = 0;
                v.reset(); w.reset();
            }

            @Override protected boolean loop(double t) {
                m.volts(volts);
                double inStep = t - stepStart;
                if (inStep > HOLD - 0.4) { v.add(m.appliedVolts()); w.add(m.rps()); }
                if (inStep >= HOLD) {
                    double x = w.mean(), y = v.mean();
                    number(String.format("Speed at %.1f V", volts), x * 60, "RPM");
                    sx += x; sy += y; sxx += x * x; sxy += x * y; syy += y * y; n++;
                    v.reset(); w.reset();
                    volts += STEP; stepStart = t;
                    return volts > testV() + 1e-6;
                }
                return false;
            }

            @Override protected Verdict evaluate() {
                if (n < 3) { warn("not enough points"); return judged(""); }
                double den = n * sxx - sx * sx;
                double kv = den == 0 ? 0 : (n * sxy - sx * sy) / den;  // volts per rps
                double ksFit = (sy - kv * sx) / n;                      // volts (line fit, can be a hair below 0)
                double ks = Math.max(0.0, ksFit);                       // friction can't be negative: < 0 means ~none
                double r = (n * sxy - sx * sy) / Math.sqrt(Math.max(1e-12, den * (n * syy - sy * sy)));
                double specKv = 60.0 / m.specKvRpmPerVolt();            // volts per rps from spec
                double kvDiff = (kv - specKv) / specKv * 100;
                report.measuredKs = ks;
                report.measuredKv = kv;
                number("Measured kS", ks, "V");
                number("kS line fit (raw)", ksFit, "V");
                number("Measured kV", kv, "V per rps");
                number("Spec kV", specKv, "V per rps");
                number("kV vs spec", kvDiff, "%");
                number("Linearity R^2", r * r, "");
                if (ks > ksWarnV.get()) warn(String.format("needs %.2f V just to turn: high friction", ks));
                if (Math.abs(kvDiff) > kvWarnPct.get()) warn(String.format("kV %.0f%% off spec: magnet / winding problem or drag", kvDiff));
                if (r * r < linearityMinR2.get()) warn(String.format("speed not proportional to volts (R^2 %.4f): drag that varies with speed", r * r));
                return judged(String.format("kS %.3f V, kV %.4f V/rps (%+.1f%% vs spec)", ks, kv, kvDiff));
            }
        };
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 5. How fast does it reach speed from a standstill?
    private ValidationStep spinUp(MotorUnderTest m) {
        return new ValidationStep("05 Spin-up Time", false, m, report, lock) {
            double goStart, finalRpm, t90, peakStator;
            boolean going;

            @Override protected void start() {
                openLoop(m);
                going = false; t90 = Double.NaN; peakStator = 0; finalRpm = 0;
            }

            @Override protected boolean loop(double t) {
                if (!going) { // make sure it is stopped first
                    m.brake();
                    if ((Math.abs(m.rpm()) < 30 && t > 0.5) || t > 4) { going = true; goStart = t; }
                    return false;
                }
                double tg = t - goStart;
                m.volts(testV());
                peakStator = Math.max(peakStator, m.statorA());
                double target = Double.isNaN(report.freeRpmAtTestVolts) ? m.specFreeRpm(testV()) * 0.9 : report.freeRpmAtTestVolts;
                if (Double.isNaN(t90) && m.rpm() >= 0.9 * target) t90 = tg;
                if (tg > 2.0) { finalRpm = m.rpm(); return true; }
                return false;
            }

            @Override protected Verdict evaluate() {
                number("Time to 90% speed", t90, "s");
                number("Peak stator current", peakStator, "A");
                number("Final speed", finalRpm, "RPM");
                if (Double.isNaN(t90)) fail("never reached 90% of its free speed within 2 s");
                else if (t90 > spinUpWarnS.get()) warn(String.format("slow spin-up (%.2f s): drag or weak motor", t90));
                return judged(String.format("90%% speed in %.2f s", t90));
            }
        };
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 6. Spin it up, let go (coast): a healthy motor keeps spinning for a while.
    private ValidationStep coastDown(MotorUnderTest m) {
        return new ValidationStep("06 Coast-down", false, m, report, lock) {
            double startRpm, releaseT, t50, t10;
            boolean released;

            @Override protected void start() {
                openLoop(m);
                released = false; t50 = t10 = Double.NaN;
            }

            @Override protected boolean loop(double t) {
                if (!released) {
                    m.volts(testV());
                    if (t > 2.0) { startRpm = m.rpm(); released = true; releaseT = t; }
                    return false;
                }
                m.coast();
                double tr = t - releaseT;
                if (Double.isNaN(t50) && m.rpm() < 0.5 * startRpm) t50 = tr;
                if (Double.isNaN(t10) && m.rpm() < 0.1 * startRpm) { t10 = tr; return true; }
                return tr > 20.0;
            }

            @Override protected Verdict evaluate() {
                number("Speed when released", startRpm, "RPM");
                number("Time to 50% speed", t50, "s");
                number("Time to 10% speed", t10, "s");
                double stop = Double.isNaN(t10) ? 20.0 : t10;
                if (stop < coastDownWarnS.get()) {
                    warn(String.format("stops in %.2f s when coasting: bearing friction / drag (compare with a known-good motor)", stop));
                }
                return judged(String.format("coasts %.1f s to 10%% speed", stop));
            }
        };
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 7. Spin it up, then brake: must stop quickly.
    private ValidationStep brakeStop(MotorUnderTest m) {
        return new ValidationStep("07 Brake Stop", false, m, report, lock) {
            double startRpm, brakeT, tStop;
            boolean braking;

            @Override protected void start() {
                openLoop(m);
                braking = false; tStop = Double.NaN;
            }

            @Override protected boolean loop(double t) {
                if (!braking) {
                    m.volts(testV());
                    if (t > 2.0) { startRpm = m.rpm(); braking = true; brakeT = t; }
                    return false;
                }
                m.brake();
                double tb = t - brakeT;
                if (m.rpm() < 0.05 * startRpm) { tStop = tb; return true; }
                return tb > 5.0;
            }

            @Override protected Verdict evaluate() {
                number("Speed when braked", startRpm, "RPM");
                number("Time to stop", tStop, "s");
                if (Double.isNaN(tStop)) fail("brake mode did not stop the motor within 5 s");
                else if (tStop > brakeStopWarnS.get()) warn(String.format("brake stop took %.2f s", tStop));
                return judged(String.format("stopped in %.2f s", tStop));
            }
        };
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 8. Set a low stator current limit and accelerate hard: current must stay at the limit.
    //    Also: how much the supply voltage drops at that current (wiring / connector resistance).
    private ValidationStep currentLimit(MotorUnderTest m) {
        return new ValidationStep("08 Current Limit", false, m, report, lock) {
            double limit, peakStator, maxDrop, dropAtA;
            boolean going;
            double goStart;

            @Override protected void start() {
                limit = currentLimitTestA.get();
                m.configureOpenLoop(maxVolts.get(), limit, supplyLimitA.get());
                peakStator = 0; maxDrop = 0; dropAtA = 0; going = false;
            }

            @Override protected boolean loop(double t) {
                if (!going) { // from standstill, so the acceleration current is high
                    m.brake();
                    if ((Math.abs(m.rpm()) < 30 && t > 0.5) || t > 4) { going = true; goStart = t; }
                    return false;
                }
                m.volts(maxVolts.get());
                peakStator = Math.max(peakStator, m.statorA());
                if (m.supplyA() > 5) {
                    double drop = RobotController.getBatteryVoltage() - m.supplyVolts();
                    if (drop > maxDrop) { maxDrop = drop; dropAtA = m.supplyA(); }
                }
                return t - goStart > 1.5;
            }

            @Override protected Verdict evaluate() {
                openLoop(m); // back to the normal limits
                number("Test limit", limit, "A");
                number("Peak stator current", peakStator, "A");
                number("Supply voltage drop", maxDrop, "V");
                number("...at supply current", dropAtA, "A");
                if (peakStator > limit * (1 + currentLimitTolPct.get() / 100)) {
                    fail(String.format("current reached %.0f A with a %.0f A limit: current limiting not working", peakStator, limit));
                } else if (peakStator < limit * 0.5) {
                    warn(String.format("inconclusive: current only reached %.0f A. Lower CurrentLimitTestA and re-run", peakStator));
                }
                if (maxDrop > wiringDropWarnV.get()) {
                    warn(String.format("supply sags %.2f V at %.0f A: check the motor's power wires, connectors and breaker", maxDrop, dropAtA));
                }
                return judged(String.format("held %.0f A limit (peak %.1f A)", limit, peakStator));
            }
        };
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 9. Closed-loop speed: ask for half speed, check it gets there accurately.
    private ValidationStep velocityControl(MotorUnderTest m) {
        return new ValidationStep("09 Velocity Control", false, m, report, lock) {
            double targetRps;
            final Stats err = new Stats();

            @Override protected void start() {
                double kv = Double.isNaN(report.measuredKv) ? 60.0 / m.specKvRpmPerVolt() : report.measuredKv;
                double ks = Double.isNaN(report.measuredKs) ? 0.1 : Math.max(0, report.measuredKs);
                m.configure(maxVolts.get(), statorLimitA.get(), supplyLimitA.get(), 0.1, ks, kv, 0, 0, false);
                targetRps = m.specFreeRpm(12.0) / 60.0 * 0.5;
                err.reset();
            }

            @Override protected boolean loop(double t) {
                m.velocityRps(targetRps);
                if (t > 1.5) err.add((m.rps() - targetRps) / targetRps * 100);
                return t > 3.0;
            }

            @Override protected Verdict evaluate() {
                openLoop(m);
                number("Target", targetRps * 60, "RPM");
                number("Average error", err.mean(), "%");
                number("Error wobble (std)", err.std(), "%");
                double e = Math.abs(err.mean());
                if (e > 3 * velocityErrWarnPct.get()) fail(String.format("speed control off by %.1f%%", e));
                else if (e > velocityErrWarnPct.get()) warn(String.format("speed control off by %.1f%%", e));
                return judged(String.format("holds %.0f RPM within %.1f%%", targetRps * 60, e));
            }
        };
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 10. Closed-loop position: 0 -> 10 rot -> 0, three times. Checks encoder + control accuracy.
    private ValidationStep positionControl(MotorUnderTest m) {
        return new ValidationStep("10 Position Control", false, m, report, lock) {
            static final double[] TARGETS = {10, 0, 10, 0, 10, 0};
            int i;
            double moveStart, worstErr, worstSettle;
            int timeouts;
            Hold settled;

            @Override protected void start() {
                double kv = Double.isNaN(report.measuredKv) ? 60.0 / m.specKvRpmPerVolt() : report.measuredKv;
                double ks = Double.isNaN(report.measuredKs) ? 0.1 : Math.max(0, report.measuredKs);
                m.configure(maxVolts.get(), statorLimitA.get(), supplyLimitA.get(), 4.0, ks, kv, 20, 100, true);
                m.zeroPosition();
                i = 0; moveStart = 0; worstErr = 0; worstSettle = 0; timeouts = 0;
                settled = new Hold(0.25);
            }

            @Override protected boolean loop(double t) {
                double target = TARGETS[i];
                m.positionRot(target);
                double err = Math.abs(m.positionRot() - target);
                boolean ok = settled.update(err < positionErrWarnRot.get(), t);
                if (ok || t - moveStart > 3.0) {
                    if (!ok) timeouts++;
                    worstErr = Math.max(worstErr, err);
                    worstSettle = Math.max(worstSettle, t - moveStart);
                    i++;
                    moveStart = t;
                    settled = new Hold(0.25);
                    return i >= TARGETS.length;
                }
                return false;
            }

            @Override protected Verdict evaluate() {
                openLoop(m);
                number("Moves", TARGETS.length, "");
                number("Worst final error", worstErr, "rot");
                number("Slowest move", worstSettle, "s");
                number("Moves that timed out", timeouts, "");
                if (timeouts > 0) warn(timeouts + " move(s) did not settle within 3 s");
                if (worstErr > 4 * positionErrWarnRot.get()) fail(String.format("position error %.3f rot", worstErr));
                return judged(String.format("6 moves, worst error %.3f rot", worstErr));
            }
        };
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 11. Run for a few minutes: temperature rise, speed drift, CAN dropouts, current.
    private ValidationStep endurance(MotorUnderTest m) {
        return new ValidationStep("11 Endurance + Thermal", false, m, report, lock) {
            double minutes, startTemp, maxTemp;
            final Stats early = new Stats(), late = new Stats(), supplyA = new Stats();
            int dropouts;
            boolean wasConnected;

            @Override protected void start() {
                openLoop(m);
                minutes = Math.max(0, enduranceMinutes.get());
                startTemp = m.tempC(); maxTemp = startTemp;
                early.reset(); late.reset(); supplyA.reset();
                dropouts = 0; wasConnected = true;
            }

            @Override protected boolean loop(double t) {
                double total = minutes * 60;
                if (total <= 0) return true;
                m.volts(Math.min(enduranceVolts.get(), maxVolts.get()));
                maxTemp = Math.max(maxTemp, m.tempC());
                supplyA.add(m.supplyA());
                if (t > 2 && t < 12) early.add(m.rpm());
                if (t > total - 10) late.add(m.rpm());
                boolean c = m.isConnected();
                if (wasConnected && !c) dropouts++;
                wasConnected = c;
                SmartDashboard.putNumber("MotorValidation/Step Time Left s", Math.max(0, total - t));
                return t >= total;
            }

            @Override protected Verdict evaluate() {
                openLoop(m);
                if (minutes <= 0) { note("skipped (EnduranceMinutes = 0)"); return Verdict.SKIPPED; }
                double rise = maxTemp - startTemp;
                double drift = early.n > 0 && late.n > 0 ? (late.mean() - early.mean()) / early.mean() * 100 : Double.NaN;
                number("Duration", minutes, "min");
                number("Start temp", startTemp, "C");
                number("Max temp", maxTemp, "C");
                number("Temp rise", rise, "C");
                number("Average supply current", Math.abs(supplyA.mean()), "A");
                number("Speed drift start->end", drift, "%");
                number("CAN dropouts", dropouts, "");
                if (rise > tempRiseFailC.get()) fail(String.format("heated %.0f C with no load: internal friction / winding fault", rise));
                else if (rise > tempRiseWarnC.get()) warn(String.format("heated %.0f C with no load", rise));
                if (Math.abs(drift) > speedDriftWarnPct.get()) warn(String.format("speed drifted %.1f%% as it warmed up", drift));
                if (dropouts > 0) fail(dropouts + " CAN dropout(s): loose CAN connector or damaged wire");
                return judged(String.format("+%.1f C over %.1f min, speed steady, no dropouts", rise, minutes));
            }
        };
    }

    // ═════════════════════════════════════════════════════════════════════════
    // 12. Faults that happened at any time during this validation (sticky faults since step 1).
    private ValidationStep faultReview(MotorUnderTest m) {
        return new ValidationStep("12 Fault Review", false, m, report, lock) {
            @Override protected void start() {
                m.coast();
            }

            @Override protected boolean loop(double t) {
                return t > 0.5;
            }

            @Override protected Verdict evaluate() {
                text("Faults during test", m.faults(true));
                number("Final motor temp", m.tempC(), "C");
                for (MotorUnderTest.Fault f : m.faultList()) {
                    if (f.sticky().getValueAsDouble() == 0) continue;
                    switch (f.name()) {
                        case "StatorCurrLimit", "SupplyCurrLimit" -> { } // expected: step 8 triggers them on purpose
                        case "Unlicensed" -> warn("a Phoenix Pro feature was requested without a license");
                        case "BootDuringEnable" -> warn("motor REBOOTED during the test: loose power connection");
                        default -> {
                            if (f.hardFail()) fail(f.name() + " fault during the test");
                            else warn(f.name() + " during the test: check battery, breaker and power wiring");
                        }
                    }
                }
                return judged("no faults during the test");
            }
        };
    }
}
