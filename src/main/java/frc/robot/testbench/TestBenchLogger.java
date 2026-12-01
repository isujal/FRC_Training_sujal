package frc.robot.testbench;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusCode;

import edu.wpi.first.hal.can.CANStatus;
import edu.wpi.first.util.datalog.DataLog;
import edu.wpi.first.util.datalog.StringLogEntry;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.WPILibVersion;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;

import java.io.InputStream;
import java.util.List;
import java.util.Properties;

/**
 * Everything about LOGGING for the test bench, in one place.
 *
 * <p>One .wpilog file per robot boot, opened in AdvantageScope. It contains:
 * <ul>
 *   <li><b>NT:/SmartDashboard/TestBench/...</b> every live value (all motors, tests, results, robot health)</li>
 *   <li><b>NT:/Preferences/...</b>               every tunable, so every change you make in Elastic is in the log</li>
 *   <li><b>/Metadata/...</b>                     git commit / branch, build time, versions, roboRIO, every mechanism's config</li>
 *   <li><b>messages</b>                          events: [TEST] [TUNE] [CMD] [FAULT] [MODE] [CAN] [SELECT] [LOG]</li>
 *   <li><b>console</b>                           everything printed to the console (same as the Driver Station / RioLog)</li>
 *   <li><b>DS: / DriverStation/...</b>           enable/disable, mode, joysticks (every button / axis)</li>
 * </ul>
 * Optional: CTRE "hoot" log (every motor signal at full speed) with the Elastic buttons
 * TestBench/Logging/CTRE Hoot Start / Stop.
 */
public final class TestBenchLogger {

    /** true if a REV PDH / CTRE PDP is on the CAN bus: logs every breaker channel's current. */
    private static final boolean kLogPowerDistribution = false;

    private List<CANBus> canivores = List.of();
    private DataLog log;

    private String lastMode = "";
    private double lastLoopTime = Double.NaN;
    private int slowLoops = 0;

    // ── Start-up ───────────────────────────────────────────────────────────────

    /** Step 1: call FIRST at boot, before the mechanisms are created, so nothing is missed. */
    public void start() {
        // .wpilog file: on a USB stick in the roboRIO if one is plugged in, else /home/lvuser/logs.
        DataLogManager.start();
        DataLogManager.logNetworkTables(true);  // every dashboard value + every tunable
        DataLogManager.logConsoleOutput(true);  // everything printed to the console
        log = DataLogManager.getLog();
        DriverStation.startDataLog(log, true);  // enable/disable, mode, all joystick buttons + axes

        writeBuildMetadata();
        logCommandEvents();

        if (kLogPowerDistribution) {
            SmartDashboard.putData("TestBench/PDH", new PowerDistribution());
        }

        SmartDashboard.putString("TestBench/Logging/Log Folder", DataLogManager.getLogDir());
        SmartDashboard.putString("TestBench/Logging/CTRE Hoot", "off");
        SmartDashboard.putData("TestBench/Logging/CTRE Hoot Start", Commands.runOnce(() -> hoot(true))
                .ignoringDisable(true).withName("Hoot Start"));
        SmartDashboard.putData("TestBench/Logging/CTRE Hoot Stop", Commands.runOnce(() -> hoot(false))
                .ignoringDisable(true).withName("Hoot Stop"));
        SmartDashboard.putData("TestBench/Logging/Mark Event", Commands.runOnce(
                () -> event("[MARK] ---- marker pressed in Elastic ----")).ignoringDisable(true).withName("Mark"));

        event("[LOG] Test bench logging started. Log folder: " + DataLogManager.getLogDir());
    }

    /** Step 2: once the mechanisms exist. canivores = CANivore buses to watch (empty if none). */
    public void addMechanisms(List<TestMechanism> mechanisms, List<CANBus> canivores) {
        this.canivores = canivores;
        StringBuilder names = new StringBuilder();
        for (TestMechanism m : mechanisms) {
            if (names.length() > 0) names.append(", ");
            names.append(m.getName());
            metadata("Mechanisms/" + m.getName(), m.describe());
        }
        metadata("MechanismList", names.toString());
    }

    /** Facts about this build / robot, written once. AdvantageScope: sidebar "Metadata" + the Metadata tab. */
    private void writeBuildMetadata() {
        Properties build = new Properties();
        try (InputStream in = TestBenchLogger.class.getResourceAsStream("/buildinfo.properties")) {
            if (in != null) build.load(in);
        } catch (Exception e) {
            // no build info: values below show "unknown"
        }
        metadata("RobotMode", "TEST BENCH (Constants.kTestBenchMode = true)");
        metadata("GitSHA", build.getProperty("GitSHA", "unknown"));
        metadata("GitBranch", build.getProperty("GitBranch", "unknown"));
        metadata("GitUncommittedChanges", build.getProperty("GitDirty", "unknown"));
        metadata("BuildDate", build.getProperty("BuildDate", "unknown"));
        metadata("BuildUser", build.getProperty("BuildUser", "unknown"));
        metadata("WPILibVersion", WPILibVersion.Version);
        metadata("JavaVersion", System.getProperty("java.version"));
        metadata("TeamNumber", String.valueOf(RobotController.getTeamNumber()));
        metadata("RoboRIOSerial", RobotController.getSerialNumber());
        metadata("RoboRIOComments", RobotController.getComments());
    }

    /** Writes one metadata value to the log file (/Metadata/...) and to the dashboard. */
    public void metadata(String key, String value) {
        new StringLogEntry(log, "/Metadata/" + key).append(value);
        SmartDashboard.putString("TestBench/Metadata/" + key, value);
    }

    /**
     * Every command start / end / cancel goes into the log as an event. Skipped: the "Idle" defaults and
     * commands that move nothing (button plumbing); E-stop and mechanism switches have their own events.
     */
    private void logCommandEvents() {
        CommandScheduler s = CommandScheduler.getInstance();
        s.onCommandInitialize(c -> commandEvent("START ", c));
        s.onCommandFinish(c -> commandEvent("END   ", c));
        s.onCommandInterrupt(c -> commandEvent("CANCEL", c));
    }

    private void commandEvent(String what, Command c) {
        if (c.getName().equals("Idle") || c.getRequirements().isEmpty()) return;
        StringBuilder who = new StringBuilder();
        c.getRequirements().forEach(r -> who.append(r instanceof TestMechanism m ? m.getName() : r.getName()).append(' '));
        event("[CMD] " + what + " " + c.getName() + (who.length() > 0 ? "  (" + who.toString().trim() + ")" : ""));
    }

    /** One line in the log's "messages" (and the console). Use it for anything that HAPPENS. */
    public static void event(String text) {
        DataLogManager.log(text);
    }

    // ── CTRE hoot log ──────────────────────────────────────────────────────────

    private void hoot(boolean on) {
        StatusCode code = on ? SignalLogger.start() : SignalLogger.stop();
        SmartDashboard.putString("TestBench/Logging/CTRE Hoot", (on ? "recording" : "off") + " (" + code + ")");
        event("[LOG] CTRE hoot log " + (on ? "STARTED" : "STOPPED") + ": " + code);
    }

    // ── Every loop ─────────────────────────────────────────────────────────────

    public void periodic() {
        double now = Timer.getFPGATimestamp();
        if (!Double.isNaN(lastLoopTime)) {
            SmartDashboard.putNumber("TestBench/Robot/Loop Time ms", (now - lastLoopTime) * 1000.0);
        }
        lastLoopTime = now;

        // Robot mode: logged as an event every time it changes.
        String mode = DriverStation.isDisabled() ? "DISABLED"
                : DriverStation.isAutonomous() ? "AUTO ENABLED"
                : DriverStation.isTest() ? "TEST ENABLED" : "TELEOP ENABLED";
        if (!mode.equals(lastMode)) {
            event("[MODE] " + mode);
            lastMode = mode;
        }
        SmartDashboard.putString("TestBench/Robot/Mode", mode);
        SmartDashboard.putBoolean("TestBench/Robot/DS Attached", DriverStation.isDSAttached());
        SmartDashboard.putBoolean("TestBench/Robot/FMS Attached", DriverStation.isFMSAttached());

        // Power / roboRIO health.
        SmartDashboard.putNumber("TestBench/Robot/Battery V", RobotController.getBatteryVoltage());
        SmartDashboard.putBoolean("TestBench/Robot/Browned Out", RobotController.isBrownedOut());
        SmartDashboard.putNumber("TestBench/Robot/roboRIO Input Current A", RobotController.getInputCurrent());
        SmartDashboard.putNumber("TestBench/Robot/roboRIO CPU Temp C", RobotController.getCPUTemp());
        SmartDashboard.putNumber("TestBench/Robot/Comms Disable Count", RobotController.getCommsDisableCount());

        // roboRIO CAN bus health (high utilization / errors = wiring or termination problems).
        CANStatus can = RobotController.getCANStatus();
        SmartDashboard.putNumber("TestBench/Robot/CAN rio/Utilization %", can.percentBusUtilization * 100.0);
        SmartDashboard.putNumber("TestBench/Robot/CAN rio/Bus Off Count", can.busOffCount);
        SmartDashboard.putNumber("TestBench/Robot/CAN rio/TX Full Count", can.txFullCount);
        SmartDashboard.putNumber("TestBench/Robot/CAN rio/RX Errors", can.receiveErrorCount);
        SmartDashboard.putNumber("TestBench/Robot/CAN rio/TX Errors", can.transmitErrorCount);

        // Slow things, every 0.5 s.
        if (++slowLoops >= 25) {
            slowLoops = 0;
            for (CANBus bus : canivores) {
                CANBus.CANBusStatus st = bus.getStatus();
                String p = "TestBench/Robot/CAN " + bus.getName() + "/";
                SmartDashboard.putNumber(p + "Utilization %", st.BusUtilization * 100.0);
                SmartDashboard.putNumber(p + "Bus Off Count", st.BusOffCount);
                SmartDashboard.putNumber(p + "TX Full Count", st.TxFullCount);
                SmartDashboard.putNumber(p + "RX Errors", st.REC);
                SmartDashboard.putNumber(p + "TX Errors", st.TEC);
                SmartDashboard.putString(p + "Status", st.Status.toString());
            }
        }

        // Every tunable you change in Elastic -> one [TUNE] event (old -> new).
        TunableNumber.logChanges();
    }
}
