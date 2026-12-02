package frc.robot.motorvalidation;

import edu.wpi.first.net.WebServer;
import edu.wpi.first.util.datalog.StringLogEntry;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.WPILibVersion;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import java.io.InputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;
import java.util.Set;

/**
 * The robot when Constants.kMotorValidationMode = true: a bench QC station for ONE motor at a time.
 *
 * <pre>
 *  1. Clamp the motor down, nothing on the shaft. Wire power (breaker!) + CAN.
 *  2. Elastic: set Preferences/MotorValidation/CAN ID (+ CAN Bus, Motor Label), pick Expected Motor.
 *  3. Enable (Teleop) -> click "Run Full Validation" (or press A on controller port 0).
 *  4. Read MotorValidation/Overall: READY TO MOUNT / CHECK / REJECT. Report saved to motor_reports/.
 *
 *  Controller port 0:  A = run full validation,  B = STOP,  X = identify (wiggle the shaft)
 *
 *  Reports -> laptop (Windows PowerShell, laptop on the roboRIO's USB port, password = press Enter):
 *    scp -r lvuser@172.22.11.2:/home/lvuser/motor_reports $HOME\Downloads\
 *  Elastic "QC Files" tab shows this (and the Wi-Fi / last-report versions) ready to copy.
 * </pre>
 * Disabling the robot also stops everything immediately.
 */
public class MotorValidationContainer {

    private static final String P = "MotorValidation/";

    /** Every step requires this, so two things can never drive the motor at the same time. */
    private final SubsystemBase lock = new SubsystemBase("Motor Validation") {};
    private final ValidationReport report = new ValidationReport();
    private final SendableChooser<String> expectedModel = new SendableChooser<>();
    private final ValidationSteps steps;
    private final CommandXboxController controller = new CommandXboxController(0);

    private final Tunable tempCutoffC = new Tunable("Settings/SafetyTempCutoffC", 75.0);
    private MotorUnderTest motor;
    private double stallSince = Double.NaN, disconnectedSince = Double.NaN;

    public MotorValidationContainer() {
        startLogging();

        // Lets Elastic load the ready-made layout: File > Download From Robot (src/main/deploy/elastic-layout.json).
        WebServer.start(5800, Filesystem.getDeployDirectory().getPath());

        Preferences.initDouble(P + "CAN ID", 1);
        Preferences.initString(P + "CAN Bus", "rio");
        Preferences.initString(P + "Motor Label", "");
        motor = new MotorUnderTest(canId(), canBus());

        expectedModel.setDefaultOption("Any (just report it)", "Any");
        for (String model : List.of("Kraken X60", "Kraken X44", "Falcon 500", "Minion")) {
            expectedModel.addOption(model, model);
        }
        SmartDashboard.putData(P + "Expected Motor", expectedModel);

        steps = new ValidationSteps(report, lock, () -> {
            String s = expectedModel.getSelected();
            return s == null ? "Any" : s;
        });

        SmartDashboard.putData(P + "Run Full Validation", fullValidation());
        SmartDashboard.putData(P + "STOP", stopCommand());
        SmartDashboard.putData(P + "Identify (wiggle shaft)", identifyCommand());
        SmartDashboard.putData(P + "Clear Motor Sticky Faults",
                Commands.runOnce(() -> motor.clearStickyFaults()).ignoringDisable(true).withName("Clear"));
        for (ValidationSteps.NamedStep s : steps.all()) {
            // Single steps, for re-running one check. They do not write a report file.
            SmartDashboard.putData(P + "Single Steps/" + s.name(),
                    Commands.defer(() -> s.factory().create(motor), Set.of(lock)).withName(s.name()));
        }
        SmartDashboard.putString(P + "Overall", "not run yet");
        SmartDashboard.putString(P + "Now Running", "-");
        SmartDashboard.putString(P + "Last Safety Stop", "none");
        SmartDashboard.putNumber(P + "Step Time Left s", 0);
        SmartDashboard.putString(P + "Report Folder", ValidationReport.reportDir().getPath());

        controller.a().onTrue(fullValidation());
        controller.b().onTrue(stopCommand());
        controller.x().onTrue(identifyCommand());

        DataLogManager.log("[VALIDATION] Motor validation station ready.");
    }

    // ── Commands ───────────────────────────────────────────────────────────────

    /** Every step in order, then the report. Built fresh each time (for the motor currently selected). */
    private Command fullValidation() {
        return Commands.defer(() -> {
            MotorUnderTest m = motor;
            String label = Preferences.getString(P + "Motor Label", "");
            report.begin(label, m);
            List<Command> all = new ArrayList<>();
            for (ValidationSteps.NamedStep s : steps.all()) all.add(s.factory().create(m));
            return Commands.sequence(all.toArray(new Command[0]))
                    .finallyDo(() -> report.finish(m));
        }, Set.of(lock)).withName("Full Validation");
    }

    private Command stopCommand() {
        // Requires the lock, so it interrupts whatever is running. The step leaves the motor coasting.
        return lock.runOnce(() -> motor.coast()).ignoringDisable(true).withName("STOP");
    }

    /** Short back-and-forth wiggle so you can see WHICH motor is under test. */
    private Command identifyCommand() {
        return Commands.sequence(
                lock.run(() -> motor.volts(1.5)).withTimeout(0.25),
                lock.run(() -> motor.volts(-1.5)).withTimeout(0.25),
                lock.run(() -> motor.volts(1.5)).withTimeout(0.25),
                lock.run(() -> motor.volts(-1.5)).withTimeout(0.25))
            .finallyDo(() -> motor.coast())
            .withName("Identify");
    }

    // ── Every loop (called from Robot.robotPeriodic) ───────────────────────────

    public void periodic() {
        boolean running = lock.getCurrentCommand() != null;

        // Changed the CAN ID / bus in Elastic? Switch to that motor (only while nothing is running).
        if (!running && (canId() != motor.canId || !canBus().equals(motor.canBus))) {
            motor.coast();
            motor = new MotorUnderTest(canId(), canBus());
            DataLogManager.log("[VALIDATION] Now testing CAN ID " + motor.canId + " on '" + motor.canBus + "'");
        }

        motor.refresh();
        if (running) safetyCheck();
        publishLive(running);
        publishCopyCommands();
    }

    public void simulationPeriodic() {
        motor.simulationPeriodic();
    }

    /** Stops everything if the motor overheats, stalls (shaft blocked?) or drops off the CAN bus. */
    private void safetyCheck() {
        double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
        String reason = null;
        if (motor.tempC() > tempCutoffC.get()) {
            reason = String.format("motor temperature %.0f C", motor.tempC());
        }
        boolean stalled = motor.statorA() > 40 && Math.abs(motor.rpm()) < 30 && Math.abs(motor.appliedVolts()) > 1;
        if (stalled) {
            if (Double.isNaN(stallSince)) stallSince = now;
            if (now - stallSince > 1.0) reason = "shaft not turning with high current (blocked?)";
        } else {
            stallSince = Double.NaN;
        }
        if (!motor.isConnected()) {
            if (Double.isNaN(disconnectedSince)) disconnectedSince = now;
            if (now - disconnectedSince > 0.5) reason = "motor stopped answering on CAN";
        } else {
            disconnectedSince = Double.NaN;
        }
        if (reason != null) {
            DriverStation.reportWarning("[SAFETY] Motor validation stopped: " + reason, false);
            DataLogManager.log("[SAFETY] Motor validation stopped: " + reason);
            SmartDashboard.putString(P + "Last Safety Stop", reason);
            CommandScheduler.getInstance().cancel(lock.getCurrentCommand());
            motor.coast();
        }
    }

    private void publishLive(boolean running) {
        String l = P + "Live/";
        SmartDashboard.putBoolean(l + "Test Running", running);
        SmartDashboard.putBoolean(l + "Connected", motor.isConnected());
        SmartDashboard.putString(l + "Motor", "CAN " + motor.canId + " '" + motor.canBus + "' - " + motor.model()
                + ", fw " + motor.firmware());
        SmartDashboard.putBoolean(l + "Pro Licensed", motor.isProLicensed());
        SmartDashboard.putNumber(l + "Speed RPM", motor.rpm());
        SmartDashboard.putNumber(l + "Position rot", motor.positionRot());
        SmartDashboard.putNumber(l + "Applied Volts", motor.appliedVolts());
        SmartDashboard.putNumber(l + "Supply Volts", motor.supplyVolts());
        SmartDashboard.putNumber(l + "Stator A", motor.statorA());
        SmartDashboard.putNumber(l + "Supply A", motor.supplyA());
        SmartDashboard.putNumber(l + "Motor Temp C", motor.tempC());
        SmartDashboard.putNumber(l + "CPU Temp C", motor.cpuTempC());
        SmartDashboard.putString(l + "Faults", motor.faults(false));
        SmartDashboard.putString(l + "Sticky Faults", motor.faults(true));
        SmartDashboard.putNumber(l + "Battery V", RobotController.getBatteryVoltage());
    }

    /**
     * Ready-to-paste PowerShell commands that copy the reports to the laptop's Downloads folder.
     * In Elastic: click into the box, Ctrl+A, Ctrl+C, then paste into PowerShell. Password = press Enter.
     */
    private void publishCopyCommands() {
        String folder = ValidationReport.reportDir().getPath();
        int team = RobotController.getTeamNumber();
        String wifiIp = "10." + (team / 100) + "." + (team % 100) + ".2";
        String f = P + "Files/";
        SmartDashboard.putString(f + "Copy ALL reports (USB cable)",
                "scp -r lvuser@172.22.11.2:" + folder + " $HOME\\Downloads\\");
        SmartDashboard.putString(f + "Copy ALL reports (Wi-Fi)",
                "scp -r lvuser@" + wifiIp + ":" + folder + " $HOME\\Downloads\\");
        SmartDashboard.putString(f + "Copy LAST report (USB cable)", report.lastReportPath.isEmpty()
                ? "(run a full validation first)"
                : "scp lvuser@172.22.11.2:" + report.lastReportPath + " $HOME\\Downloads\\");
    }

    private int canId() {
        return (int) Preferences.getDouble(P + "CAN ID", 1);
    }

    private String canBus() {
        String b = Preferences.getString(P + "CAN Bus", "rio").trim();
        return b.isEmpty() ? "rio" : b;
    }

    // ── Logging ────────────────────────────────────────────────────────────────

    /** One .wpilog per boot (USB stick if present): every value above, all events, console, DS data. */
    private void startLogging() {
        DataLogManager.start();
        DataLogManager.logNetworkTables(true);
        DataLogManager.logConsoleOutput(true);
        DriverStation.startDataLog(DataLogManager.getLog(), true);

        Properties build = new Properties();
        try (InputStream in = MotorValidationContainer.class.getResourceAsStream("/buildinfo.properties")) {
            if (in != null) build.load(in);
        } catch (Exception e) {
            // no build info -> "unknown"
        }
        metadata("RobotMode", "MOTOR VALIDATION (Constants.kMotorValidationMode = true)");
        metadata("GitSHA", build.getProperty("GitSHA", "unknown"));
        metadata("GitBranch", build.getProperty("GitBranch", "unknown"));
        metadata("GitUncommittedChanges", build.getProperty("GitDirty", "unknown"));
        metadata("BuildDate", build.getProperty("BuildDate", "unknown"));
        metadata("WPILibVersion", WPILibVersion.Version);
        metadata("RoboRIOSerial", RobotController.getSerialNumber());
    }

    private static void metadata(String key, String value) {
        new StringLogEntry(DataLogManager.getLog(), "/Metadata/" + key).append(value);
        SmartDashboard.putString(P + "Metadata/" + key, value);
    }
}
