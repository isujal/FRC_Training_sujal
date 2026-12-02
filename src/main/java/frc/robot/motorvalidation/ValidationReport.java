package frc.robot.motorvalidation;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * The result of validating one motor: every step's verdict + numbers, and the overall verdict.
 *
 * <p>At the end of a full run it is:
 * <ul>
 *   <li>shown in Elastic (MotorValidation/Overall, MotorValidation/Results/...)</li>
 *   <li>written as a text report:  motor_reports/&lt;label&gt;_&lt;date&gt;.txt  (USB stick if plugged in)</li>
 *   <li>added as one row to       motor_reports/summary.csv  (one line per motor, opens in Excel)</li>
 *   <li>written into the robot log (AdvantageScope "messages")</li>
 * </ul>
 *
 * <p>GETTING THE REPORTS ONTO YOUR LAPTOP (Windows PowerShell, laptop plugged into the roboRIO by USB;
 * password = just press Enter). Elastic shows these ready to copy on the "QC Files" tab:
 * <pre>
 *   scp -r lvuser@172.22.11.2:/home/lvuser/motor_reports $HOME\Downloads\
 * </pre>
 * Over Wi-Fi use lvuser@10.TE.AM.2 (team 7539 = 10.75.39.2). With a USB stick in the roboRIO the
 * folder is /u/motor_reports instead.
 */
final class ValidationReport {

    enum Verdict { PASS, WARN, FAIL, SKIPPED, ABORTED }

    record StepResult(String step, Verdict verdict, String note, Map<String, String> numbers) {}

    private final List<StepResult> results = new ArrayList<>();
    private boolean criticalFailure = false;
    private String label = "", identity = "";
    private LocalDateTime started = LocalDateTime.now();
    /** Path of the last report file written (for the "copy" command in Elastic), or "" if none yet. */
    String lastReportPath = "";

    // Values measured by one step and used by later steps.
    double measuredKs = Double.NaN;   // volts to start turning
    double measuredKv = Double.NaN;   // volts per rps
    double freeRpmAtTestVolts = Double.NaN;

    /** Start a new report (Run Full Validation). */
    void begin(String motorLabel, MotorUnderTest m) {
        results.clear();
        criticalFailure = false;
        measuredKs = measuredKv = freeRpmAtTestVolts = Double.NaN;
        label = motorLabel.isBlank() ? "CAN" + m.canId : motorLabel.trim();
        started = LocalDateTime.now();
        identity = String.format("CAN ID %d on bus '%s'", m.canId, m.canBus);
        SmartDashboard.putString("MotorValidation/Overall", "RUNNING...");
        SmartDashboard.putString("MotorValidation/Report File", "-");
        for (String key : SmartDashboard.getKeys()) {
            if (key.startsWith("MotorValidation/Results/")) SmartDashboard.putString(key, "-");
        }
        DataLogManager.log("[VALIDATION] ===== START: " + label + " (" + identity + ") =====");
    }

    void add(StepResult r, boolean critical) {
        results.add(r);
        if (critical && r.verdict() == Verdict.FAIL) criticalFailure = true;
        String line = r.verdict() + (r.note().isEmpty() ? "" : " - " + r.note());
        SmartDashboard.putString("MotorValidation/Results/" + r.step(), line);
        StringBuilder nums = new StringBuilder();
        r.numbers().forEach((k, v) -> nums.append("  ").append(k).append('=').append(v));
        DataLogManager.log("[STEP] " + r.step() + ": " + line + " |" + nums);
    }

    /** True once a step that everything else depends on has failed: the rest are skipped. */
    boolean criticalFailure() {
        return criticalFailure;
    }

    /** End of a full run: overall verdict, text report, CSV row. */
    void finish(MotorUnderTest m) {
        int fails = 0, warns = 0, aborted = 0;
        for (StepResult r : results) {
            if (r.verdict() == Verdict.FAIL) fails++;
            if (r.verdict() == Verdict.WARN) warns++;
            if (r.verdict() == Verdict.ABORTED) aborted++;
        }
        String overall = aborted > 0 ? "INCOMPLETE - run was stopped, run it again"
                : fails > 0 ? "REJECT - do not mount (" + fails + " fail, " + warns + " warn)"
                : warns > 0 ? "CHECK - mountable only if the warnings are understood (" + warns + " warn)"
                : "READY TO MOUNT - all checks passed";
        SmartDashboard.putString("MotorValidation/Overall", overall);

        String text = buildText(m, overall);
        for (String line : text.split("\n")) DataLogManager.log("[REPORT] " + line);
        SmartDashboard.putString("MotorValidation/Report File", writeFiles(m, overall, text, fails, warns));
        DataLogManager.log("[VALIDATION] ===== END: " + label + ": " + overall + " =====");
    }

    private String buildText(MotorUnderTest m, String overall) {
        StringBuilder sb = new StringBuilder();
        sb.append("MOTOR VALIDATION REPORT\n");
        sb.append("=======================\n");
        sb.append("Motor label     : ").append(label).append('\n');
        sb.append("Date            : ").append(started.format(DateTimeFormatter.ofPattern("yyyy-MM-dd HH:mm"))).append('\n');
        sb.append("Device          : ").append(identity).append('\n');
        sb.append("Detected model  : ").append(m.model()).append('\n');
        sb.append("Firmware        : ").append(m.firmware()).append('\n');
        sb.append("Phoenix Pro     : ").append(m.isProLicensed() ? "licensed" : "not licensed").append('\n');
        sb.append("Spec kV         : ").append(String.format("%.1f RPM/V", m.specKvRpmPerVolt())).append('\n');
        sb.append("Battery at end  : ").append(String.format("%.2f V", RobotController.getBatteryVoltage())).append('\n');
        sb.append('\n').append("OVERALL: ").append(overall).append("\n\n");
        int i = 1;
        for (StepResult r : results) {
            sb.append(String.format("%2d. %-28s %-8s %s%n", i++, r.step(), r.verdict(), r.note()));
            r.numbers().forEach((k, v) -> sb.append(String.format("       %-34s %s%n", k, v)));
        }
        return sb.toString();
    }

    /** Writes the .txt report and appends the CSV row. Returns where it was saved. */
    private String writeFiles(MotorUnderTest m, String overall, String text, int fails, int warns) {
        File dir = reportDir();
        String stamp = started.format(DateTimeFormatter.ofPattern("yyyyMMdd_HHmmss"));
        File txt = new File(dir, label.replaceAll("[^A-Za-z0-9_-]", "_") + "_" + stamp + ".txt");
        File csv = new File(dir, "summary.csv");
        try {
            dir.mkdirs();
            try (FileWriter w = new FileWriter(txt)) {
                w.write(text);
            }
            boolean newCsv = !csv.exists();
            try (FileWriter w = new FileWriter(csv, true)) {
                if (newCsv) {
                    w.write("date,label,can_id,bus,model,firmware,overall,fails,warns,"
                            + "free_rpm_test_volts,free_speed_pct,kS,kV,report_file\n");
                }
                String pct = numberFrom("03 Free Speed + Current", "Speed % of spec");
                w.write(String.join(",", started.format(DateTimeFormatter.ISO_LOCAL_DATE_TIME), csvSafe(label),
                        String.valueOf(m.canId), m.canBus, m.model(), m.firmware(), csvSafe(overall.split(" - ")[0]),
                        String.valueOf(fails), String.valueOf(warns),
                        fmt(freeRpmAtTestVolts), pct, fmt(measuredKs), fmt(measuredKv), txt.getName()) + "\n");
            }
            lastReportPath = txt.getPath();
            return txt.getPath();
        } catch (IOException e) {
            DataLogManager.log("[VALIDATION] Could not write report file: " + e.getMessage());
            return "not saved (" + e.getMessage() + ") - see the robot log";
        }
    }

    /** USB stick if one is plugged into the roboRIO, else the roboRIO itself. Laptop simulation: project folder. */
    static File reportDir() {
        if (RobotBase.isSimulation()) return new File("motor_reports");
        File usb = new File("/u");
        return usb.isDirectory() && usb.canWrite() ? new File("/u/motor_reports") : new File("/home/lvuser/motor_reports");
    }

    private String numberFrom(String step, String key) {
        for (StepResult r : results) {
            if (r.step().equals(step) && r.numbers().containsKey(key)) return r.numbers().get(key).split(" ")[0];
        }
        return "";
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "" : String.format("%.4f", v);
    }

    private static String csvSafe(String s) {
        return "\"" + s.replace("\"", "'") + "\"";
    }

    static Map<String, String> newNumbers() {
        return new LinkedHashMap<>();
    }
}
