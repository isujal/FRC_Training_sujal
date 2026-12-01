package frc.robot.motorvalidation;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.motorvalidation.ValidationReport.Verdict;

import java.util.Map;

/**
 * Base class of every validation step. A step only says:
 * <ol>
 *   <li>{@link #start()}           what to do once at the beginning</li>
 *   <li>{@link #loop(double)}      what to do every 20 ms; return true when done</li>
 *   <li>{@link #evaluate()}        record numbers with {@link #number}, call {@link #fail} / {@link #warn} for every
 *       problem found, and return {@link #judged(String)}</li>
 * </ol>
 * This class handles: skipping when an earlier critical step failed, timing, leaving the motor in coast at
 * the end, ABORTED when stopped, and sending the result to the report.
 */
abstract class ValidationStep extends Command {

    final String stepName;
    private final boolean critical;
    protected final MotorUnderTest m;
    protected final ValidationReport report;

    private Map<String, String> numbers;
    private String note = "";
    private Verdict worst = Verdict.PASS;
    private final StringBuilder issues = new StringBuilder();
    private double startTime;
    private boolean done, skipped;

    /** @param critical true = if this step FAILS, all later steps are skipped (e.g. motor not found). */
    ValidationStep(String stepName, boolean critical, MotorUnderTest m, ValidationReport report, Subsystem lock) {
        this.stepName = stepName;
        this.critical = critical;
        this.m = m;
        this.report = report;
        setName(stepName);
        addRequirements(lock);
    }

    protected abstract void start();

    /** @param t seconds since this step started. @return true when the step is done. */
    protected abstract boolean loop(double t);

    protected abstract Verdict evaluate();

    // ── Helpers ────────────────────────────────────────────────────────────────

    /** Record one measured number (shown in Elastic and in the report). */
    protected final void number(String key, double value, String unit) {
        String text = Double.isNaN(value) ? "n/a" : String.format("%.3f %s", value, unit).trim();
        numbers.put(key, text);
        SmartDashboard.putNumber("MotorValidation/Results/" + stepName + "/" + key, value);
    }

    /** Record one text value. */
    protected final void text(String key, String value) {
        numbers.put(key, value);
        SmartDashboard.putString("MotorValidation/Results/" + stepName + "/" + key, value);
    }

    /** One sentence for the mechanical team explaining the verdict. */
    protected final void note(String n) {
        note = n;
    }

    /** A problem that means: do NOT mount this motor. */
    protected final void fail(String why) {
        worst = Verdict.FAIL;
        addIssue("FAIL: " + why);
    }

    /** A problem worth looking at before mounting. */
    protected final void warn(String why) {
        if (worst != Verdict.FAIL) worst = Verdict.WARN;
        addIssue("WARN: " + why);
    }

    private void addIssue(String text) {
        if (issues.length() > 0) issues.append(" | ");
        issues.append(text);
    }

    /** The verdict from all fail()/warn() calls. passNote is shown when there were none. */
    protected final Verdict judged(String passNote) {
        note(worst == Verdict.PASS ? passNote : issues.toString());
        return worst;
    }

    // ── Command plumbing ───────────────────────────────────────────────────────

    @Override
    public final void initialize() {
        numbers = ValidationReport.newNumbers();
        note = "";
        worst = Verdict.PASS;
        issues.setLength(0);
        done = false;
        skipped = report.criticalFailure();
        startTime = Timer.getFPGATimestamp();
        SmartDashboard.putString("MotorValidation/Now Running", stepName);
        if (skipped) {
            done = true;
            return;
        }
        start();
    }

    @Override
    public final void execute() {
        if (!done) done = loop(Timer.getFPGATimestamp() - startTime);
    }

    @Override
    public final boolean isFinished() {
        return done;
    }

    @Override
    public final void end(boolean interrupted) {
        m.coast();
        SmartDashboard.putString("MotorValidation/Now Running", "-");
        Verdict v;
        if (skipped) {
            v = Verdict.SKIPPED;
            note("Skipped: an earlier critical step failed");
        } else {
            v = evaluate();
            if (interrupted) {
                v = Verdict.ABORTED;
                note("Stopped before it finished");
            }
        }
        report.add(new ValidationReport.StepResult(stepName, v, note, numbers), critical);
    }

    /** Small helper: is a condition continuously true for some time? */
    static final class Hold {
        private final double seconds;
        private double since = Double.NaN;

        Hold(double seconds) { this.seconds = seconds; }

        boolean update(boolean condition, double t) {
            if (!condition) {
                since = Double.NaN;
                return false;
            }
            if (Double.isNaN(since)) since = t;
            return t - since >= seconds;
        }
    }

    /** Running mean / standard deviation / min / max of a value. */
    static final class Stats {
        double sum, sumSq, min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
        int n;

        void add(double v) {
            sum += v; sumSq += v * v; n++;
            min = Math.min(min, v); max = Math.max(max, v);
        }

        double mean() { return n == 0 ? Double.NaN : sum / n; }
        double std()  { return n < 2 ? 0 : Math.sqrt(Math.max(0, sumSq / n - mean() * mean())); }
        void reset()  { sum = sumSq = 0; n = 0; min = Double.MAX_VALUE; max = -Double.MAX_VALUE; }
    }
}
