package frc.robot.motorvalidation;

import edu.wpi.first.wpilibj.Preferences;

/**
 * A setting or pass/fail limit you can change from Elastic without redeploying.
 * Shown in Elastic as Preferences/MotorValidation/&lt;key&gt;. Saved on the roboRIO (survives reboot).
 */
final class Tunable {
    private final String key;
    private final double codeDefault;

    Tunable(String key, double codeDefault) {
        this.key = "MotorValidation/" + key;
        this.codeDefault = codeDefault;
        Preferences.initDouble(this.key, codeDefault);
    }

    double get() {
        return Preferences.getDouble(key, codeDefault);
    }
}
