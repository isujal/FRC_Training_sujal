package frc.robot.motorvalidation;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ConnectedMotorValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

import java.util.ArrayList;
import java.util.List;

/**
 * ONE bare TalonFX motor on the bench (Kraken X60 / X44, Falcon 500, Minion...).
 *
 * <p>Everything is MOTOR SHAFT units: rotations, RPM. No gear ratio: the motor is tested on its own.
 * Commutation is normal (trapezoidal, not FOC) so every motor is measured the same way, licensed or not.
 */
public final class MotorUnderTest {

    final int canId;
    final String canBus;
    private final TalonFX motor;

    private final BaseStatusSignal position, velocity, appliedVolts, supplyVolts, stator, supply, temp, cpuTemp;
    private final StatusSignal<ConnectedMotorValue> connectedMotor;
    private final BaseStatusSignal firmwareMajor, firmwareFull, proLicensed, motorKv, stallCurrent;
    private final List<Fault> faults = new ArrayList<>();
    private final BaseStatusSignal[] allSignals;

    private final VoltageOut voltsRequest = new VoltageOut(0).withEnableFOC(false);
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withEnableFOC(false);
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(false);
    private final CoastOut coastRequest = new CoastOut();
    private final StaticBrake brakeRequest = new StaticBrake();

    /** Only used in simulation: a bare Kraken rotor, so the whole procedure can be tried on a laptop. */
    private final DCMotorSim sim = RobotBase.isSimulation()
            ? new DCMotorSim(LinearSystemId.createDCMotorSystem(DCMotor.getKrakenX60(1), 0.00005, 1.0),
                    DCMotor.getKrakenX60(1))
            : null;

    MotorUnderTest(int canId, String canBus) {
        this.canId = canId;
        this.canBus = canBus;
        motor = new TalonFX(canId, new CANBus(canBus));

        position = motor.getPosition(false);
        velocity = motor.getVelocity(false);
        appliedVolts = motor.getMotorVoltage(false);
        supplyVolts = motor.getSupplyVoltage(false);
        stator = motor.getStatorCurrent(false);
        supply = motor.getSupplyCurrent(false);
        temp = motor.getDeviceTemp(false);
        cpuTemp = motor.getProcessorTemp(false);
        connectedMotor = motor.getConnectedMotor(false);
        firmwareMajor = motor.getVersionMajor(false);
        firmwareFull = motor.getVersion(false);
        proLicensed = motor.getIsProLicensed(false);
        motorKv = motor.getMotorKV(false);
        stallCurrent = motor.getMotorStallCurrent(false);

        faults.add(new Fault("Hardware", motor.getFault_Hardware(false), motor.getStickyFault_Hardware(false), true));
        faults.add(new Fault("MotorOverTemp", motor.getFault_DeviceTemp(false), motor.getStickyFault_DeviceTemp(false), true));
        faults.add(new Fault("CpuOverTemp", motor.getFault_ProcTemp(false), motor.getStickyFault_ProcTemp(false), true));
        faults.add(new Fault("Undervoltage", motor.getFault_Undervoltage(false), motor.getStickyFault_Undervoltage(false), false));
        faults.add(new Fault("BridgeBrownout", motor.getFault_BridgeBrownout(false), motor.getStickyFault_BridgeBrownout(false), false));
        faults.add(new Fault("BootDuringEnable", motor.getFault_BootDuringEnable(false), motor.getStickyFault_BootDuringEnable(false), false));
        faults.add(new Fault("OverSupplyV", motor.getFault_OverSupplyV(false), motor.getStickyFault_OverSupplyV(false), false));
        faults.add(new Fault("UnstableSupplyV", motor.getFault_UnstableSupplyV(false), motor.getStickyFault_UnstableSupplyV(false), false));
        faults.add(new Fault("StatorCurrLimit", motor.getFault_StatorCurrLimit(false), motor.getStickyFault_StatorCurrLimit(false), false));
        faults.add(new Fault("SupplyCurrLimit", motor.getFault_SupplyCurrLimit(false), motor.getStickyFault_SupplyCurrLimit(false), false));
        faults.add(new Fault("Unlicensed", motor.getFault_UnlicensedFeatureInUse(false), motor.getStickyFault_UnlicensedFeatureInUse(false), false));

        List<BaseStatusSignal> list = new ArrayList<>(List.of(position, velocity, appliedVolts, supplyVolts, stator,
                supply, temp, cpuTemp, connectedMotor, firmwareMajor, firmwareFull, proLicensed, motorKv, stallCurrent));
        for (Fault f : faults) {
            list.add(f.active);
            list.add(f.sticky);
        }
        allSignals = list.toArray(new BaseStatusSignal[0]);

        // The measurements need fresh data: 100 Hz for the fast-changing values.
        BaseStatusSignal.setUpdateFrequencyForAll(100, position, velocity, appliedVolts, supplyVolts, stator, supply);
    }

    /** One motor fault. hardFail = the motor itself is broken / overheated (vs. a power-wiring problem). */
    record Fault(String name, BaseStatusSignal active, BaseStatusSignal sticky, boolean hardFail) {}

    // ── Configuration ──────────────────────────────────────────────────────────

    /** Open-loop config: no gains. */
    void configureOpenLoop(double maxVolts, double statorLimitA, double supplyLimitA) {
        configure(maxVolts, statorLimitA, supplyLimitA, 0, 0, 0, 0, 0, false);
    }

    /**
     * Sends a full config. Gains in volts per motor rotation (position) or per rps (velocity).
     * kSTowardTarget = kS pushes toward the target even when standing still (position control).
     */
    void configure(double maxVolts, double statorLimitA, double supplyLimitA,
                   double kP, double kS, double kV, double cruiseRps, double accelRps2, boolean kSTowardTarget) {
        TalonFXConfiguration c = new TalonFXConfiguration();
        c.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive; // + volts = CCW looking at the shaft
        c.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        c.Voltage.PeakForwardVoltage = maxVolts;
        c.Voltage.PeakReverseVoltage = -maxVolts;
        c.CurrentLimits.StatorCurrentLimit = statorLimitA;
        c.CurrentLimits.StatorCurrentLimitEnable = true;
        c.CurrentLimits.SupplyCurrentLimit = supplyLimitA;
        c.CurrentLimits.SupplyCurrentLimitEnable = true;
        c.Slot0.kP = kP;
        c.Slot0.kS = kS;
        c.Slot0.kV = kV;
        c.Slot0.StaticFeedforwardSign = kSTowardTarget ? StaticFeedforwardSignValue.UseClosedLoopSign
                                                       : StaticFeedforwardSignValue.UseVelocitySign;
        c.MotionMagic.MotionMagicCruiseVelocity = cruiseRps;
        c.MotionMagic.MotionMagicAcceleration = accelRps2;
        motor.getConfigurator().apply(c, 0.1);
    }

    // ── Driving it ─────────────────────────────────────────────────────────────

    void volts(double v)            { motor.setControl(voltsRequest.withOutput(v)); }
    void velocityRps(double rps)    { motor.setControl(velocityRequest.withVelocity(rps)); }
    void positionRot(double rot)    { motor.setControl(positionRequest.withPosition(rot)); }
    /** Output off, motor spins freely. */
    void coast()                    { motor.setControl(coastRequest); }
    /** Output off, motor windings shorted: stops fast. */
    void brake()                    { motor.setControl(brakeRequest); }
    void zeroPosition()             { motor.setPosition(0); }
    void clearStickyFaults()        { motor.clearStickyFaults(); }

    // ── Reading it (call refresh() once per loop first) ────────────────────────

    void refresh() {
        BaseStatusSignal.refreshAll(allSignals);
    }

    boolean isConnected()      { return motor.isConnected(); }
    double rps()               { return velocity.getValueAsDouble(); }
    double rpm()               { return rps() * 60.0; }
    double positionRot()       { return position.getValueAsDouble(); }
    double appliedVolts()      { return appliedVolts.getValueAsDouble(); }
    double supplyVolts()       { return supplyVolts.getValueAsDouble(); }
    double statorA()           { return stator.getValueAsDouble(); }
    double supplyA()           { return supply.getValueAsDouble(); }
    double tempC()             { return temp.getValueAsDouble(); }
    double cpuTempC()          { return cpuTemp.getValueAsDouble(); }
    boolean isProLicensed()    { return proLicensed.getValueAsDouble() != 0; }
    int firmwareMajor()        { return (int) firmwareMajor.getValueAsDouble(); }
    double stallCurrentA()     { return stallCurrent.getValueAsDouble(); }

    /** The motor's own kV spec, in RPM per volt (Phoenix reports it for the detected motor type). */
    double specKvRpmPerVolt() {
        double kv = motorKv.getValueAsDouble();
        return kv < 50 ? kv * 60.0 : kv; // tolerate rps/V or RPM/V
    }

    /** Free speed this motor should reach at the given voltage, according to its own spec. */
    double specFreeRpm(double volts) {
        return specKvRpmPerVolt() * volts;
    }

    /** e.g. "Kraken X60" (detected by the motor controller itself). */
    String model() {
        ConnectedMotorValue v = connectedMotor.getValue();
        return switch (v) {
            case KrakenX60_Integrated -> "Kraken X60";
            case KrakenX44_Integrated -> "Kraken X44";
            case Falcon500_Integrated -> "Falcon 500";
            case Minion_JST -> "Minion";
            case Unknown -> "Unknown";
            default -> v.toString();
        };
    }

    /** e.g. "26.3.0.0". */
    String firmware() {
        long v = (long) firmwareFull.getValueAsDouble();
        if (v == 0) return "unknown";
        return ((v >> 24) & 0xFF) + "." + ((v >> 16) & 0xFF) + "." + ((v >> 8) & 0xFF) + "." + (v & 0xFF);
    }

    List<Fault> faultList() { return faults; }

    /** e.g. "Undervoltage, StatorCurrLimit" or "none". */
    String faults(boolean sticky) {
        StringBuilder sb = new StringBuilder();
        for (Fault f : faults) {
            if ((sticky ? f.sticky : f.active).getValueAsDouble() != 0) {
                if (sb.length() > 0) sb.append(", ");
                sb.append(f.name);
            }
        }
        return sb.length() == 0 ? "none" : sb.toString();
    }

    // ── Simulation only ────────────────────────────────────────────────────────

    /** Moves the simulated rotor (laptop only). Does nothing on the real robot. */
    void simulationPeriodic() {
        if (sim == null) return;
        TalonFXSimState s = motor.getSimState();
        s.setSupplyVoltage(RobotController.getBatteryVoltage());
        sim.setInputVoltage(MathUtil.clamp(s.getMotorVoltage(), -12, 12));
        sim.update(0.02);
        s.setRawRotorPosition(sim.getAngularPositionRotations());
        s.setRotorVelocity(sim.getAngularVelocityRPM() / 60.0);
    }
}
