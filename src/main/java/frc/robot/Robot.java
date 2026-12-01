// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.motorvalidation.MotorValidationContainer;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;

    // Exactly ONE of these exists, picked by Constants.kMotorValidationMode. The other one stays null.
    private final RobotContainer m_robotContainer;                // competition robot
    private final MotorValidationContainer m_motorValidation;     // bench QC for single motors

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {
        if (Constants.kMotorValidationMode) {
            m_motorValidation = new MotorValidationContainer();
            m_robotContainer = null;
        } else {
            m_robotContainer = new RobotContainer();
            m_motorValidation = null;
        }
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run();
        if (m_robotContainer != null) m_robotContainer.updateField();
        if (m_motorValidation != null) m_motorValidation.periodic();
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        m_autonomousCommand = m_robotContainer != null ? m_robotContainer.getAutonomousCommand() : null;

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationPeriodic() {
        if (m_motorValidation != null) m_motorValidation.simulationPeriodic();
    }
}
