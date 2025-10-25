// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;
import frc.robot.Constants.OperatorConstants;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkMaxConfig;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.DigitalInput;
// import edu.wpi.first.wpilibj.drive.RobotDriveBase.MotorType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class MotorSubsystem extends SubsystemBase {
  private final SparkMax m_PIDMotor = new SparkMax(OperatorConstants.kMotor1, MotorType.kBrushless);
  // private final SparkClosedLoopController closedLoopControllerRight = m_rightMotor.getClosedLoopController();
  private final SparkClosedLoopController pidController = m_PIDMotor.getClosedLoopController();
  // private final RelativeEncoder rightEncoder = m_rightMotor.getEncoder();
  private final RelativeEncoder PIDEncoder = m_PIDMotor.getEncoder();
  private final SparkMaxConfig motorConfig = new SparkMaxConfig();

  private final DigitalInput limitSwitch = new DigitalInput(9);

  /** Creates a new ExampleSubsystem. */
  public MotorSubsystem() {
    PIDEncoder.setPosition(0);
    motorConfig.encoder
      .positionConversionFactor(1)
      .velocityConversionFactor(1);

    motorConfig.closedLoop
      .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
      // Set PID values for position control. We don't need to pass a closed loop
      // slot, as it will default to slot 0.
      .p(0.4)
      .i(0.0)
      .d(0.2)
      .outputRange(-1, 1);

    motorConfig.closedLoop.maxMotion
      // Set MAXMotion parameters for position control. We don't need to pass
      // a closed loop slot, as it will default to slot 0.
      .maxVelocity(2500)
      .maxAcceleration(1000)
      .allowedClosedLoopError(0.1);

    motorConfig.smartCurrentLimit(80);

    m_PIDMotor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
    goToPosition0();
  }

  /**
   * Example command factory method.
   *
   * @return a command
   */
  public Command goToPosition0() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return runOnce(
        () -> {
          pidController.setReference(0.0, ControlType.kMAXMotionPositionControl, ClosedLoopSlot.kSlot0);
        });
  }

  public Command goToPosition1() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return runOnce(
        () -> {
          pidController.setReference(539.0, ControlType.kMAXMotionPositionControl, ClosedLoopSlot.kSlot0);
        });
  }

  public Command goForward() {
    return run(
        () -> {
          if (limitSwitch.get()) {
            m_PIDMotor.set(0.3);
          } else {
            m_PIDMotor.set(0.0);
          }
        });
  }

  public Command goBackward() {
    return run(
        () -> {
          if (limitSwitch.get()) {
            m_PIDMotor.set(-0.3);
          } else {
            m_PIDMotor.set(0.0);
          }
        });
  }

  public Command stop() {
    return runOnce(
      () -> {
        m_PIDMotor.set(0.0);
      });
  }

  @Override
  public void periodic() {
    // if (limitSwitch.get()) {
    //   System.out.println("yes");
    // } else {
    //   System.out.println("no");
    // }
    // This method will be called once per scheduler run
    System.out.println(PIDEncoder.getPosition());
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
