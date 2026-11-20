// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.Map;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

/* import org.wpilib.shuffleboard.BuiltInWidgets;
import org.wpilib.shuffleboard.Shuffleboard;
import org.wpilib.smartdashboard.SmartDashboard; */
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.bus.CANPort;

import frc.robot.Constants;
import org.wpilib.networktables.GenericEntry;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

public class R2Jesu_ShooterSubsystem extends SubsystemBase {
  private SparkMax shooterMotor = new SparkMax(CANPort.CAN_D0, 52, MotorType.kBrushless);
  private SparkMax kickerbarMotor = new SparkMax(CANPort.CAN_D0, 53, MotorType.kBrushed);
  private SparkMax kickerbar2Motor = new SparkMax(CANPort.CAN_D0, 55, MotorType.kBrushless);
  private GenericEntry ThrowRpmEntry;
  /** Creates a new R2Jesu_ShooterSubsystem. */
  private final SparkClosedLoopController shooterController =
      shooterMotor.getClosedLoopController();

  public R2Jesu_ShooterSubsystem() {
    // Query some boolean state, such as a digital sensor.
    SparkMaxConfig shooterConfig = new SparkMaxConfig();
    /* shooterConfig.encoder.positionConversionFactor(1).velocityConversionFactor(1); // TODO: does not have a fix right now */

    shooterConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .p(.001)
        .i(0.0000007)
        .d(0.00001)
        .outputRange(0, 1);

    shooterMotor.configure(
        shooterConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
/*     ThrowRpmEntry =
        Shuffleboard.getTab("Throw")
            .add("Throw RPM", Constants.kDefaultShootSpeed)
            .withWidget(BuiltInWidgets.kNumberSlider)
            .withProperties(Map.of("min", 1000, "max", 5000))
            .getEntry(); */
            // TODO: add slider in different dashboard; maybe create directly in Elastic
  }

  /**
   * R2Jesu_Shooter command factory method.
   *
   * @return a command
   */
  public Command R2Jesu_ShooterMethodCommand() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return runOnce(
        () -> {
          // shooterController.setSetpoint(3000, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
          /* one-time action goes here */
        });
  }


  public double getThrowRpm() {
      return ThrowRpmEntry != null
            ? ThrowRpmEntry.getDouble(Constants.kDefaultShootSpeed)
            : Constants.kDefaultShootSpeed;
  }
  public void runShooter(double speed) {
    if (speed == 0.0) {
      shooterController.setSetpoint(speed, ControlType.kDutyCycle);
    } else{
      shooterController.setSetpoint(speed, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
    }
/*     if (speed > 0.0) {
      kickerbarMotor.set(-1.0);
      kickerbar2Motor.set(.20);
    } else {
      kickerbarMotor.set(0.0);
      kickerbar2Motor.set(0.0);
    } */
    Telemetry.log("Subsystem shoot speed", speed);
  }

  @Override
  public void periodic() {
    if ((shooterController.getSetpoint().get() > 0.0  
        && (shooterMotor.getEncoder().getVelocity().get() >= (shooterController.getSetpoint().get() * .80)))) {
      kickerbarMotor.setThrottle(-1.0);
      kickerbar2Motor.setThrottle(.10);
    } else {
      kickerbarMotor.setThrottle(0.0);
      kickerbar2Motor.setThrottle(0.0);
    }
    Telemetry.log("Shoot setpoint", shooterController.getSetpoint());
    Telemetry.log("Actual Speed", shooterMotor.getEncoder().getVelocity());
    Telemetry.log("Current", shooterMotor.getOutputCurrent());
    Telemetry.log("BusVolt", shooterMotor.getBusVoltage());
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
