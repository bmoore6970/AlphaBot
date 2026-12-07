package frc.robot.subsystems;

import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import frc.robot.config.MechanismJsonConfig.ArmCfg;
import frc.robot.config.YamsConfigFactory;
import yams.commands2.mechanisms.Arm;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.local.SparkWrapper;

/**
 * An arm driven by a NEO through a SparkMAX, using YAMS.
 *
 * <p>Angles are measured from horizontal: 0 degrees points the arm straight out, and positive
 * angles raise it.
 */
public class ArmSubsystem extends SubsystemBase {

  private final SmartMotorController smartMotor;
  private final Arm arm;


  public ArmSubsystem (ArmCfg cfg) 
  {
    var smartMotorConfig = YamsConfigFactory.buildArmMotorConfig(this, cfg);
    var rawMotor = new SparkMax(
        cfg.motor().canBus(),
        cfg.motor().canId(),
        MotorType.kBrushless);

    smartMotor = new SparkWrapper(
        rawMotor,
        DCMotor.getNEO(1),
        smartMotorConfig);

    // The vendor motor controller object: a SPARK MAX with CAN ID 2 on CAN bus CAN_S1.
    this.arm = new Arm(YamsConfigFactory.buildArmConfig(cfg), smartMotor);
  }


  /** Go to an angle and hold it. This command does not end on its own. */
  public Command run(Angle angle) {
    return arm.run(angle);
  }

  /** Go to an angle, and end once the arm is within the tolerance of it. */
  public Command runTo(Angle angle, Angle tolerance) {
    return arm.runTo(angle, tolerance);
  }

  /** Drive the arm with a duty cycle from -1 to 1. The closed loop is not used. */
  public Command set(double dutyCycle) {
    return arm.set(dutyCycle);
  }

  /** True while the arm is within a tolerance of an angle. */
  public Trigger near(Angle angle, Angle tolerance) {
    return arm.near(angle, tolerance);
  }

  @Override
  public void periodic() {
    // Publishes the arm's telemetry, and applies anything changed through live tuning.
    arm.updateTelemetry();
  }

  @Override
  public void simulationPeriodic() {
    // Runs the arm's physics simulation.
    arm.simIterate();
  }
}
