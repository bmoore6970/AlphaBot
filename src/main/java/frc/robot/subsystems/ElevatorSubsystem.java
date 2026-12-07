package frc.robot.subsystems;

import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Distance;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import frc.robot.config.MechanismJsonConfig.ElevatorCfg;
import frc.robot.config.YamsConfigFactory;
import yams.commands2.mechanisms.Elevator;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.local.SparkWrapper;

/**
 * An elevator driven by a NEO through a SparkMAX, using YAMS.
 */
public class ElevatorSubsystem extends SubsystemBase {

    private final SmartMotorController smartMotor;
    private final Elevator elevator;

    public ElevatorSubsystem(ElevatorCfg cfg) {
        var smartMotorConfig = YamsConfigFactory.buildElevatorMotorConfig(this, cfg);
        var rawMotor = new SparkMax(
                cfg.motor().canBus(),
                cfg.motor().canId(),
                MotorType.kBrushless);

        smartMotor = new SparkWrapper(
                rawMotor,
                DCMotor.getNEO(1),
                smartMotorConfig);

        this.elevator = new Elevator(YamsConfigFactory.buildElevatorConfig(cfg), smartMotor);
    }

    /**
     * Go to a height and hold it. This command does not end on its own.
     */
    public Command run(Distance height) {
        return elevator.run(height);
    }

    /**
     * Go to a height, and end once the carriage is within the tolerance of it.
     */
    public Command runTo(Distance height, Distance tolerance) {
        return elevator.runTo(height, tolerance);
    }

    /**
     * Drive the elevator with a duty cycle from -1 to 1. The closed loop is not
     * used.
     */
    public Command set(double dutyCycle) {
        return elevator.set(dutyCycle);
    }

    /**
     * True while the carriage is within a tolerance of a height.
     */
    public Trigger near(Distance height, Distance tolerance) {
        return elevator.near(height, tolerance);
    }

    @Override
    public void periodic() {
        // Publishes the elevator's telemetry, and applies anything changed through live tuning.
        elevator.updateTelemetry();
    }

    @Override
    public void simulationPeriodic() {
        // Runs the elevator's physics simulation.
        elevator.simIterate();
    }
}
