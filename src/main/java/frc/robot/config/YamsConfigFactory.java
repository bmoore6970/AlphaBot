package frc.robot.config;

import org.wpilib.command2.Subsystem;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.ElevatorFeedforward;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;

import frc.robot.config.MechanismJsonConfig.ArmCfg;
import frc.robot.config.MechanismJsonConfig.ElevatorCfg;
import frc.robot.config.MechanismJsonConfig.FlywheelCfg;
import frc.robot.config.MechanismJsonConfig.MotorConfig;
import frc.robot.config.MechanismJsonConfig.PivotCfg;
import frc.robot.config.MechanismJsonConfig.SwerveCfg;
import frc.robot.config.MechanismJsonConfig.TurretCfg;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.config.SwerveDriveConfig;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.ArmConfig;
import yams.core.mechanisms.config.ElevatorConfig;
import yams.core.mechanisms.config.FlyWheelConfig;
import yams.core.mechanisms.config.PivotConfig;

public final class YamsConfigFactory {
/*
** Class Methods to build YAMS motor and mechanism configurations
** from the JSON configuration file.
** This class is not instantiable.
*/

    private YamsConfigFactory() {
    }

    public static SwerveDriveConfig buildSwerveConfig(Subsystem subsystem, SwerveCfg cfg) {
        return new SwerveDriveConfig()
         .withStartingPose(new Pose2d(3, 3, new Rotation2d(0.0))) // for sim
         .withSubsystem(subsystem)
         .withTranslationController(
            new PIDController(
               cfg.translationPid().kP(), 
               cfg.translationPid().kI(), 
               cfg.translationPid().kD()
            )
         )
         // YAMS stops any module asked for less than 0.1 m/s (its default module
         // velocity deadband), so a weak
         // rotation gain leaves heading control and driveToPoseYAMS short of their
         // target. At kP = 3 that dead zone
         // is under 4.5 degrees.
         .withRotationController(
            new PIDController(
               cfg.rotationPid().kP(),
               cfg.rotationPid().kI(),
               cfg.rotationPid().kD()
            )
         )
         .withTelemetry(cfg.telemetry().name(), cfg.telemetry().verbosity());
    }

    // =========================================================================
    // 1. Shared Base Motor Builder
    // =========================================================================
    private static SmartMotorControllerConfig createBaseMotorConfig(
            Subsystem subsystem,
            MotorConfig m
    ) {
        double[] stages = m.reductionStages().stream().mapToDouble(Double::doubleValue).toArray();

        return new SmartMotorControllerConfig(subsystem)
                .withControlMode(m.controlMode())
                .withClosedLoopController(m.pid().kP(), m.pid().kI(), m.pid().kD())
                .withGearing(new MechanismGearing(GearBox.fromReductionStages(stages)))
                .withStatorCurrentLimit(Amps.of(m.statorCurrentLimitAmps()))
                .withMotorInverted(m.inverted())
                .withZeroPower(m.zeroPowerMode())
                .withTelemetry(m.telemetry().name(), m.telemetry().verbosity());
    }

    // =========================================================================
    // 2. Angular Mechanism (Arm / Pivot) -> Uses Degrees
    // =========================================================================
    public static SmartMotorControllerConfig buildArmMotorConfig(
            Subsystem subsystem,
            ArmCfg cfg
    ) {
        MotorConfig m = cfg.motor();
        return createBaseMotorConfig(subsystem, m)
                .withMomentOfInertia(Meters.of(cfg.lengthMeters()), Kilograms.of(cfg.massKg()))
                .withFeedforward(
                        new ArmFeedforward(
                                m.feedforward().kS(),
                                m.feedforward().kG(),
                                m.feedforward().kV(),
                                m.feedforward().kA()))
                .withTrapezoidalProfile(
                        DegreesPerSecond.of(m.profile().maxVelocity()),
                        DegreesPerSecondPerSecond.of(m.profile().maxAcceleration()))
                .withSoftLimits(
                        Degrees.of(m.softLimits().min()),
                        Degrees.of(m.softLimits().max()))
                .withStartingPosition(Degrees.of(m.startingPosition()));
    }

    public static ArmConfig buildArmConfig(ArmCfg cfg) {
        return new ArmConfig()
                .withLength(Meters.of(cfg.lengthMeters()))
                //        .withMass(Kilograms.of(cfg.massKg()))
                .withHardLimits(
                        Degrees.of(cfg.hardLimits().min()),
                        Degrees.of(cfg.hardLimits().max()))
                .withTelemetry(cfg.telemetry().name(), cfg.telemetry().verbosity());
    }

    // =========================================================================
    // 3. Linear Mechanism (Elevator) -> Uses Meters & Drum Circumference
    // =========================================================================
    public static SmartMotorControllerConfig buildElevatorMotorConfig(
            Subsystem subsystem,
            ElevatorCfg cfg
    ) {
        MotorConfig m = cfg.motor();
        // Convert motor rotations to linear travel via drum circumference (2 * pi * r)
        double circumferenceMeters = 2.0 * Math.PI * cfg.drumRadiusMeters();

        return createBaseMotorConfig(subsystem, m)
                .withMechanismCircumference(Meters.of(circumferenceMeters))
                .withFeedforward(
                        new ElevatorFeedforward(
                                m.feedforward().kS(),
                                m.feedforward().kG(),
                                m.feedforward().kV(),
                                m.feedforward().kA()))
                .withTrapezoidalProfile(
                        MetersPerSecond.of(m.profile().maxVelocity()),
                        MetersPerSecondPerSecond.of(m.profile().maxAcceleration()))
                .withSoftLimits(
                        Meters.of(m.softLimits().min()),
                        Meters.of(m.softLimits().max()))
                .withStartingPosition(Meters.of(m.startingPosition()));
    }

    public static ElevatorConfig buildElevatorConfig(
        ElevatorCfg cfg) {
        return new ElevatorConfig()
                .withCarriageWeight(Kilograms.of(cfg.carriageMassKg()))
                .withHardLimits(
                        Meters.of(cfg.hardLimitsMeters().min()),
                        Meters.of(cfg.hardLimitsMeters().max()))
                .withTelemetry(cfg.telemetry().name(), cfg.telemetry().verbosity());
    }

    // =========================================================================
    // 4. Velocity Mechanism (Flywheel / Shooter) -> Uses RPM
    // =========================================================================
    public static SmartMotorControllerConfig buildFlywheelMotorConfig(
            Subsystem subsystem,
            FlywheelCfg cfg
    ) {
        MotorConfig m = cfg.motor();
        return createBaseMotorConfig(subsystem, m)
                .withWheelMomentOfInertia(Meters.of(cfg.diameterMeters()), Kilograms.of(cfg.massKg()))
                .withFeedforward(
                        new SimpleMotorFeedforward(
                                m.feedforward().kS(),
                                m.feedforward().kV(),
                                m.feedforward().kA()))
                .withTrapezoidalProfile(
                        RPM.of(m.profile().maxVelocity()),
                        RotationsPerSecondPerSecond.of(m.profile().maxAcceleration() / 60.0));
    }

    public static FlyWheelConfig buildFlywheelConfig(
        FlywheelCfg cfg) {
        return new FlyWheelConfig()
                .withDiameter(Meters.of(cfg.diameterMeters()))
                .withTelemetry(cfg.telemetry().name(), cfg.telemetry().verbosity());
    }

  // =========================================================================
  // 5. Pivot Mechanism (Angular, No Gravity) -> SimpleMotorFeedforward + MoI
  // =========================================================================
  public static SmartMotorControllerConfig buildPivotMotorConfig(
      Subsystem subsystem, PivotCfg cfg) {
    MotorConfig m = cfg.motor();

    return createBaseMotorConfig(subsystem, m)
        .withMomentOfInertia(Meters.of(cfg.lengthMeters()), Kilograms.of(cfg.massKg()))
        .withFeedforward(
            new SimpleMotorFeedforward(
                m.feedforward().kS(),
                m.feedforward().kV(),
                m.feedforward().kA()))
        .withTrapezoidalProfile(
            DegreesPerSecond.of(m.profile().maxVelocity()),
            DegreesPerSecondPerSecond.of(m.profile().maxAcceleration()))
        .withSoftLimits(
            Degrees.of(m.softLimits().min()),
            Degrees.of(m.softLimits().max()))
        .withStartingPosition(Degrees.of(m.startingPosition()));
  }

  public static PivotConfig buildPivotConfig(PivotCfg cfg) {
    return new PivotConfig()
        .withHardLimits(
            Degrees.of(cfg.hardLimitsDegrees().min()),
            Degrees.of(cfg.hardLimitsDegrees().max()))
        .withTelemetry(cfg.telemetry().name(), cfg.telemetry().verbosity());
  }

  // =========================================================================
  // 6. Turret Mechanism (Horizontal Aiming) -> Wheel/Disk MoI + Hard Limits
  // =========================================================================
  public static SmartMotorControllerConfig buildTurretMotorConfig(
      Subsystem subsystem, TurretCfg cfg) {
    MotorConfig m = cfg.motor();

    return createBaseMotorConfig(subsystem, m)
        .withWheelMomentOfInertia(Meters.of(cfg.radiusMeters() * 2.0), Kilograms.of(cfg.massKg()))
        .withFeedforward(
            new SimpleMotorFeedforward(
                m.feedforward().kS(),
                m.feedforward().kV(),
                m.feedforward().kA()))
        .withTrapezoidalProfile(
            DegreesPerSecond.of(m.profile().maxVelocity()),
            DegreesPerSecondPerSecond.of(m.profile().maxAcceleration()))
        .withSoftLimits(
            Degrees.of(m.softLimits().min()),
            Degrees.of(m.softLimits().max()))
        .withStartingPosition(Degrees.of(m.startingPosition()));
  }

  public static PivotConfig buildTurretConfig(TurretCfg cfg) {
    return new PivotConfig()
        .withHardLimits(
            Degrees.of(cfg.hardLimitsDegrees().min()),
            Degrees.of(cfg.hardLimitsDegrees().max()))
        .withTelemetry(cfg.telemetry().name(), cfg.telemetry().verbosity());
  }

}
