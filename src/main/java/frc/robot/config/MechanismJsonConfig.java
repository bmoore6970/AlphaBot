package frc.robot.config;

import java.util.List;

import org.wpilib.hardware.bus.CANPort;

import io.avaje.jsonb.Json;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.telemetry.enums.TelemetryVerbosity;

/******************************************************************************
 * Defines the JSON configuration for the robot's mechanisms.
 */
 
@Json
public record MechanismJsonConfig(
        SwerveCfg swerve,
        ArmCfg arm,
        ElevatorCfg elevator,
        FlywheelCfg flywheel,
        PivotCfg pivot,
        TurretCfg turret) {

    @Json
    public record SwerveCfg(
            boolean enabled,
            boolean hasCamera,
            PidConfig translationPid,
            PidConfig rotationPid,
            TelemetryConfig telemetry
            ) {}

    @Json
    public record ArmCfg(
            boolean enabled,
            double lengthMeters,
            double massKg,
            LimitsConfig hardLimits,
            TelemetryConfig telemetry,
            MotorConfig motor) {

    }

    @Json
    public record ElevatorCfg(
            boolean enabled,
            double drumRadiusMeters,
            double carriageMassKg,
            LimitsConfig hardLimitsMeters,
            TelemetryConfig telemetry,
            MotorConfig motor) {

    }

    @Json
    public record FlywheelCfg(
            boolean enabled,
            double diameterMeters,
            double massKg,
            TelemetryConfig telemetry,
            MotorConfig motor) {

    }

    @Json
    public record PivotCfg(
            boolean enabled,
            double lengthMeters,
            double massKg,
            LimitsConfig hardLimitsDegrees,
            TelemetryConfig telemetry,
            MotorConfig motor) {

    }

    @Json
    public record TurretCfg(
            boolean enabled,
            boolean hasCamera,
            double radiusMeters,
            double massKg,
            LimitsConfig hardLimitsDegrees,
            TelemetryConfig telemetry,
            MotorConfig motor) {

    }

    @Json
    public record MotorConfig(
            int canId,
            CANPort canBus,
            boolean inverted,
            MotorMode zeroPowerMode,
            ControlMode controlMode,
            double statorCurrentLimitAmps,
            List<Double> reductionStages,
            PidConfig pid,
            PidConfig simPid,
            FeedforwardConfig feedforward,
            FeedforwardConfig simFeedforward,
            MoiConfig moi,
            ProfileConfig profile,
            LimitsConfig softLimits,
            double startingPosition,
            TelemetryConfig telemetry) {

    }

    @Json
    public record PidConfig(double kP, double kI, double kD) {

    }

    @Json
    public record FeedforwardConfig(double kS, double kG, double kV, double kA) {

    }

    @Json
    public record ProfileConfig(double maxVelocity, double maxAcceleration) {

    }

    @Json
    public record LimitsConfig(double min, double max) {

    }

    @Json
    public record TelemetryConfig(String name, TelemetryVerbosity verbosity) {

    }

    @Json
    public record MoiConfig(double meters, double kilograms) {

    }

}
