package frc.robot.config;

import java.util.List;

import org.wpilib.hardware.bus.CANPort;

import io.avaje.jsonb.Json;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.telemetry.enums.TelemetryVerbosity;

@Json
public record MechanismJsonConfig(
        ArmCfg arm,
        ElevatorCfg elevator,
        FlywheelCfg flywheel,
        PivotCfg pivot,
        TurretCfg turret) {

    @Json
    public record ArmCfg(
            MotorConfig motor,
            double lengthMeters,
            double massKg,
            LimitsConfig hardLimits,
            TelemetryConfig telemetry) {

    }

    @Json
    public record ElevatorCfg(
            MotorConfig motor,
            double drumRadiusMeters,
            double carriageMassKg,
            LimitsConfig hardLimitsMeters,
            TelemetryConfig telemetry) {

    }

    @Json
    public record FlywheelCfg(
            MotorConfig motor,
            double diameterMeters,
            double massKg,
            TelemetryConfig telemetry) {

    }

    @Json
    public record PivotCfg(
            MotorConfig motor,
            double lengthMeters,
            double massKg,
            LimitsConfig hardLimitsDegrees,
            TelemetryConfig telemetry) {

    }

    @Json
    public record TurretCfg(
            MotorConfig motor,
            double radiusMeters,
            double massKg,
            LimitsConfig hardLimitsDegrees,
            TelemetryConfig telemetry) {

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
