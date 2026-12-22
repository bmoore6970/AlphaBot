package frc.robot;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MilliOhms;
import static org.wpilib.units.Units.Volts;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

import com.pathplanner.lib.auto.AutoBuilder;

import frc.robot.config.ConfigLoader;
import frc.robot.config.MechanismJsonConfig;
import frc.robot.subsystems.ArmSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.FlywheelSubsystem;
import frc.robot.subsystems.PivotSubsystem;
import frc.robot.subsystems.SwerveDriveSubsystem;
import frc.robot.subsystems.TurretSubsystem;
import yams.commands2.swerve.SwerveInputStream;
import yams.core.motorcontrollers.simulation.BatterySim;

public class RobotContainer
{
   /**
    * This class is where the bulk of the robot should be declared. Since
    * Command-based is a "declarative" paradigm, very little robot logic should
    * actually be handled in the {@link Robot} periodic methods (other than the
    * scheduler calls). Instead, the structure of the robot (including subsystems,
    * commands, and trigger mappings) should be declared here.
    */

   // The driver's controller
   private final CommandXboxController driverXbox = new CommandXboxController(0);
   private final CommandXboxController operatorXbox = new CommandXboxController(1);

   // The robot's subsystems and commands
   // Subsystems are instantiated only if enabled in the JSON configuration file.
   private final SwerveDriveSubsystem swerve;
   private final SwerveInputStream driveStream;

   private final ArmSubsystem arm;
   private final ElevatorSubsystem elevator;
   private final FlywheelSubsystem flywheel;
   private final PivotSubsystem pivot;
   private final TurretSubsystem turret;


   // Toggled with the A button to switch the drive stream between angular velocity
   // control (right stick X spins the
   // robot) and heading control (the right stick points the way the robot should
   // face).
   private boolean headingControlEnabled = false;

   // Establish a Selectable that is published as a tunable, allowing selection of
   // desired auto.
   // Built from PathPlanner's AutoBuilder once the swerve subsystem has configured
   // it, so autos discovered in
   // deploy/pathplanner/autos (e.g. "New Auto") show up automatically.
   private final Selectable<Command> autoChooser;

   /**
    * ***************************************************************************
    */
   public RobotContainer()
   {
      /*
       * Constructor creates subsystems enabled by configuration.
       */

      // Load the mechanism configuration from JSON and use it to configure the
      // subsystems. This allows the same code to run on different robots with
      // different mechanisms, as long as the JSON is updated to match.
      MechanismJsonConfig cfg = ConfigLoader.load("mechanisms/mechanisms.json", MechanismJsonConfig.class);

      if (cfg.swerve().enabled())
      {
         swerve = new SwerveDriveSubsystem(cfg.swerve());
         driveStream = swerveDriveInputStream();
      } else
      {
         swerve = null;
         driveStream = null;
      }

      arm = (cfg.arm().enabled() ? new ArmSubsystem(cfg.arm()) : null);
      elevator = (cfg.elevator().enabled() ? new ElevatorSubsystem(cfg.elevator()) : null);
      flywheel = (cfg.flywheel().enabled() ? new FlywheelSubsystem(cfg.flywheel()) : null);
      pivot = (cfg.pivot().enabled() ? new PivotSubsystem(cfg.pivot()) : null);
      turret = (cfg.turret().enabled() ? new TurretSubsystem(cfg.turret()) : null);

      configureBatterySim();

      autoChooser = AutoBuilder.buildAutoChooser();
      Tunables.publish("Auto Chooser", autoChooser);

      configureBindings();

   } // RobotContainer()

   private SwerveInputStream swerveDriveInputStream()
   {
      // Field relative drive stream. Xbox sticks read negative when pushed
      // forward/left, so every axis is negated:
      // - translation: left stick forward drives away from the driver station, left
      // drives left.
      // - angular velocity: right stick right spins clockwise (YAMS' positive
      // rotation is counter-clockwise).
      // - heading: the right stick points the direction to face, so up faces away
      // from the driver station.
      // Translation is alliance relative (flipped on red) by YAMS; the heading axes
      // are flipped here to match, since a
      // field relative heading is not.
      return 
         swerve
         .getAngularVelocityStream(
            () -> -driverXbox.getLeftY(), 
            () -> -driverXbox.getLeftX(), 
            () -> -driverXbox.getRightX()
         )
         .withControllerHeadingAxis(
            () -> -driverXbox.getRightX() * allianceSign(), 
            () -> -driverXbox.getRightY() * allianceSign()
         )
         .withHeadingControl(
            () -> headingControlEnabled
         )
         .withDeadband(
            0.05
         )
         .withAllianceRelativeControl()
      ;
   } // swerveDriveInputStream() 
   
   private void configureBindings()
   {
      /**
       * trigger->command mappings.
       */
      Trigger neverTrigger = new Trigger(() -> false); // for unmapped commands.

      // Driver trigger mappings.
      Trigger zeroGyroTrigger = driverXbox.menu().and(driverXbox.view());
      Trigger sysIdFLTrigger = driverXbox.b();

      //Operator trigger mappings.
      Trigger armExtendTrigger = operatorXbox.a();
      Trigger elevatorUpTrigger = operatorXbox.b();
      Trigger flywheelSpinTrigger = operatorXbox.x();
      Trigger pivot90Trigger = operatorXbox.y();
      Trigger turretLeftTrigger = operatorXbox.a();
      Trigger turretRightTrigger = operatorXbox.b();
      Trigger turretZeroTrigger = operatorXbox.x();

      /********************************************************************/
      // Swerve.
      if (swerve != null)
      {
         swerve.setDefaultCommand(swerve.driveFieldRelative(driveStream));

         // driverXbox.a().onTrue(Commands.runOnce(() -> headingControlEnabled =
         // !headingControlEnabled));

         sysIdFLTrigger.whileTrue(swerve.sysIdModule("frontleft"));

         // driverXbox.x().whileTrue(swerve.driveToPose(new Pose2d(Meters.of(3),
         // Meters.of(3), Rotation2d.fromDegrees(180))));

         // driverXbox.y().whileTrue(swerve.driveToPoseYAMS(new Pose2d(Meters.of(3),
         // Meters.of(3), Rotation2d.fromDegrees(180))));

         zeroGyroTrigger.onTrue(swerve.zeroGyro());

         // Utility (formerly test) mode is for YAMS' live tuning: hold the drive with an
         // idle command so the default drive
         // command doesn't fight the tuning command. See the "Live tuning" section of
         // the README.
         RobotModeTriggers.utility().whileTrue(Commands.idle(swerve).withName("Live Tuning"));
      }

      /********************************************************************/
      // Arm.
      if (arm != null)
      {
         arm.setDefaultCommand(
            arm.runTo(
               Angle.ofBaseUnits(0.0, Degrees), 
               Angle.ofBaseUnits(1.0, Degrees)
            )
         );

         armExtendTrigger.whileTrue(
            arm.runTo(
               Angle.ofBaseUnits(90.0, Degrees), 
               Angle.ofBaseUnits(1.0, Degrees)
            )
         );
      }

      /********************************************************************/
      // Elevator.
      if (elevator != null)
      {
         elevator.setDefaultCommand(
            elevator.runTo(
               Distance.ofBaseUnits(0.0, Meters), 
               Distance.ofBaseUnits(0.1, Meters)
            )
         );

         elevatorUpTrigger.whileTrue(
            elevator.runTo(
               Distance.ofBaseUnits(1.0, Meters), 
               Distance.ofBaseUnits(0.1, Meters)
            )
         );
      }

      /********************************************************************/
      // Flywheel.
      if (flywheel != null)
      {
         // flywheel.setDefaultCommand(flywheel.run(AngularVelocity.ofBaseUnits(0.0,
         // RadiansPerSecond)));
         flywheel.setDefaultCommand(flywheel.set(0.0));

         flywheelSpinTrigger.whileTrue(flywheel.set(0.5));
      }
      /********************************************************************/
      // Pivot.
      if (pivot != null)
      {
         pivot.setDefaultCommand(
            pivot.runTo(
               Angle.ofBaseUnits(0.0, Degrees), 
               Angle.ofBaseUnits(1.0, Degrees)
            )
         );

         pivot90Trigger.whileTrue(
            pivot.runTo(
               Angle.ofBaseUnits(90.0, Degrees), 
               Angle.ofBaseUnits(1.0, Degrees)
            )
         );
      }

      /********************************************************************/
      // Turret.
      if (turret != null)
      {
         turret.setDefaultCommand(
            turret.hasCamera() ? 
               turret.trackTargetCommand():
               turret.runTo(Degrees.of(0.0), Degrees.of(1.0))
         );

         turretRightTrigger.whileTrue(turret.runTo(Degrees.of(90.0), Degrees.of(1.0)));
         turretLeftTrigger.whileTrue(turret.runTo(Degrees.of(-90.0), Degrees.of(1.0)));
         turretZeroTrigger.whileTrue(turret.runTo(Degrees.of(0.0), Degrees.of(1.0)));

      }
   } //configureBindings()

   private void configureBatterySim()
   {
      /**
       * Configure the simulated battery's state-of-charge curve and discharge
       * behavior.
       */

      InterpolatingDoubleTreeMap wornBatteryCurve = new InterpolatingDoubleTreeMap();
      wornBatteryCurve.put(0.00, 6.0);
      wornBatteryCurve.put(0.05, 6.5);
      wornBatteryCurve.put(0.10, 9.5);
      wornBatteryCurve.put(0.20, 10.2);
      wornBatteryCurve.put(0.40, 10.6);
      wornBatteryCurve.put(0.60, 10.9);
      wornBatteryCurve.put(0.80, 11.2);
      wornBatteryCurve.put(0.90, 11.4);
      wornBatteryCurve.put(1.00, 11.6);
      BatterySim.replaceSOCInterpolation(wornBatteryCurve);
      BatterySim.enableDischarge(18, Volts.of(11), MilliOhms.of(20));

   } //configureBatterySim()

   private static double allianceSign()
   {
      /*
       * Sign that turns a blue alliance relative input into an alliance relative one:
       * -1 on the red alliance (whose driver station faces the other way down the
       * field), 1 otherwise.
       *
       * @return -1 on the red alliance, 1 otherwise.
       */

      return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED ? -1 : 1;
   }

   public Command getAutonomousCommand()
   {
      /**
       * Use this to pass the autonomous command to the main {@link Robot} class.
       *
       * @return the command to run in autonomous
       */

      // Pass in the selected auto from the SmartDashboard as our desired autnomous
      // commmand
      return autoChooser.getSelected();
   }

}
