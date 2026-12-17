// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.studio.LimelightFusion;
import frc.robot.studio.StudioDrive;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.studio.StudioGuard;
import frc.robot.advisor.HubAdvisor;

public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    /* Ordinate 2D studio: while the driver HOLDS the right trigger (the deadman), in teleop, the studio's virtual robot drives
       this one, through StudioGuard's rules (0.5 m/s, 100 ms timeout). Let go and the joystick drives again. */
    public final StudioDrive studio = new StudioDrive(() -> joystick.getRightTriggerAxis() > 0.5, StudioGuard.firstRuns());
    // The two Limelights' names, as set on each one's web page (Settings → hostname): one at the front, one at the back
    private static final String[] LIMELIGHTS = { "limelight-front", "limelight-back" };

    /* Driver advisor step 1: the hub shift clock (Advisor/ in NetworkTables) and a rumble 5 s before our hub turns on or off. */
    public final HubAdvisor advisor = new HubAdvisor(joystick.getHID());

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        // A and B wait while the studio drives (they would take the drivetrain over)
        joystick.a().and(() -> !studio.takingOver()).whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.b().and(() -> !studio.takingOver()).whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));

        // Run SysId routines when holding back/start and X/Y (not while the studio drives, like A and B). Each test stops by
        // itself (SMALL_SPACE in CommandSwerveDrivetrain): start from the middle of the 2 x 2 m square.
        // Note that each routine should be run exactly once in a single log.
        joystick.back().and(joystick.y()).and(() -> !studio.takingOver()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).and(() -> !studio.takingOver()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).and(() -> !studio.takingOver()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).and(() -> !studio.takingOver()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // Reset the field-centric heading on left bumper press.
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        drivetrain.registerTelemetry(logger::telemeterize);

        // Wheel offsets from straightened wheels, disabled only (OffsetCapture): a SmartDashboard button prints the lines to paste.
        OffsetCapture.install(drivetrain);

        // The studio drives while it is allowed to (StudioGuard decides every loop). "Enabled" is part of the trigger: disabling cancels
        // the command, and a trigger that stayed true through a disable (deadman still held) would never start it again (found in the
        // WPILib simulator, 2026-12-14: after disable and enable the guard said "following the studio" and the robot stood still).
        new Trigger(() -> studio.takingOver() && DriverStation.isEnabled()).whileTrue(drivetrain.applyRequest(() -> studio.request(drivetrain.getState().Pose)));
    }

    /** Every loop, before the scheduler: the studio's decision and the Limelight's position. */
    public void studioPeriodic() {
        studio.periodic();
        advisor.periodic();
        for (String ll : LIMELIGHTS) LimelightFusion.update(drivetrain, ll);   // each camera that sees a tag adds its measurement
    }

    /** While disabled: the robot's position set from the tags (MegaTag1). */
    public void studioSeed() { for (String ll : LIMELIGHTS) if (LimelightFusion.seed(drivetrain, ll)) break; }

    public Command getAutonomousCommand() {
        // Simple drive forward auton
        final var idle = new SwerveRequest.Idle();
        return Commands.sequence(
            // Reset our field centric heading to match the robot
            // facing away from our alliance station wall (0 deg).
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
            // Then slowly drive forward (away from us) for 5 seconds.
            drivetrain.applyRequest(() ->
                drive.withVelocityX(0.5)
                    .withVelocityY(0)
                    .withRotationalRate(0)
            )
            .withTimeout(5.0),
            // Finally idle for the rest of auton
            drivetrain.applyRequest(() -> idle)
        );
    }
}
