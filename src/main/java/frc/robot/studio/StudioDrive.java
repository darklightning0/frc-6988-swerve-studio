// Ordinate 2D, FRC plugin step 4: the robot listens to the studio, only through StudioGuard (reports/12-frc-plugin.md R22).
// The only file that touches WPILib and the drivetrain. See robot_bridge/robot_side/README.md for the three lines that wire it in.
package frc.robot.studio;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;

import java.util.function.BooleanSupplier;

/**
 * Reads the studio's speed from NetworkTables ({@code Ordinate2D/Command}), lets {@link StudioGuard} decide, and turns the decision into
 * a swerve request. Publishes what it does ({@code Ordinate2D/Status}, {@code Ordinate2D/Limits}) so the studio can show it, and writes
 * every change to the robot's log (DataLogManager: the .wpilog on the roboRIO and the console).
 *
 * <p>Call {@link #periodic()} once per loop BEFORE the CommandScheduler runs; bind {@link #request(Pose2d)} to the drivetrain while
 * {@link #takingOver()} is true. It never enables the robot and never acts while the robot is disabled.
 */
public final class StudioDrive {
    private final StudioGuard guard;
    private final BooleanSupplier deadman;
    private final DoubleArraySubscriber command;
    private final StringPublisher status;
    private final DoubleArrayPublisher limits;
    private final SwerveRequest.RobotCentric drive = new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.Velocity);   // closed loop: open-loop voltage lost ~20 % to friction at the studio's 0.5 m/s (simulator, 2026-12-14)
    private StudioGuard.Decision decision = null;
    private long logged = -1;

    /**
     * @param deadman true while a person holds the deadman button (for example {@code () -> driverJoystick.getRightTriggerAxis() > 0.5})
     * @param guard the limits ({@link StudioGuard#firstRuns()} for the first runs)
     */
    public StudioDrive(BooleanSupplier deadman, StudioGuard guard) {
        this.deadman = deadman;
        this.guard = guard;
        NetworkTable t = NetworkTableInstance.getDefault().getTable("Ordinate2D");
        command = t.getDoubleArrayTopic("Command").subscribe(new double[0], PubSubOption.periodic(0.01));
        status = t.getStringTopic("Status").publish();
        limits = t.getDoubleArrayTopic("Limits").publish();
        limits.set(new double[] {guard.maxSpeed(), guard.maxOmega()});
        status.set(guard.status());
    }

    /** Once per robot loop, before the CommandScheduler: reads the studio, decides, reports. */
    public void periodic() {
        double[] cmd = command.get();
        decision = guard.update(Timer.getFPGATimestamp(), DriverStation.isEnabled(), DriverStation.isTeleopEnabled(), deadman.getAsBoolean(),
                cmd.length >= 5 ? cmd : null);
        status.set(decision.status);
        if (guard.changes() != logged) {
            logged = guard.changes();
            DataLogManager.log("Ordinate2D: " + decision + " (loops taken " + guard.taken() + ", kept still " + guard.refused() + ")");
        }
    }

    /** True while the deadman button is held: the studio's speed (or standing still) replaces the joystick. */
    public boolean takingOver() { return decision != null && decision.takeOver; }

    /** The swerve request for this loop: the guard's field-frame speed turned into the robot's own frame with the robot's heading. */
    public SwerveRequest request(Pose2d pose) {
        StudioGuard.Decision d = decision;
        if (d == null || !d.takeOver) return drive.withVelocityX(0).withVelocityY(0).withRotationalRate(0);
        double c = pose.getRotation().getCos(), s = pose.getRotation().getSin();
        return drive.withVelocityX(c * d.vx + s * d.vy).withVelocityY(-s * d.vx + c * d.vy).withRotationalRate(d.omega);
    }
}
