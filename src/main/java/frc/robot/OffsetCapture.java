package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Wheel offsets from straightened wheels, without hand arithmetic (test day 1, 2026-12-17: three wheels pointed a few degrees off, and
 * offsets worked out by hand from readings taken with the wheels not straightened made it worse).
 *
 * <p>Robot disabled. Turn all four wheels straight forward by hand against a ruler, every bevel gear on the same side as when the
 * offsets were first made. Press "Offsets/Capture" on SmartDashboard (or Shuffleboard / Elastic). The four lines to paste into
 * TunerConstants.java are printed in the Driver Station console. Nothing moves: it only reads the CANcoders, and it refuses while enabled.
 *
 * <p>Each CANcoder's reading already has the offset in this code applied, so a straight wheel should read 0. The new offset is the old one
 * minus the reading. A reading over a quarter turn means a wheel was not straight or its bevel faces the other way: it says so and prints
 * nothing for that wheel.
 */
public final class OffsetCapture {
    private static final String[] NAMES = {"FrontLeft", "FrontRight", "BackLeft", "BackRight"};
    private static final SwerveModuleConstants<?, ?, ?>[] MODULES = {
        TunerConstants.FrontLeft, TunerConstants.FrontRight, TunerConstants.BackLeft, TunerConstants.BackRight
    };
    private static final double QUARTER_TURN = 0.25;

    private OffsetCapture() {}

    /** The new offset in rotations, in [-0.5, 0.5): the old one minus what a straight wheel reads. */
    static double newOffset(double oldOffset, double reading) {
        double v = oldOffset - reading;
        return v - Math.floor(v + 0.5);
    }

    /** Puts the button and each wheel's reading in degrees (0 when straight) on SmartDashboard. */
    public static void install(CommandSwerveDrivetrain drivetrain) {
        SmartDashboard.putData("Offsets/Capture", capture(drivetrain));
    }

    /** Called every loop: each wheel's reading in degrees, so straightening can be watched. */
    public static void publish(CommandSwerveDrivetrain drivetrain) {
        for (int i = 0; i < 4; i++) {
            SmartDashboard.putNumber("Offsets/" + NAMES[i] + " deg", reading(drivetrain, i) * 360.0);
        }
    }

    private static double reading(CommandSwerveDrivetrain drivetrain, int i) {
        return drivetrain.getModule(i).getEncoder().getAbsolutePosition().refresh().getValueAsDouble();
    }

    private static Command capture(CommandSwerveDrivetrain drivetrain) {
        return Commands.runOnce(() -> {
            if (!DriverStation.isDisabled()) {
                System.out.println("[Offsets] Refused: disable the robot first.");
                return;
            }
            System.out.println("[Offsets] Paste into src/main/java/frc/robot/generated/TunerConstants.java:");
            for (int i = 0; i < 4; i++) {
                double r = reading(drivetrain, i);
                double old = MODULES[i].EncoderOffset;
                if (Math.abs(r) > QUARTER_TURN) {
                    System.out.printf("[Offsets] %s reads %.1f deg: not straight, or its bevel faces the other way. Skipped.%n", NAMES[i], r * 360.0);
                    continue;
                }
                System.out.printf("    private static final Angle k%sEncoderOffset = Rotations.of(%.6f);   // was %.6f, read %.1f deg%n",
                        NAMES[i], newOffset(old, r), old, r * 360.0);
            }
        }).ignoringDisable(true);
    }
}
