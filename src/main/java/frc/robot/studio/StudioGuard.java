// Ordinate 2D, FRC plugin step 4: the robot-side safety layer (reports/12-frc-plugin.md R22).
// Plain Java, no WPILib: every rule is tested without a robot (src/test/java/frc/robot/studio/StudioGuardChecks.java).
// StudioDrive.java connects it to the robot.
package frc.robot.studio;

/**
 * Decides, every robot loop (20 ms), whether the studio's speeds may drive the robot, and how fast.
 *
 * <p>The studio sends {@code [seq, vx, vy, omega, armed]}: a counter that goes up with every message (50 a second), the speed in the
 * robot's own field frame (its odometry: metres per second along the pose's x and y), the turning rate (radians per second,
 * counter-clockwise) and 1 when the studio's user has armed it. The robot follows it only while ALL of these hold:
 * <ul>
 *   <li>a person holds the deadman button on the driver's controller (let go: the joystick drives, as always);</li>
 *   <li>the Driver Station has the robot enabled, in teleop (this class never enables anything);</li>
 *   <li>a message arrived after the button was pressed (one left over from before is never acted on);</li>
 *   <li>the studio's messages keep coming: a counter that has not moved for {@code timeout} seconds stops the robot (at 50 loops a second and 0.1 s: the fifth loop);</li>
 *   <li>the studio is armed and the numbers are finite.</li>
 * </ul>
 * While the button is held and any of these fails, the robot stands still (it does not go back to the joystick). The speed is clamped
 * to {@code maxSpeed} and {@code maxOmega} and may grow by at most {@code maxAccel} / {@code maxAlpha} per second; slowing down and
 * stopping are never held back. {@link #status()} says what it is doing, for the studio and the robot's log.
 */
public final class StudioGuard {
    /** What to do this loop: take over and drive at (vx, vy, omega) in the field frame (zero: stand still), or not take over. */
    public static final class Decision {
        public final boolean takeOver;
        public final double vx, vy, omega;
        public final String status;

        Decision(boolean takeOver, double vx, double vy, double omega, String status) {
            this.takeOver = takeOver; this.vx = vx; this.vy = vy; this.omega = omega; this.status = status;
        }

        public boolean moving() { return takeOver && (vx != 0 || vy != 0 || omega != 0); }

        @Override
        public String toString() { return status + (takeOver ? String.format(" (%.3f, %.3f, %.3f)", vx, vy, omega) : ""); }
    }

    public static final String OFF = "off: the deadman button is not held";
    public static final String FOLLOWING = "following the studio";

    private final double maxSpeed, maxOmega, maxAccel, maxAlpha, timeout;
    private boolean held = false;
    private double pressedAt = Double.NEGATIVE_INFINITY;
    private double lastSeq = Double.NaN, lastSeqAt = Double.NEGATIVE_INFINITY, lastNow = Double.NaN;
    private double vx = 0, vy = 0, omega = 0;   // what was given last loop (for the acceleration limit)
    private String status = OFF;
    private long taken = 0, refused = 0, changes = 0;

    /**
     * @param maxSpeed the top speed the studio may ask for, m/s
     * @param maxOmega the top turning rate, rad/s
     * @param maxAccel how fast the speed may grow, m/s² (a stop is not limited)
     * @param maxAlpha how fast the turning rate may grow, rad/s²
     * @param timeout seconds without a new message before the robot stops
     */
    public StudioGuard(double maxSpeed, double maxOmega, double maxAccel, double maxAlpha, double timeout) {
        if (!(maxSpeed > 0 && maxOmega > 0 && maxAccel > 0 && maxAlpha > 0 && timeout > 0)) throw new IllegalArgumentException("the limits must be positive");
        this.maxSpeed = maxSpeed; this.maxOmega = maxOmega; this.maxAccel = maxAccel; this.maxAlpha = maxAlpha; this.timeout = timeout;
    }

    /** The first runs' limits: 0.5 m/s, 1.5 rad/s, 2 m/s², 6 rad/s², a stop after 100 ms without a message. */
    public static StudioGuard firstRuns() { return new StudioGuard(0.5, 1.5, 2.0, 6.0, 0.1); }

    /**
     * One robot loop.
     *
     * @param now the robot's clock in seconds (Timer.getFPGATimestamp())
     * @param enabled the Driver Station has the robot enabled
     * @param teleop it is in teleop (not autonomous, not test)
     * @param deadman the deadman button is held now
     * @param cmd the studio's latest message (null or short: none yet)
     */
    public Decision update(double now, boolean enabled, boolean teleop, boolean deadman, double[] cmd) {
        double dt = Double.isNaN(lastNow) ? 0.02 : Math.max(0, Math.min(0.1, now - lastNow));
        lastNow = now;
        if (cmd != null && cmd.length >= 5 && Double.isFinite(cmd[0]) && cmd[0] != lastSeq) { lastSeq = cmd[0]; lastSeqAt = now; }   // a new message
        if (!deadman) {
            held = false;
            vx = vy = omega = 0;
            return report(new Decision(false, 0, 0, 0, OFF), false);
        }
        if (!held) { held = true; pressedAt = now; vx = vy = omega = 0; }
        String why = null;
        if (!enabled) why = "stopped: the robot is disabled";
        else if (!teleop) why = "stopped: not in teleop";
        else if (cmd == null || cmd.length < 5) why = "stopped: no message from the studio";
        else if (!(lastSeqAt > pressedAt)) why = "stopped: waiting for a new message from the studio";
        else if (now - lastSeqAt >= timeout - 1e-6) why = "stopped: the studio went quiet";
        else if (!(Double.isFinite(cmd[1]) && Double.isFinite(cmd[2]) && Double.isFinite(cmd[3]))) why = "stopped: a message that is not a number";
        else if (cmd[4] != 1) why = "stopped: the studio is not armed";
        if (why != null) { vx = vy = omega = 0; return report(new Decision(true, 0, 0, 0, why), false); }
        // the clamp, then the acceleration limit (it only holds back growing; slowing down passes at once)
        double tx = cmd[1], ty = cmd[2], tw = Math.max(-maxOmega, Math.min(maxOmega, cmd[3]));
        double sp = Math.hypot(tx, ty);
        if (sp > maxSpeed) { tx *= maxSpeed / sp; ty *= maxSpeed / sp; }
        double dx = tx - vx, dy = ty - vy, dv = Math.hypot(dx, dy), lim = maxAccel * dt;
        if (dv > lim && Math.hypot(tx, ty) > Math.hypot(vx, vy)) { tx = vx + dx * lim / dv; ty = vy + dy * lim / dv; }
        double dw = tw - omega, wl = maxAlpha * dt;
        if (Math.abs(dw) > wl && Math.abs(tw) > Math.abs(omega)) tw = omega + Math.signum(dw) * wl;
        vx = tx; vy = ty; omega = tw;
        return report(new Decision(true, vx, vy, omega, FOLLOWING), true);
    }

    private Decision report(Decision d, boolean took) {
        if (took) taken++;
        else if (d.takeOver) refused++;
        if (!d.status.equals(status)) { status = d.status; changes++; }
        return d;
    }

    /** What it is doing now, one line (published to the studio and logged when it changes). */
    public String status() { return status; }
    /** How many times the status changed (a new count means: log it). */
    public long changes() { return changes; }
    /** Loops in which the studio's speed was used. */
    public long taken() { return taken; }
    /** Loops in which the button was held but the robot was kept still. */
    public long refused() { return refused; }
    public double maxSpeed() { return maxSpeed; }
    public double maxOmega() { return maxOmega; }
}
