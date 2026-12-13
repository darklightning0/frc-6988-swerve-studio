// The checks of the safety layer, with no robot and no WPILib: run with plain Java (robot_bridge/robot_side/check.sh) or through
// JUnit in the team's project (StudioGuardTest.java). Every guard of R22 is here: the button, disabled, not teleop, a stale message,
// the studio going quiet, not armed, not a number, the clamp, the acceleration limit, an immediate stop.
package frc.robot.studio;

import java.util.ArrayList;
import java.util.List;

public final class StudioGuardChecks {
    private final List<String> failed = new ArrayList<>();
    private int passed = 0;

    private void check(String name, boolean ok, Object detail) {
        if (ok) passed++; else failed.add(name + " :: " + detail);
    }

    private static double[] msg(double seq, double vx, double vy, double w, double armed) { return new double[] {seq, vx, vy, w, armed}; }

    /** Runs the robot's loop from t0 for `secs` at 50 Hz with a studio sending (vx, vy, w) 50 times a second; returns the last decision. */
    private static StudioGuard.Decision drive(StudioGuard g, double[] t, double secs, boolean deadman, double vx, double vy, double w, double[] seq) {
        StudioGuard.Decision d = null;
        for (double end = t[0] + secs; t[0] < end - 1e-9; t[0] += 0.02) d = g.update(t[0], true, true, deadman, msg(++seq[0], vx, vy, w, 1));
        return d;
    }

    public List<String> run() {
        double[] t = {100}, seq = {0};
        // the button
        StudioGuard g = StudioGuard.firstRuns();
        StudioGuard.Decision d = g.update(t[0], true, true, false, msg(1, 0.3, 0, 0, 1));
        check("no button: the robot is not taken over (the joystick drives)", !d.takeOver && d.status.equals(StudioGuard.OFF), d);
        d = g.update(t[0] += 0.02, true, true, true, msg(1, 0.3, 0, 0, 1));
        check("button pressed, but the message is from before: it stands still", d.takeOver && !d.moving() && d.status.contains("waiting"), d);
        d = g.update(t[0] += 0.02, true, true, true, msg(2, 0.3, 0, 0, 1));
        check("a new message after the press: it follows", d.moving() && d.status.equals(StudioGuard.FOLLOWING), d);
        seq[0] = 2;
        d = drive(g, t, 1.0, true, 0.3, 0, 0, seq);
        check("after the ramp it drives at the asked 0.3 m/s", Math.abs(d.vx - 0.3) < 1e-9 && d.vy == 0, d);
        d = g.update(t[0] += 0.02, true, true, false, msg(++seq[0], 0.3, 0, 0, 1));
        check("let go of the button: not taken over at once", !d.takeOver, d);
        // disabled, not teleop
        d = g.update(t[0] += 0.02, false, true, true, msg(++seq[0], 0.3, 0, 0, 1));
        check("disabled: it stands still", d.takeOver && !d.moving() && d.status.contains("disabled"), d);
        d = g.update(t[0] += 0.02, true, false, true, msg(++seq[0], 0.3, 0, 0, 1));
        check("autonomous or test: it stands still", !d.moving() && d.status.contains("teleop"), d);
        // the studio goes quiet: a stop within 100 ms, at once (not ramped down)
        g = StudioGuard.firstRuns(); t[0] = 200; seq[0] = 0;
        g.update(t[0], true, true, true, null);
        d = drive(g, t, 1.0, true, 0.4, 0, 0, seq);
        check("following at 0.4 m/s", Math.abs(d.vx - 0.4) < 1e-9, d);
        double[] last = msg(seq[0], 0.4, 0, 0, 1);
        double stoppedAt = -1;
        for (int i = 0; i < 10; i++) { d = g.update(t[0] += 0.02, true, true, true, last); if (!d.moving() && stoppedAt < 0) stoppedAt = (i + 1) * 0.02; }
        check("the same message over and over (the studio stopped): stopped within 100 ms", stoppedAt > 0 && stoppedAt <= 0.1 + 1e-9, stoppedAt);
        check("... and says why", d.status.contains("quiet"), d);
        check("... and the stop is immediate (no ramp down)", d.vx == 0 && d.vy == 0 && d.omega == 0, d);
        d = g.update(t[0] += 0.02, true, true, true, msg(++seq[0], 0.4, 0, 0, 1));
        check("messages again: it follows again, ramping up from still", d.moving() && d.vx <= 2.0 * 0.02 + 1e-9, d);
        // not armed, not a number, nothing at all
        d = g.update(t[0] += 0.02, true, true, true, msg(++seq[0], 0.4, 0, 0, 0));
        check("the studio not armed: it stands still", !d.moving() && d.status.contains("armed"), d);
        d = g.update(t[0] += 0.02, true, true, true, msg(++seq[0], Double.NaN, 0, 0, 1));
        check("a NaN: it stands still", !d.moving() && d.status.contains("number"), d);
        d = g.update(t[0] += 0.02, true, true, true, msg(++seq[0], Double.POSITIVE_INFINITY, 0, 0, 1));
        check("an infinity: it stands still", !d.moving(), d);
        d = g.update(t[0] += 0.02, true, true, true, new double[] {++seq[0], 1});
        check("a short message: it stands still", !d.moving(), d);
        StudioGuard fresh = StudioGuard.firstRuns();
        d = fresh.update(1, true, true, true, null);
        check("no message ever: it stands still", d.takeOver && !d.moving(), d);
        // the clamp and the acceleration limit
        g = StudioGuard.firstRuns(); t[0] = 300; seq[0] = 0;
        g.update(t[0], true, true, true, null);
        d = drive(g, t, 2.0, true, 3, 4, 20, seq);
        check("5 m/s asked: clamped to 0.5 m/s, same direction", Math.abs(Math.hypot(d.vx, d.vy) - 0.5) < 1e-9 && Math.abs(d.vy / d.vx - 4.0 / 3) < 1e-9, d);
        check("20 rad/s asked: clamped to 1.5", Math.abs(d.omega - 1.5) < 1e-9, d);
        g = StudioGuard.firstRuns(); t[0] = 400; seq[0] = 0;
        g.update(t[0], true, true, true, null);
        d = drive(g, t, 0.1, true, 0.5, 0, 0, seq);
        check("from still, 0.1 s later it is at most 2 m/s² × 0.1 s = 0.2 m/s", d.vx <= 0.2 + 1e-9 && d.vx > 0.15, d);
        d = drive(g, t, 0.5, true, 0.5, 0, 0, seq);
        d = g.update(t[0] += 0.02, true, true, true, msg(++seq[0], 0, 0, 0, 1));
        check("asked to stop while at 0.5 m/s: it stops at once", d.vx == 0, d);
        d = g.update(t[0] += 0.02, true, true, true, msg(++seq[0], -0.5, 0, 0, 1));
        check("reversing from still is ramped too", d.vx < 0 && d.vx >= -0.04 - 1e-9, d);
        // the counts the robot logs
        check("the counts of loops taken and refused go up", g.taken() > 0 && fresh.refused() == 1, g.taken() + " " + fresh.refused());
        check("each change of state is counted once (for the log)", g.changes() >= 2, g.changes());
        boolean threw = false;
        try { new StudioGuard(0, 1, 1, 1, 0.1); } catch (IllegalArgumentException e) { threw = true; }
        check("limits of zero are refused", threw, "");
        return failed;
    }

    public int passed() { return passed; }

    public static void main(String[] args) {
        StudioGuardChecks c = new StudioGuardChecks();
        List<String> f = c.run();
        for (String s : f) System.out.println("FAIL " + s);
        System.out.println("StudioGuard: " + c.passed() + " passed, " + f.size() + " failed");
        System.exit(f.isEmpty() ? 0 : 1);
    }
}
