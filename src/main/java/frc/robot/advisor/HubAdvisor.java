package frc.robot.advisor;

import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.Timer;

/**
 * Driver advisor step 1 (Ordinate 2D robot_bridge/DRIVER_ADVISOR.md): the hub shift clock. In TELEOP it publishes under
 * {@code Advisor/} our hub's state and one line for the drive team, and rumbles the driver's controller 5 s before our hub
 * turns on (two short) or off (one long). It never drives. {@code Advisor/Rumble} (default on) lets the drivers turn the rumble off.
 *
 * <p>Time left: on the field, the DS match time (it counts down). Off the field the DS time counts up in plain TELEOP, so the
 * clock is our own timer from the start of TELEOP (also right in the DS practice match). To try it off the field, type R or B in
 * the Driver Station's Setup tab, Game Data box.
 */
public final class HubAdvisor {
    private final GenericHID[] rumblers;
    private final Timer sinceTeleop = new Timer();
    private double lastLeft = -1;
    private ShiftClock.Change rumbling;
    private final Timer rumbleTimer = new Timer();

    private final StringPublisher line, shift, order;
    private final BooleanPublisher hubOn, known;
    private final DoublePublisher left, toChange;
    private final BooleanEntry rumbleOn;

    /** @param rumblers the controllers to rumble (the driver's, and the second driver's when it has one) */
    public HubAdvisor(GenericHID... rumblers) {
        this.rumblers = rumblers;
        NetworkTable t = NetworkTableInstance.getDefault().getTable("Advisor");
        line = t.getStringTopic("Line").publish();
        shift = t.getStringTopic("Shift").publish();
        order = t.getStringTopic("InactiveFirst").publish();
        hubOn = t.getBooleanTopic("HubOn").publish();
        known = t.getBooleanTopic("OrderKnown").publish();
        left = t.getDoubleTopic("TimeLeft").publish();
        toChange = t.getDoubleTopic("NextChangeIn").publish();
        rumbleOn = t.getBooleanTopic("Rumble").getEntry(true);
        rumbleOn.setDefault(true);
        line.set("");
    }

    /** Call from teleopInit. */
    public void teleopInit() {
        sinceTeleop.restart();
        lastLeft = -1;
    }

    /** Call every loop (robotPeriodic). */
    public void periodic() {
        if (!DriverStation.isTeleopEnabled()) {
            stopRumble();
            lastLeft = -1;
            line.set(DriverStation.isAutonomousEnabled() ? "AUTO: both hubs on" : "");
            return;
        }
        double now = DriverStation.isFMSAttached() ? DriverStation.getMatchTime() : ShiftClock.TELEOP - sinceTeleop.get();
        var alliance = DriverStation.getAlliance();
        char us = alliance.isEmpty() ? 0 : alliance.get() == DriverStation.Alliance.Red ? 'R' : 'B';
        char first = ShiftClock.inactiveFirst(DriverStation.getGameSpecificMessage());

        Boolean on = ShiftClock.active(now, us, first);
        ShiftClock.Change next = ShiftClock.next(now, us, first);
        line.set(ShiftClock.line(now, us, first));
        shift.set(ShiftClock.name(now));
        order.set(first == 0 ? "" : String.valueOf(first));
        known.set(on != null);
        hubOn.set(on != null && on);
        left.set(now);
        toChange.set(next == null ? -1 : now - next.at());

        ShiftClock.Change warn = ShiftClock.warning(lastLeft, now, us, first);
        if (warn != null && rumbleOn.get()) {
            rumbling = warn;
            rumbleTimer.restart();
        }
        lastLeft = now;

        if (rumbling != null) {
            double s = ShiftClock.rumble(rumbling.on(), rumbleTimer.get());
            if (s < 0) stopRumble();
            else for (GenericHID h : rumblers) h.setRumble(RumbleType.kBothRumble, s);
        }
    }

    private void stopRumble() {
        rumbling = null;
        for (GenericHID h : rumblers) h.setRumble(RumbleType.kBothRumble, 0);
    }
}
