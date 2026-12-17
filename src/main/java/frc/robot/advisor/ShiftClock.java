package frc.robot.advisor;

/**
 * REBUILT (2026) hub shifts, worked out from the time left in TELEOP and FMS's game data. No WPILib here, so it is unit-tested.
 *
 * <p>Game manual 6.4, table 62, and docs.wpilib.org "2026 Game Data": TELEOP is 2:20. The TRANSITION SHIFT (2:20-2:10) and END GAME
 * (0:30-0:00) have both hubs active. In SHIFTS 1-4 (2:10-1:45, 1:45-1:20, 1:20-0:55, 0:55-0:30) one hub is active at a time. FMS
 * sends one letter about 3 s after AUTO: 'R' or 'B', the alliance that scored more FUEL in AUTO, whose hub goes inactive first
 * (inactive in SHIFTS 1 and 3, active in 2 and 4). Before that the letter is empty.
 */
public final class ShiftClock {
    private ShiftClock() {}

    /** TELEOP length in seconds; the ends of the shifts in time left, from the start of TELEOP down. */
    public static final double TELEOP = 140.0;
    static final double[] ENDS = { 130.0, 105.0, 80.0, 55.0, 30.0 };
    static final String[] NAMES = { "TRANSITION", "SHIFT 1", "SHIFT 2", "SHIFT 3", "SHIFT 4", "END GAME" };

    /** Which part of TELEOP: 0 transition, 1-4 the shifts, 5 end game. */
    public static int period(double timeLeft) {
        for (int i = 0; i < ENDS.length; i++) if (timeLeft > ENDS[i]) return i;
        return ENDS.length;
    }

    public static String name(double timeLeft) { return NAMES[period(timeLeft)]; }

    /** No game data yet. */
    public static final char UNKNOWN = 0;

    /** The letter of the alliance whose hub goes off first, or UNKNOWN if FMS has not sent it yet (or sent something else). */
    public static char inactiveFirst(String gameData) {
        if (gameData == null || gameData.isEmpty()) return 0;
        char c = Character.toUpperCase(gameData.charAt(0));
        return c == 'R' || c == 'B' ? c : 0;
    }

    /**
     * Is our hub active with this much TELEOP left? {@code us} is 'R' or 'B'. Unknown order (no game data yet): null in the shifts,
     * since both answers are possible; the transition and end game are always active.
     */
    public static Boolean active(double timeLeft, char us, char inactiveFirst) {
        int p = period(timeLeft);
        if (p == 0 || p == 5) return true;
        if (inactiveFirst == 0 || (us != 'R' && us != 'B')) return null;
        boolean offFirst = us == inactiveFirst;
        boolean odd = p % 2 == 1;                       // SHIFTS 1 and 3
        return offFirst ? !odd : odd;
    }

    /** A coming change of our hub: when (time left) and to what. */
    public record Change(double at, boolean on) {}

    /** The next time our hub turns on or off, after {@code timeLeft}; null if it doesn't change again or the order is unknown. */
    public static Change next(double timeLeft, char us, char inactiveFirst) {
        Boolean now = active(timeLeft, us, inactiveFirst);
        if (now == null) now = true;                    // in the transition: unknown later, but the first boundary is still checked
        for (double end : ENDS) {
            if (end >= timeLeft) continue;
            Boolean after = active(end - 0.01, us, inactiveFirst);
            if (after == null) return null;
            if (after != now) return new Change(end, after);
        }
        return null;
    }

    /** The one line for the drive team. */
    public static String line(double timeLeft, char us, char inactiveFirst) {
        if (timeLeft < 0) return "";
        Boolean a = active(timeLeft, us, inactiveFirst);
        String state = a == null ? "hub ?" : a ? "HUB ON" : "hub off";
        Change c = next(timeLeft, us, inactiveFirst);
        String tail;
        if (c != null) tail = (c.on() ? " - ON in " : " - OFF in ") + (int) Math.ceil(timeLeft - c.at());
        else if (inactiveFirst == 0 && period(timeLeft) < 5) tail = " - order not sent yet";
        else tail = "";
        return name(timeLeft) + ": " + state + tail;
    }

    /** Warnings come this many seconds before a change. */
    public static final double WARN = 5.0;

    /**
     * A warning to give between two readings of the time left ({@code before} the last loop, {@code now} this loop): the change
     * whose warning time (change + WARN) was crossed, or null. A jump of more than a second (the clock reset, a practice match
     * restarted) gives nothing, so a stale warning is never given late.
     */
    public static Change warning(double before, double now, char us, char inactiveFirst) {
        if (before < 0 || now < 0 || before - now > 1.0 || now >= before) return null;
        Change c = next(now, us, inactiveFirst);
        if (c == null) return null;
        double warnAt = c.at() + WARN;
        return before > warnAt && now <= warnAt ? c : null;
    }

    /**
     * Rumble patterns, strength 0-1 at {@code t} seconds after it started; negative when finished. ON: two short; OFF: one long.
     */
    public static double rumble(boolean on, double t) {
        if (t < 0) return 0;
        if (on) {
            if (t < 0.2) return 1;
            if (t < 0.35) return 0;
            if (t < 0.55) return 1;
            return -1;
        }
        return t < 0.8 ? 1 : -1;
    }
}
