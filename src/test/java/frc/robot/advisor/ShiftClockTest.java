package frc.robot.advisor;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class ShiftClockTest {
    @Test
    void periodsFollowTheManual() {
        assertEquals("TRANSITION", ShiftClock.name(140));
        assertEquals("TRANSITION", ShiftClock.name(130.5));
        assertEquals("SHIFT 1", ShiftClock.name(130));
        assertEquals("SHIFT 2", ShiftClock.name(105));
        assertEquals("SHIFT 3", ShiftClock.name(80));
        assertEquals("SHIFT 4", ShiftClock.name(55));
        assertEquals("END GAME", ShiftClock.name(30));
        assertEquals("END GAME", ShiftClock.name(0));
    }

    @Test
    void gameDataIsOneLetter() {
        assertEquals(0, ShiftClock.inactiveFirst(""));
        assertEquals(0, ShiftClock.inactiveFirst(null));
        assertEquals(0, ShiftClock.inactiveFirst("X"));
        assertEquals('R', ShiftClock.inactiveFirst("R"));
        assertEquals('B', ShiftClock.inactiveFirst("b"));
    }

    @Test
    void theAutoWinnerIsOffInShifts1And3() {
        // red won AUTO ('R'): red off in 1 and 3, on in 2 and 4; blue the other way
        assertEquals(false, ShiftClock.active(120, 'R', 'R'));
        assertEquals(true, ShiftClock.active(100, 'R', 'R'));
        assertEquals(false, ShiftClock.active(70, 'R', 'R'));
        assertEquals(true, ShiftClock.active(40, 'R', 'R'));
        assertEquals(true, ShiftClock.active(120, 'B', 'R'));
        assertEquals(false, ShiftClock.active(100, 'B', 'R'));
        assertEquals(true, ShiftClock.active(70, 'B', 'R'));
        assertEquals(false, ShiftClock.active(40, 'B', 'R'));
    }

    @Test
    void transitionAndEndGameAreAlwaysOn() {
        assertEquals(true, ShiftClock.active(135, 'R', ShiftClock.UNKNOWN));
        assertEquals(true, ShiftClock.active(10, 'B', ShiftClock.UNKNOWN));
        assertNull(ShiftClock.active(120, 'R', ShiftClock.UNKNOWN));       // order not sent yet
    }

    @Test
    void nextChange() {
        // red, red off first: off at 2:10, on at 1:45, off at 1:20, on at 0:55, then stays on
        assertEquals(new ShiftClock.Change(130, false), ShiftClock.next(140, 'R', 'R'));
        assertEquals(new ShiftClock.Change(105, true), ShiftClock.next(120, 'R', 'R'));
        assertEquals(new ShiftClock.Change(55, true), ShiftClock.next(70, 'R', 'R'));
        assertNull(ShiftClock.next(40, 'R', 'R'));
        // blue, red off first: on through the transition into SHIFT 1, off at 1:45 ... on again at 0:30
        assertEquals(new ShiftClock.Change(105, false), ShiftClock.next(140, 'B', 'R'));
        assertEquals(new ShiftClock.Change(30, true), ShiftClock.next(50, 'B', 'R'));
        assertNull(ShiftClock.next(140, 'B', ShiftClock.UNKNOWN));
    }

    @Test
    void lineForTheDriveTeam() {
        assertEquals("TRANSITION: HUB ON - OFF in 10", ShiftClock.line(140, 'R', 'R'));
        assertEquals("SHIFT 1: hub off - ON in 15", ShiftClock.line(120, 'R', 'R'));
        assertEquals("SHIFT 1: hub ? - order not sent yet", ShiftClock.line(120, 'R', ShiftClock.UNKNOWN));
        assertEquals("END GAME: HUB ON", ShiftClock.line(20, 'R', 'R'));
    }

    @Test
    void warningOnceFiveSecondsBefore() {
        // red off first: the change at 130 is warned at 135
        assertNull(ShiftClock.warning(135.04, 135.02, 'R', 'R'));
        assertEquals(new ShiftClock.Change(130, false), ShiftClock.warning(135.01, 134.99, 'R', 'R'));
        assertNull(ShiftClock.warning(134.99, 134.97, 'R', 'R'));
        // the field's whole-second clock
        assertEquals(new ShiftClock.Change(105, true), ShiftClock.warning(111, 110, 'R', 'R'));
        // a jump (practice restarted) or no clock gives nothing
        assertNull(ShiftClock.warning(140, 134, 'R', 'R'));
        assertNull(ShiftClock.warning(-1, 134.99, 'R', 'R'));
        // blue with red off first: nothing at 130 (blue stays on), so nothing is warned at 135
        assertNull(ShiftClock.warning(135.01, 134.99, 'B', 'R'));
    }

    @Test
    void everyChangeOfAMatchIsWarnedOnce() {
        for (char us : new char[] { 'R', 'B' }) for (char first : new char[] { 'R', 'B' }) {
            int n = 0;
            for (double t = 140; t > 0; t -= 0.02) if (ShiftClock.warning(t, t - 0.02, us, first) != null) n++;
            assertEquals(4, n, "us " + us + " first " + first);     // four of the five boundaries change our hub
        }
    }

    @Test
    void rumblePatterns() {
        assertEquals(1, ShiftClock.rumble(true, 0.1));
        assertEquals(0, ShiftClock.rumble(true, 0.3));
        assertEquals(1, ShiftClock.rumble(true, 0.5));
        assertTrue(ShiftClock.rumble(true, 0.6) < 0);
        assertEquals(1, ShiftClock.rumble(false, 0.7));
        assertTrue(ShiftClock.rumble(false, 0.9) < 0);
    }
}
