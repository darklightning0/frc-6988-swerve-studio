package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class OffsetCaptureTest {
    @Test
    void aStraightWheelKeepsItsOffset() {
        assertEquals(0.099121, OffsetCapture.newOffset(0.099121, 0.0), 1e-9);
    }

    @Test
    void aWheelReadingOffByTheTurnMovesItsOffsetBack() {
        // front right, test day 1: read -0.0259 rotations (9 degrees) when straight
        assertEquals(0.125021, OffsetCapture.newOffset(0.099121, -0.0259), 1e-9);
    }

    @Test
    void theResultStaysWithinHalfATurn() {
        assertEquals(-0.45, OffsetCapture.newOffset(0.45, -0.1), 1e-9);    // 0.55 wraps to -0.45
        assertEquals(0.45, OffsetCapture.newOffset(-0.45, 0.1), 1e-9);     // -0.55 wraps to 0.45
    }
}
