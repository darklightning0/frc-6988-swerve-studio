// The safety layer's checks through JUnit, so `./gradlew test` (and the team's CI) runs them in the robot project.
package frc.robot.studio;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

import org.junit.jupiter.api.Test;

class StudioGuardTest {
    @Test
    void everyGuardHolds() {
        List<String> failed = new StudioGuardChecks().run();
        assertTrue(failed.isEmpty(), String.join("\n", failed));
    }
}
