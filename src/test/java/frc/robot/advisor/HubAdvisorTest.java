package frc.robot.advisor;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** The advisor in the WPILib simulator: a red robot, red won AUTO ('R'), off the field (our own clock). */
class HubAdvisorTest {
    XboxController pad;
    XboxControllerSim padSim;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        pad = new XboxController(3);
        padSim = new XboxControllerSim(pad);
        DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
        DriverStationSim.setFmsAttached(false);
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setGameSpecificMessage("R");
        DriverStationSim.notifyNewData();
    }

    @AfterEach
    void tearDown() {
        DriverStationSim.setEnabled(false);
        DriverStationSim.setGameSpecificMessage("");
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }

    String line() { return NetworkTableInstance.getDefault().getTable("Advisor").getEntry("Line").getString("?"); }

    /** Runs 20 ms loops until {@code seconds} of TELEOP have passed; returns the strongest rumble seen. */
    double run(HubAdvisor a, double seconds) {
        double max = 0;
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            SimHooks.stepTiming(0.02);
            DriverStationSim.notifyNewData();
            a.periodic();
            max = Math.max(max, padSim.getRumble(RumbleType.kLeftRumble));
        }
        return max;
    }

    @Test
    void rumblesFiveSecondsBeforeOurHubTurnsOff() {
        HubAdvisor a = new HubAdvisor(pad);
        a.teleopInit();
        assertEquals(0, run(a, 4.5), 1e-9);                     // 135.5 left: no warning yet
        assertEquals("TRANSITION: HUB ON - OFF in 6", line());
        assertEquals(1, run(a, 0.8), 1e-3);                     // 135 crossed: the long rumble
        run(a, 1.0);
        assertEquals(0, padSim.getRumble(RumbleType.kLeftRumble), 1e-9);   // and it stops
        run(a, 5.0);                                            // 128.7 left
        assertTrue(line().startsWith("SHIFT 1: hub off - ON in"), line());
    }

    @Test
    void noRumbleWhenTheDriversTurnItOff() {
        HubAdvisor a = new HubAdvisor(pad);
        NetworkTableInstance.getDefault().getTable("Advisor").getEntry("Rumble").setBoolean(false);
        a.teleopInit();
        assertEquals(0, run(a, 7), 1e-9);
        NetworkTableInstance.getDefault().getTable("Advisor").getEntry("Rumble").setBoolean(true);
    }
}
