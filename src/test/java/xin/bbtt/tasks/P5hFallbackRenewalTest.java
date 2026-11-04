package xin.bbtt.tasks;

import static org.junit.jupiter.api.Assertions.*;
import java.util.List;
import org.joml.Vector3d;
import org.junit.jupiter.api.Test;
import xin.bbtt.physics.*;

/** A long flight is not one fallback episode: resumed proven flight renews the budget. */
class P5hFallbackRenewalTest extends P5eFallbackOwnerTest {
    /** Exhausts the 24-tick fallback episode over lava. */
    private void exhaustFallback() throws Exception {
        lava = true;
        sync.claimFlightControlOwner(this, FlightControlAdmission.Mode.LOCAL_SOLVER);
        motion.run();
        assertTrue(fallbackActive());
        for (int tick = 0; tick < 24 && fallbackActive(); tick++) {
            sync.completePhysicsStep();
            sync.snapshotInput();
        }
        assertFalse(fallbackActive(), "fixture must exhaust the episode budget");
        assertEquals(1, uses());
    }

    /** Admitted navigation control flown on consecutive committed ticks. */
    private void flyProven(int ticks) {
        var control = new ElytraFlightController.Decision(0, -5, false, ElytraFlightController.Phase.CRUISE);
        for (int tick = 0; tick < ticks; tick++) {
            sync.position.set(new Vector3d(.5, 10, .5));
            sync.velocity.set(new Vector3d(0, -.08, 0));
            var source = FlightControlAdmission.snapshot(sync);
            sync.submitFlightControls(new FlightControlAdmission.Envelope(this, source,
                    List.of(new FlightControlAdmission.Step(control, source.state())), null, () -> {}, List.of()));
            sync.snapshotInput();
            assertEquals(-5f, sync.pitch.get(), "the admitted control must be the one flown");
            sync.completePhysicsStep();
        }
    }

    /** The next hazard tick with no admitted control. */
    private void hazardWithoutOwner() {
        sync.invalidateFlightControls();
        sync.position.set(new Vector3d(.5, 10, .5));
        sync.velocity.set(new Vector3d(0, -.08, 0));
        sync.pitch.set(17f);
        sync.snapshotInput();
    }

    @Test void resumedProvenFlightRenewsTheFallbackBudget() throws Exception {
        exhaustFallback();
        flyProven(40);
        hazardWithoutOwner();
        assertTrue(fallbackActive(), "a later hazard on the same flight gets a fresh episode");
        assertEquals(-55f, sync.pitch.get());
    }

    @Test void briefProvenFlightDoesNotRenewTheBudget() throws Exception {
        exhaustFallback();
        flyProven(39);
        hazardWithoutOwner();
        assertFalse(fallbackActive());
        assertEquals(17f, sync.pitch.get());
        assertEquals(1, uses());
    }

    @Test void interruptedProvenFlightMustStartOver() throws Exception {
        exhaustFallback();
        flyProven(30);
        hazardWithoutOwner(); // no admitted control: the consecutive count restarts
        sync.completePhysicsStep();
        flyProven(30);
        hazardWithoutOwner();
        assertFalse(fallbackActive(), "two short spans are not 40 consecutive proven ticks");
        assertEquals(1, uses());
    }
}
