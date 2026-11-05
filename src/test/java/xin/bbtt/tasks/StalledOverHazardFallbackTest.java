package xin.bbtt.tasks;

import static org.junit.jupiter.api.Assertions.*;
import java.util.List;
import org.joml.Vector3d;
import org.junit.jupiter.api.Test;
import xin.bbtt.physics.*;

/** A glide prefix does not hold a stalled body just above lava: the checked rescue goes first. */
class StalledOverHazardFallbackTest extends P5eFallbackOwnerTest {
    private void publishGlidePrefix() {
        sync.claimFlightControlOwner(this, FlightControlAdmission.Mode.LOCAL_SOLVER);
        var source = FlightControlAdmission.snapshot(sync);
        var glide = new ElytraFlightController.Decision(0, -5, false, ElytraFlightController.Phase.CRUISE);
        sync.submitFlightControls(FlightControlAdmission.createPrefix(this, source,
                List.of(new FlightControlAdmission.Step(glide, source.state())), List.of(), null, () -> {}));
    }

    @Test void stalledGlideJustAboveLavaIsRescued() {
        lava = true;
        sync.position.set(new Vector3d(.5, 10, .5));
        sync.velocity.set(new Vector3d(0, -.08, .1));
        publishGlidePrefix();
        motion.run();
        assertEquals(-55f, sync.pitch.get(), "the rescue climb replaces the sinking glide");
        assertEquals(1, uses());
    }

    @Test void movingGlideJustAboveLavaKeepsItsPrefix() {
        lava = true;
        sync.position.set(new Vector3d(.5, 10, .5));
        sync.velocity.set(new Vector3d(0, -.08, 1.0));
        publishGlidePrefix();
        motion.run();
        assertEquals(-5f, sync.pitch.get(), "a glide with speed is the solver's to fly");
        assertEquals(0, uses());
    }
}
