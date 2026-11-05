package xin.bbtt.tasks;

import static org.junit.jupiter.api.Assertions.*;
import java.util.List;
import org.joml.Vector3d;
import java.lang.reflect.Field;
import org.junit.jupiter.api.Test;
import xin.bbtt.MovementSync;
import xin.bbtt.physics.*;
import xin.bbtt.world.World;

/** An abandoned prefix does not leave the body in a steep dive; a fallback rocket heading is swept for its whole boost. */
class HeldDiveLevelOutTest extends P5eFallbackOwnerTest {
    private void registerOutsideItsCorridor(float pitch) {
        registerOutsideItsCorridor(pitch, new Vector3d(5.5, 10, 80.5));
    }

    private void registerOutsideItsCorridor(float pitch, Vector3d goal) {
        supported = true;
        sync.fallDistance.set(3d);
        sync.pitch.set(pitch);
        sync.claimFlightControlOwner(this, FlightControlAdmission.Mode.LOCAL_SOLVER);
        var source = FlightControlAdmission.snapshot(sync);
        var route = new WaypointFlightTarget(List.of(new Vector3d(5.5, 10, .5), goal),
                goal, false, false, .5);
        assertFalse(route.contains(source.state().position(), source.state().position()),
                "fixture: the corridor climb is rejected");
        assertTrue(sync.registerForwardFlightEmergency(this, source, 0, route));
    }

    @Test void abandonedSteepDiveLevelsOut() {
        registerOutsideItsCorridor(50f);
        sync.snapshotInput();
        assertTrue(sync.pitch.get() <= 0f, "pitch " + sync.pitch.get());
        assertTrue(sync.getFlightControlFailure().reason().contains("UNPROVEN_EMERGENCY"));
        assertEquals(0, uses(), "levelling out requests no rocket");
    }

    @Test void arrivalDescentNearTheGoalIsKept() {
        registerOutsideItsCorridor(50f, new Vector3d(5.5, 10, 20.5));
        sync.snapshotInput();
        assertEquals(50f, sync.pitch.get(), "within the arrival radius the dive is the planned descent");
    }

    @Test void poweredSweepCoversTheWholeRocketBoost() throws Exception {
        // A wall 30 blocks ahead: clear for twelve powered ticks, rammed within one rocket's boost.
        World walled = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public int getBlockAt(Vector3d p) { return p.z >= 30 && p.z < 31 && p.y < 120 ? 1 : 0; }
        };
        Field field = MovementSync.class.getDeclaredField("world");
        field.setAccessible(true);
        field.set(sync, walled);
        var sweep = FlightControlAdmission.class.getDeclaredMethod("fallbackSweep",
                MovementSync.class, PhysicsState.class, float.class, float.class, boolean.class);
        sweep.setAccessible(true);
        var state = new PhysicsState(new Vector3d(.5, 60, .5), new Vector3d(0, -.1, .8), false, 0, PlayerPose.GLIDING);
        assertEquals("SAFE", sweep.invoke(null, sync, state, 180f, -15f, true).toString(), "fixture: away from the wall");
        var twelve = state;
        for (int i = 0; i < 12; i++) {
            var next = new GlidingPhysics(0, -15, true, PlayerInput.NONE, sync.getMovementParameters())
                    .step(walled, twelve, PlayerPose.HALF_WIDTH, PlayerPose.GLIDING.height());
            assertFalse(next.collidedZ(), "fixture: twelve powered ticks stop short of the wall");
            twelve = new PhysicsState(next.position(), next.velocity(), next.onGround(), next.fallDistance(), next.pose());
        }
        assertEquals("BLOCKED", sweep.invoke(null, sync, state, 0f, -15f, true).toString());
    }

    @Test void abandonedShallowDescentIsKept() {
        registerOutsideItsCorridor(23f);
        sync.snapshotInput();
        assertEquals(23f, sync.pitch.get());
    }
}
