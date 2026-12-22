package xin.bbtt.tasks;

import static org.junit.jupiter.api.Assertions.*;
import java.lang.reflect.Field;
import java.util.Map;
import org.joml.Vector3d;
import org.junit.jupiter.api.Test;
import xin.bbtt.MovementSync;
import xin.bbtt.physics.*;
import xin.bbtt.world.World;

/** A roof over the held climb is not the only way out of a low lava hazard. */
class P5gFallbackEscapeTest extends P5eFallbackOwnerTest {
    /** Solid one-block slab over the body and the held heading (+z); open to the sides. */
    void roofWorld(double roofY, Vector3d position, Vector3d velocity) throws Exception {
        World world = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public xin.bbtt.Block.BlockState getBlockStateAt(Vector3d p) {
                if (p.y < 7) return new xin.bbtt.Block.BlockState("minecraft:lava", 0,
                        Map.of(), "empty", 0, false, "LAVA");
                return super.getBlockStateAt(p);
            }
            @Override public int getBlockAt(Vector3d p) {
                return p.y >= roofY && p.y < roofY + 1 && p.x >= -2 && p.x < 3 && p.z >= -8 && p.z < 40 ? 1 : 0;
            }
        };
        Field field = MovementSync.class.getDeclaredField("world");
        field.setAccessible(true);
        field.set(sync, world);
        sync.position.set(position);
        sync.velocity.set(velocity);
        sync.pitch.set(23f);
    }

    private String sweep(float yaw, float pitch, boolean powered) throws Exception {
        return sweep(FlightControlAdmission.snapshot(sync).state(), yaw, pitch, powered);
    }

    private String sweep(PhysicsState state, float yaw, float pitch, boolean powered) throws Exception {
        var method = FlightControlAdmission.class.getDeclaredMethod("fallbackSweep",
                MovementSync.class, PhysicsState.class, float.class, float.class, boolean.class);
        method.setAccessible(true);
        return String.valueOf(method.invoke(null, sync, state, yaw, pitch, powered));
    }

    /** Checks the chosen attitude against the state it was chosen from, before the tick ran. */
    private void assertCheckedEscape(PhysicsState before) throws Exception {
        float yaw = sync.yaw.get(), pitch = sync.pitch.get();
        assertTrue(fallbackActive(), "a checked escape must own the body instead of releasing");
        assertTrue(sync.getFlightControlFailure().reason().startsWith("HARD_FALLBACK"));
        assertFalse(yaw == 0f && pitch == -55f, "the unpowered-only held climb must not be flown");
        assertEquals("SAFE", sweep(before, yaw, pitch, false), "escape requires a safe unpowered future");
        assertEquals("SAFE", sweep(before, yaw, pitch, true), "escape requires a safe powered future");
        assertEquals(1, uses(), "the escape is powered by one checked rocket request");
    }

    @Test void blockedHeldClimbTakesAnotherCheckedPoweredHeading() throws Exception {
        roofWorld(12, new Vector3d(.5, 9, .5), new Vector3d(0, .4, .7));
        assertEquals("BLOCKED", sweep(0f, -55f, false), "fixture must block the held climb");

        var before = FlightControlAdmission.snapshot(sync).state();
        motion.run();

        assertCheckedEscape(before);
    }

    @Test void unpoweredOnlyHeldClimbTakesAnotherCheckedPoweredHeading() throws Exception {
        roofWorld(11, new Vector3d(.5, 9, .5), new Vector3d(0, -.08, 0));
        assertEquals("SAFE", sweep(0f, -55f, false));
        assertEquals("BLOCKED", sweep(0f, -55f, true), "fixture must deny the held powered climb");

        var before = FlightControlAdmission.snapshot(sync).state();
        motion.run();

        assertCheckedEscape(before);
    }

    @Test void coolingRocketKeepsSafeUnpoweredHeldClimb() throws Exception {
        roofWorld(11, new Vector3d(.5, 9, .5), new Vector3d(0, -.08, 0));
        assertEquals("SAFE", sweep(0f, -55f, false));
        assertEquals("BLOCKED", sweep(0f, -55f, true), "fixture must deny only the powered future");
        assertTrue(sync.useFirework());

        motion.run();

        assertTrue(fallbackActive());
        assertEquals(-55f, sync.pitch.get(), "a hypothetical boost must not disturb safe unpowered flight");
        assertEquals(1, uses(), "the cooling period must not dispatch another rocket");
    }

    @Test void coolingRocketTakesCheckedUnpoweredLevelEscape() throws Exception {
        roofWorld(10, new Vector3d(.5, 9, .5), new Vector3d(0, .1, .7));
        assertEquals("BLOCKED", sweep(0f, -55f, false), "fixture must block the held climb");
        assertTrue(sync.useFirework());
        assertFalse(sync.fireworkRequestReady(), "fixture must be inside the request cooldown");

        var before = FlightControlAdmission.snapshot(sync).state();
        motion.run();

        assertTrue(fallbackActive(), "a cooling rocket must permit a checked unpowered escape");
        assertEquals(0f, sync.pitch.get(), "all climbing pitches are roof-blocked; level flight remains open");
        assertEquals("SAFE", sweep(before, sync.yaw.get(), sync.pitch.get(), false));
        assertEquals(1, uses(), "the cooling period must not dispatch another rocket");
    }

    @Test void requestedButDetachedRocketTakesCheckedUnpoweredLevelEscape() throws Exception {
        roofWorld(10, new Vector3d(.5, 9, .5), new Vector3d(0, .1, .7));
        assertEquals("BLOCKED", sweep(0f, -55f, false), "fixture must block the held climb");
        Field controls = MovementSync.class.getDeclaredField("flightControls");
        controls.setAccessible(true);
        Object admission = controls.get(sync);
        Field anchor = FlightControlAdmission.class.getDeclaredField("fallbackAnchor");
        anchor.setAccessible(true);
        anchor.set(admission, sync.position.get());
        Field requested = FlightControlAdmission.class.getDeclaredField("fallbackRequested");
        requested.setAccessible(true);
        requested.setBoolean(admission, true);
        assertTrue(sync.fireworkRequestReady(), "fixture must isolate the fallback request latch");

        var before = FlightControlAdmission.snapshot(sync).state();
        motion.run();

        assertTrue(fallbackActive(), "a detached requested rocket must permit a checked unpowered escape");
        assertEquals(0f, sync.pitch.get());
        assertEquals("SAFE", sweep(before, sync.yaw.get(), sync.pitch.get(), false));
        assertEquals(0, uses(), "the pending request must not be duplicated");
    }

    @Test void noRocketKeepsBlockedClimbRelease() throws Exception {
        roofWorld(12, new Vector3d(.5, 9, .5), new Vector3d(0, .4, .7));
        sync.inventoryManager.getInventory()[36] = null;

        motion.run();

        assertFalse(fallbackActive(), "without a rocket no alternative escape is admitted");
        assertEquals(23f, sync.pitch.get());
        assertEquals(0, uses());
    }
}
