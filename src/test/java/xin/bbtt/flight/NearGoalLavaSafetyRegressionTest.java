package xin.bbtt.flight;

import java.lang.reflect.Field;
import java.util.List;
import java.util.Map;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import org.joml.Vector3d;
import org.junit.jupiter.api.Test;
import xin.bbtt.Block.BlockState;
import xin.bbtt.ElytraCommandTestSupport;
import xin.bbtt.MovementSync;
import xin.bbtt.physics.*;
import xin.bbtt.world.World;

import static org.junit.jupiter.api.Assertions.*;

/** Regressions for near-goal unproven window rockets and blind attached flight into Nether lava/walls. */
final class NearGoalLavaSafetyRegressionTest extends ElytraCommandTestSupport {
    private static final BlockState NETHERRACK = new BlockState("minecraft:netherrack", 1, Map.of(),
            "block", 0.4, true, "NETHERRACK");
    private static final BlockState LAVA = new BlockState("minecraft:lava", 2, Map.of(),
            "fluid", 100.0, false, "LAVA");
    private static final HazardRecovery.Context READY_ROCKET =
            new HazardRecovery.Context(new int[] {1}, 0, false, null);
    private static final HazardRecovery.Context ATTACHED_ROCKET =
            new HazardRecovery.Context(new int[] {1}, 0, true, null);

    /** Matches video56-n180 tick 4853: 16.5 blocks from a supported ledge with a wall+lava column
     * behind the goal and a roof overhead so full-lifetime rocket proof fails while a 15-tick
     * window rocket would still blindly launch straight toward the wall and lava. */
    private static final World DEAD_END_LAVA_CANYON = new World() {
        @Override public boolean chunkLoaded(int x, int z) { return true; }
        @Override public BlockState getBlockStateAt(Vector3d p) {
            int x = (int) Math.floor(p.x), y = (int) Math.floor(p.y), z = (int) Math.floor(p.z);
            // Low ceiling across the canyon (typical Nether roof slot).
            if (y >= 72) return NETHERRACK;
            // Solid floor ledge around the goal (16, 60, 0).
            if (x >= 10 && x <= 26 && z >= -12 && z <= 12 && y < 60) return NETHERRACK;
            // Canyon floor well below the approach.
            if (y < 40) return NETHERRACK;
            // Vertical lava curtain & canyon wall 24 blocks past the approach (8 blocks behind goal).
            if (x == 24 && z >= -10 && z <= 10 && y >= 50 && y < 72) return LAVA;
            if (x >= 25 && z >= -12 && z <= 12 && y >= 45 && y < 72) return NETHERRACK;
            // Side canyon walls bounding the slot.
            if ((z <= -10 || z >= 10) && x >= -10 && x <= 30 && y >= 45 && y < 72) return NETHERRACK;
            return super.getBlockStateAt(p);
        }
    };

    private void installWorld(World world) throws Exception {
        world.getEntities().clear();
        Field worldField = MovementSync.class.getDeclaredField("world");
        worldField.setAccessible(true);
        worldField.set(movementSync, world);
        inventory[36] = item("firework_rocket", 1);
        movementSync.inventoryManager.setContainerItems(0, inventory);
    }

    private void attachFirework(World world, Vector3d position) {
        movementSync.entityId = 1;
        var firework = new xin.bbtt.Entity.Entity(777, java.util.UUID.randomUUID(),
                org.geysermc.mcprotocollib.protocol.data.game.entity.type.EntityType.FIREWORK_ROCKET,
                position.x, position.y, position.z, 0, 0, 0, new Vector3d());
        firework.getMetadata().put("attached_to_target", java.util.OptionalInt.of(1));
        world.getEntities().put(777, firework);
        assertTrue(movementSync.hasAttachedFirework());
    }

    private FlightControlAdmission.Envelope pendingEnvelope() throws Exception {
        Field controlsField = MovementSync.class.getDeclaredField("flightControls");
        controlsField.setAccessible(true);
        var admission = (FlightControlAdmission) controlsField.get(movementSync);
        Field pendingField = FlightControlAdmission.class.getDeclaredField("pending");
        pendingField.setAccessible(true);
        return (FlightControlAdmission.Envelope) pendingField.get(admission);
    }

    @Test void nearGoalDoesNotFireUnprovenWindowRocketIntoCanyonWallAndLava() throws Exception {
        // Confined Nether slot: 16 blocks to supported ledge at (16.5, 60, 0.5),
        // solid floor only under the goal, low roof at y=70, narrow side walls,
        // and a vertical lava curtain + wall 22 blocks ahead (6 blocks behind goal).
        World confinedLavaSlot = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                int x = (int) Math.floor(p.x), y = (int) Math.floor(p.y), z = (int) Math.floor(p.z);
                if (y >= 66) return NETHERRACK;
                if (x >= 10 && x <= 20 && z >= -4 && z <= 4 && y < 60) return NETHERRACK;
                if (y < 52) return NETHERRACK;
                if (x == 18 && y >= 52 && y < 66) return LAVA;
                if (x >= 19 && y >= 52 && y < 66) return NETHERRACK;
                if (x <= -3 && y >= 52 && y < 66) return NETHERRACK;
                if ((z <= -4 || z >= 4) && x >= -4 && x <= 20 && y >= 52 && y < 66) return NETHERRACK;
                return super.getBlockStateAt(p);
            }
        };
        installWorld(confinedLavaSlot);
        var goal = new Vector3d(14.5, 60.0, 0.5);
        // Already at goal elevation (arriving && !needsClimb) with a lava curtain behind the goal:
        // must not fire an unproven window rocket straight past the goal into the lava wall.
        var initial = new PhysicsState(new Vector3d(0.5, 61.5, 0.5),
                new Vector3d(0.45, -0.05, 0.0), false, 1.0, PlayerPose.GLIDING);
        var route = LowAltitudePlanner.plan(confinedLavaSlot, initial, goal, MovementParameters.DEFAULT);
        assertNotNull(route);
        assertTrue(route.terrainValidated());

        movementSync.position.set(initial.position());
        movementSync.velocity.set(initial.velocity());
        movementSync.fallDistance.set(initial.fallDistance());
        movementSync.onGround.set(false);
        movementSync.setGliding(true);
        movementSync.yaw.set(-90f);
        movementSync.pitch.set(-15f);
        Object owner = new Object();
        movementSync.claimFlightControlOwner(owner, FlightControlAdmission.Mode.LOCAL_SOLVER);
        var source = FlightControlAdmission.snapshot(movementSync);
        var accepted = new AtomicInteger();

        try (var controller = new LocalGotoController()) {
            assertTrue(controller.request(movementSync, owner, source, route, goal,
                    true, accepted::incrementAndGet, null, READY_ROCKET, false, false));
            assertTrue(controller.awaitIdle(5, TimeUnit.SECONDS));
            var result = controller.latest();
            assertNotNull(result);
            assertEquals(LocalGotoController.Status.SAFE_PREFIX, result.status());
            var envelope = pendingEnvelope();
            assertNotNull(envelope);
            if (result.rocket()) {
                assertNotNull(envelope.rocketLifetime(),
                        "within 32 blocks of a static goal, a rocket must carry a full-lifetime proof, never an unproven window rocket");
            }
        }
    }

    @Test void attachedRocketInArrivalApproachKeepsSteeringAwayFromLavaWall() throws Exception {
        installWorld(DEAD_END_LAVA_CANYON);
        var goal = new Vector3d(16.5, 60.0, 0.5);
        // Inside arrivalApproach (distance < 32, y >= goal.y - 1) while a rocket is already attached
        // and heading fast toward the vertical lava curtain at x=24.
        var initial = new PhysicsState(new Vector3d(12.0, 62.5, 0.5),
                new Vector3d(1.35, 0.15, 0.0), false, 1.0, PlayerPose.GLIDING);
        var route = LowAltitudePlanner.plan(DEAD_END_LAVA_CANYON,
                new PhysicsState(new Vector3d(0.5, 56.0, 0.5), new Vector3d(0.68, 0.20, 0), false, 1, PlayerPose.GLIDING),
                goal, MovementParameters.DEFAULT);
        assertNotNull(route);
        assertTrue(route.terrainValidated());

        movementSync.position.set(initial.position());
        movementSync.velocity.set(initial.velocity());
        movementSync.fallDistance.set(initial.fallDistance());
        movementSync.onGround.set(false);
        movementSync.setGliding(true);
        attachFirework(DEAD_END_LAVA_CANYON, initial.position());
        movementSync.yaw.set(-90f);
        movementSync.pitch.set(-10f);
        Object owner = new Object();
        movementSync.claimFlightControlOwner(owner, FlightControlAdmission.Mode.LOCAL_SOLVER);
        var source = FlightControlAdmission.snapshot(movementSync);

        try (var controller = new LocalGotoController()) {
            assertTrue(controller.request(movementSync, owner, source, route, goal,
                    false, () -> {}, null, ATTACHED_ROCKET, false, false));
            assertTrue(controller.awaitIdle(5, TimeUnit.SECONDS));
            var result = controller.latest();
            assertNotNull(result);
            assertEquals(LocalGotoController.Status.SAFE_PREFIX, result.status(),
                    "an attached rocket entering arrivalApproach must keep publishing airborne avoidance steering instead of going UNPROVEN");
            var envelope = pendingEnvelope();
            assertNotNull(envelope);
            assertTrue(envelope.requireAirborne(), "attached avoidance during arrivalApproach must stay strictly airborne");
        }
    }

    @Test void attachedRocketPushedOffStaticRouteRecapturesInsteadOfCrashingIntoLava() throws Exception {
        // Open canyon except a lava wall directly ahead at x=30, and a static route that ended at x=16.
        World openWithLavaWall = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                int x = (int) Math.floor(p.x), y = (int) Math.floor(p.y);
                if (y < 60 && x >= 10 && x <= 20) return NETHERRACK;
                if (y < 40) return NETHERRACK;
                if (x >= 32 && y >= 45 && y <= 85) return LAVA;
                return super.getBlockStateAt(p);
            }
        };
        installWorld(openWithLavaWall);
        var goal = new Vector3d(16.5, 60.0, 0.5);
        // Rocket inertia carried the bot past the end of the 4-block-radius static route (x=16+4=20).
        var initial = new PhysicsState(new Vector3d(24.5, 66.0, 0.5),
                new Vector3d(1.25, 0.25, 0.0), false, 1.0, PlayerPose.GLIDING);
        var route = LowAltitudePlanner.plan(openWithLavaWall,
                new PhysicsState(new Vector3d(0.5, 57.0, 0.5), new Vector3d(0.68, 0.20, 0), false, 1, PlayerPose.GLIDING),
                goal, MovementParameters.DEFAULT);
        assertNotNull(route);
        assertTrue(route.terrainValidated());
        assertFalse(route.contains(initial.position(), initial.position()),
                "precondition: attached body has already overshot the static route");

        movementSync.position.set(initial.position());
        movementSync.velocity.set(initial.velocity());
        movementSync.fallDistance.set(initial.fallDistance());
        movementSync.onGround.set(false);
        movementSync.setGliding(true);
        attachFirework(openWithLavaWall, initial.position());
        movementSync.yaw.set(-90f);
        movementSync.pitch.set(-15f);
        Object owner = new Object();
        movementSync.claimFlightControlOwner(owner, FlightControlAdmission.Mode.LOCAL_SOLVER);
        var source = FlightControlAdmission.snapshot(movementSync);

        try (var controller = new LocalGotoController()) {
            assertTrue(controller.request(movementSync, owner, source, route, goal,
                    false, () -> {}, null, ATTACHED_ROCKET, false, false));
            assertTrue(controller.awaitIdle(5, TimeUnit.SECONDS));
            var result = controller.latest();
            assertNotNull(result);
            assertEquals(LocalGotoController.Status.SAFE_PREFIX, result.status(),
                    "an attached rocket pushed past a static route must recapture away from lava instead of returning UNPROVEN");
            var envelope = pendingEnvelope();
            assertNotNull(envelope);
            assertTrue(envelope.requireAirborne());
            movementSync.snapshotInput();
            assertFalse(movementSync.remainingFlightControls().isEmpty(),
                    "admission must accept the off-route attached recapture witness");
        }
    }
}
