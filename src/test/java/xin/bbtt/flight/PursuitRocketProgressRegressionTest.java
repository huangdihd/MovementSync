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

/** Regressions for pursuit mid-rocket 180-degree reversals and short-corridor rocket stalls. */
final class PursuitRocketProgressRegressionTest extends ElytraCommandTestSupport {
    private static final BlockState STONE = new BlockState("minecraft:stone", 1, Map.of(),
            "block", 1.5, true, "STONE");
    private static final HazardRecovery.Context RESOURCES =
            new HazardRecovery.Context(new int[] {1}, 0, false, null);

    private static final World SAVANNA_HILL = new World() {
        @Override public boolean chunkLoaded(int x, int z) { return true; }
        @Override public BlockState getBlockStateAt(Vector3d position) {
            double floor = position.x > -176 ? 65 : position.x > -205 ? 67 : 70;
            return position.y < floor ? STONE : super.getBlockStateAt(position);
        }
    };

    @Test void pursuitRocketDoesNotReverseBackwardsOnGentleAscendingRoute() {
        var initial = new PhysicsState(new Vector3d(-171.7, 66.80, 28.04),
                new Vector3d(-.26, -.152, .071), false, 1.15, PlayerPose.GLIDING);
        var route = new WaypointFlightTarget(List.of(
                new Vector3d(-170.7, 67.41, 27.71),
                new Vector3d(-178.7, 73.41, 27.71),
                new Vector3d(-227.9, 82.76, 28.50)),
                new Vector3d(-227.9, 82.76, 28.50), false, false, 8);
        var tracking = new LocalLookaheadSolver.MovingTarget(
                new Vector3d(-193.0, 64.80, 28.50), new Vector3d(-.8, 0, 0));
        var selected = new ElytraFlightController.Decision(87.88f, -45, true,
                ElytraFlightController.Phase.CRUISE);

        var episode = LocalGotoController.prepareRocketEpisode(SAVANNA_HILL, MovementParameters.DEFAULT,
                initial, selected, 12, FireworkSchedule.lifetimeBounds(1), tracking.predict(12),
                route, false, tracking);
        assertEquals(27, episode.prefix().size(), "ascending pursuit route must still prove a rocket episode");

        for (var step : episode.prefix()) {
            double delta = Math.toRadians(step.control().yaw() - selected.yaw());
            assertTrue(Math.cos(delta) > 0,
                    "pursuit rocket must not reverse 180 deg backwards: selected="
                            + selected.yaw() + " step=" + step.control());
        }
        var proof = LocalGotoController.rocketTransitionProof(SAVANNA_HILL, MovementParameters.DEFAULT,
                initial, episode.prefix(), episode.reserve(), episode.bridge(), tracking.predict(12),
                RESOURCES, route);
        assertNotNull(proof);
        for (var branch : proof.branches().subList(1, proof.branches().size())) {
            var end = branch.states().get(branch.states().size() - 1);
            assertTrue(end.position().x < initial.position().x - 20,
                    "powered pursuit rocket must advance strongly along -X instead of hovering in place: " + end);
        }
    }

    @Test void shortPursuitCorridorFallsBackToExecutionWitnessRocketInsteadOfStalling() throws Exception {
        Field worldField = MovementSync.class.getDeclaredField("world");
        worldField.setAccessible(true);
        worldField.set(movementSync, SAVANNA_HILL);
        inventory[36] = item("firework_rocket", 1);
        movementSync.inventoryManager.setContainerItems(0, inventory);

        var initial = new PhysicsState(new Vector3d(-167.7, 71.0, 28.5),
                new Vector3d(-.55, -.12, 0), false, 1.0, PlayerPose.GLIDING);
        // Short 24-block validated pursuit corridor: shorter than a 34-tick straight Flight-1 burn.
        var route = LowAltitudePlanner.planPursuit(SAVANNA_HILL, initial,
                new Vector3d(-191.5, 67.0, 28.5), MovementParameters.DEFAULT, RESOURCES);
        assertNotNull(route);
        var tracking = new LocalLookaheadSolver.MovingTarget(
                new Vector3d(-178.0, 67.0, 28.5), new Vector3d(-.8, 0, 0));

        movementSync.position.set(initial.position());
        movementSync.velocity.set(initial.velocity());
        movementSync.fallDistance.set(initial.fallDistance());
        movementSync.onGround.set(false);
        movementSync.setGliding(true);
        movementSync.yaw.set(90f);
        movementSync.pitch.set(0f);
        Object owner = new Object();
        movementSync.claimFlightControlOwner(owner, FlightControlAdmission.Mode.LOCAL_SOLVER);
        var source = FlightControlAdmission.snapshot(movementSync);
        var accepted = new AtomicInteger();

        try (var controller = new LocalGotoController()) {
            assertTrue(controller.request(movementSync, owner, source, route, tracking.predict(12),
                    true, accepted::incrementAndGet, tracking, RESOURCES, true, false));
            assertTrue(controller.awaitIdle(5, TimeUnit.SECONDS));
            var result = controller.latest();
            assertNotNull(result);
            assertEquals(LocalGotoController.Status.SAFE_PREFIX, result.status());
            assertTrue(result.rocket(),
                    "pursuit needing speed on a short corridor must still fire an execution-witness rocket");
            movementSync.snapshotInput();
            assertEquals(1, accepted.get(), "execution-witness rocket must be admitted and executed");
            var remaining = movementSync.remainingFlightControls();
            assertFalse(remaining.isEmpty());
            for (var control : remaining) {
                double delta = Math.toRadians(control.yaw() - 90f);
                assertTrue(Math.cos(delta) > 0,
                        "execution-witness pursuit rocket must not reverse backwards: " + control);
            }
        }
    }

    @Test void attachedPursuitRocketDoesNotDiveIntoGroundWithExcessiveFallDistance() throws Exception {
        World flat = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d position) {
                return position.y < 65 ? STONE : super.getBlockStateAt(position);
            }
        };
        Field worldField = MovementSync.class.getDeclaredField("world");
        worldField.setAccessible(true);
        worldField.set(movementSync, flat);
        inventory[36] = item("firework_rocket", 1);
        movementSync.inventoryManager.setContainerItems(0, inventory);

        var initial = new PhysicsState(new Vector3d(-120.3, 77.33, 28.48),
                new Vector3d(-.917, -.442, 0), false, 1.165, PlayerPose.GLIDING);
        var tracking = new LocalLookaheadSolver.MovingTarget(
                new Vector3d(-128.0, 65.0, 28.5), new Vector3d(-.8, 0, 0));
        var route = LowAltitudePlanner.planPursuit(flat, initial, tracking.predict(34),
                MovementParameters.DEFAULT);
        assertNotNull(route);

        movementSync.position.set(initial.position());
        movementSync.velocity.set(initial.velocity());
        movementSync.fallDistance.set(initial.fallDistance());
        movementSync.onGround.set(false);
        movementSync.setGliding(true);
        movementSync.entityId = 1;
        var firework = new xin.bbtt.Entity.Entity(777, java.util.UUID.randomUUID(),
                org.geysermc.mcprotocollib.protocol.data.game.entity.type.EntityType.FIREWORK_ROCKET,
                initial.position().x, initial.position().y, initial.position().z, 0, 0, 0, new Vector3d());
        firework.getMetadata().put("attached_to_target", java.util.OptionalInt.of(1));
        flat.getEntities().put(777, firework);
        assertTrue(movementSync.hasAttachedFirework());
        movementSync.yaw.set(90f);
        movementSync.pitch.set(25f);
        Object owner = new Object();
        movementSync.claimFlightControlOwner(owner, FlightControlAdmission.Mode.LOCAL_SOLVER);
        var source = FlightControlAdmission.snapshot(movementSync);
        var attachedResources = new HazardRecovery.Context(new int[] {1}, 35, true, null);

        try (var controller = new LocalGotoController()) {
            assertTrue(controller.request(movementSync, owner, source, route, tracking.predict(12),
                    false, () -> {}, tracking, attachedResources, true, false));
            assertTrue(controller.awaitIdle(5, TimeUnit.SECONDS));
            assertEquals(LocalGotoController.Status.SAFE_PREFIX, controller.latest().status());
            movementSync.snapshotInput();
            var controls = movementSync.remainingFlightControls();
            assertFalse(controls.isEmpty());
            PhysicsState state = initial;
            for (var control : controls) {
                var next = new GlidingPhysics(control.yaw(), control.pitch(), true,
                        PlayerInput.NONE, MovementParameters.DEFAULT)
                        .step(flat, state, PlayerPose.HALF_WIDTH, PlayerPose.GLIDING.height());
                assertFalse(next.onGround(), "attached pursuit rocket must not dive into the ground");
                assertTrue(next.fallDistance() < MovementParameters.DEFAULT.safeFallDistance(),
                        "attached pursuit rocket must not accumulate lethal dive fallDistance: "
                                + next + " under " + control);
                state = new PhysicsState(next.position(), next.velocity(), false,
                        next.fallDistance(), PlayerPose.GLIDING);
            }
        }
    }

    @Test void pursuitAheadOfTargetWithAirborneCoastDoesNotFireOvershootRocket() throws Exception {
        World flat = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d position) {
                return position.y < 71 ? STONE : super.getBlockStateAt(position);
            }
        };
        Field worldField = MovementSync.class.getDeclaredField("world");
        worldField.setAccessible(true);
        worldField.set(movementSync, flat);
        inventory[36] = item("firework_rocket", 1);
        movementSync.inventoryManager.setContainerItems(0, inventory);

        // Bot is already ahead of the moving pursuit target and 13 blocks above ground.
        var initial = new PhysicsState(new Vector3d(-266.4, 84.24, 28.42),
                new Vector3d(-.085, -.164, 0), false, 1.16, PlayerPose.GLIDING);
        var tracking = new LocalLookaheadSolver.MovingTarget(
                new Vector3d(-260.1, 71.0, 28.5), new Vector3d(-.8, 0, 0));
        var route = new WaypointFlightTarget(List.of(initial.position(), tracking.predict(12)),
                tracking.predict(12), false);

        movementSync.position.set(initial.position());
        movementSync.velocity.set(initial.velocity());
        movementSync.fallDistance.set(initial.fallDistance());
        movementSync.onGround.set(false);
        movementSync.setGliding(true);
        movementSync.yaw.set(90f);
        movementSync.pitch.set(0f);
        Object owner = new Object();
        movementSync.claimFlightControlOwner(owner, FlightControlAdmission.Mode.LOCAL_SOLVER);
        var source = FlightControlAdmission.snapshot(movementSync);

        try (var controller = new LocalGotoController()) {
            assertTrue(controller.request(movementSync, owner, source, route, tracking.predict(12),
                    true, () -> {}, tracking, RESOURCES, true, false));
            assertTrue(controller.awaitIdle(5, TimeUnit.SECONDS));
            var result = controller.latest();
            assertNotNull(result);
            assertEquals(LocalGotoController.Status.SAFE_PREFIX, result.status());
            assertFalse(result.rocket(),
                    "pursuit already ahead of target with safe glide room must not fire an overshoot rocket");
        }
    }

    @Test void directLandingTurnOutsideArrivalRadiusPublishesExecutionCorridor() throws Exception {
        World flat = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d position) {
                return position.y < 71 ? STONE : super.getBlockStateAt(position);
            }
        };
        Field worldField = MovementSync.class.getDeclaredField("world");
        worldField.setAccessible(true);
        worldField.set(movementSync, flat);
        inventory[36] = item("firework_rocket", 1);
        movementSync.inventoryManager.setContainerItems(0, inventory);

        // Curving back from -261.2 toward fixed landing site -293.2 (distance 33.5 > 32 arrival radius).
        var initial = new PhysicsState(new Vector3d(-261.2, 81.02, 27.09),
                new Vector3d(.811, .235, .131), false, 1.0, PlayerPose.GLIDING);
        var goal = new Vector3d(-293.2, 71.0, 28.08);
        var route = new WaypointFlightTarget(List.of(initial.position(), goal), goal, false);

        movementSync.position.set(initial.position());
        movementSync.velocity.set(initial.velocity());
        movementSync.fallDistance.set(initial.fallDistance());
        movementSync.onGround.set(false);
        movementSync.setGliding(true);
        movementSync.yaw.set(-90f);
        movementSync.pitch.set(0f);
        Object owner = new Object();
        movementSync.claimFlightControlOwner(owner, FlightControlAdmission.Mode.LOCAL_SOLVER);
        var source = FlightControlAdmission.snapshot(movementSync);

        try (var controller = new LocalGotoController()) {
            assertTrue(controller.request(movementSync, owner, source, route, goal,
                    false, () -> {}, null, RESOURCES, true, false));
            assertTrue(controller.awaitIdle(5, TimeUnit.SECONDS));
            assertEquals(LocalGotoController.Status.SAFE_PREFIX, controller.latest().status());
            movementSync.snapshotInput();
            assertFalse(movementSync.remainingFlightControls().isEmpty(),
                    "direct landing turn outside 32-block arrival radius must pass admission PREFIX_GATE");
        }
    }
}
