package xin.bbtt.movements;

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
import xin.bbtt.flight.LocalGotoController;
import xin.bbtt.physics.*;
import xin.bbtt.world.World;

import static org.junit.jupiter.api.Assertions.*;

/** Regressions for live pc1 follow launch jitter, stale low-route handoff, and bridge renewal cadence. */
final class FollowLaunchAndBridgeRegressionTest extends ElytraCommandTestSupport {
    private static final BlockState STONE = new BlockState("minecraft:stone", 1, Map.of(),
            "block", 1.5, true, "STONE");
    private static final HazardRecovery.Context RESOURCES =
            new HazardRecovery.Context(new int[] {1}, 0, false, null);

    private static final class FlatGroundWorld extends World {
        @Override public boolean chunkLoaded(int x, int z) { return true; }
        @Override public BlockState getBlockStateAt(Vector3d position) {
            return position.y < 64 ? STONE : super.getBlockStateAt(position);
        }
    }

    @Test void directFollowLaunchSurvivesOneTickDelayedDeployment() throws Exception {
        var world = new FlatGroundWorld();
        var standing = new PhysicsState(new Vector3d(-61.62, 64, 28.5), new Vector3d(), true, 0, PlayerPose.STANDING);
        var aim = new Vector3d(-90, 64, 28.5);
        Field worldField = MovementSync.class.getDeclaredField("world");
        worldField.setAccessible(true);
        worldField.set(movementSync, world);
        inventory[36] = item("firework_rocket", 1);
        movementSync.inventoryManager.setContainerItems(0, inventory);
        Object owner = new Object();
        movementSync.claimFlightControlOwner(owner, FlightControlAdmission.Mode.LOCAL_SOLVER);

        var prepared = LowAltitudeFlightPlan.launchControls(world, standing, aim,
                MovementParameters.DEFAULT, RESOURCES).get(5, TimeUnit.SECONDS);
        assertNotNull(prepared, "open-sky follow launch must prepare controls");
        assertNotNull(prepared.preparedLaunch(), "open-sky follow launch must include launch controls");

        for (var delayed : List.of(
                new PhysicsState(new Vector3d(-61.67, 65.08, 28.5), new Vector3d(-.021, -.092, 0), false, .18, PlayerPose.GLIDING),
                new PhysicsState(new Vector3d(-61.62, 65.02, 28.5), new Vector3d(0, -.1523, 0), false, .25, PlayerPose.GLIDING))) {
            movementSync.position.set(delayed.position());
            movementSync.velocity.set(delayed.velocity());
            movementSync.fallDistance.set(delayed.fallDistance());
            movementSync.onGround.set(false);
            movementSync.setGliding(true);
            var source = FlightControlAdmission.snapshot(movementSync);
            var accepted = new AtomicInteger();
            try (var controller = new LocalGotoController()) {
                assertTrue(controller.publishLaunch(movementSync, owner, source, prepared.preparedLaunch(),
                        prepared.route(), aim, RESOURCES, accepted::incrementAndGet),
                        "prepared launch must still publish after 1-tick deployment jitter: " + delayed);
            }
            movementSync.invalidateFlightControls();
            movementSync.claimFlightControlOwner(owner, FlightControlAdmission.Mode.LOCAL_SOLVER);
        }
    }

    @Test void stalePursuitRouteStillAllowsPreparedLowFollowLaunch() {
        assertTrue(ElytraFlyMovement.preparedLaunchEligible(
                true, false, false, true, true, false,
                xin.bbtt.inventory.InventoryManager.ElytraAction.READY),
                "target motion during the 6-tick jump must not discard a prepared low-altitude follow launch");
        assertFalse(ElytraFlyMovement.preparedLaunchEligible(
                false, true, false, true, true, false,
                xin.bbtt.inventory.InventoryManager.ElytraAction.READY),
                "static travel still requires a non-stale matching route");
        assertFalse(ElytraFlyMovement.preparedLaunchEligible(
                true, false, false, true, true, false,
                xin.bbtt.inventory.InventoryManager.ElytraAction.WAITING),
                "waiting equipment must still gate prepared launch");
    }

    @Test void earlyMovingTargetLaunchAimPointsForwardInsteadOfReversingBehindBot() throws Exception {
        var world = new FlatGroundWorld();
        var standing = new PhysicsState(new Vector3d(-61.63, 64, 28.5), new Vector3d(), true, 0, PlayerPose.STANDING);
        var target = new EntityFlightTarget(99, 6, new Vector3d(-63.1, 63, 28.5), new Vector3d(-.16, 0, 0));
        // Confirm the raw pursuitAim + 12-tick prediction really was behind the bot.
        var raw = new xin.bbtt.physics.LocalLookaheadSolver.MovingTarget(
                WaypointFlightTarget.pursuitAim(target, standing), target.velocity()).predict(12);
        assertTrue(raw.x > standing.position().x, "raw trailing aim falls behind the standing bot on tick 1");

        var aim = ElytraFlyMovement.launchAim(target, standing);
        assertTrue(aim.x < target.position().x - 10,
                "ground launch aim must project forward along target motion, got " + aim);

        Field worldField = MovementSync.class.getDeclaredField("world");
        worldField.setAccessible(true);
        worldField.set(movementSync, world);
        inventory[36] = item("firework_rocket", 1);
        movementSync.inventoryManager.setContainerItems(0, inventory);
        Object owner = new Object();
        movementSync.claimFlightControlOwner(owner, FlightControlAdmission.Mode.LOCAL_SOLVER);

        var prepared = LowAltitudeFlightPlan.launchControls(world, standing, aim,
                MovementParameters.DEFAULT, RESOURCES).get(5, TimeUnit.SECONDS);
        assertNotNull(prepared);
        assertNotNull(prepared.preparedLaunch());
        assertEquals(90f, prepared.yaw(), 1e-3f, "launch yaw must face -X (+90 deg), not backwards (-90 deg)");

        movementSync.position.set(new Vector3d(-61.65, 65.08, 28.5));
        movementSync.velocity.set(new Vector3d(-.018, -.092, 0));
        movementSync.fallDistance.set(.18);
        movementSync.onGround.set(false);
        movementSync.setGliding(true);
        var source = FlightControlAdmission.snapshot(movementSync);
        try (var controller = new LocalGotoController()) {
            assertTrue(controller.publishLaunch(movementSync, owner, source, prepared.preparedLaunch(),
                    prepared.route(), aim, RESOURCES, () -> {}));
        }
    }
}
