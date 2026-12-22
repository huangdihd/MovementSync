package xin.bbtt.flight;

import java.util.Map;
import org.joml.Vector3d;
import org.junit.jupiter.api.Test;
import xin.bbtt.Block.BlockState;
import xin.bbtt.ElytraCommandTestSupport;
import xin.bbtt.physics.*;
import xin.bbtt.world.World;

import static org.junit.jupiter.api.Assertions.*;

/** Verifies terminal arrival closes within 1.5 blocks from off-axis and late-rocket approaches. */
class TerminalArrivalPrecisionRegressionTest extends ElytraCommandTestSupport {
    private static World roofedCorridor() {
        BlockState stone = new BlockState("minecraft:stone", 1, Map.of(), "block", 1.5, true, "STONE");
        return new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                return p.y < 64 || p.y >= 80 ? stone : super.getBlockStateAt(p);
            }
        };
    }

    @Test void offAxisApproachesLandWithinOnePointFiveBlocks() {
        World world = roofedCorridor();
        Vector3d goal = new Vector3d(16.5, 64, 608.5);
        PhysicsState[] seeds = {
                new PhysicsState(new Vector3d(22.0, 65.8, 608.8), new Vector3d(-0.75, -0.05, -0.03),
                        false, 1.05, PlayerPose.GLIDING),
                new PhysicsState(new Vector3d(20.5, 65.4, 609.0), new Vector3d(-0.45, -0.08, -0.05),
                        false, 1.08, PlayerPose.GLIDING),
                new PhysicsState(new Vector3d(25.0, 66.5, 609.5), new Vector3d(-1.20, -0.02, -0.08),
                        false, 1.02, PlayerPose.GLIDING),
                new PhysicsState(new Vector3d(19.5, 65.2, 608.7), new Vector3d(-0.30, -0.06, -0.02),
                        false, 1.06, PlayerPose.GLIDING)
        };
        for (PhysicsState seed : seeds) {
            PhysicsState state = seed;
            float yaw = 90f;
            for (int tick = 0; tick < 80 && !state.onGround(); tick++) {
                var controls = LocalGotoController.arrival(world, MovementParameters.DEFAULT,
                        state, goal, false, yaw);
                assertFalse(controls.isEmpty(), "arrival must stay proved at " + state);
                var control = controls.get(0).control();
                var episode = LocalGotoController.prepareEpisode(world, MovementParameters.DEFAULT,
                        state, control, false, false, controls.size(), null, goal, true, true, null, true);
                assertFalse(episode.prefix().isEmpty(),
                        "arrival prefix must pass prepareEpisode at " + state + " control=" + control);
                var next = new GlidingPhysics(control.yaw(), control.pitch(), false,
                        PlayerInput.NONE, MovementParameters.DEFAULT)
                        .step(world, state, PlayerPose.HALF_WIDTH, PlayerPose.GLIDING.height());
                assertFalse(next.collidedX() || next.collidedZ(), "no impact at " + state);
                state = new PhysicsState(next.position(), next.velocity(), next.onGround(),
                        next.fallDistance(), PlayerPose.GLIDING);
                yaw = control.yaw();
            }
            assertTrue(state.onGround(), "must land from seed " + seed + " ended at " + state);
            assertTrue(state.position().distance(goal) <= 1.5,
                    "must land within 1.5 blocks from seed " + seed + ", landed at " + state.position()
                            + " dist=" + state.position().distance(goal));
        }
    }

    @Test void lateAttachedRocketIntoArrivalStillLandsWithinOnePointFiveBlocks() {
        World world = roofedCorridor();
        Vector3d goal = new Vector3d(16.5, 64, 608.5);
        for (int remainingAttached : new int[]{6, 12, 18, 24}) {
            PhysicsState state = new PhysicsState(new Vector3d(16.5, 65.3, 578.0),
                    new Vector3d(0, -0.015, 1.68), false, 1.03, PlayerPose.GLIDING);
            float yaw = 0f;
            for (int tick = 0; tick < 120 && !state.onGround(); tick++) {
                boolean attached = tick < remainingAttached;
                var controls = LocalGotoController.arrival(world, MovementParameters.DEFAULT,
                        state, goal, attached, yaw);
                assertFalse(controls.isEmpty(),
                        "arrival must stay proved (remainingAttached=" + remainingAttached + ") at tick=" + tick + " " + state);
                var control = controls.get(0).control();
                var next = new GlidingPhysics(control.yaw(), control.pitch(), attached,
                        PlayerInput.NONE, MovementParameters.DEFAULT)
                        .step(world, state, PlayerPose.HALF_WIDTH, PlayerPose.GLIDING.height());
                assertFalse(next.collidedX() || next.collidedZ());
                state = new PhysicsState(next.position(), next.velocity(), next.onGround(),
                        next.fallDistance(), PlayerPose.GLIDING);
                yaw = control.yaw();
            }
            assertTrue(state.onGround(), "must land for remainingAttached=" + remainingAttached + " at " + state);
            assertTrue(state.position().distance(goal) <= 1.5,
                    "must land within 1.5 blocks for remainingAttached=" + remainingAttached
                            + ", landed at " + state.position() + " dist=" + state.position().distance(goal));
        }
    }
}
