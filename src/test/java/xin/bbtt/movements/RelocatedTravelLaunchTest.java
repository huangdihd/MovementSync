package xin.bbtt.movements;

import org.joml.Vector3d;
import org.junit.jupiter.api.Test;
import xin.bbtt.Block.BlockState;
import xin.bbtt.physics.*;
import xin.bbtt.world.World;
import java.util.Map;
import java.util.concurrent.TimeUnit;
import static org.junit.jupiter.api.Assertions.*;

/**
 * A ground deployment glides only a few ticks above the floor. A travel launch from a relocated
 * spot must therefore carry prepared rocket controls, as a direct travel launch does, instead of
 * waiting on the first airborne solve.
 */
final class RelocatedTravelLaunchTest {
    private static World flatGround() {
        BlockState stone = new BlockState("minecraft:stone", 1, Map.of(), "block", 1.5, true, "STONE");
        return new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d position) {
                return position.y < 64 ? stone : super.getBlockStateAt(position);
            }
        };
    }

    @Test void relocatedTravelLaunchPreparesRocketControlsLikeDirectTravel() throws Exception {
        World world = flatGround();
        var ground = new PhysicsState(new Vector3d(16.5, 64, 8.5), new Vector3d(0, -0.0784, 0), true);
        var goal = new Vector3d(200, 64, 8.5);
        int[] rockets = new int[16];
        java.util.Arrays.fill(rockets, 1);
        var resources = new HazardRecovery.Context(rockets, 0, false, null);
        float heading = (float) Math.toDegrees(Math.atan2(-(goal.x - ground.position().x),
                goal.z - ground.position().z));

        var direct = LowAltitudeFlightPlan.travel(world, ground, goal, MovementParameters.DEFAULT, false,
                resources).get(30, TimeUnit.SECONDS);
        assertNotNull(direct);
        assertNotNull(direct.preparedLaunch(), "fixture: a direct travel launch prepares controls here");

        var relocated = LowAltitudeFlightPlan.travelHeading(world, ground, goal, MovementParameters.DEFAULT,
                resources, heading).get(30, TimeUnit.SECONDS);
        assertNotNull(relocated);
        assertEquals(heading, relocated.yaw(), 1e-4f, "the relocated launch keeps its searched heading");
        assertNotNull(relocated.preparedLaunch(), "a relocated travel launch prepares controls too");
        assertTrue(relocated.preparedLaunch().matches(resources));
    }

    @Test void relocationSearchProofStaysWithoutLaunchControls() throws Exception {
        // InlandLaunchSearch proves many candidate headings; it only needs the route, not controls.
        World world = flatGround();
        var ground = new PhysicsState(new Vector3d(16.5, 64, 8.5), new Vector3d(0, -0.0784, 0), true);
        int[] rockets = new int[16];
        java.util.Arrays.fill(rockets, 1);
        var proof = LowAltitudeFlightPlan.submitHeading(world, ground, new Vector3d(200, 64, 8.5),
                MovementParameters.DEFAULT, new HazardRecovery.Context(rockets, 0, false, null), -90f)
                .get(30, TimeUnit.SECONDS);
        assertNotNull(proof);
        assertNull(proof.preparedLaunch());
    }
}
