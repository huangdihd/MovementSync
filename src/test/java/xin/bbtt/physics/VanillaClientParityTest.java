package xin.bbtt.physics;

import java.util.Map;
import java.util.function.Function;
import org.joml.Vector3d;
import org.junit.jupiter.api.Test;
import xin.bbtt.Block.BlockState;
import xin.bbtt.world.World;
import static org.junit.jupiter.api.Assertions.*;

/** ClientPlayerEntity.pushOutOfBlocks and LivingEntity.travelGliding's climbing stop (1.21.11). */
final class VanillaClientParityTest {
    private static final BlockState AIR = new BlockState("minecraft:air", 0, Map.of(), "empty", 0, false, "AIR");
    private static final BlockState STONE = new BlockState("minecraft:stone", 1, Map.of(), "block", 1.5, true, "STONE");

    private static World world(Function<Vector3d, BlockState> blocks) {
        return new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) { return blocks.apply(p); }
        };
    }

    /** A passable block (no collision) with the given name, as climbables are sampled by name. */
    private static BlockState named(String name, Map<String, String> properties) {
        return new BlockState("minecraft:" + name, 0, properties, "empty", 0, false, "PLANT");
    }

    @Test void bodyOverlappingABlockColumnIsPushedTowardTheNearestFreeSide() {
        // Stone fills the column x in [0,1), z in [0,1). The body stands with its centre at x=1.1:
        // its -x corners (x=0.89) sit inside that column, nearest its east face.
        World world = world(p -> Math.floor(p.x) == 0 && Math.floor(p.z) == 0 && p.y >= 64 && p.y < 66 ? STONE : AIR);
        var pushed = PushOutOfBlocks.apply(world, new Vector3d(1.1, 64, .5), new Vector3d(.03, 0, .02), .3, 1.8);
        assertEquals(.1, pushed.x, 1e-12, "pushed east, out through the nearest face");
        assertEquals(.02, pushed.z, 1e-12, "the other axis keeps its velocity");
    }

    @Test void freeBodyKeepsItsVelocity() {
        World world = world(p -> p.y < 64 ? STONE : AIR);
        var velocity = new Vector3d(.2, -.1, .3);
        assertEquals(velocity, PushOutOfBlocks.apply(world, new Vector3d(.5, 64, .5), velocity, .3, 1.8),
                "standing on a floor, touching it only at the feet, is not inside a block");
    }

    @Test void onlyLaddersScaffoldingAndLadderTrapdoorsStopAGlide() {
        Vector3d feet = new Vector3d(.5, 70.2, .5);
        for (String glidable : new String[] {"vine", "weeping_vines", "weeping_vines_plant", "twisting_vines",
                "twisting_vines_plant", "cave_vines", "cave_vines_plant", "air"})
            assertFalse(EnvironmentalPhysics.climbingWhileGliding(world(p -> named(glidable, Map.of())), feet),
                    glidable + " is passed through by a glide");
        for (String climbable : new String[] {"ladder", "scaffolding"})
            assertTrue(EnvironmentalPhysics.climbingWhileGliding(world(p -> named(climbable, Map.of())), feet),
                    climbable + " stops a glide");

        var trapdoor = named("oak_trapdoor", Map.of("open", "true", "facing", "north"));
        var ladder = named("ladder", Map.of("facing", "north"));
        assertTrue(EnvironmentalPhysics.climbingWhileGliding(
                world(p -> Math.floor(p.y) == 70 ? trapdoor : ladder), feet), "an open trapdoor over its ladder");
        assertFalse(EnvironmentalPhysics.climbingWhileGliding(
                world(p -> Math.floor(p.y) == 70 ? trapdoor : AIR), feet), "an open trapdoor alone");
    }

    @Test void glidingTickInALadderTravelsInMidAir() {
        World world = world(p -> Math.floor(p.y) == 70 ? named("ladder", Map.of()) : AIR);
        var state = new PhysicsState(new Vector3d(.5, 70.2, .5), new Vector3d(1.2, -.3, 0), false);
        var glide = new GlidingPhysics(-90, 10, false, PlayerInput.NONE, MovementParameters.DEFAULT)
                .step(world, state, PlayerPose.HALF_WIDTH, PlayerPose.GLIDING.height());
        var midAir = new WalkingPhysics(PlayerInput.NONE, -90, false, MovementParameters.DEFAULT)
                .step(world, state, PlayerPose.HALF_WIDTH, PlayerPose.GLIDING.height());
        assertEquals(midAir.position(), glide.position());
        assertEquals(midAir.velocity(), glide.velocity());

        World open = world(p -> AIR);
        var gliding = new GlidingPhysics(-90, 10, false, PlayerInput.NONE, MovementParameters.DEFAULT)
                .step(open, state, PlayerPose.HALF_WIDTH, PlayerPose.GLIDING.height());
        assertNotEquals(midAir.velocity(), gliding.velocity(), "fixture: outside the ladder the glide differs");
    }
}
