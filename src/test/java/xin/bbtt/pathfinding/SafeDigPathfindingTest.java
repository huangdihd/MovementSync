package xin.bbtt.pathfinding;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;
import java.util.function.Function;
import org.joml.Vector3d;
import org.joml.Vector3i;
import org.junit.jupiter.api.Test;
import xin.bbtt.Block.BlockState;
import xin.bbtt.world.World;

/** A dig edge never opens a cell that lava or water could flow into, or that a falling block drops into. */
final class SafeDigPathfindingTest {
    private static final BlockState STONE = new BlockState("minecraft:stone", 1, Map.of(), "block", 1.5, true, "STONE");
    private static final BlockState AIR = new BlockState("minecraft:air", 0, Map.of(), "empty", 0.0, false, "AIR");
    private static final BlockState LAVA = new BlockState("minecraft:lava", 0, Map.of(), "empty", 100, false, "LAVA");
    private static final BlockState WATER = new BlockState("minecraft:water", 0, Map.of(), "empty", 100, false, "WATER");
    private static final BlockState GRAVEL = new BlockState("minecraft:gravel", 0, Map.of(), "block", .6, true, "GRAVEL");

    /** Floor at y=63 and a two-high wall at x=1 that the walk from (0,64,0) must dig through. */
    private static World wallWith(Function<Vector3i, BlockState> extra) {
        return new World() {
            @Override public boolean chunkLoaded(int chunkX, int chunkZ) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d position) {
                var cell = new Vector3i((int) Math.floor(position.x), (int) Math.floor(position.y), (int) Math.floor(position.z));
                BlockState placed = extra.apply(cell);
                if (placed != null) return placed;
                if (cell.y == 63) return STONE;
                if (cell.x == 1 && (cell.y == 64 || cell.y == 65)) return STONE;
                return AIR;
            }
        };
    }

    private static boolean digsEast(World world) {
        var edges = new PathfindingContextBuilder(world).addWalk(true).build().getEdges(new Node(0, 64, 0));
        return edges.stream().anyMatch(edge -> edge.getType() == BuiltinMovementType.DIG
                && edge.getTarget().equals(new Node(1, 64, 0)));
    }

    @Test void plainWallIsDugThrough() {
        assertTrue(digsEast(wallWith(cell -> null)), "fixture: the wall is diggable");
    }

    @Test void lavaBehindTheWallBlocksTheDig() {
        assertFalse(digsEast(wallWith(cell -> cell.equals(new Vector3i(2, 64, 0)) ? LAVA : null)),
                "lava behind the feet cell would flow into the opening");
        assertFalse(digsEast(wallWith(cell -> cell.equals(new Vector3i(1, 65, 1)) ? LAVA : null)),
                "lava beside the head cell would flow into the opening");
        assertFalse(digsEast(wallWith(cell -> cell.equals(new Vector3i(1, 66, 0)) ? LAVA : null)),
                "lava above the head cell would flow into the opening");
        assertFalse(digsEast(wallWith(cell -> cell.equals(new Vector3i(2, 65, 0)) ? WATER : null)),
                "water flows in as well");
    }

    @Test void fallingBlockAboveTheOpeningBlocksTheDig() {
        assertFalse(digsEast(wallWith(cell -> cell.equals(new Vector3i(1, 66, 0)) ? GRAVEL : null)),
                "gravel above the head cell would drop into the opening");
    }
}
