package xin.bbtt.pathfinding;

import org.joml.Vector3d;
import xin.bbtt.world.World;

public abstract class AbstractMovementStrategy implements MovementStrategy {
    
    protected boolean isStandable(int x, int y, int z, World world) {
        return StandablePositionResolver.feetY(world, x, y, z).isPresent();
    }

    protected boolean canDigThrough(int x, int y, int z, World world) {
        if (!world.chunkLoaded(x >> 4, z >> 4)) return false;
        if (StandablePositionResolver.supportY(world, x, y, z).isEmpty()) return false;
        xin.bbtt.Block.BlockState feet = world.getBlockStateAt(new Vector3d(x, y, z));
        xin.bbtt.Block.BlockState head = world.getBlockStateAt(new Vector3d(x, y + 1, z));
        if (feet.isPassable() && head.isPassable()) return false; 
        if (!(feet.diggable() || feet.isPassable()) || !(head.diggable() || head.isPassable())) return false;
        // Opening a cell beside a fluid lets it flow into the body's space (a lava pocket inside
        // a pillar), and a falling block above the head drops into the opening.
        for (int dy = 0; dy <= 1; dy++) {
            xin.bbtt.Block.BlockState cell = dy == 0 ? feet : head;
            if (cell.isPassable()) continue;
            int[][] around = {{1, 0, 0}, {-1, 0, 0}, {0, 0, 1}, {0, 0, -1}, {0, 1, 0}, {0, -1, 0}};
            for (int[] d : around) {
                int ny = y + dy + d[1];
                if (ny == y || ny == y + 1) { if (d[0] == 0 && d[2] == 0) continue; }
                if (fluid(world.getBlockStateAt(new Vector3d(x + d[0], ny, z + d[2])))) return false;
            }
        }
        return !falling(world.getBlockStateAt(new Vector3d(x, y + 2, z)));
    }

    private static boolean fluid(xin.bbtt.Block.BlockState state) {
        String name = state.blockName();
        return name.contains("lava") || name.contains("water") || name.endsWith("bubble_column");
    }

    private static boolean falling(xin.bbtt.Block.BlockState state) {
        String name = state.blockName();
        return name.endsWith("sand") || name.endsWith("gravel") || name.endsWith("concrete_powder")
                || name.endsWith("anvil") || name.endsWith("pointed_dripstone") || name.endsWith("scaffolding");
    }

    protected double getEuclideanDistance(Node a, Node b) {
        return Math.sqrt(Math.pow(a.x - b.x, 2) + Math.pow(a.y - b.y, 2) + Math.pow(a.z - b.z, 2));
    }
}
