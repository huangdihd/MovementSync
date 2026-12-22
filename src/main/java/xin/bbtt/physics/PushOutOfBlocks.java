package xin.bbtt.physics;

import org.joml.Vector3d;
import xin.bbtt.world.World;

/**
 * ClientPlayerEntity.pushOutOfBlocks (1.21.11): before each tick's movement the client samples
 * four points at 0.35 of its width from the centre. When the full block column at a point,
 * spanning the body's height, collides, the horizontal velocity toward the nearest free
 * neighbouring column is set to 0.1. Later points overwrite earlier ones, as in vanilla.
 */
public final class PushOutOfBlocks {
    private static final double CONTRACT = 1.0E-7;
    private static final double PUSH = 0.1;

    private PushOutOfBlocks() {}

    /** The velocity after vanilla's four corner pushes; {@code velocity} is not modified. */
    public static Vector3d apply(World world, Vector3d position, Vector3d velocity, double halfWidth, double height) {
        Vector3d result = new Vector3d(velocity);
        double offset = 2 * halfWidth * 0.35;
        double minY = position.y, maxY = position.y + height;
        push(world, position.x - offset, position.z + offset, position.y, minY, maxY, result);
        push(world, position.x - offset, position.z - offset, position.y, minY, maxY, result);
        push(world, position.x + offset, position.z - offset, position.y, minY, maxY, result);
        push(world, position.x + offset, position.z + offset, position.y, minY, maxY, result);
        return result;
    }

    private static void push(World world, double x, double z, double y, double minY, double maxY, Vector3d velocity) {
        int blockX = (int) Math.floor(x), blockZ = (int) Math.floor(z);
        if (!collides(world, blockX, blockZ, minY, maxY)) return;
        double dx = x - blockX, dz = z - blockZ;
        // Vanilla order: west, east, north, south; the strictly nearest free side wins.
        int[][] sides = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
        double nearest = Double.MAX_VALUE;
        int[] chosen = null;
        for (int[] side : sides) {
            double along = side[0] != 0 ? dx : dz;
            double distance = side[0] + side[1] > 0 ? 1.0 - along : along;
            if (distance < nearest && !collides(world, blockX + side[0], blockZ + side[1], minY, maxY)) {
                nearest = distance;
                chosen = side;
            }
        }
        if (chosen == null) return;
        if (chosen[0] != 0) velocity.x = PUSH * chosen[0];
        else velocity.z = PUSH * chosen[1];
    }

    /** ClientPlayerEntity.wouldCollideAt: the full column at the body's height, contracted by 1e-7. */
    private static boolean collides(World world, int blockX, int blockZ, double minY, double maxY) {
        return world.isBoxColliding(blockX + CONTRACT, minY + CONTRACT, blockZ + CONTRACT,
                blockX + 1 - CONTRACT, maxY - CONTRACT, blockZ + 1 - CONTRACT);
    }
}
