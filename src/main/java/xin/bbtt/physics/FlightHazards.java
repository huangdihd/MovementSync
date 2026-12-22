package xin.bbtt.physics;

import org.joml.Vector3d;
import xin.bbtt.world.World;

/** Conservative contact estimates, not a simulation of ignition or damage cooldowns.
 * Fluid cells and hot blocks use their full cell: uncertain edges are not safe routes.
 * Armor, fire resistance and ongoing burning are not modeled by the planning snapshot.
 */
public final class FlightHazards {
    private FlightHazards() {}

    /** Shared landing filter; check standing clearance for hazards as well as hot support. */
    public static boolean safeLanding(World world, Vector3d feet) {
        return contact(world, feet, feet, 1.8, true) == 0
                && contact(world, feet, feet, 1.8, false) == 0;
    }

    /** Exact swept-body contact check. Callers must provide the tick-end pose they are
     * proving; flight previews commonly normalize it to {@link PlayerPose#GLIDING}. */
    public static boolean safeTravel(World world, PhysicsState before, PhysicsResult after) {
        return damage(world, before, after, DamageParameters.NONE, true).raw() == 0
                && damage(world, before, after, DamageParameters.NONE, false).raw() == 0;
    }

    static DamageModel.Damage damage(World world, PhysicsState before, PhysicsResult after,
            DamageParameters mitigation, boolean lava) {
        float raw = contact(world, before.position(), after.position(),
                Math.max(before.pose().height(), after.pose().height()), lava);
        // These sources do not bypass armor. Until armor/fire protection are in the snapshot,
        // deliberately grant only known general protection/resistance (a conservative estimate).
        return DamageModel.apply(raw, DamageModel.Source.WALL, mitigation);
    }

    private static float contact(World world, Vector3d from, Vector3d to, double height, boolean lava) {
        float raw = 0;
        double radius = PlayerPose.HALF_WIDTH;
        for (int x = (int) Math.floor(Math.min(from.x, to.x) - radius - 1.0e-7);
                x <= (int) Math.floor(Math.max(from.x, to.x) + radius + 1.0e-7); x++) {
            for (int y = (int) Math.floor(Math.min(from.y, to.y) - 1.0e-7);
                    y <= (int) Math.floor(Math.max(from.y, to.y) + height - 1.0e-7); y++) {
                for (int z = (int) Math.floor(Math.min(from.z, to.z) - radius - 1.0e-7);
                        z <= (int) Math.floor(Math.max(from.z, to.z) + radius + 1.0e-7); z++) {
                    if (!intersects(from, to, x - radius - 1.0e-7, y - height + 1.0e-7, z - radius - 1.0e-7,
                            x + 1 + radius + 1.0e-7, y + 1 + 1.0e-7, z + 1 + radius + 1.0e-7)) continue;
                    float damage = cellDamage(world, new Vector3d(x, y, z), lava);
                    // Multiple cells of one source are not independent damage events.
                    raw = Math.max(raw, damage);
                }
            }
        }
        return raw;
    }

    /** Contact damage of one block cell from lava, or else from fire-like sources. */
    private static float cellDamage(World world, Vector3d cell, boolean lava) {
        String name = world.getBlockNameAt(cell);
        if (name == null) return 0;
        name = name.replace("minecraft:", "");
        return lava ? switch (name) {
            case "lava", "lava_cauldron" -> 4;
            default -> 0;
        } : switch (name) {
            case "fire", "magma_block" -> 1;
            case "soul_fire" -> 2;
            // Only lit state needs the property map.
            case "campfire" -> "false".equals(world.getBlockStateAt(cell).getProperty("lit")) ? 0 : 1;
            case "soul_campfire" -> "false".equals(world.getBlockStateAt(cell).getProperty("lit")) ? 0 : 2;
            default -> 0;
        };
    }

    /** Whether a body touching this one cell takes lava or fire contact damage. */
    public static boolean harmfulCell(World world, int x, int y, int z) {
        Vector3d cell = new Vector3d(x, y, z);
        return cellDamage(world, cell, true) > 0 || cellDamage(world, cell, false) > 0;
    }

    private static boolean intersects(Vector3d from, Vector3d to, double minX, double minY,
            double minZ, double maxX, double maxY, double maxZ) {
        double enter = 0, exit = 1;
        for (int axis = 0; axis < 3; axis++) {
            double start = from.get(axis), delta = to.get(axis) - start;
            double min = axis == 0 ? minX : axis == 1 ? minY : minZ;
            double max = axis == 0 ? maxX : axis == 1 ? maxY : maxZ;
            if (delta == 0) {
                if (start <= min || start >= max) return false;
            } else {
                double a = (min - start) / delta, b = (max - start) / delta;
                enter = Math.max(enter, Math.min(a, b));
                exit = Math.min(exit, Math.max(a, b));
                if (enter > exit) return false;
            }
        }
        return true;
    }
}
