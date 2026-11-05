package xin.bbtt.movements;

import static org.junit.jupiter.api.Assertions.*;

import java.util.List;
import java.util.Map;
import org.joml.Vector3d;
import org.joml.Vector3i;
import org.junit.jupiter.api.Test;
import xin.bbtt.Block.BlockState;
import xin.bbtt.MovementSync;
import xin.bbtt.pathfinding.BuiltinMovementType;
import xin.bbtt.pathfinding.Node;
import xin.bbtt.pathfinding.PathStep;
import xin.bbtt.world.World;

/**
 * A travel leg digs inside its own movement. Inserting the dig ahead of the controller's current
 * movement stops that movement, and a stopped travel request does not resume: the request was
 * left with its goal set and nothing running.
 */
final class TravelLegInlineDigTest {
    private static final BlockState STONE = new BlockState("minecraft:stone", 1, Map.of(), "block", 1.5, true, "STONE");
    private static final BlockState AIR = new BlockState("minecraft:air", 0, Map.of(), "empty", 0, false, "AIR");

    private static MovementSync syncWithWall() {
        World terrain = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                int x = (int) Math.floor(p.x), y = (int) Math.floor(p.y);
                if (y == 63) return STONE;
                return x == 1 && (y == 64 || y == 65) ? STONE : AIR;
            }
        };
        MovementSync sync = new MovementSync() {
            @Override public World getWorld() { return terrain; }
        };
        sync.position.set(new Vector3d(.5, 64, .5));
        sync.onGround.set(true);
        return sync;
    }

    private static List<PathStep> throughTheWall() {
        return List.of(new PathStep(new Node(0, 64, 0), BuiltinMovementType.WALK),
                new PathStep(new Node(1, 64, 0), BuiltinMovementType.DIG),
                new PathStep(new Node(2, 64, 0), BuiltinMovementType.WALK));
    }

    /** Dispatches the leg's first step (the dig) and returns the child the leg itself now runs. */
    private static Object dispatchDig(boolean inline) throws Exception {
        MovementSync sync = syncWithWall();
        long generation = sync.beginStaticNavigationRequest(new Vector3i(2, 64, 0));
        PathMovement leg = new PathMovement(throughTheWall(), -1, true, new Vector3i(2, 64, 0), -1, generation);
        if (inline) leg.runningChildrenInline();
        leg.init();
        var child = PathMovement.class.getDeclaredField("placement");
        child.setAccessible(true);
        Object owned = null;
        for (int tick = 0; tick < 5 && owned == null && !leg.isFinished(); tick++) {
            leg.onTick();
            owned = child.get(leg);
        }
        sync.movementController.cancelAll();
        return owned;
    }

    @Test void travelLegRunsItsDigStepItself() throws Exception {
        assertInstanceOf(DigBlockMovement.class, dispatchDig(true),
                "the leg owns the dig instead of inserting it ahead of the travel request");
    }

    @Test void plainGotoStillHandsItsDigStepToTheController() throws Exception {
        assertNull(dispatchDig(false), "without inline children the dig goes to the controller, as before");
    }

    @Test void legWithItsDigAllowanceSpentHandsBackInsteadOfDigging() {
        MovementSync sync = syncWithWall();
        long generation = sync.beginStaticNavigationRequest(new Vector3i(2, 64, 0));
        PathMovement leg = new PathMovement(throughTheWall(), -1, true, new Vector3i(2, 64, 0), -1, generation)
                .runningChildrenInline().limitingDigs(0);
        leg.init();
        for (int tick = 0; tick < 5 && !leg.isFinished(); tick++) leg.onTick();
        assertTrue(leg.isFinished());
        assertEquals(PathMovement.Completion.DIG_LIMIT, leg.completion(),
                "the parent decides what follows a spent dig allowance");
        assertTrue(sync.isNavigationRequestCurrent(generation), "the request itself stays alive");
    }

    @Test void digCutoffEndsTheWalkBeforeTheThirteenthOpening() {
        var path = new java.util.ArrayList<PathStep>();
        for (int i = 0; i < 20; i++)
            path.add(new PathStep(new Node(i, 64, 0), i % 1 == 0 && i > 0 ? BuiltinMovementType.DIG : BuiltinMovementType.WALK));
        assertEquals(13, TravelMovement.digCutoff(path), "steps 1..12 dig; the walk stops before step 13");
        assertEquals(3, TravelMovement.digCutoff(path.subList(0, 3)), "a short dig route is kept whole");
    }
}
