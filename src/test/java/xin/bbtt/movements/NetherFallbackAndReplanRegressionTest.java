package xin.bbtt.movements;

import java.lang.reflect.Field;
import java.util.List;
import java.util.Map;
import org.geysermc.mcprotocollib.protocol.data.game.item.ItemStack;
import org.joml.Vector3d;
import org.joml.Vector3i;
import org.junit.jupiter.api.Test;
import xin.bbtt.Block.BlockState;
import xin.bbtt.MovementSync;
import xin.bbtt.inventory.ItemRegistry;
import xin.bbtt.movement.Movement;
import xin.bbtt.pathfinding.BuiltinMovementType;
import xin.bbtt.pathfinding.DStarLite;
import xin.bbtt.pathfinding.Node;
import xin.bbtt.pathfinding.PathStep;
import xin.bbtt.physics.WaypointFlightTarget;
import xin.bbtt.world.World;

import static org.junit.jupiter.api.Assertions.*;

/** Regressions for video51-n600: 28s dig-fallback stall, 2-minute walk without relaunch, and obsolete route revert. */
final class NetherFallbackAndReplanRegressionTest {
    private static final BlockState STONE = new BlockState("minecraft:stone", 1, Map.of(), "block", 1.5, true, "STONE");
    private static final BlockState AIR = new BlockState("minecraft:air", 0, Map.of(), "empty", 0, false, "AIR");

    @Test void budgetExhaustedWalkingPathMakingStrongProgressSkipsExpensiveDigFallback() {
        var start = new Node(586, 56, 24);
        var goal = new Node(778, 40, -31);
        var endpoint = new Node(660, 54, 4);
        var walkingProgress = new DStarLite.PathResult(
                List.of(new PathStep(start, BuiltinMovementType.WALK),
                        new PathStep(endpoint, BuiltinMovementType.WALK)),
                85.0,
                new DStarLite.SearchDiagnostics(DStarLite.Termination.BUDGET_EXHAUSTED, 5000, 5000, 420, endpoint, 2));
        assertFalse(TravelMovement.needsDigFallback(start, goal, walkingProgress),
                "a partial walking route advancing 70+ blocks toward a distant goal must not trigger a 20k-node dig search");

        var walledStart = new Node(614, 49, -6);
        var walledGoal = new Node(619, 49, -15);
        var walledEnd = new Node(615, 49, -6);
        var walledOff = new DStarLite.PathResult(
                List.of(new PathStep(walledStart, BuiltinMovementType.WALK),
                        new PathStep(walledEnd, BuiltinMovementType.WALK)),
                1.0,
                new DStarLite.SearchDiagnostics(DStarLite.Termination.BUDGET_EXHAUSTED, 5000, 5000, 10, walledEnd, 2));
        assertTrue(TravelMovement.needsDigFallback(walledStart, walledGoal, walledOff),
                "a blocked wall making < 8 blocks of progress must still invoke dig fallback");

        var enclosed = new DStarLite.PathResult(
                List.of(new PathStep(start, BuiltinMovementType.WALK),
                        new PathStep(endpoint, BuiltinMovementType.WALK)),
                85.0,
                new DStarLite.SearchDiagnostics(DStarLite.Termination.EXHAUSTED, 120, 5000, 0, endpoint, 2));
        assertTrue(TravelMovement.needsDigFallback(start, goal, enclosed),
                "an exhausted search with no remaining walking frontier must still invoke dig fallback");
    }

    @Test void fallbackWalkRetriesFlightAfterWalkingOutOfCrampedLaunchArea() throws Exception {
        World flat = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) { return p.y < 56 ? STONE : AIR; }
        };
        MovementSync sync = new MovementSync() {
            @Override public World getWorld() { return flat; }
        };
        ItemStack[] inv = new ItemStack[46];
        inv[6] = new ItemStack(ItemRegistry.Instance.getItem("elytra").getId(), 1);
        inv[36] = new ItemStack(ItemRegistry.Instance.getItem("firework_rocket").getId(), 64);
        sync.inventoryManager.setContainerItems(0, inv);
        sync.position.set(new Vector3d(586.5, 56, 24.5));
        sync.velocity.set(new Vector3d());
        sync.onGround.set(true);
        sync.setGliding(false);

        Vector3i goal = new Vector3i(778, 40, -31);
        long generation = sync.beginStaticNavigationRequest(goal);
        int[] flights = {0};
        PathMovement walk = new PathMovement(
                List.of(new PathStep(new Node(586, 56, 24), BuiltinMovementType.WALK),
                        new PathStep(new Node(630, 56, 24), BuiltinMovementType.WALK)),
                -1, false, goal, -1, generation).asIntermediateLeg(goal);
        TravelMovement travel = new TravelMovement(goal, generation, true, new TravelMovement.Legs() {
            @Override public List<PathStep> plan(Vector3i destination) { return List.of(); }
            @Override public double flightCost(Vector3i destination) { return 100; }
            @Override public Movement walk(List<PathStep> path, Vector3i destination, boolean intermediate) { return walk; }
            @Override public Movement flight() {
                flights[0]++;
                return new ElytraFlyMovement(new Vector3d(goal.x + .5, goal.y, goal.z + .5), generation);
            }
        }, new xin.bbtt.flight.FlightContextBuilder().addStandard(), true);

        setField(travel, "stage", Enum.valueOf(stageClass(), "WALK"));
        setField(travel, "routeSelected", true);
        setField(travel, "child", walk);
        setField(travel, "lowFlightFailure", "deployment trajectory blocked");
        setField(travel, "lastLaunchAttempt", new Vector3d(586.5, 56, 24.5));
        setField(travel, "relaunches", 1);

        // Still within 24 blocks of failed launch spot: keep walking without restarting flight.
        sync.position.set(new Vector3d(600.5, 56, 24.5));
        travel.onTick();
        assertSame(walk, getField(travel, "child"), "must not spam relaunch before walking 24 blocks");

        // Moved 30 blocks away onto open safe ground while still > 48 blocks from goal: retry flight.
        sync.position.set(new Vector3d(616.5, 56, 24.5));
        travel.onTick();
        assertNull(getField(travel, "child"), "long fallback walk must yield to fresh flight preparation");
        assertEquals("PREPARE", getField(travel, "stage").toString());
        assertEquals(2, getField(travel, "relaunches"));
        assertNull(getField(travel, "lowFlightFailure"));
    }

    @Test void previousLowRouteRevertRejectedOnceBodyHasLeftOrPassedOldCorridor() {
        var previous = new WaypointFlightTarget(List.of(
                new Vector3d(494.4, 48.24, 20.14),
                new Vector3d(540.4, 52.24, 12.14),
                new Vector3d(542.4, 52.24, 10.14)),
                new Vector3d(542.4, 52.24, 10.14), false, true, 8);
        assertTrue(ElytraFlyMovement.canRevertToPreviousLowRoute(previous, new Vector3d(520, 50, 16)),
                "body still inside the previous corridor may safely revert to it");
        assertFalse(ElytraFlyMovement.canRevertToPreviousLowRoute(previous, new Vector3d(580.2, 53.79, 13.16)),
                "body 38 blocks past the previous corridor endpoint must never revert to an obsolete corridor");
    }

    @Test void inlandLaunchSearchTriesAlternateHeadingInPlaceBeforeRelocating() throws Exception {
        // Flat floor at y=53 under a nether-style ceiling at y=90, with a pillar directly ahead
        // (+X) blocking the straight-ahead deployment/excursion while +/-45 and +/-90 stay wide open.
        World world = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                if (p.y < 53 || p.y >= 90) return STONE;
                if (p.x >= 8 && p.x < 14 && Math.abs(p.z) < 4) return STONE;
                return AIR;
            }
        };
        int[] rockets = new int[16];
        java.util.Arrays.fill(rockets, 1);
        var resources = new xin.bbtt.physics.HazardRecovery.Context(rockets, 0, false, null);
        var origin = new Vector3d(0.5, 53, 0.5);
        var goal = new Vector3d(200, 53, 0.5);
        var found = InlandLaunchSearch.submit(world, origin, goal,
                xin.bbtt.physics.MovementParameters.DEFAULT, resources,
                dest -> List.of()).get(30, java.util.concurrent.TimeUnit.SECONDS);
        assertNotNull(found, "blocked straight-ahead pillar must still admit an in-place alternate launch heading");
        assertTrue(found.path().isEmpty(), "in-place alternate heading needs no relocation walk");
        assertTrue(Math.abs(found.yaw() - (-90f)) > 10f, "must pick a non-direct heading that clears the pillar");
    }

    @Test void relocationSearchUsesBoundedWalkingBudgetInsteadOfFullGoalSearch() {
        var goal = new Vector3i(778, 40, -31);
        var nearbyPad = new Vector3i(620, 62, 31);
        assertEquals(5000, TravelMovement.walkingSearchBudget(goal, goal));
        assertTrue(TravelMovement.walkingSearchBudget(nearbyPad, goal) <= 500,
                "unreachable nearby relocation pads must fail fast instead of burning 5000-node searches");
    }

    @Test void staticNetherLaunchPrefersForwardClimbOverPingPongReversals() {
        World netherCorridor = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                return p.y < 33 || p.y >= 90 ? STONE : AIR;
            }
        };
        var initial = new xin.bbtt.physics.PhysicsState(new Vector3d(245.5, 34.17, 20.5),
                new Vector3d(0, -.084, 0), false, .084, xin.bbtt.physics.PlayerPose.GLIDING);
        var route = new WaypointFlightTarget(List.of(
                new Vector3d(245.5, 34.25, 20.5),
                new Vector3d(429.5, 34.25, 12.5)),
                new Vector3d(429.5, 34.25, 12.5), false, true, 8);
        int[] rockets = new int[16];
        java.util.Arrays.fill(rockets, 1);
        var resources = new xin.bbtt.physics.HazardRecovery.Context(rockets, 0, false, null);
        float launchYaw = -87.5f;
        var prepared = xin.bbtt.flight.LocalGotoController.prepareLaunch(netherCorridor,
                xin.bbtt.physics.MovementParameters.DEFAULT, initial, route,
                new Vector3d(778.5, 40.0, -30.5), launchYaw, 0f, resources, true);
        assertNotNull(prepared);
        assertFalse(prepared.window());
        // Inspect the prepared launch controls via reflection to guarantee zero 180-deg ping-pong.
        try {
            Field controlsField = prepared.getClass().getDeclaredField("controls");
            controlsField.setAccessible(true);
            @SuppressWarnings("unchecked")
            var controls = (List<xin.bbtt.physics.ElytraFlightController.Decision>) controlsField.get(prepared);
            for (var step : controls) {
                double delta = Math.toRadians(step.yaw() - launchYaw);
                assertTrue(Math.cos(delta) > 0,
                        "open-corridor static launch must not 180-deg ping-pong over lava: " + step);
            }
        } catch (ReflectiveOperationException e) {
            throw new AssertionError(e);
        }
    }

    @Test void retriedRelocatedHeadingRejectsLaunchWithoutPreparedControls() throws Exception {
        World corridor = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                return p.y < 57 || p.y >= 70 ? STONE : AIR;
            }
        };
        var ground = new xin.bbtt.physics.PhysicsState(new Vector3d(355.5, 57, 17.5),
                new Vector3d(0, -0.0784, 0), true);
        int[] rockets = new int[16];
        java.util.Arrays.fill(rockets, 1);
        // Active rocket cooldown makes prepareLaunch return null; initial launch still returns a
        // route with preparedLaunch=null, whereas retried launch (requireLaunchControl=true) must
        // reject instead of repeating an unpowered hop in place.
        var resources = new xin.bbtt.physics.HazardRecovery.Context(rockets, 1, false, null);
        var unretried = LowAltitudeFlightPlan.travelHeading(corridor, ground, new Vector3d(778.5, 57, -30.5),
                xin.bbtt.physics.MovementParameters.DEFAULT, resources, -90f, false);
        var initialPlan = unretried.get(15, java.util.concurrent.TimeUnit.SECONDS);
        assertNotNull(initialPlan, "fixture: unretried heading launch produces a corridor");
        assertNull(initialPlan.preparedLaunch(), "fixture: cooldown prevents prepared launch controls");

        var retried = LowAltitudeFlightPlan.travelHeading(corridor, ground, new Vector3d(778.5, 57, -30.5),
                xin.bbtt.physics.MovementParameters.DEFAULT, resources, -90f, true);
        var retriedPlan = retried.get(15, java.util.concurrent.TimeUnit.SECONDS);
        assertNull(retriedPlan, "retried heading launch must reject when no launch controls can be prepared");
        assertEquals(LowAltitudeFlightPlan.Status.DEPLOYMENT_REJECTED, retried.status());
    }

    @SuppressWarnings("unchecked")
    private static Class<Enum> stageClass() throws Exception {
        for (Class<?> nested : TravelMovement.class.getDeclaredClasses())
            if (nested.getSimpleName().equals("Stage")) return (Class<Enum>) nested;
        throw new AssertionError("TravelMovement.Stage not found");
    }

    private static void setField(Object target, String name, Object value) throws Exception {
        Field f = target.getClass().getDeclaredField(name);
        f.setAccessible(true);
        f.set(target, value);
    }

    private static Object getField(Object target, String name) throws Exception {
        Field f = target.getClass().getDeclaredField(name);
        f.setAccessible(true);
        return f.get(target);
    }
}
