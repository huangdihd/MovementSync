package xin.bbtt.movements;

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
import xin.bbtt.pathfinding.PathStep;
import xin.bbtt.world.World;

import static org.junit.jupiter.api.Assertions.*;

/** A flight that lands short on safe support is a pause in the request, not its end. */
final class TravelRelaunchTest {
    static final class Sync extends MovementSync {
        final World terrain;
        int aborts;
        String reason;
        Sync(World terrain) { this.terrain = terrain; }
        @Override public World getWorld() { return terrain; }
        @Override public void abandonNavigationRequest(long generation, String why) {
            aborts++;
            reason = why;
            super.abandonNavigationRequest(generation, why);
        }
    }

    private final List<ElytraFlyMovement> flights = new java.util.ArrayList<>();
    private final List<Movement> walks = new java.util.ArrayList<>();
    /** The walking route route selection sees; empty unless a test gives the request one. */
    private List<PathStep> walkingRoute = List.of();
    private Sync sync;
    private TravelMovement travel;
    private int walkingPlans;

    private void start(boolean fireworks) {
        BlockState stone = new BlockState("minecraft:stone", 1, Map.of(), "block", 1.5, true, "STONE");
        BlockState air = new BlockState("minecraft:air", 0, Map.of(), "empty", 0, false, "AIR");
        sync = new Sync(new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) { return p.y < 64 ? stone : air; }
        });
        sync.inventoryManager.setContainerItems(0, new ItemStack[46]);
        if (fireworks) sync.inventoryManager.getInventory()[36] =
                new ItemStack(ItemRegistry.Instance.getItem("firework_rocket").getId(), 8);
        sync.position.set(new Vector3d(.5, 64, .5));
        sync.velocity.set(new Vector3d());
        sync.onGround.set(true);
        sync.setGliding(true);
        Vector3i goal = new Vector3i(400, 64, 0);
        long generation = sync.beginStaticNavigationRequest(goal);
        travel = new TravelMovement(goal, generation, true, new TravelMovement.Legs() {
            @Override public List<PathStep> plan(Vector3i destination) {
                walkingPlans++;
                return walkingRoute;
            }
            @Override public double flightCost(Vector3i destination) { return 100; }
            @Override public Movement walk(List<PathStep> path, Vector3i destination, boolean intermediate) {
                if (walkingRoute.isEmpty()) throw new AssertionError("a relaunch must not start walking");
                Movement walk = new Movement() {
                    @Override public void init() {}
                    @Override public void onTick() {}
                    @Override public long getTime() { return -1; }
                    @Override public void onStop() {}
                };
                walks.add(walk);
                return walk;
            }
            @Override public Movement flight() {
                var flight = new ElytraFlyMovement(new Vector3d(400.5, 64, .5), generation);
                flights.add(flight);
                return flight;
            }
        }, new xin.bbtt.flight.FlightContextBuilder().addStandard(), true);
        travel.init();
        travel.onTick();
        assertEquals(1, flights.size());
    }

    /** The current flight touches down at {@code x} on stone and ends without arriving. */
    private void landAt(double x) {
        sync.position.set(new Vector3d(x, 64, .5));
        sync.velocity.set(new Vector3d());
        sync.onGround.set(true);
        sync.setGliding(false);
        travel.onTick();
        assertEquals(ElytraFlyMovement.Completion.FAILED, flights.get(flights.size() - 1).completion());
    }

    /** The next leg starts from the observed stop; its glide is then established for the next landing. */
    private void relaunch() {
        travel.onTick();
        sync.setGliding(true);
        sync.onGround.set(false);
        sync.position.set(new Vector3d(sync.position.get()).add(0, 2, 0));
        travel.onTick();
    }

    @Test void shortLandingAfterProgressStartsAFreshFlight() {
        start(true);
        landAt(40.5);

        assertFalse(travel.isFinished(), "a short landing on safe support keeps the request");
        assertEquals(0, sync.aborts);
        relaunch();
        assertEquals(2, flights.size(), "the next leg is a fresh flight from the landing");
        assertEquals(1, walkingPlans, "a short landing also retains the selected flight route");
    }

    @Test void glideEndingInTheAirAfterProgressIsNotAbandoned() {
        start(true);
        sync.onGround.set(false);
        sync.position.set(new Vector3d(.5, 66, .5));
        travel.onTick(); // the first leg observes its glide
        sync.position.set(new Vector3d(40.5, 70, .5));
        sync.velocity.set(new Vector3d(0, -.5, 0));
        sync.setGliding(false);
        travel.onTick();

        assertEquals(ElytraFlyMovement.Completion.FAILED, flights.get(0).completion());
        assertFalse(travel.isFinished(), "a falling body that made progress keeps an owner");
        assertEquals(0, sync.aborts);
    }

    @Test void failedTakeoffIsRetriedFromWhereTheBodyStopped() {
        start(true);
        landAt(4.5);

        assertFalse(travel.isFinished(), "a takeoff that came straight back down is retried");
        assertEquals(0, sync.aborts);
        relaunch();
        assertEquals(2, flights.size(), "the retry is a fresh flight");
        assertEquals(1, walkingPlans, "only the initial route comparison searches the ground");
    }

    @Test void landingWithoutProgressAbortsOnceTakeoffRetriesAreSpent() {
        start(true);
        for (int retry = 1; retry <= 2; retry++) {
            landAt(4.5);
            assertFalse(travel.isFinished(), "retry " + retry);
            relaunch();
            assertEquals(retry + 1, flights.size());
        }
        landAt(4.5);

        assertTrue(travel.isFinished());
        assertEquals(1, sync.aborts);
        assertEquals("flight leg failed before destination arrival", sync.reason);
    }

    @Test void takeoffRetriesKeepTheRelaunchBudget() {
        start(true);
        landAt(4.5);
        relaunch();
        for (int leg = 1; leg <= 3; leg++) {
            landAt(40.5 * leg);
            assertFalse(travel.isFinished(), "relaunch " + leg + " after a retried takeoff");
            relaunch();
        }
        assertEquals(5, flights.size(), "one retry and three relaunches");
    }

    @Test void takeoffWithoutProgressWalksTheCompleteWalkingRouteInstead() {
        // A complete walking route that loses to flight on cost (400 blocks against 100).
        walkingRoute = List.of(new PathStep(new xin.bbtt.pathfinding.Node(0, 64, 0),
                        xin.bbtt.pathfinding.BuiltinMovementType.WALK),
                new PathStep(new xin.bbtt.pathfinding.Node(400, 64, 0),
                        xin.bbtt.pathfinding.BuiltinMovementType.WALK));
        start(true);
        for (int retry = 1; retry <= 2; retry++) {
            landAt(1.5);
            relaunch();
        }
        landAt(1.5);

        assertFalse(travel.isFinished(), "flight only won on cost; the walking route still reaches the goal");
        assertEquals(0, sync.aborts);
        travel.onTick();
        assertEquals(1, walks.size(), "the request walks once the body is down");
        assertEquals(3, flights.size(), "the takeoff was retried, then the request walks");
    }

    @Test void landingWithoutFireworksStillAborts() {
        start(false);
        landAt(40.5);

        assertTrue(travel.isFinished());
        assertEquals(1, sync.aborts);
    }

    @Test void relaunchesAreBounded() {
        start(true);
        for (int leg = 1; leg <= 3; leg++) {
            landAt(40.5 * leg);
            assertFalse(travel.isFinished(), "relaunch " + leg);
            relaunch();
            assertEquals(leg + 1, flights.size());
        }
        landAt(200.5);
        assertTrue(travel.isFinished(), "a fourth short landing ends the request");
        assertEquals(1, sync.aborts);
    }
}
