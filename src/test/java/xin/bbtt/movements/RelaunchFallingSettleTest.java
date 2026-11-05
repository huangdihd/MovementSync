package xin.bbtt.movements;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import org.cloudburstmc.nbt.NbtMap;
import org.geysermc.mcprotocollib.protocol.data.game.item.ItemStack;
import org.joml.Vector3d;
import org.joml.Vector3i;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import xin.bbtt.Block.BlockState;
import xin.bbtt.inventory.ItemRegistry;
import xin.bbtt.listeners.RegistryDataListener;
import xin.bbtt.movement.Movement;
import xin.bbtt.pathfinding.PathStep;
import xin.bbtt.world.World;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Under a roof, a body that lands short and then slides off its ledge does not spend its
 * relaunches on launch attempts from the air: it waits until it stops on the ground.
 */
final class RelaunchFallingSettleTest {
    private List<NbtMap> dimensions, saved;
    private Field index;
    private int savedIndex;
    private final List<ElytraFlyMovement> flights = new ArrayList<>();
    private TravelRelaunchTest.Sync sync;
    private TravelMovement travel;

    @BeforeEach @SuppressWarnings("unchecked") void roofedDimension() throws Exception {
        Field field = RegistryDataListener.class.getDeclaredField("dimensionTypes");
        field.setAccessible(true);
        dimensions = (List<NbtMap>) field.get(null);
        saved = new ArrayList<>(dimensions);
        index = RegistryDataListener.class.getDeclaredField("currentDimensionIndex");
        index.setAccessible(true);
        savedIndex = index.getInt(null);
        dimensions.clear();
        dimensions.add(NbtMap.builder().putBoolean("has_ceiling", true)
                .putInt("min_y", 0).putInt("height", 256).putInt("logical_height", 128).build());
        index.setInt(null, 0);
    }

    @AfterEach void restore() throws Exception {
        dimensions.clear();
        dimensions.addAll(saved);
        index.setInt(null, savedIndex);
    }

    @Test void relaunchWaitsWhileTheBodyFallsOffItsLanding() {
        BlockState stone = new BlockState("minecraft:stone", 1, Map.of(), "block", 1.5, true, "STONE");
        BlockState air = new BlockState("minecraft:air", 0, Map.of(), "empty", 0, false, "AIR");
        // Floor at y<64, a roof from y=100, and a one-block ledge at x=40 the body slides off.
        sync = new TravelRelaunchTest.Sync(new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                return p.y < 64 || p.y >= 100 || Math.floor(p.x) == 40 && Math.floor(p.y) == 64 ? stone : air;
            }
        });
        sync.inventoryManager.setContainerItems(0, new ItemStack[46]);
        sync.inventoryManager.getInventory()[36] =
                new ItemStack(ItemRegistry.Instance.getItem("firework_rocket").getId(), 8);
        sync.position.set(new Vector3d(.5, 64, .5));
        sync.velocity.set(new Vector3d());
        sync.onGround.set(true);
        sync.setGliding(true);
        Vector3i goal = new Vector3i(400, 64, 0);
        long generation = sync.beginStaticNavigationRequest(goal);
        travel = new TravelMovement(goal, generation, true, new TravelMovement.Legs() {
            @Override public List<PathStep> plan(Vector3i destination) { return List.of(); }
            @Override public double flightCost(Vector3i destination) { return 100; }
            @Override public Movement walk(List<PathStep> path, Vector3i destination, boolean intermediate) {
                throw new AssertionError("no walking route exists");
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

        // The flight lands short on the ledge, 40 blocks nearer the goal...
        sync.position.set(new Vector3d(40.9, 65, .5));
        sync.velocity.set(new Vector3d());
        sync.onGround.set(true);
        sync.setGliding(false);
        travel.onTick();
        assertEquals(ElytraFlyMovement.Completion.FAILED, flights.get(0).completion());
        // ...and slides off its edge.
        sync.onGround.set(false);
        for (int tick = 0; tick < 4; tick++) {
            sync.position.set(new Vector3d(41.5, 64.8 - tick * .2, .5));
            sync.velocity.set(new Vector3d(0, -.3, 0));
            travel.onTick();
            assertFalse(travel.isFinished(), "falling at tick " + tick);
        }
        assertEquals(1, flights.size(), "no launch was attempted from the air");
        assertEquals(0, sync.aborts);
    }
}
