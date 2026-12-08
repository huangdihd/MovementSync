package xin.bbtt.movements;

import org.cloudburstmc.math.vector.Vector3i;
import org.geysermc.mcprotocollib.protocol.data.game.entity.player.PlayerAction;
import org.geysermc.mcprotocollib.protocol.packet.ingame.serverbound.player.ServerboundPlayerActionPacket;
import org.joml.Vector3d;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import xin.bbtt.Block.BlockState;
import xin.bbtt.MovementSync;
import xin.bbtt.world.World;

import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

class DigBlockMovementTest {
    @AfterEach void reset() { MovementSync.INSTANCE = null; }

    private MovementSync setup() throws Exception {
        MovementSync sync = new MovementSync();
        var field = MovementSync.class.getDeclaredField("world");
        field.setAccessible(true);
        field.set(sync, new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                boolean stone = (int) Math.floor(p.x) == 1 && (int) Math.floor(p.y) == 64
                        && (int) Math.floor(p.z) == 0;
                return new BlockState(stone ? "minecraft:stone" : "minecraft:air", stone ? 1 : 0,
                        Map.of(), stone ? "block" : "empty", 1.5, true, "STONE");
            }
        });
        sync.position.set(new Vector3d(.5, 64, .5));
        return sync;
    }

    @Test void diggingWaitsForReportedAimAndQueuesBeforeMovement() throws Exception {
        MovementSync sync = setup();
        DigBlockMovement movement = new DigBlockMovement(Vector3i.from(1, 64, 0));
        movement.init();

        movement.onTick();
        assertNull(sync.pollBeforeMovementPacket(), "aiming in this tick has not been reported yet");

        sync.publishPlacementFrame(.5, 64, .5, sync.yaw.get(), sync.pitch.get(), 1.62);
        movement.onTick();
        var start = assertInstanceOf(ServerboundPlayerActionPacket.class, sync.pollBeforeMovementPacket());
        assertEquals(PlayerAction.START_DIGGING, start.getAction());
        assertNull(sync.pollBeforeMovementPacket());

        var breakTime = DigBlockMovement.class.getDeclaredField("breakTime");
        breakTime.setAccessible(true);
        breakTime.setLong(movement, 0);
        movement.onTick();
        var finish = assertInstanceOf(ServerboundPlayerActionPacket.class, sync.pollBeforeMovementPacket());
        assertEquals(PlayerAction.FINISH_DIGGING, finish.getAction());
        assertTrue(movement.isFinished());
        assertNull(sync.pollBeforeMovementPacket());
    }

    @Test void stoppingAnActiveDigQueuesCancellationBeforeMovement() throws Exception {
        MovementSync sync = setup();
        DigBlockMovement movement = new DigBlockMovement(Vector3i.from(1, 64, 0));
        movement.init();
        sync.publishPlacementFrame(.5, 64, .5, sync.yaw.get(), sync.pitch.get(), 1.62);
        movement.onTick();
        assertInstanceOf(ServerboundPlayerActionPacket.class, sync.pollBeforeMovementPacket());

        movement.onStop();

        var cancel = assertInstanceOf(ServerboundPlayerActionPacket.class, sync.pollBeforeMovementPacket());
        assertEquals(PlayerAction.CANCEL_DIGGING, cancel.getAction());
        assertNull(sync.pollBeforeMovementPacket());
    }
}
