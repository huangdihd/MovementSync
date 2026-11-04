package xin.bbtt.movement;

import org.junit.jupiter.api.Test;
import xin.bbtt.MovementSync;

import static org.junit.jupiter.api.Assertions.*;

/** A movement the physics tick starts is added only after the tick releases MovementSync. */
final class MovementStartAfterTickTest {
    @Test void aMovementStartedInsideTheTickWaitsUntilTheTickReleasesMovementSync() {
        var sync = new MovementSync();
        var controller = sync.getMovementController();
        var started = new Movement() {
            @Override public void init() {}
            @Override public void onTick() {}
            @Override public long getTime() { return 60_000; }
            @Override public void onStop() {}
        };
        synchronized (sync) {
            sync.addMovementOutsideTick(started);
            assertFalse(controller.hasCurrentMovement(), "no controller lock is taken under the tick monitor");
        }
        sync.startMovementsAfterTick();
        assertSame(started, controller.getCurrentMovement());

        var direct = new Movement() {
            @Override public void init() {}
            @Override public void onTick() {}
            @Override public long getTime() { return 60_000; }
            @Override public void onStop() {}
        };
        controller.cancelAll();
        sync.addMovementOutsideTick(direct);
        assertSame(direct, controller.getCurrentMovement(), "outside the tick it is added at once");
        controller.cancelAll();
        if (sync.movementService != null) sync.movementService.shutdownNow();
    }
}
