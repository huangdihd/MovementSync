package xin.bbtt.movement;

import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;
import xin.bbtt.MovementSync;

import static org.junit.jupiter.api.Assertions.*;

/** The physics tick holds MovementSync; stopping a movement takes the controller lock, then MovementSync. */
final class MovementLockOrderTest {
    @Test void physicsTickReadingTheMovementDoesNotDeadlockWithAStop() throws Exception {
        var sync = new MovementSync();
        var controller = sync.getMovementController();
        controller.addMovement(new Movement() {
            @Override public void init() {}
            @Override public void onTick() {}
            @Override public long getTime() { return 60_000; }
            @Override public void onStop() {}
        });
        assertNotNull(controller.getCurrentMovement());

        var holding = new CountDownLatch(1);
        var stopBlocked = new CountDownLatch(1);
        Thread tick = new Thread(() -> {
            synchronized (sync) {
                holding.countDown();
                try {
                    if (!stopBlocked.await(2, TimeUnit.SECONDS)) return;
                } catch (InterruptedException e) {
                    return;
                }
                sync.applyPersistentGazeIfIdle();
            }
        });
        tick.setDaemon(true);
        tick.start();
        assertTrue(holding.await(2, TimeUnit.SECONDS));
        // The stop holds the controller lock and then needs MovementSync to revoke flight controls.
        Thread stop = new Thread(controller::cancelAll);
        stop.setDaemon(true);
        stop.start();
        long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(2);
        while (stop.getState() != Thread.State.BLOCKED && System.nanoTime() < deadline) Thread.sleep(5);
        assertEquals(Thread.State.BLOCKED, stop.getState(), "fixture: the stop must be waiting on MovementSync");
        stopBlocked.countDown();

        tick.join(3000);
        stop.join(3000);
        assertFalse(tick.isAlive(), "the physics tick must not wait on the controller lock");
        assertFalse(stop.isAlive(), "the stop must complete once the tick releases MovementSync");
        assertNull(controller.getCurrentMovement());
        if (sync.movementService != null) sync.movementService.shutdownNow();
    }
}
