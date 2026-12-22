package xin.bbtt.physics;

import java.util.List;
import java.util.Map;
import org.joml.Vector3d;
import org.junit.jupiter.api.Test;
import xin.bbtt.Block.BlockState;
import xin.bbtt.world.World;
import static org.junit.jupiter.api.Assertions.*;

/** Synthetic diagnostics only: unavailable actual180 field state is not reconstructed. */
final class LaunchRejectionDiagnosticTest {
    private static final BlockState AIR = new BlockState("minecraft:air", 0, Map.of(), "empty", 0, false, "AIR");
    private static final BlockState STONE = new BlockState("minecraft:stone", 1, Map.of(), "block", 1.5, true, "STONE");
    private static final PhysicsState STATE = new PhysicsState(new Vector3d(0, 80, 0), new Vector3d(), false);

    private World air() {
        return new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) { return AIR; }
        };
    }

    @Test void invalidResourcesAreReportedBeforeScheduling() {
        for (var resources : List.of(new HazardRecovery.Context(new int[] {256}, 0, false, null, 0),
                new HazardRecovery.Context(new int[] {1}, 7, false, null, -1))) {
            var result = KnownLandingReserve.launchAssessment(air(), STATE, MovementParameters.DEFAULT,
                    resources, 0, 0, List.of());
            assertEquals(KnownLandingReserve.LaunchReason.INVALID_RESOURCES, result.reason());
            assertTrue(result.attemptedPitches().isEmpty());
            assertFalse(KnownLandingReserve.launchReserve(air(), STATE, MovementParameters.DEFAULT,
                    resources, 0, 0, List.of()));
        }
    }

    @Test void blockedExcursionRecordsAllClimbAttemptsWithoutClaimingShortage() {
        var wall = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) { return STONE; }
        };
        var result = KnownLandingReserve.launchAssessment(wall, STATE, MovementParameters.DEFAULT,
                HazardRecovery.Context.EMPTY, 0, 0, List.of());
        assertEquals(KnownLandingReserve.LaunchReason.BLOCKED_EXCURSION, result.reason());
        assertEquals(List.of(0f, -10f, -30f), result.attemptedPitches());
        assertNull(result.reserve());
        assertTrue(result.excursionTicks() > 0);
        assertFalse(result.canContinue());
    }

    @Test void terrainSafeExcursionWithNoAnchorStopsWithoutTryingClimbs() {
        var resources = new HazardRecovery.Context(new int[] {1, 1, 1}, 0, false, null, 0);
        var result = KnownLandingReserve.launchAssessment(air(), STATE, MovementParameters.DEFAULT,
                resources, 0, 0, List.of());
        assertEquals(KnownLandingReserve.LaunchReason.NO_ANCHOR, result.reason());
        assertEquals(List.of(0f), result.attemptedPitches());
        assertEquals(40, result.excursionTicks());
        assertEquals(1, result.consumedRockets());
        assertEquals(0, result.cooldownTicks());
        assertEquals(0, result.boostTicks());
        assertEquals(KnownLandingReserve.Status.NO_SITE, result.reserve().status());
    }

    @Test void launchLedgeTooSmallForAGlideLandingAreaIsStillAReturnSite() {
        // One-block stone column out of a lava sea: no 5x5 landing area anywhere.
        BlockState lava = new BlockState("minecraft:lava", 0, Map.of(), "empty", 0, false, "LAVA");
        var sea = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                if (p.x >= 0 && p.x < 1 && p.z >= 0 && p.z < 1 && p.y < 80) return STONE;
                return p.y < 31 ? lava : AIR;
            }
        };
        var ledge = new Vector3d(.5, 80, .5);
        var launch = new PhysicsState(new Vector3d(.5, 81.5, .5), new Vector3d(), false);
        int[] rockets = new int[16];
        java.util.Arrays.fill(rockets, 1);
        var resources = new HazardRecovery.Context(rockets, 0, false, null, 0);
        assertNull(ElytraFlightController.landingSite(sea, ledge.x, ledge.z, ledge.y + 1),
                "fixture ledge must be too small for a broad landing area");

        var without = KnownLandingReserve.launchAssessment(sea, launch, MovementParameters.DEFAULT,
                resources, 0, 0, List.of(ledge));
        assertEquals(KnownLandingReserve.LaunchReason.NO_ANCHOR, without.reason());

        var with = KnownLandingReserve.launchAssessment(sea, launch, MovementParameters.DEFAULT,
                resources, 0, 0, List.of(), ledge, null);
        assertEquals(KnownLandingReserve.LaunchReason.ADMITTED, with.reason());
        assertEquals(ledge, with.reserve().returnSite());

        var floating = KnownLandingReserve.launchAssessment(sea, launch, MovementParameters.DEFAULT,
                resources, 0, 0, List.of(), new Vector3d(5.5, 80, 5.5), null);
        assertEquals(KnownLandingReserve.LaunchReason.NO_ANCHOR, floating.reason(),
                "a standing site needs real support under the feet");
    }

    @Test void caveTurnWithinTheExcursionIsCheckedAlongThePlannedRoute() {
        // A cave hall: solid floor below y=78, roof from y=90, wall at z=30, open to +x.
        var cave = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                return p.y < 78 || p.y >= 90 || p.z >= 30 || p.z < -3 || p.x < -3 ? STONE : AIR;
            }
        };
        var launch = new PhysicsState(new Vector3d(.5, 81.5, .5), new Vector3d(), false);
        int[] rockets = new int[16];
        java.util.Arrays.fill(rockets, 1);
        var resources = new HazardRecovery.Context(rockets, 0, false, null, 0);
        var standing = new Vector3d(.5, 78, .5);

        var straight = KnownLandingReserve.launchAssessment(cave, launch, MovementParameters.DEFAULT,
                resources, 0, 0, List.of(), standing, null);
        assertEquals(KnownLandingReserve.LaunchReason.BLOCKED_EXCURSION, straight.reason(),
                "fixture must block every fixed-heading excursion");

        var route = List.of(new Vector3d(.5, 81.5, .5), new Vector3d(10, 82, 10), new Vector3d(150, 82, 12));
        var routed = KnownLandingReserve.launchAssessment(cave, launch, MovementParameters.DEFAULT,
                resources, 0, 0, List.of(), standing, route);
        assertEquals(KnownLandingReserve.LaunchReason.ADMITTED, routed.reason());
        assertEquals(4, routed.attemptedPitches().size());
        assertTrue(Float.isNaN(routed.attemptedPitches().get(3)), "the route-following attempt is recorded");
    }

    @Test void excursionRetracedToTheLaunchLedgeIsAReturnWhenNoDirectCorridorIs() {
        // The cave hall above, with a pillar between the excursion's end and the launch ledge.
        // The route passes north of it; the straight way back cuts through it.
        var cave = new World() {
            @Override public boolean chunkLoaded(int x, int z) { return true; }
            @Override public BlockState getBlockStateAt(Vector3d p) {
                boolean pillar = p.x >= 20 && p.x < 26 && p.z < 8;
                return pillar || p.y < 78 || p.y >= 90 || p.z >= 30 || p.z < -3 || p.x < -3 ? STONE : AIR;
            }
        };
        var launch = new PhysicsState(new Vector3d(.5, 81.5, .5), new Vector3d(), false);
        int[] rockets = new int[16];
        java.util.Arrays.fill(rockets, 1);
        var resources = new HazardRecovery.Context(rockets, 0, false, null, 0);
        var standing = new Vector3d(.5, 78, .5);
        var route = List.of(new Vector3d(.5, 81.5, .5), new Vector3d(10, 82, 10), new Vector3d(150, 82, 12));

        var routed = KnownLandingReserve.launchAssessment(cave, launch, MovementParameters.DEFAULT,
                resources, 0, 0, List.of(), standing, route);
        assertEquals(KnownLandingReserve.LaunchReason.ADMITTED, routed.reason());
        assertEquals(standing, routed.reserve().returnSite());
        var back = routed.reserve().returnPath();
        assertNotNull(back, "the return retraces the excursion rather than a direct corridor");
        assertEquals(standing, back.get(back.size() - 1));
        assertTrue(back.get(0).x > 26, "the retrace starts where the excursion ended, past the pillar");

        // Launched in the air, 3.5 blocks above the floor, with no observed stop: nothing to retrace to.
        var unsupported = KnownLandingReserve.launchAssessment(cave, launch, MovementParameters.DEFAULT,
                resources, 0, 0, List.of(), null, route);
        assertNotEquals(KnownLandingReserve.LaunchReason.ADMITTED, unsupported.reason(),
                "without support to retrace to, the excursion is no return");
    }

    @Test void routeLookaheadTurnsOntoTheNextSegmentBeforeTheBend() {
        var route = List.of(new Vector3d(0, 80, 0), new Vector3d(10, 80, 0), new Vector3d(10, 80, 10));
        var aim = KnownLandingReserve.pointAhead(route, new Vector3d(8, 80, .4), 4);
        assertEquals(10, aim.x, 1e-9);
        assertEquals(2, aim.z, 1e-9, "two blocks to the bend, then two along the next segment");
        var end = KnownLandingReserve.pointAhead(route, new Vector3d(10, 80, 9), 4);
        assertEquals(new Vector3d(10, 80, 10), end, "the lookahead stops at the route's end");
    }

    @Test void onlyProvenEstimateWithInsufficientSurplusIsInventoryMargin() {
        for (var status : List.of(KnownLandingReserve.Status.UNPROVEN,
                KnownLandingReserve.Status.BLOCKED_OR_UNKNOWN)) {
            var result = new KnownLandingReserve.Result(status, new Vector3d(), -1, 1,
                    Integer.MIN_VALUE, true, false);
            assertEquals(KnownLandingReserve.LaunchReason.UNPROVEN_RETURN,
                    KnownLandingReserve.launchReason(result));
        }
        var margin = new KnownLandingReserve.Result(KnownLandingReserve.Status.VALID,
                new Vector3d(), 2, 1, 0, true, true);
        assertEquals(KnownLandingReserve.LaunchReason.INVENTORY_MARGIN, KnownLandingReserve.launchReason(margin));
        var admitted = new KnownLandingReserve.Result(KnownLandingReserve.Status.VALID,
                new Vector3d(), 2, 1, 1, true, true);
        assertEquals(KnownLandingReserve.LaunchReason.ADMITTED, KnownLandingReserve.launchReason(admitted));
    }
}
