package xin.bbtt.movements;

import java.util.LinkedHashMap;
import org.joml.Vector3d;
import xin.bbtt.physics.ElytraFlightController;
import xin.bbtt.world.World;

/** Session-owned flight observations, retained across navigation cancellation. */
public final class LandingMemory {
    // Engineering bounds: one representative per 8x8 chunks (128 blocks), 64 cells.
    // This avoids spending the budget on adjacent columns; insertion age eviction
    // retains about 8 km of a straight route, independently of observation frequency.
    private final LinkedHashMap<Long, Vector3d> sites = new LinkedHashMap<>();
    private Vector3d takeoff;
    private Vector3d lastLanding;
    private String dimension;
    private int sampleOffset;
    // The body's own path since it left supported ground: flown, hence clear, even after
    // its chunks unload. Engineering bounds: a point every 6 blocks, about 3 km in all.
    private static final double TRAIL_SPACING = 6;
    private static final int TRAIL_POINTS = 512;
    private static final double TRAIL_CAPTURE = 12;
    private Vector3d trailSite;
    private final java.util.ArrayList<Vector3d> trail = new java.util.ArrayList<>();

    public synchronized void clear() {
        sites.clear();
        takeoff = null;
        lastLanding = null;
        sampleOffset = 0;
        trailSite = null;
        trail.clear();
    }

    /**
     * Forget route-local anchors on a discontinuous authoritative correction, not
     * ordinary anti-cheat reconciliation. Use pre-packet speed: a teleport's new
     * velocity must not make its own displacement look like ordinary flight.
     */
    public synchronized void authoritativeCorrection(Vector3d before, Vector3d corrected,
                                                       Vector3d previousVelocity) {
        // Eight blocks tolerates small reconciliation; faster flight gets one
        // tick of its actual speed plus two blocks of reconciliation slack.
        double plausibleTick = Math.max(8.0, previousVelocity.length() + 2.0);
        if (before.distance(corrected) > plausibleTick) clear();
    }

    public synchronized void dimension(String value) {
        if (!java.util.Objects.equals(dimension, value)) clear();
        dimension = value;
    }

    /** Pin the first valid departure ground until the session/dimension is cleared. */
    public synchronized void takeoff(World world, Vector3d position) {
        if (takeoff == null)
            takeoff = ElytraFlightController.landingSite(world, position.x, position.z, position.y);
    }

    /** Called only on actual solid-ground touchdown, not on nearby ground observations. */
    public synchronized void landed(World world, Vector3d position) {
        Vector3d site = ElytraFlightController.landingSite(world, position.x, position.z, position.y);
        if (site != null) lastLanding = site;
        departure(world, position);
    }

    /** Start a new trail from the supported ground underfoot; an airborne call keeps the old one. */
    public synchronized void departure(World world, Vector3d position) {
        Vector3d site = ElytraFlightController.landingSite(world, position.x, position.z, position.y);
        if (site == null || position.y - site.y > 1) return;
        trailSite = site;
        trail.clear();
    }

    /** Reverse of the flown trail back to its departure site, or null when the body is off it. */
    public synchronized java.util.List<Vector3d> returnTrail(Vector3d position) {
        if (trailSite == null || trail.size() >= TRAIL_POINTS) return null;
        Vector3d last = trail.isEmpty() ? trailSite : trail.get(trail.size() - 1);
        if (Math.hypot(last.x - position.x, last.z - position.z) > TRAIL_CAPTURE) return null;
        var path = new java.util.ArrayList<Vector3d>(trail.size() + 1);
        for (int i = trail.size() - 1; i >= 0; i--) path.add(new Vector3d(trail.get(i)));
        path.add(new Vector3d(trailSite));
        return path;
    }

    private void extendTrail(Vector3d position) {
        if (trailSite == null || trail.size() >= TRAIL_POINTS) return;
        Vector3d last = trail.isEmpty() ? trailSite : trail.get(trail.size() - 1);
        if (last.distance(position) >= TRAIL_SPACING) trail.add(new Vector3d(position));
    }

    public synchronized void observe(World world, Vector3d position) {
        extendTrail(position);
        remember(ElytraFlightController.landingSite(world, position.x, position.z, position.y));
        // Engineering budget: one underfoot + at most nine nearby probes per observation.
        // Start at each chunk's centre; rotate through all 16x16 column offsets in
        // 256 observations so a stationary observer also discovers off-centre ground.
        int chunkX = (int) Math.floor(position.x) >> 4;
        int chunkZ = (int) Math.floor(position.z) >> 4;
        double offsetX = ((8 + sampleOffset % 16) % 16) + .5;
        double offsetZ = ((8 + sampleOffset / 16) % 16) + .5;
        sampleOffset = (sampleOffset + 1) % 256;
        for (int x = chunkX - 1; x <= chunkX + 1; x++) {
            for (int z = chunkZ - 1; z <= chunkZ + 1; z++) {
                if (!world.chunkLoaded(x, z)) continue;
                remember(ElytraFlightController.landingSite(world,
                        x * 16.0 + offsetX, z * 16.0 + offsetZ, position.y));
            }
        }
    }

    private void remember(Vector3d site) {
        // Unknown/unloaded terrain must not invalidate an earlier observation.
        if (site == null) return;
        int x = (int) Math.floor(site.x / 128);
        int z = (int) Math.floor(site.z / 128);
        long key = ((long) x << 32) | (z & 0xffffffffL);
        sites.putIfAbsent(key, new Vector3d(site));
        while (sites.size() > 64) sites.remove(sites.keySet().iterator().next());
    }

    /** Detached snapshot of bounded observations and pinned departure/touchdown sites. */
    public synchronized java.util.List<Vector3d> snapshot() {
        return java.util.stream.Stream.concat(sites.values().stream(),
                java.util.stream.Stream.of(takeoff, lastLanding).filter(java.util.Objects::nonNull))
                .map(Vector3d::new).toList();
    }

    public synchronized Vector3d nearest(Vector3d position) {
        return java.util.stream.Stream.concat(sites.values().stream(),
                java.util.stream.Stream.of(takeoff, lastLanding).filter(java.util.Objects::nonNull))
                .min(java.util.Comparator.comparingDouble(site ->
                Math.hypot(site.x - position.x, site.z - position.z)))
                .map(Vector3d::new).orElse(null);
    }
}
