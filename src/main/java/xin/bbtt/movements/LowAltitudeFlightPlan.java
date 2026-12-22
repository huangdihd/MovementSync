package xin.bbtt.movements;

import org.joml.Vector3d;
import xin.bbtt.physics.*;
import xin.bbtt.world.World;

import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;

/** Pure worker planning. Owners publish results only inside their navigation-generation guard. */
final class LowAltitudeFlightPlan {
    private static final ThreadPoolExecutor WORKER = new ThreadPoolExecutor(1, 1, 0, TimeUnit.MILLISECONDS,
            new ArrayBlockingQueue<>(8), runnable -> {
        Thread thread = new Thread(runnable, "low-altitude-flight-planner");
        thread.setDaemon(true);
        return thread;
    });
    private static final java.util.concurrent.ConcurrentHashMap<java.util.concurrent.FutureTask<?>, World> ACTIVE_JOBS =
            new java.util.concurrent.ConcurrentHashMap<>();

    private static void cancelOtherWorldJobs(World world) {
        ACTIVE_JOBS.forEach((job, jobWorld) -> {
            if (jobWorld != world) {
                job.cancel(true);
                WORKER.remove(job);
                ACTIVE_JOBS.remove(job);
            }
        });
    }

    record Result(WaypointFlightTarget route, Vector3d origin, Vector3d destination, float yaw, float pitch,
                  xin.bbtt.flight.LocalGotoController.PreparedLaunch preparedLaunch) {
        Result(WaypointFlightTarget route, Vector3d origin, Vector3d destination, float yaw, float pitch) {
            this(route, origin, destination, yaw, pitch, null);
        }
    }

    /** Worker outcome, not a claim about the reason a particular terrain cell was blocked. */
    enum Status { PENDING, COMPLETE, PARTIAL, INVALID_COORDINATES, DEPLOYMENT_REJECTED,
        NO_CORRIDOR, CANCELLED, BUSY, FAILED }

    static final class PlanFuture extends CompletableFuture<Result> {
        private volatile Status status = Status.PENDING;
        private volatile String detail;
        String detail() { return detail; }
        Status status() { return isCancelled() ? Status.CANCELLED : status; }
        private void finish(Result result, Status outcome) {
            status = outcome;
            complete(result);
        }
    }

    static PlanFuture submit(World world, PhysicsState state, Vector3d destination,
                                             MovementParameters parameters, boolean gliding) {
        return submit(world, state, destination, parameters, gliding, HazardRecovery.Context.EMPTY);
    }

    static PlanFuture submit(World world, PhysicsState state, Vector3d destination,
            MovementParameters parameters, boolean gliding, HazardRecovery.Context context) {
        return submit(world, state, destination, parameters, gliding, false, false, context);
    }

    /** Follow owns local launch controls even when loss turns pursuit into a fixed landing trip. */
    static PlanFuture fixedFollow(World world, PhysicsState state, Vector3d destination,
            MovementParameters parameters, boolean gliding, HazardRecovery.Context context) {
        return submit(world, state, destination, parameters, gliding, false, false, context, null, true);
    }

    static CompletableFuture<Result> pursuit(World world, PhysicsState state, Vector3d destination,
                                              MovementParameters parameters, boolean gliding) {
        return pursuit(world, state, destination, parameters, gliding, HazardRecovery.Context.EMPTY);
    }

    static CompletableFuture<Result> pursuit(World world, PhysicsState state, Vector3d destination,
            MovementParameters parameters, boolean gliding, HazardRecovery.Context context) {
        return submit(world, state, destination, parameters, gliding, false, true, context);
    }

    static CompletableFuture<Result> emergency(World world, PhysicsState state, MovementParameters parameters) {
        return emergency(world, state, parameters, HazardRecovery.Context.EMPTY);
    }

    static CompletableFuture<Result> emergency(World world, PhysicsState state, MovementParameters parameters,
            HazardRecovery.Context context) {
        return submit(world, state, state.position(), parameters, true, true, false, context);
    }

    private static PlanFuture submit(World world, PhysicsState state, Vector3d destination,
                                                    MovementParameters parameters, boolean gliding, boolean emergency, boolean pursuit, HazardRecovery.Context context) {
        return submit(world, state, destination, parameters, gliding, emergency, pursuit, context, null, pursuit);
    }

    /** Same full launch/route proof, with an explicitly selected relocation launch heading. */
    static PlanFuture submitHeading(World world, PhysicsState state, Vector3d destination,
            MovementParameters parameters, HazardRecovery.Context context, float yaw) {
        return submit(world, state, destination, parameters, false, false, false, context, yaw, false);
    }

    /** A relocated static travel launch, on the heading its search proved: like {@link #travel},
     * it prepares launch controls when it can, so the rocket does not wait on the first airborne
     * solve while a ground deployment has only a few ticks of glide above the floor. */
    static PlanFuture travelHeading(World world, PhysicsState state, Vector3d destination,
            MovementParameters parameters, HazardRecovery.Context context, float yaw) {
        return travelHeading(world, state, destination, parameters, context, yaw, false);
    }

    static PlanFuture travelHeading(World world, PhysicsState state, Vector3d destination,
            MovementParameters parameters, HazardRecovery.Context context, float yaw,
            boolean requireLaunchControl) {
        return submit(world, state, destination, parameters, false, false, false, context, yaw,
                requireLaunchControl, true);
    }

    /** Static travel prepares launch controls when it can, but may still deploy without them. */
    static PlanFuture travel(World world, PhysicsState state, Vector3d destination,
            MovementParameters parameters, boolean gliding, HazardRecovery.Context context) {
        return travel(world, state, destination, parameters, gliding, context, false);
    }

    /** As {@link #travel}; {@code requireLaunchControl} rejects a deployment without complete
     * launch controls (for a retry after such a deployment already came straight back down). */
    static PlanFuture travel(World world, PhysicsState state, Vector3d destination,
            MovementParameters parameters, boolean gliding, HazardRecovery.Context context,
            boolean requireLaunchControl) {
        return submit(world, state, destination, parameters, gliding, false, false, context, null,
                requireLaunchControl, true);
    }

    private static PlanFuture submit(World world, PhysicsState state, Vector3d destination,
            MovementParameters parameters, boolean gliding, boolean emergency, boolean pursuit,
            HazardRecovery.Context context, Float launchYaw, boolean requireLaunchControl) {
        return submit(world, state, destination, parameters, gliding, emergency, pursuit, context,
                launchYaw, requireLaunchControl, requireLaunchControl);
    }

    private static PlanFuture submit(World world, PhysicsState state, Vector3d destination,
            MovementParameters parameters, boolean gliding, boolean emergency, boolean pursuit,
            HazardRecovery.Context context, Float launchYaw, boolean requireLaunchControl,
            boolean prepareLaunchControl) {
        Vector3d goal = new Vector3d(destination);
        PlanFuture result = new PlanFuture();
        if (!admissible(state.position(), goal)) {
            result.finish(null, Status.INVALID_COORDINATES);
            return result;
        }
        cancelOtherWorldJobs(world);
        @SuppressWarnings("unchecked")
        final java.util.concurrent.FutureTask<Void>[] jobRef = new java.util.concurrent.FutureTask[1];
        java.util.concurrent.FutureTask<Void> job = new java.util.concurrent.FutureTask<>(() -> {
            try {
                Vector3d delta = new Vector3d(goal).sub(state.position());
                float yaw = launchYaw == null ? (float) Math.toDegrees(Math.atan2(-delta.x, delta.z)) : launchYaw;
                float pitch = 0;
                var abort = gliding ? null : launchYaw == null
                        ? DeploymentSafety.assess(world, state, parameters, yaw, pitch)
                        : DeploymentSafety.assessRelocation(world, state, parameters, yaw, pitch);
                PhysicsState launch = gliding ? state : !abort.safe() ? null
                        : deployment(world, state, parameters, yaw, pitch);
                if (abort != null && !abort.safe()) result.detail = abort.reason();
                WaypointFlightTarget route = launch == null || Thread.currentThread().isInterrupted() ? null
                        : emergency ? emergencyRoute(world, launch, parameters, context)
                        : pursuit ? LowAltitudePlanner.planPursuit(world, launch, goal, parameters, context)
                        : LowAltitudePlanner.plan(world, launch, goal, parameters, context,
                                gliding && knownReturnReserve(world, launch, parameters, context));
                if (launch != null && route == null) {
                    var reserve = HazardRecovery.assess(world, launch, parameters, context);
                    result.detail = reserve.admissible() ? "no validated corridor within search budget"
                            : reserve.reason();
                }
                xin.bbtt.flight.LocalGotoController.PreparedLaunch preparedLaunch = null;
                boolean needsLaunchControl = !gliding && requireLaunchControl
                        && context.rocketFlightDurations().length > 0;
                boolean prepareLaunch = needsLaunchControl || !gliding && prepareLaunchControl
                        && context.rocketFlightDurations().length > 0;
                if (route != null && prepareLaunch) {
                    // Deployment's first travel step is unpowered; the next planner observation
                    // must already own complete controls rather than start a cold search in mid-air.
                    var firstGlide = new GlidingPhysics(yaw, pitch, false, PlayerInput.NONE, parameters)
                            .step(world, launch, PlayerPose.HALF_WIDTH, PlayerPose.STANDING.height());
                    if (!firstGlide.onGround() && FlightHazards.safeTravel(world, launch, firstGlide))
                        preparedLaunch = xin.bbtt.flight.LocalGotoController.prepareLaunch(world, parameters,
                                state(firstGlide), route, goal, yaw, pitch, context, !needsLaunchControl);
                    if (preparedLaunch == null && needsLaunchControl)
                        result.detail = "no complete launch control episode";
                }
                Result planned = route == null || needsLaunchControl && preparedLaunch == null ? null
                        : new Result(route, state.position(), emergency ? route.goal() : goal, yaw, pitch,
                                preparedLaunch);
                result.finish(planned, Thread.currentThread().isInterrupted() ? Status.CANCELLED
                        : launch == null || needsLaunchControl && preparedLaunch == null ? Status.DEPLOYMENT_REJECTED
                        : route == null ? Status.NO_CORRIDOR
                        : route.partial() ? Status.PARTIAL : Status.COMPLETE);
            } catch (RuntimeException failure) {
                result.finish(null, Status.FAILED);
            } finally {
                if (jobRef[0] != null) ACTIVE_JOBS.remove(jobRef[0]);
            }
            return null;
        });
        jobRef[0] = job;
        ACTIVE_JOBS.put(job, world);
        result.whenComplete((value, error) -> {
            if (result.isCancelled()) {
                job.cancel(true);
                WORKER.remove(job);
                ACTIVE_JOBS.remove(job);
            }
        });
        try {
            WORKER.execute(job);
        } catch (java.util.concurrent.RejectedExecutionException busy) {
            WORKER.purge();
            try {
                WORKER.execute(job);
            } catch (java.util.concurrent.RejectedExecutionException stillBusy) {
                ACTIVE_JOBS.remove(job);
                result.finish(null, Status.BUSY);
            }
        }
        return result;
    }

    /** Open-sky follow deploys without a corridor plan; its launch controls are prepared
     * on the planner worker during the jump, against a pursuit corridor to the aim point. */
    static CompletableFuture<Result> launchControls(World world,
            PhysicsState state, Vector3d goal, MovementParameters parameters, HazardRecovery.Context context) {
        var result = new CompletableFuture<Result>();
        Vector3d aim = new Vector3d(goal);
        cancelOtherWorldJobs(world);
        @SuppressWarnings("unchecked")
        final java.util.concurrent.FutureTask<Void>[] jobRef = new java.util.concurrent.FutureTask[1];
        java.util.concurrent.FutureTask<Void> job = new java.util.concurrent.FutureTask<>(() -> {
            try {
                Vector3d delta = new Vector3d(aim).sub(state.position());
                float yaw = (float) Math.toDegrees(Math.atan2(-delta.x, delta.z));
                PhysicsState launch = deployment(world, state, parameters, yaw, 0);
                if (launch == null || Thread.currentThread().isInterrupted()) { result.complete(null); return null; }
                var firstGlide = new GlidingPhysics(yaw, 0, false, PlayerInput.NONE, parameters)
                        .step(world, launch, PlayerPose.HALF_WIDTH, PlayerPose.STANDING.height());
                if (firstGlide.onGround() || !FlightHazards.safeTravel(world, launch, firstGlide)
                        || Thread.currentThread().isInterrupted()) {
                    result.complete(null);
                    return null;
                }
                // The pursuit corridor keeps the steering reserve above the entity's feet.
                var route = LowAltitudePlanner.planPursuit(world, launch, aim, parameters, context);
                var prepared = route == null || Thread.currentThread().isInterrupted() ? null
                        : xin.bbtt.flight.LocalGotoController.prepareLaunch(
                                world, parameters, state(firstGlide), route, aim, yaw, 0, context);
                result.complete(prepared == null ? null
                        : new Result(route, state.position(), aim, yaw, 0, prepared));
            } catch (RuntimeException failure) {
                result.complete(null);
            } finally {
                if (jobRef[0] != null) ACTIVE_JOBS.remove(jobRef[0]);
            }
            return null;
        });
        jobRef[0] = job;
        ACTIVE_JOBS.put(job, world);
        result.whenComplete((value, error) -> {
            if (result.isCancelled()) {
                job.cancel(true);
                WORKER.remove(job);
                ACTIVE_JOBS.remove(job);
            }
        });
        try {
            WORKER.execute(job);
        } catch (java.util.concurrent.RejectedExecutionException busy) {
            WORKER.purge();
            try {
                WORKER.execute(job);
            } catch (java.util.concurrent.RejectedExecutionException stillBusy) {
                ACTIVE_JOBS.remove(job);
                result.complete(null);
            }
        }
        return result;
    }

    /** Mid-sea, the known-site reserve (not bounded stalled recovery) is the exposure policy. */
    private static boolean knownReturnReserve(World world, PhysicsState state,
            MovementParameters parameters, HazardRecovery.Context context) {
        if (!KnownLandingReserve.nearLava(world, state)) return false;
        return KnownLandingReserve.assess(world, state, parameters, context,
                xin.bbtt.flight.DangerousEntryGate.knownSites(world, state, context), 10, 1).canContinue();
    }

    /** A distant shore requires only a loaded prefix plus a known return reserve.
     * COMPLETE retains its geometric meaning; callers must not relabel partial routes.
     */
    static boolean usableLaunch(World world, PhysicsState state, Vector3d destination,
            MovementParameters parameters, HazardRecovery.Context resources, Result result, Status status) {
        if (result == null) return false;
        if (status == Status.COMPLETE) return true;
        if (status != Status.PARTIAL) return false;
        if (!KnownLandingReserve.nearLava(world, state)) return true;
        var sites = new java.util.ArrayList<>(xin.bbtt.flight.DangerousEntryGate.knownSites(world, state, resources));
        var shore = ElytraFlightController.landingSite(world, state.position().x, state.position().z,
                state.position().y);
        if (shore != null) sites.add(shore);
        // Standing still on support too small for a broad glide landing area (a ledge) is still
        // a support the body can return to for this launch.
        Vector3d standing = shore == null && state.onGround() && state.velocity().x == 0 && state.velocity().z == 0
                ? new Vector3d(state.position()) : null;
        // The supported sample costs zero; it is not the launch/deployment excursion.
        boolean excursion = state.onGround() && (shore != null || standing != null)
                && FlightHazards.safeLanding(world, state.position());
        KnownLandingReserve.LaunchResult launch = excursion ? KnownLandingReserve.launchAssessment(world,
                deployment(world, state, parameters, result.yaw(), result.pitch()), parameters,
                resources, result.yaw(), result.pitch(), sites, standing, result.route().waypoints()) : null;
        var reserve = excursion ? launch.reserve()
                : KnownLandingReserve.assess(world, state, parameters, resources, sites, 10, 1);
        var reason = excursion ? launch.reason() : KnownLandingReserve.launchReason(reserve);
        if (reason == KnownLandingReserve.LaunchReason.ADMITTED) return true;
        xin.bbtt.MovementSync.getLogger().info(
                "Low-altitude launch rejected: reason={} state={} velocity={} onGround={} pose={} fall={} inventory={} cooldown={} boost={} attached={} source={} shore={} sites={} yaw={} pitch={} attempts={} checkpoint={} reserve={}",
                reason, state.position(), state.velocity(), state.onGround(), state.pose(), state.fallDistance(),
                java.util.Arrays.toString(resources.rocketFlightDurations()), resources.cooldownTicks(),
                resources.guaranteedBoostTicks(), resources.attached(),
                excursion ? standing != null ? "deployment-excursion/knownSites+standing-ledge"
                        : "deployment-excursion/knownSites+current-shore" : "current-state/knownSites+current-shore",
                shore, sites, result.yaw(), result.pitch(),
                launch == null ? java.util.List.of() : launch.attemptedPitches(), launch, reserve);
        return false;
    }

    private static WaypointFlightTarget emergencyRoute(World world, PhysicsState state,
            MovementParameters parameters, HazardRecovery.Context context) {
        // Every candidate, including remembered ground, needs a complete loaded corridor.
        WaypointFlightTarget[] accepted = {null};
        java.util.function.Predicate<Vector3d> reachable = site -> {
            if (Thread.currentThread().isInterrupted()) return false;
            var route = LowAltitudePlanner.plan(world, state, site, parameters, context);
            if (route == null || route.partial()) return false;
            accepted[0] = route;
            return true;
        };
        Vector3d remembered = context.memory() == null ? null : context.memory().nearest(state.position());
        if (remembered != null) {
            Vector3d site = ElytraFlightController.landingSite(world, remembered.x, remembered.z, remembered.y);
            if (site != null && reachable.test(site)) return accepted[0];
        }
        Vector3d selected = new LandingSearch().selectReachable(world, state,
                context.rocketFlightDurations(), context.attached(), parameters, reachable);
        return selected == null ? null : accepted[0];
    }

    /** Only reject invalid coordinates; distant destinations use rolling partial routes. */
    static boolean admissible(Vector3d origin, Vector3d goal) {
        return origin.isFinite() && goal.isFinite();
    }

    /**
     * Success-only preview of the actual stationary jump and descending deployment.
     * Not launch authorization: submit and lifecycle init must also pass DeploymentSafety,
     * including no-deploy, interruption, and independent delayed-metadata landing branches.
     */
    static PhysicsState deployment(World world, PhysicsState initial, MovementParameters parameters,
                                   float yaw, float pitch) {
        PhysicsState state = initial;
        for (int tick = 0; tick < 40; tick++) {
            if (Thread.currentThread().isInterrupted()) return null;
            if (!state.onGround() && state.velocity().y <= 0) {
                PhysicsState deployed = state;
                for (int glide = 0; glide < 5; glide++) {
                    PhysicsResult next = new GlidingPhysics(yaw, pitch, false, PlayerInput.NONE, parameters)
                            .step(world, deployed, (double) 0.6f / 2, glide == 0 ? (double) 1.8f : (double) 0.6f);
                    if (!safe(world, next) || next.onGround()) return null;
                    deployed = state(next);
                }
                return state;
            }
            PhysicsResult next = new WalkingPhysics(PlayerInput.NONE.withJump(tick == 0 && initial.onGround()),
                    yaw, true, parameters).step(world, state, (double) 0.6f / 2, (double) 1.8f);
            if (!safe(world, next) || next.onGround()) return null;
            state = state(next);
        }
        return null;
    }

    static PhysicsState state(PhysicsResult result) {
        return new PhysicsState(result.position(), result.velocity(), result.onGround(), result.fallDistance(), result.pose());
    }

    private static boolean safe(World world, PhysicsResult result) {
        Vector3d p = result.position();
        var environment = EnvironmentalPhysics.sample(world, p, (double) 0.6f / 2, (double) 1.8f);
        return FlightHazards.safeLanding(world, p) && !result.collidedX() && !result.collidedZ()
                && world.chunkLoaded((int) Math.floor(p.x) >> 4, (int) Math.floor(p.z) >> 4)
                && environment.waterHeight() == 0 && environment.lavaHeight() == 0;
    }
}
