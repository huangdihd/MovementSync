package xin.bbtt.movements;

import java.util.List;
import xin.bbtt.physics.PlayerPose;
import org.joml.Vector3d;
import xin.bbtt.MovementSync;
import xin.bbtt.mcbot.LangManager;
import xin.bbtt.movement.Movement;
import xin.bbtt.physics.ElytraFlightController;
import xin.bbtt.physics.PhysicsState;

/** Owns flight requests and lifecycle; steering predictions never mutate live physics. */
public final class ElytraFlyMovement extends Movement implements NavigationBoundMovement {
    public enum Completion { NORMAL, FAILED }
    public static final double DEFAULT_ARRIVAL_RADIUS = 16;
    private final double arrivalRadius;
    private final xin.bbtt.flight.FlightConfiguration flightConfiguration;
    private xin.bbtt.physics.FlightTarget target;
    private boolean targetBelowRoof;
    private xin.bbtt.physics.FlightTarget roofGoal;
    private boolean completedAboveRoof;
    private Completion completion = Completion.NORMAL;
    private xin.bbtt.physics.WaypointFlightTarget lowRoute;
    private xin.bbtt.flight.LocalGotoController.PreparedLaunch preparedLaunch;
    // Open-sky follow takeoff: launch controls prepared while the jump is in progress.
    private java.util.concurrent.CompletableFuture<LowAltitudeFlightPlan.Result> pendingLaunch;
    private int pendingLaunchAirborneTicks;
    private Vector3d lowRouteDestination;
    private boolean lowPursuitRouteStale;
    private boolean capturingAirborneTarget;
    private xin.bbtt.physics.WaypointFlightTarget airborneCaptureRoute;
    private java.util.concurrent.CompletableFuture<LowAltitudeFlightPlan.Result> lowPlan;
    private int lowPlanTicks;
    private int lowPlanPredictionTicks = PURSUIT_PREDICTION_TICKS;
    private int lowRoutePredictionTicks = PURSUIT_PREDICTION_TICKS;
    private boolean lowAltitude;
    private boolean followOwned;
    private static final double PURSUIT_REPLAN_DISTANCE_SQUARED = 256;
    private static final double PURSUIT_RESULT_FRESHNESS_DISTANCE_SQUARED = 256;
    private static final double FIXED_ROUTE_DESTINATION_DISTANCE_SQUARED = 16;
    private static final int PURSUIT_PREDICTION_TICKS = 12;
    private static final int PENDING_LAUNCH_TICKS = 6;
    private static final double ARRIVAL_ROCKET_MIN_DISTANCE = 16;
    private static final double STOPPED_TARGET_SPEED = .05;
    // Successful live crossings kept at least 22 blocks of proven route ahead.
    private static final double FORWARD_EXHAUSTION_DISTANCE = 16;
    private static final double FORWARD_EXHAUSTION_GOAL_DISTANCE = 48;
    private static final double RETURN_WAYPOINT_REACHED = 8;
    // One brief proof is not executability: a replacement must hold for this long.
    private static final long ROUTE_TRIAL_TICKS = 10;
    // Planner latency in live play is up to about a second; the body crosses the gap meanwhile.
    private static final int HELD_REPLAN_TICKS = 15;
    private static final int MAX_PLANNING_LEAD_TICKS = 12;
    ElytraFlyMovement forFollow() { followOwned = true; return this; }
    private final xin.bbtt.flight.LocalGotoController localGoto = new xin.bbtt.flight.LocalGotoController();
    // A reserve return is not arrival at the original navigation destination.
    private Vector3d reserveReturnSite;
    // Remaining flown-trail waypoints of a retraced return; null for a direct one.
    private java.util.List<Vector3d> reserveReturnPath;
    private xin.bbtt.physics.WaypointFlightTarget previousLowRoute;
    private long lowRouteAcceptedPhysicsTick;
    private int lowPlanSubmittedTick;
    private int lastPlanningLatencyTicks = 8;
    private long lowPlanSubmittedNanos;
    private boolean replanAccepted;
    private LowAltitudeFlightPlan.Result heldReplan;
    private int heldReplanUntil;
    private boolean completedPlannedReturn;
    private boolean unsupportedGoalRejected;
    boolean completedPlannedReturn() { return completedPlannedReturn; }
    private long returnControlEpoch = Long.MIN_VALUE;
    private boolean returnEpisodeSubmitted;
    /** The return was started only because the proven forward route ran out, not for fuel. */
    private boolean exhaustionReturn;
    /** The latest completed replan since the current route was bound found no corridor. */
    private boolean forwardDenied;
    private static final int HAZARD_STAND_TICKS = 20;
    private int hazardStandTicks;
    private long lastReturnPreviewTick = Long.MIN_VALUE;
    private xin.bbtt.physics.FlightControlAdmission.Failure returnFailure;
    private final xin.bbtt.flight.ReserveMonitor reserveMonitor = new xin.bbtt.flight.ReserveMonitor();
    private final xin.bbtt.flight.LocalClimbHandoff climbHandoff = new xin.bbtt.flight.LocalClimbHandoff();
    private long lastClimbObservationTick = Long.MIN_VALUE;
    private long climbObservationContinuity = Long.MIN_VALUE;

    private boolean staticTravel() {
        return !followOwned && target instanceof xin.bbtt.physics.FixedFlightTarget;
    }

    private boolean localClimbEnabled(MovementSync sync) {
        return !lowAltitude && !safeLandingLeg && !independentLanding && !emergencyLanding
                && ((!followOwned && target instanceof xin.bbtt.physics.FixedFlightTarget)
                    || localFollowEnabled(sync)) && flightConfiguration.isLegacy()
                && climbHandoff.phase() != xin.bbtt.flight.LocalClimbHandoff.Phase.CRUISE
                && (!xin.bbtt.listeners.RegistryDataListener.hasCeiling()
                    || xin.bbtt.physics.CeilingCollision.isAboveRoof(sync.getWorld(), sync.position.get()))
                && (localFollowEnabled(sync) || sync.getFlightScopeRouter().route(xin.bbtt.flight.ScopeRouter.Scope.LOCAL_CLIMB,
                        "minecraft:the_end".equals(sync.getRecoveryDimension()), false)
                        == xin.bbtt.flight.ScopeRouter.Route.LOCAL);
    }

    /** Consume every committed physics frame so a slower planner cannot manufacture gaps
     * in the ten-tick clearance proof or retain local ownership indefinitely.
     */
    private void observeLocalClimb(MovementSync sync) {
        long continuity = sync.flightTickContinuity();
        if (continuity != climbObservationContinuity) {
            climbObservationContinuity = continuity;
            // Invalidation already removed old evidence; retain every published frame
            // from the new continuity, including frames preceding this planner tick.
            lastClimbObservationTick = Long.MIN_VALUE;
            climbHandoff.resetClearance();
        }
        var samples = sync.flightTicksAfter(lastClimbObservationTick, continuity);
        if (samples.isEmpty()) {
            // Deployment metadata can arrive between physical publications. Start local
            // ownership now, but only committed physical frames may prove clearance.
            if (climbHandoff.phase() == xin.bbtt.flight.LocalClimbHandoff.Phase.DEPLOYMENT) {
                var state = xin.bbtt.physics.FlightControlAdmission.snapshot(sync).state();
                climbHandoff.deployed(state.position().y);
            }
            return;
        }
        for (var sample : samples) {
            var trace = sample.trace();
            lastClimbObservationTick = sample.tick();
            if (!trace.gliding()
                    && climbHandoff.phase() == xin.bbtt.flight.LocalClimbHandoff.Phase.DEPLOYMENT) continue;
            var state = new PhysicsState(trace.position(), trace.velocity(), trace.onGround(),
                    trace.fallDistance(), PlayerPose.GLIDING);
            climbHandoff.deployed(state.position().y);
            var route = climbHandoff.route(state, target.position(), trace.yaw());
            climbHandoff.observe(sample.tick(), trace.gliding()
                    && climbHandoff.clear(sync.getWorld(), state, route),
                    sample.tick() == sync.physicsTickVersion());
        }
    }

    private boolean localGotoEnabled(MovementSync sync) {
        return lowAltitude && !followOwned && !lowPursuit() && !safeLandingLeg && flightConfiguration.isLegacy()
                && sync.getFlightScopeRouter().route(xin.bbtt.flight.ScopeRouter.Scope.UNDERROOF_GOTO,
                        "minecraft:the_end".equals(sync.getRecoveryDimension()), false)
                        == xin.bbtt.flight.ScopeRouter.Route.LOCAL;
    }
    /** An attached rocket cannot be steered off for a whole lifetime. Near the goal, or a
     * stopped entity, that lifetime carries the body past the landing it is about to begin;
     * an arrival short of the goal walks the remainder instead. */
    private boolean arrivalRocketAllowed(PhysicsState state) {
        // Lava keeps its escape thrust; walking the remainder is not available there.
        if (xin.bbtt.physics.KnownLandingReserve.nearLava(MovementSync.INSTANCE.getWorld(), state)) return true;
        Vector3d p = state.position(), q = target.position();
        boolean near = Math.hypot(q.x - p.x, q.z - p.z) <= ARRIVAL_ROCKET_MIN_DISTANCE;
        // A moving entity is pursued at a lag; only one stopped on the ground is about to be
        // landed beside. One held in the air still needs thrust to stay at its height.
        if (target instanceof xin.bbtt.physics.EntityFlightTarget entity)
            return !(near && entity.landed() && entity.pursuitSpeed() < STOPPED_TARGET_SPEED);
        return !near;
    }

    private boolean localFollowEnabled(MovementSync sync) {
        return (followOwned || target instanceof xin.bbtt.physics.EntityFlightTarget)
                && !safeLandingLeg && !independentLanding && !emergencyLanding
                && flightConfiguration.isLegacy()
                && sync.getFlightScopeRouter().route(xin.bbtt.flight.ScopeRouter.Scope.LOCAL_FOLLOW,
                        "minecraft:the_end".equals(sync.getRecoveryDimension()), false)
                        == xin.bbtt.flight.ScopeRouter.Route.LOCAL;
    }

    private boolean lowEmergencyRoute;
    private int lowRouteAcceptedTick;
    private ElytraFlightController.Decision lastLowDecision;
    private xin.bbtt.physics.PhysicsResult lastLowPrediction;
    private MovementSync.FlightTickTrace lastLowPredictionBase;
    private int lastLowAirborneProofDecisionTick = -1;
    private long lastLowPredictionPhysicsTick = -1;
    private long lastLowAirborneProofPhysicsTick = -1;

    ElytraFlyMovement withLowAltitudePlan(LowAltitudeFlightPlan.Result result) {
        lowRoute = result.route();
        preparedLaunch = result.preparedLaunch();
        MovementSync.getLogger().info("Low-altitude plan accepted: preparedLaunch={}", preparedLaunch != null);
        lowRouteDestination = new Vector3d(result.destination());
        // Follow's deployment plan uses its closing-time aim, not a fixed-tick forecast.
        lowRoutePredictionTicks = -1;
        if (lowRoute.pursuit()) lowRoute.follow(target, result.destination());
        lowPlanTicks = 1;
        lowAltitude = true;
        lifecycle.allowLowAltitudeTakeoff(result.yaw(), result.pitch());
        return this;
    }

    /** Keep corridor landing in the local planner even for a fixed target in an ordinary dimension. */
    ElytraFlyMovement withLowAltitudeLanding() {
        lowAltitude = true;
        return this;
    }

    private xin.bbtt.physics.FlightTarget steeringTarget() {
        return lowRoute == null ? target : lowRoute;
    }

    /** Whether this leg landed at the roof substitute for an inaccessible static goal. */
    boolean completedAboveRoof() { return completedAboveRoof; }
    public Completion completion() { return completion; }
    private long generation;
    private int flightTicks;
    private xin.bbtt.flight.FlightMode controllingMode;
    private xin.bbtt.flight.FlightTransitions.Selection transition;
    private xin.bbtt.flight.FlightTransitions.Kind transitionKind;
    private final VanillaGlideLifecycle lifecycle = new VanillaGlideLifecycle();
    private boolean emergencyLanding;
    private boolean safeLandingLeg;
    private boolean emergencyHoldWarned;
    private boolean independentLanding;
    // Preserve an observed glide across metadata loss without treating plugin flight as vanilla takeoff.
    private boolean observedVanillaAirborne;
    private final xin.bbtt.physics.LandingSearch landingSearch = new xin.bbtt.physics.LandingSearch();

    /** Safety control has no navigation request or destination intent. */
    public ElytraFlyMovement forIndependentLanding() {
        independentLanding = true;
        return forSafeLanding();
    }

    /** Physics admission may exempt only this navigation-independent landing owner. */
    public boolean ownsIndependentLandingControl() {
        return independentLanding;
    }

    private boolean runIfCurrent(Runnable action) {
        MovementSync sync = MovementSync.INSTANCE;
        return independentLanding ? sync.runIfSafetyMovementCurrent(this, action)
                : sync.runIfNavigationRequestCurrent(generation, action);
    }

    public ElytraFlyMovement(Vector3d target) {
        this(target, MovementSync.INSTANCE.getNavigationGeneration());
    }

    public ElytraFlyMovement(Vector3d target, long generation) {
        this(target, generation, DEFAULT_ARRIVAL_RADIUS);
    }

    public ElytraFlyMovement(Vector3d target, long generation, double arrivalRadius) {
        this(new xin.bbtt.physics.FixedFlightTarget(target), generation, arrivalRadius);
    }

    public ElytraFlyMovement(Vector3d target, xin.bbtt.flight.FlightContextBuilder builder) {
        this(target, MovementSync.INSTANCE.getNavigationGeneration(), DEFAULT_ARRIVAL_RADIUS, builder);
    }

    public ElytraFlyMovement(Vector3d target, long generation, xin.bbtt.flight.FlightContextBuilder builder) {
        this(target, generation, DEFAULT_ARRIVAL_RADIUS, builder);
    }

    public ElytraFlyMovement(Vector3d target, long generation, double arrivalRadius,
                             xin.bbtt.flight.FlightContextBuilder builder) {
        this(new xin.bbtt.physics.FixedFlightTarget(target), generation, arrivalRadius, builder);
    }

    public ElytraFlyMovement(xin.bbtt.physics.FlightTarget target, long generation, double arrivalRadius) {
        this(target, generation, arrivalRadius, new xin.bbtt.flight.FlightContextBuilder().addStandard());
    }

    public ElytraFlyMovement(xin.bbtt.physics.FlightTarget target, long generation, double arrivalRadius,
                             xin.bbtt.flight.FlightContextBuilder builder) {
        if (!Double.isFinite(arrivalRadius) || arrivalRadius <= 0) throw new IllegalArgumentException("Radius must be positive");
        this.arrivalRadius = arrivalRadius;
        this.target = java.util.Objects.requireNonNull(target);
        this.generation = generation;
        this.flightConfiguration = java.util.Objects.requireNonNull(builder).build();
    }

    /** Deploy through takeoff, then use the existing solid-ground emergency landing controller. */
    public ElytraFlyMovement forSafeLanding() {
        emergencyLanding = true;
        safeLandingLeg = true;
        return this;
    }

    @Override
    public void bindNavigationRequest(long generation) {
        this.generation = generation;
    }

    public Vector3d getTarget() {
        return target.position();
    }

    @Override
    public void init() {
        MovementSync movementSync = MovementSync.INSTANCE;
        if (isFinished()) return;
        // Independent cancellation already owns an observed glide. Scheduler init is
        // synchronous under the navigation lock: no terrain search or takeoff here.
        if (independentLanding) {
            lifecycle.markAirborne();
            return;
        }
        if (!flightConfiguration.isLegacy() && !runIfCurrent(() -> {})) {
            setFinished(true);
            return;
        }
        if (!lowAltitude && !flightConfiguration.isLegacy() && !movementSync.isGliding()) {
            var state = new PhysicsState(movementSync.position.get(), movementSync.velocity.get(),
                    movementSync.onGround.get(), movementSync.fallDistance.get());
            if (startTransition(movementSync, state, xin.bbtt.flight.FlightTransitions.Kind.TAKEOFF)) return;
        }
        if (!runIfCurrent(() -> {
            if (isFinished()) return;
            if (!movementSync.isGliding() && preparedLaunch != null
                    && (!preparedLaunch.matches(recoveryContext(movementSync))
                            || !movementSync.fireworkRequestReady())) {
                preparedLaunch = null;
                // Static travel only prepared its launch opportunistically; deploy and
                // let the live controller search, as it would without a preparation.
                if (!staticTravel()) {
                    finish(false);
                    return;
                }
            }
            if (!movementSync.isGliding() && preparedLaunch == null && lowRoute == null
                    && movementSync.onGround.get() && localFollowEnabled(movementSync)
                    && target instanceof xin.bbtt.physics.EntityFlightTarget) {
                var state = new PhysicsState(movementSync.position.get(), movementSync.velocity.get(),
                        true, movementSync.fallDistance.get());
                var aim = launchAim(target, state);
                pendingLaunch = LowAltitudeFlightPlan.launchControls(movementSync.getWorld(), state, aim,
                        movementSync.getMovementParameters(), recoveryContext(movementSync));
                pendingLaunchAirborneTicks = 0;
            }
            lifecycle.init(movementSync);
            observedVanillaAirborne = movementSync.isGliding();
            var cursor = movementSync.flightTickCursor();
            lastClimbObservationTick = cursor.tick();
            climbObservationContinuity = cursor.continuity();
            if (observedVanillaAirborne) climbHandoff.inheritAirborne();
        })) setFinished(true);
    }

    /** Retire installed return control before any touchdown or steering decision after correction. */
    private void refreshReturnControlEpoch(MovementSync sync) {
        synchronized (sync) {
            long epoch = sync.flightControlEpoch();
            if (returnControlEpoch == epoch) return;
            reserveReturnSite = null;
            reserveReturnPath = null;
            completedPlannedReturn = false;
            returnEpisodeSubmitted = false;
            exhaustionReturn = false;
            lastReturnPreviewTick = Long.MIN_VALUE;
            returnFailure = null;
            unsupportedGoalRejected = false;
            returnControlEpoch = epoch;
        }
    }

    /** Unknown geometry/proof is an entry veto, not evidence of resource exhaustion. */
    private boolean installResourceReturn(xin.bbtt.physics.KnownLandingReserve.Result reserve) {
        if (reserveReturnSite != null || reserve == null
                || reserve.status() != xin.bbtt.physics.KnownLandingReserve.Status.VALID
                || !reserve.shouldReturn()
                || reserve.returnSite() == null) return false;
        preparedLaunch = null;
        reserveReturnSite = reserve.returnSite();
        var path = reserve.returnPath();
        reserveReturnPath = path == null ? null : new java.util.ArrayList<>(path);
        return true;
    }

    private boolean installReturnSite(xin.bbtt.physics.KnownLandingReserve.Result reserve) {
        if (reserveReturnSite != null || reserve.status() != xin.bbtt.physics.KnownLandingReserve.Status.VALID
                || reserve.returnSite() == null) return false;
        preparedLaunch = null;
        reserveReturnSite = reserve.returnSite();
        var path = reserve.returnPath();
        reserveReturnPath = path == null ? null : new java.util.ArrayList<>(path);
        return true;
    }

    /** Retrace the flown trail: drop the waypoints already reached, keep the rest in order. */
    private java.util.List<Vector3d> returnWaypoints(Vector3d position) {
        var points = new java.util.ArrayList<Vector3d>();
        points.add(position);
        if (reserveReturnPath != null) {
            while (reserveReturnPath.size() > 1 && Math.hypot(reserveReturnPath.get(0).x - position.x,
                    reserveReturnPath.get(0).z - position.z) <= RETURN_WAYPOINT_REACHED)
                reserveReturnPath.remove(0);
            points.addAll(reserveReturnPath);
        } else points.add(reserveReturnSite);
        return points;
    }

    /** The partial route's proven end is near and the latest finished replan did not extend it
     * (no corridor, an answer that could not bind, or a replacement that could not be flown).
     * A replan still running or held for binding is forward progress, not exhaustion. */
    private boolean forwardExhausted(xin.bbtt.world.World world, PhysicsState state) {
        var route = lowRoute;
        if (route == null || lowPursuitRouteStale || !forwardDenied) return false;
        var points = route.waypoints();
        Vector3d end = points.get(points.size() - 1), goal = target.position();
        Vector3d p = state.position();
        // Near the destination a partial end is the approach, not an exhausted crossing.
        if (Math.hypot(goal.x - end.x, goal.z - end.z) <= 2
                || Math.hypot(goal.x - p.x, goal.z - p.z) <= FORWARD_EXHAUSTION_GOAL_DISTANCE) return false;
        return Math.hypot(end.x - p.x, end.z - p.z) <= FORWARD_EXHAUSTION_DISTANCE
                && xin.bbtt.physics.KnownLandingReserve.nearLava(world, state);
    }

    /** Goal knowledge is independent of return fuel. Unknown footprint is not negative evidence. */
    boolean rejectUnsupportedGoal(xin.bbtt.world.World world, Vector3d goal,
            xin.bbtt.physics.KnownLandingReserve.Result reserve) {
        // A resource-triggered return takes precedence over destination validation.
        if (reserveReturnSite != null || reserve == null || !reserve.canContinue()) return false;
        // Missing neighbourhood terrain is unknown, never negative evidence.
        // Retain this conservative knowledge gate, not its broad support-area requirement.
        for (int cx = (int) Math.floor(goal.x - 2.1) >> 4; cx <= (int) Math.floor(goal.x + 2.1) >> 4; cx++)
            for (int cz = (int) Math.floor(goal.z - 2.1) >> 4; cz <= (int) Math.floor(goal.z + 2.1) >> 4; cz++)
                if (!world.chunkLoaded(cx, cz)) return false;
        if (standableAtExactGoal(world, goal)) return false;
        if (!unsupportedGoalRejected) {
            unsupportedGoalRejected = true;
            MovementSync.getLogger().warn("Flight goal rejected: exact goal is not walking-standable in loaded terrain; goal={}; retaining airborne control until safe landing or resource-triggered return", goal);
        }
        return true;
    }

    /** Mirrors StandablePositionResolver's walking body, fluid and hazard checks,
     * without snapping X/Z to a cell or replacing the requested Y with lower terrain.
     * A valid walking destination need not offer a broad gliding landing corridor.
     */
    private static boolean standableAtExactGoal(xin.bbtt.world.World world, Vector3d goal) {
        double half = xin.bbtt.pathfinding.StandablePositionResolver.PLAYER_HALF_WIDTH;
        double height = xin.bbtt.pathfinding.StandablePositionResolver.PLAYER_HEIGHT;
        double epsilon = 1.0e-7;
        var support = world.findHighestCollisionTop(goal.x - half, goal.y - epsilon,
                goal.z - half, goal.x + half, goal.y + epsilon, goal.z + half);
        if (support.isEmpty() || Math.abs(support.getAsDouble() - goal.y) > epsilon
                || world.isBoxColliding(goal.x - half, goal.y + epsilon, goal.z - half,
                    goal.x + half, goal.y + height, goal.z + half)) return false;
        var environment = xin.bbtt.physics.EnvironmentalPhysics.sample(world, goal, half, height);
        if (environment.lavaHeight() > 0 || environment.waterHeight() > 0
                || !xin.bbtt.physics.FlightHazards.safeLanding(world, goal)) return false;
        for (int x = (int) Math.floor(goal.x - half + epsilon); x <= (int) Math.floor(goal.x + half - epsilon); x++)
            for (int z = (int) Math.floor(goal.z - half + epsilon); z <= (int) Math.floor(goal.z + half - epsilon); z++)
                for (int y = (int) Math.floor(goal.y + epsilon); y <= (int) Math.floor(goal.y + height - epsilon); y++) {
                    String name = world.getBlockNameAt(new Vector3d(x, y, z));
                    if (name != null) name = name.replace("minecraft:", "");
                    if ("cobweb".equals(name) || "sweet_berry_bush".equals(name)
                            || "powder_snow".equals(name) || "lava".equals(name)) return false;
                }
        return true;
    }

    /** Entity fluid-height contact using the current player body, not a block-depth threshold. */
    static boolean touchingWater() {
        var sync = MovementSync.INSTANCE;
        return xin.bbtt.physics.EnvironmentalPhysics.sample(sync.getWorld(), sync.position.get(),
                PlayerPose.HALF_WIDTH, sync.isGliding() ? PlayerPose.GLIDING.height() : (double) 1.8f).waterHeight() > 0;
    }

    @Override
    public void onTick() {
        if (isFinished()) return;
        MovementSync movementSync = MovementSync.INSTANCE;
        if (!runIfCurrent(() -> {})) {
            onStop();
            return;
        }
        refreshReturnControlEpoch(movementSync);
        // Glide metadata can clear before physical touchdown (including between
        // safety publication and init). Keep this same owner; do not restart glide
        // or mistake a flight-mode transition for a supported stop.
        if (safeLandingLeg && !movementSync.isGliding()
                && (independentLanding || controllingMode == null && observedVanillaAirborne)) {
            tickNonglidingLanding(movementSync);
            return;
        }
        projectRoofTarget(movementSync);
        if (transition != null) {
            runIfCurrent(() -> {
                if (isFinished() || transition == null) return;
                var active = transition;
                movementSync.claimFlightControlOwner(this, xin.bbtt.physics.FlightControlAdmission.Mode.TRANSITION);
                if (!active.movement().isFinished()) active.movement().onTick();
                if (active.movement().isFinished()) {
                    transition = null;
                    movementSync.invalidateFlightControls();
                    active.movement().onStop();
                    controllingMode = active.mode();
                    if (transitionKind == xin.bbtt.flight.FlightTransitions.Kind.TAKEOFF) lifecycle.markAirborne();
                }
            });
            return;
        }
        // Snapshot and mode change share the physical monitor: retiring the local prefix
        // also invalidates any pending worker publication before legacy cruise can run.
        synchronized (movementSync) {
            if (localClimbEnabled(movementSync) && movementSync.isGliding() && !movementSync.onGround.get())
                observeLocalClimb(movementSync);
            // Keep an established plugin owner across ticks instead of briefly claiming DIRECT.
            movementSync.claimFlightControlOwner(this,
                    controllingMode != null && !(controllingMode instanceof xin.bbtt.flight.VanillaGlideMode)
                            ? xin.bbtt.physics.FlightControlAdmission.Mode.EXTENSION
                            : localFollowEnabled(movementSync) || localGotoEnabled(movementSync) || localClimbEnabled(movementSync)
                                    && climbHandoff.phase() == xin.bbtt.flight.LocalClimbHandoff.Phase.LOCAL_CLIMB
                                    ? xin.bbtt.physics.FlightControlAdmission.Mode.LOCAL_SOLVER
                            : lowAltitude ? xin.bbtt.physics.FlightControlAdmission.Mode.LOCAL
                                    : xin.bbtt.physics.FlightControlAdmission.Mode.DIRECT);
        }
        refreshReturnControlEpoch(movementSync);
        var controlSource = xin.bbtt.physics.FlightControlAdmission.snapshot(movementSync);
        PhysicsState state = controlSource.state();
        diagnoseLowFlight(movementSync, state);
        updateLowRoute(movementSync, state);
        // The legacy policy keeps its per-tick work: no context snapshot, gliding ends the flight.
        var airborneContext = lowAltitude || flightConfiguration.isLegacy() ? null
                : extendedContext(movementSync, state, inventorySnapshot(movementSync), emergencyLanding);
        if (airborneContext != null && controllingMode == null && !state.onGround()) {
            for (var mode : flightConfiguration.modes()) {
                if (mode.isAvailable(airborneContext) && mode.isAirborne(airborneContext, movementSync)) {
                    controllingMode = mode;
                    break;
                }
            }
        }
        if (controllingMode == null && !observedVanillaAirborne && lifecycle.awaitingTakeoff(movementSync)) {
            runIfCurrent(() -> {
                if (isFinished()) return;
                lifecycle.tickTakeoff(movementSync, () -> finish(false));
            });
            return;
        }
        observedVanillaAirborne |= movementSync.isGliding();
        lifecycle.markAirborne();
        // One observation per second limits collision-column work during flight.
        if (state.onGround() || flightTicks % 20 == 0)
            runIfCurrent(() -> movementSync.getLandingMemory().observe(movementSync.getWorld(), state.position()));
        boolean landed = state.onGround() || touchingWater();
        boolean airborne = controllingMode == null || airborneContext == null ? movementSync.isGliding()
                : controllingMode.isAirborne(airborneContext, movementSync);
        // No time limit: a long route ends on arrival, landing, or the durability and rocket budget.
        flightTicks++;
        if (state.onGround() && hazardousGroundHandoff(movementSync)) {
            if (!movementSync.isGliding()) {
                if (!GroundedFlightStop.stopped(movementSync)) {
                    // Step off harmful support when a walking exit is proven; otherwise crouch.
                    var exit = xin.bbtt.physics.GroundHazardExit.prove(movementSync.getWorld(),
                            new PhysicsState(movementSync.position.get(), movementSync.velocity.get(),
                                    movementSync.onGround.get(), movementSync.fallDistance.get()),
                            movementSync.getMovementParameters());
                    runIfCurrent(() -> {
                        if (exit == null) {
                            GroundedFlightStop.hold(movementSync);
                            return;
                        }
                        movementSync.clearInput();
                        movementSync.setYawToward(exit.yaw());
                        movementSync.setInput(exit.input());
                    });
                    // A crouched body standing still with no proven exit is handed to the owner
                    // (finish keeps the crouch) instead of being held here forever.
                    hazardStandTicks = exit == null && stationaryOnGround(movementSync) ? hazardStandTicks + 1 : 0;
                    if (hazardStandTicks < HAZARD_STAND_TICKS) return;
                    MovementSync.getLogger().info("Flight ended crouched on harmful support with no proven exit at {}",
                            movementSync.position.get());
                }
            } else {
                // Selector treats onGround as LANDED (yaw=0); bypass it until metadata clears.
                runIfCurrent(() -> {
                    if (!GroundedFlightStop.steerGroundedGlide(movementSync) && flightTicks % 20 == 0)
                        MovementSync.getLogger().warn("Grounded glide stop unproved: position={}, velocity={}; retaining physical braking, awaiting metadata",
                                movementSync.position.get(), movementSync.velocity.get());
                });
                return;
            }
        }
        final boolean landedNow = landed;
        if (landedNow || !airborne) {
            runIfCurrent(() -> {
                if (isFinished()) return;
                Vector3d position = state.position();
                if (state.onGround()) movementSync.getLandingMemory().landed(movementSync.getWorld(), position);
                if (safeLandingLeg && landedNow) {
                    if (independentLanding && hazardousGroundHandoff(movementSync)
                            && !GroundedFlightStop.stopped(movementSync)) return;
                    setFinished(true);
                    MovementSync.getLogger().info("Elytra safe landing complete at {}", position);
                } else {
                    MovementSync.getLogger().info("Flight lifecycle ended: reason={}, follow={}, onGround={}, water={}, airborne={}, position={}, velocity={}, lowAltitude={}, lowRoute={}, rocketCooldown={}, flightTicks={}",
                            landedNow ? "ground-or-water-contact" : "gliding-state-ended",
                            target instanceof xin.bbtt.physics.EntityFlightTarget,
                            state.onGround(), touchingWater(), airborne, position, state.velocity(),
                            lowAltitude, lowRoute != null, lifecycle.rocketCooldown(), flightTicks);
                    finish(reserveReturnSite == null && !emergencyLanding && !(target instanceof xin.bbtt.physics.EntityFlightTarget entity && !entity.gliding())
                            && landedNow && Math.abs(position.y - target.position().y) <= 1.0
                            && Math.hypot(position.x - target.position().x, position.z - target.position().z) <= arrivalRadius);
                }
            });
            return;
        }
        if (!lowAltitude && !flightConfiguration.isLegacy() && (safeLandingLeg
                || !emergencyLanding && Math.hypot(state.position().x - target.position().x,
                        state.position().z - target.position().z) <= arrivalRadius)
                && startTransition(movementSync, state, xin.bbtt.flight.FlightTransitions.Kind.LANDING)) return;
        lifecycle.tickCooldown(movementSync);
        var equipmentAction = movementSync.inventoryManager.tickElytraSwap(false,
                movementSync::queueBeforeMovement, () -> xin.bbtt.mcbot.Bot.INSTANCE.getAndIncreaseSequence(),
                movementSync.yaw.get(), movementSync.pitch.get());
        // Plugin-only configurations must never acquire implicit vanilla steering.
        boolean hasVanilla = flightConfiguration.modes().stream()
                .anyMatch(mode -> mode instanceof xin.bbtt.flight.VanillaGlideMode);
        if (!hasVanilla && tickExtended(movementSync, state, equipmentAction, null)) return;
        if (!emergencyLanding && equipmentAction == xin.bbtt.inventory.InventoryManager.ElytraAction.LAND) {
            // Spare-equipment replacement must be attempted before latching this emergency.
            emergencyLanding = true;
            MovementSync.getLogger().warn("Elytra durability low; seeking solid emergency landing ground");
        }
        boolean localClimb = localClimbEnabled(movementSync)
                && climbHandoff.phase() == xin.bbtt.flight.LocalClimbHandoff.Phase.LOCAL_CLIMB;
        boolean localFollow = localFollowEnabled(movementSync);
        if (localClimb || localFollow || localGotoEnabled(movementSync)) {
            // This early return removes selector, six-successor recovery and terminal preparation
            // from local control; legacy/End retain their original contract.
            // FollowMovement alone replaces a live entity leg with its stopped/lost anchor.
            // Even a momentarily stationary entity observation must remain airborne here.
            var tracking = localFollow && target instanceof xin.bbtt.physics.EntityFlightTarget
                    ? new xin.bbtt.physics.LocalLookaheadSolver.MovingTarget(
                            xin.bbtt.physics.WaypointFlightTarget.pursuitAim(target, state), target.velocity())
                    : null;
            Vector3d goal = tracking == null ? target.position()
                    : tracking.predict(PURSUIT_PREDICTION_TICKS);
            Vector3d forward = new Vector3d(goal).sub(state.position());
            float heading = forward.x == 0 && forward.z == 0 ? movementSync.yaw.get()
                    : (float) Math.toDegrees(Math.atan2(-forward.x, forward.z));
            long event = java.util.Objects.hash(lowRoute == null ? null : lowRoute.waypoints(),
                    movementSync.getMovementParameterState().health(),
                    lowRoute != null && lowRoute.contains(state.position(), state.position()));
            // Static under-roof lava travel opts into the known-ground resource policy.
            // Follow and End retain the legacy recovery observer and entry gate.
            boolean knownReturn = !followOwned && !(target instanceof xin.bbtt.physics.EntityFlightTarget)
                    && !"minecraft:the_end".equals(movementSync.getRecoveryDimension())
                    && (lowAltitude || "minecraft:the_nether".equals(movementSync.getRecoveryDimension()))
                    && (reserveReturnSite != null
                            || xin.bbtt.physics.KnownLandingReserve.nearLava(movementSync.getWorld(), state));
            var resources = recoveryContext(movementSync);
            if (Boolean.getBoolean("traceAdmission"))
                System.err.println("LOCAL_LIVE tick=" + controlSource.tick() + " state=" + state
                        + " goal=" + goal + " stale=" + lowPursuitRouteStale
                        + " route=" + (lowRoute == null ? null : lowRoute.waypoints())
                        + " attached=" + resources.attached() + " cooldown=" + resources.cooldownTicks()
                        + " yaw=" + movementSync.yaw.get() + " pitch=" + movementSync.pitch.get()
                        + " ownership=" + movementSync.flightControlOwnership());
            if (knownReturn) reserveMonitor.observeKnownReturn(movementSync, controlSource, event, resources);
            else reserveMonitor.observe(movementSync, controlSource, event, resources);
            var reserveReport = reserveMonitor.latest();
            var knownReserve = reserveReport.reserve();
            var retainedReturn = reserveMonitor.returnIntent();
            boolean startingReturn = reserveReturnSite == null;
            boolean retainedTrigger = knownReturn && startingReturn && installResourceReturn(retainedReturn);
            boolean freshReserve = reserveReport.status() == xin.bbtt.flight.ReserveMonitor.Status.SAFE
                    && knownReserve != null;
            // The policy is a known return at any time: once the proven route runs out over
            // lava without a replacement, turn back while the reserve still names the site.
            boolean forwardExhausted = knownReturn && startingReturn && !retainedTrigger && freshReserve
                    && forwardExhausted(movementSync.getWorld(), state) && installReturnSite(knownReserve);
            if (forwardExhausted) exhaustionReturn = true;
            if (knownReturn && reserveReport.status() != xin.bbtt.flight.ReserveMonitor.Status.STALE
                    && reserveReport.status() != xin.bbtt.flight.ReserveMonitor.Status.UNKNOWN)
                installResourceReturn(knownReserve);
            // Rejection must not release steering above lava. Keep local control and
            // reserve monitoring alive; only resources may trigger the return.
            if (knownReturn && freshReserve)
                rejectUnsupportedGoal(movementSync.getWorld(), goal, knownReserve);
            if (startingReturn && reserveReturnSite != null) {
                var triggerReserve = retainedTrigger ? retainedReturn : knownReserve;
                var triggerReport = retainedTrigger ? reserveMonitor.returnIntentReport() : reserveReport;
                var triggerResources = retainedTrigger ? reserveMonitor.returnIntentResources() : resources;
                String trigger = forwardExhausted ? "FORWARD_EXHAUSTED"
                        : xin.bbtt.flight.ReserveMonitor.returnTrigger(triggerReserve);
                MovementSync.getLogger().info("Planned return: trigger={}, retained={}, tick={}, observation={}, "
                                + "state={}, goal={}, site={}, distance={}, reserve={}, "
                                + "rocketFlights={}, cooldown={}, attached={}, boost={}, "
                                + "observedRocketFlights={}, observedCooldown={}, observedAttached={}, observedBoost={}",
                        trigger, retainedTrigger, controlSource.tick(), triggerReport, state, goal, reserveReturnSite,
                        state.position().distance(reserveReturnSite), triggerReserve,
                        java.util.Arrays.toString(resources.rocketFlightDurations()), resources.cooldownTicks(),
                        resources.attached(), resources.guaranteedBoostTicks(),
                        triggerResources == null ? "unavailable" : java.util.Arrays.toString(triggerResources.rocketFlightDurations()),
                        triggerResources == null ? -1 : triggerResources.cooldownTicks(),
                        triggerResources != null && triggerResources.attached(),
                        triggerResources == null ? -1 : triggerResources.guaranteedBoostTicks());
            }
            if (reserveReturnSite != null) {
                Vector3d returnDelta = new Vector3d(reserveReturnSite).sub(state.position());
                var escapeRoute = new xin.bbtt.physics.WaypointFlightTarget(
                        returnWaypoints(state.position()), reserveReturnSite, false);
                movementSync.registerForwardFlightEmergency(this, controlSource,
                        (float) Math.toDegrees(Math.atan2(-returnDelta.x, returnDelta.z)), escapeRoute);
                // A valid episode owns steering. Keep local control available for a
                // rejected episode: an unpowered hold above lava is not an escape.
                var failure = movementSync.getFlightControlFailure();
                if (failure != null && failure != returnFailure) {
                    if (returnEpisodeSubmitted)
                        MovementSync.getLogger().info("Return episode failed: tick={} reason={} owner={}",
                                failure.tick(), failure.reason(), failure.responsibleOwner());
                    returnFailure = failure;
                    returnEpisodeSubmitted = false;
                }
                if (!returnEpisodeSubmitted && (lastReturnPreviewTick == Long.MIN_VALUE
                        || controlSource.tick() - lastReturnPreviewTick >= xin.bbtt.flight.ReserveMonitor.INTERVAL_TICKS)) {
                    lastReturnPreviewTick = controlSource.tick();
                    var preview = xin.bbtt.physics.KnownReturnPlan.preview(movementSync.getWorld(), state,
                            movementSync.getMovementParameters(), resources, reserveReturnSite, 0,
                            movementSync.yaw.get());
                    returnEpisodeSubmitted = preview.proven();
                    MovementSync.getLogger().info("Return episode: tick={}, state={}, site={}, proven={}, searchSteps={}, trajectoryTicks={}, requiredRockets={}, reason={}",
                            controlSource.tick(), state, reserveReturnSite, preview.proven(), preview.simulatedSteps(),
                            preview.trajectoryTicks(), preview.requiredRockets(), preview.reason());
                    if (preview.proven()) {
                        var envelope = xin.bbtt.physics.FlightControlAdmission.knownReturn(this, controlSource,
                                preview, resources.rocketFlightDurations(),
                                decision -> lifecycle.execute(movementSync, decision, equipmentAction));
                        runIfCurrent(() -> movementSync.submitFlightControls(envelope));
                    }
                }
                if (!returnEpisodeSubmitted) {
                    localGoto.request(movementSync, this, controlSource, escapeRoute, reserveReturnSite,
                            !resources.attached() && resources.cooldownTicks() == 0
                                    && resources.rocketFlightDurations().length > 0,
                            () -> lifecycle.execute(movementSync, new ElytraFlightController.Decision(
                                    movementSync.yaw.get(), movementSync.pitch.get(), true,
                                    ElytraFlightController.Phase.CRUISE), equipmentAction),
                            null, resources, true, true);
                }
                return;
            }
            var executed = localGoto.latest();
            if (previousLowRoute != null && executed != null && executed.tick() >= lowRouteAcceptedPhysicsTick) {
                if (!canRevertToPreviousLowRoute(previousLowRoute, state.position())) {
                    previousLowRoute = null;
                } else if (executed.status() == xin.bbtt.flight.LocalGotoController.Status.UNPROVEN) {
                    MovementSync.getLogger().info("Low-altitude route reverted: replacement unproven at tick={}, restoring {}",
                            executed.tick(), previousLowRoute.waypoints());
                    lowRoute = previousLowRoute;
                    localGoto.observeRoute(movementSync, this, lowRoute);
                    previousLowRoute = null;
                    forwardDenied = true; // The extension could not be flown; the old end stands.
                } else if (executed.tick() - lowRouteAcceptedPhysicsTick >= ROUTE_TRIAL_TICKS) previousLowRoute = null;
            }
            // Revoke stale navigation geometry, not local control. The fresh live-goal
            // request must prove its own swept episode while the replacement planner runs;
            // otherwise an unpowered bridge can exhaust all lift before a route arrives.
            xin.bbtt.physics.WaypointFlightTarget route;
            if (localClimb) route = climbHandoff.route(state, goal, movementSync.yaw.get());
            else if (capturingAirborneTarget) route = airborneCaptureRoute;
            else if (lowRoute == null || lowPursuitRouteStale)
                route = new xin.bbtt.physics.WaypointFlightTarget(List.of(state.position(), goal), goal, false);
            else route = lowRoute;
            if (reserveReturnSite != null)
                route = new xin.bbtt.physics.WaypointFlightTarget(java.util.List.of(state.position(), goal), goal, false);
            // Keep the live entity and its heading, but score the shared clearance waypoint
            // during deployment: a same-height entity must not starve the initial climb.
            // Non-null tracking also keeps touchdown disabled throughout this prefix.
            if (localClimb && tracking != null)
                tracking = new xin.bbtt.physics.LocalLookaheadSolver.MovingTarget(route.goal(), target.velocity());
            boolean directLaunch = false;
            var launchRoute = route;
            if (pendingLaunch != null && movementSync.isGliding() && !state.onGround()) {
                // The deployment window is a few ticks; a later preparation would be stale.
                if (preparedLaunch != null || lowRoute != null) {
                    pendingLaunch.cancel(false);
                    pendingLaunch = null;
                } else if (pendingLaunch.isDone()) {
                    var prepared = pendingLaunch.getNow(null);
                    if (prepared != null) {
                        // Publish against the pursuit corridor the controls were proved in.
                        preparedLaunch = prepared.preparedLaunch();
                        launchRoute = prepared.route();
                        directLaunch = true;
                    }
                    pendingLaunch = null;
                } else if (++pendingLaunchAirborneTicks > PENDING_LAUNCH_TICKS) {
                    pendingLaunch.cancel(false);
                    pendingLaunch = null;
                }
            }
            if (preparedLaunch != null) {
                var launch = preparedLaunch;
                preparedLaunch = null;
                if (!directLaunch && localFollow && lowRoute != null) launchRoute = lowRoute;
                boolean eligible = preparedLaunchEligible(localFollow, staticTravel(), directLaunch,
                        lowRoute != null, lowPursuitRouteStale, route == lowRoute, equipmentAction);
                boolean published = eligible && localGoto.publishLaunch(movementSync, this, controlSource, launch,
                        launchRoute, goal, resources, () -> lifecycle.execute(movementSync,
                                new ElytraFlightController.Decision(movementSync.yaw.get(),
                                        movementSync.pitch.get(), true,
                                        ElytraFlightController.Phase.CRUISE), equipmentAction));
                MovementSync.getLogger().info("Prepared launch: tick={} direct={} eligible={} published={} routeStale={} sameRoute={} equipment={}",
                        controlSource.tick(), directLaunch, eligible, published, lowPursuitRouteStale, launchRoute == lowRoute, equipmentAction);
                if (published) return;
            }
            movementSync.registerForwardFlightEmergency(this, controlSource, heading, route);
            localGoto.request(movementSync, this, controlSource, route, localClimb ? route.goal() : goal,
                    !movementSync.hasAttachedFirework() && lifecycle.rocketCooldown() == 0
                            && movementSync.countHotbarFireworks() > 0 && arrivalRocketAllowed(state),
                    () -> lifecycle.execute(movementSync, new ElytraFlightController.Decision(
                            movementSync.yaw.get(), movementSync.pitch.get(), true,
                            ElytraFlightController.Phase.CRUISE), equipmentAction), tracking, resources,
                    // Missing advisory reports do not authorize entry themselves. The
                    // worker independently proves remaining resources at every branch's
                    // entry checkpoint before publication; a known return veto still wins.
                    !knownReturn || reserveReturnSite != null || knownReserve == null
                            || knownReserve.canContinue()
                            || xin.bbtt.flight.DangerousEntryGate.exposed(movementSync.getWorld(), state),
                    knownReturn);
            if (localFollow) publishPursuitBridge(movementSync, controlSource, state);
            // Planner-only bounded handoff. Physics keeps consuming its finite prefix while
            // a slow worker runs; never join from the physical monitor.
            if (!Thread.holdsLock(movementSync)) {
                try { localGoto.awaitIdle(30, java.util.concurrent.TimeUnit.MILLISECONDS); }
                catch (java.util.concurrent.TimeoutException pending) { /* retain finite prefix */ }
                catch (InterruptedException interrupted) { Thread.currentThread().interrupt(); }
                catch (Exception failed) { MovementSync.getLogger().debug("Local goto worker failed", failed); }
            }
            return;
        }
        // A stalled static corridor leg above harm cannot wait for asynchronous replanning.
        // This runs before emergencyHold, whose unpowered descent is not a rescue from lava.
        if (hasVanilla && lowAltitude && !(target instanceof xin.bbtt.physics.EntityFlightTarget)
                && !state.onGround()
                && harmBelow(movementSync.getWorld(), state)
                && (emergencyLanding || lowRoute == null || Math.hypot(state.velocity().x, state.velocity().z) < .3)) {
            var context = extendedContext(movementSync, state, inventorySnapshot(movementSync), true);
            var rescue = lowHazardDecision(context, flightConfiguration, recoveryContext(movementSync));
            if (flightTicks % 20 == 1 || rescue == null) {
                MovementSync.getLogger().warn("Low flight hazard rescue: position={}, velocity={}, onGround={}, route={}, attached={}, availableNow={}, inventoryRockets={}, cooldownTicks={}, selected={}, lastPhysicsTick={}",
                        state.position(), state.velocity(), state.onGround(), lowRoute != null,
                        context.attached(), context.fireworks(), movementSync.countHotbarFireworks(),
                        lifecycle.rocketCooldown(), rescue, movementSync.getLastFlightTick());
            }
            if (rescue != null) {
                var rescueEnvelope = xin.bbtt.physics.FlightControlAdmission.prepare(movementSync,
                        this, controlSource, rescue, null,
                        () -> lifecycle.execute(movementSync, rescue, equipmentAction));
                runIfCurrent(() -> {
                    if (isFinished()) return;
                    emergencyLanding = true;
                    controllingMode = xin.bbtt.flight.VanillaGlideMode.INSTANCE;
                    movementSync.submitFlightControls(rescueEnvelope);
                    predictLowDecision(movementSync, state, rescue);
                });
                return;
            }
            // Never relinquish airborne ownership when rescue is unproven.
            // Retain damage-first steering and retry as terrain/state changes.
        }
        ElytraFlightController.Decision decision;
        try {
            xin.bbtt.physics.MovementParameters parameters = movementSync.getMovementParameters();
            ElytraFlightController controller = new ElytraFlightController(parameters,
                    xin.bbtt.physics.DamageParameters.fromPlayer(movementSync.inventoryManager,
                            movementSync.getMovementParameterState().effectsSnapshot()),
                    movementSync.getMovementParameterState().health());
            boolean attached = movementSync.hasAttachedFirework();
            int fireworks = lifecycle.rocketCooldown() == 0 ? movementSync.countHotbarFireworks() : 0;
            int[] rocketFlights = lifecycle.rocketCooldown() == 0
                    ? movementSync.inventoryManager.getHotbarFireworkFlightDurations() : new int[0];
            if (!emergencyLanding && !attached && movementSync.countHotbarFireworks() == 0
                    && "minecraft:the_end".equals(movementSync.getRecoveryDimension())) {
                Vector3d p = state.position();
                var support = movementSync.getWorld().findHighestCollisionTop(p.x - PlayerPose.HALF_WIDTH,
                        xin.bbtt.world.World.getMinWorldY(), p.z - PlayerPose.HALF_WIDTH, p.x + PlayerPose.HALF_WIDTH, p.y, p.z + PlayerPose.HALF_WIDTH);
                if (support.isEmpty()) {
                    emergencyLanding = true;
                    MovementSync.getLogger().warn("Fireworks exhausted above void; diverting to known solid ground");
                }
            }
            ElytraFlightController.Decision selected;
            if (lowAltitude && (lowRoute == null || emergencyLanding && !lowEmergencyRoute)) {
                // Do not wait for a worker above harm when a terminal powered exit is proven.
                var context = extendedContext(movementSync, state, inventorySnapshot(movementSync), true);
                selected = routeRejoinDecision(context, movementSync);
                if (selected == null) selected = lowPursuit() ? localPursuitDecision(context,
                        xin.bbtt.physics.WaypointFlightTarget.pursuitAim(target, state), flightConfiguration) : null;
                if (selected == null && harmBelow(movementSync.getWorld(), state)) {
                    selected = lowHazardDecision(context, flightConfiguration, recoveryContext(movementSync));
                }
                if (selected == null) selected = controller.emergencyHold(movementSync.getWorld(), state,
                        movementSync.yaw.get(), movementSync.pitch.get(), attached);
            } else if (emergencyLanding && !lowAltitude) {
                selected = controller.forceLand(movementSync.getWorld(), state,
                        movementSync.yaw.get(), movementSync.pitch.get(), attached, rocketFlights, arrivalRadius,
                        movementSync.getLandingMemory(), landingSearch);
            } else {
                try {
                    if (lowAltitude && lowRoute != null) {
                        var context = extendedContext(movementSync, state, inventorySnapshot(movementSync), emergencyLanding);
                        var recovery = recoveryContext(movementSync);
                        selected = controller.decide(movementSync.getWorld(), state,
                                movementSync.yaw.get(), movementSync.pitch.get(), attached, lowRoute, fireworks, arrivalRadius,
                                recovery,
                                candidate -> lowDecisionSafe(context, candidate, flightConfiguration, recovery)
                                        && (!lowPursuit() || airbornePursuitPreview(context, candidate, flightConfiguration) != null));
                    } else {
                        selected = controller.decide(movementSync.getWorld(), state,
                                movementSync.yaw.get(), movementSync.pitch.get(), attached, steeringTarget(), fireworks, arrivalRadius);
                    }
                } catch (IllegalStateException unavailable) {
                    if (!lowAltitude) emergencyLanding = true;
                    if (lowAltitude) {
                        var context = extendedContext(movementSync, state, inventorySnapshot(movementSync), true);
                        // A stale/exhausted corridor is not a request to land. On ordinary
                        // mountain support HazardRecovery is NOT_EXPOSED and has no control
                        // to return; try a newly swept local pursuit before emergency descent.
                        selected = routeRejoinDecision(context, movementSync);
                        if (selected == null) selected = lowPursuit() ? localPursuitDecision(context,
                                xin.bbtt.physics.WaypointFlightTarget.pursuitAim(target, state), flightConfiguration) : null;
                        if (selected != null && !lowDecisionSafe(context, selected, flightConfiguration,
                                recoveryContext(movementSync))) selected = null;
                        if (selected == null)
                            selected = lowHazardDecision(context, flightConfiguration, recoveryContext(movementSync));
                        if (selected == null) throw unavailable;
                    } else {
                        selected = controller.forceLand(movementSync.getWorld(), state,
                                movementSync.yaw.get(), movementSync.pitch.get(), attached, rocketFlights, arrivalRadius,
                                movementSync.getLandingMemory(), landingSearch);
                    }
                }
                if (!lowAltitude && !emergencyLanding && selected.phase() == ElytraFlightController.Phase.FORCED_LANDING) {
                    emergencyLanding = true;
                    selected = controller.forceLand(movementSync.getWorld(), state,
                            movementSync.yaw.get(), movementSync.pitch.get(), attached, rocketFlights, arrivalRadius,
                            movementSync.getLandingMemory(), landingSearch);
                }
            }
            if (lowAltitude && !emergencyLanding
                    && selected.phase() == ElytraFlightController.Phase.FORCED_LANDING) {
                var rejoin = routeRejoinDecision(extendedContext(movementSync, state,
                        inventorySnapshot(movementSync), false), movementSync);
                if (rejoin != null) selected = rejoin;
            }
            if (lowPursuit()) {
                var context = extendedContext(movementSync, state, inventorySnapshot(movementSync), false);
                var local = retainAirbornePursuit(context, selected,
                        xin.bbtt.physics.WaypointFlightTarget.pursuitAim(target, state), flightConfiguration);
                // Only fall back to damage-first landing when no known airborne control exists.
                if (local != null) selected = local;
            }
            decision = selected;
        } catch (IllegalStateException error) {
            if (!lowAltitude) emergencyLanding = true;
            if (!emergencyHoldWarned) {
                MovementSync.getLogger().warn("Emergency landing unavailable at {} with velocity {}: {}; "
                                + "trying proven route rejoin before last-resort steering; safe touchdown is not guaranteed",
                        state.position(), state.velocity(), error.getMessage());
                emergencyHoldWarned = true;
            }
            var parameters = movementSync.getMovementParameters();
            decision = lowAltitude ? routeRejoinDecision(
                    extendedContext(movementSync, state, inventorySnapshot(movementSync), emergencyLanding), movementSync) : null;
            if (decision == null) decision = new ElytraFlightController(parameters,
                    xin.bbtt.physics.DamageParameters.fromPlayer(movementSync.inventoryManager,
                            movementSync.getMovementParameterState().effectsSnapshot()),
                    movementSync.getMovementParameterState().health())
                    .emergencyHold(movementSync.getWorld(), state, movementSync.yaw.get(), movementSync.pitch.get(),
                            movementSync.hasAttachedFirework());
        }
        if (emergencyLanding && flightTicks % 5 == 0) {
            MovementSync.getLogger().debug("Emergency steering at {} velocity {} fallDistance={} yaw={} pitch={}",
                    state.position(), state.velocity(), state.fallDistance(), decision.yaw(), decision.pitch());
        }
        // Compute vanilla landing/memory/firework-budget decisions before plugin arbitration.
        if (!lowAltitude && !flightConfiguration.isLegacy() && tickExtended(movementSync, state, equipmentAction, decision)) return;
        if (lowAltitude && !lowDecisionSafe(
                extendedContext(movementSync, state, inventorySnapshot(movementSync), emergencyLanding), decision, flightConfiguration, recoveryContext(movementSync))) {
            var context = extendedContext(movementSync, state, inventorySnapshot(movementSync), true);
            var fallback = routeRejoinDecision(context, movementSync);
            if (fallback == null) fallback = new ElytraFlightController(context.movement(), context.damage(), context.health())
                    .emergencyHold(context.world(), state, context.yaw(), context.pitch(), context.attached());
            if (lowPursuit()) {
                var local = retainAirbornePursuit(context, fallback,
                        xin.bbtt.physics.WaypointFlightTarget.pursuitAim(target, state), flightConfiguration);
                if (local != null) fallback = local;
            }
            if (!lowDecisionSafe(context, fallback, flightConfiguration, recoveryContext(movementSync))) {
                // A terminal recovery proves its changing controls, not six ticks
                // of its first input. Revalidate that proof instead of abandoning
                // airborne ownership when the constant-input preview fails.
                var rescue = lowHazardDecision(context, flightConfiguration, recoveryContext(movementSync));
                if (rescue != null) fallback = rescue;
            }
            decision = fallback;
        }
        // The generic safety gate permits harmless solid-ground touchdown. Pursuit does not:
        // recheck after every fallback (including exceptions and the final safety replacement),
        // rather than trusting the decision's phase label or presence of a stale corridor.
        if (lowPursuit()) {
            var context = extendedContext(movementSync, state, inventorySnapshot(movementSync), false);
            var airborneControl = retainAirbornePursuit(context, decision,
                    xin.bbtt.physics.WaypointFlightTarget.pursuitAim(target, state), flightConfiguration);
            if (airborneControl != null && lowDecisionSafe(context, airborneControl, flightConfiguration, recoveryContext(movementSync))) {
                decision = airborneControl;
            }
        }
        ElytraFlightController.Decision applied = decision;
        if (lowAltitude && !lowPursuit() && flightConfiguration.isLegacy()
                && movementSync.getFlightScopeRouter().route(
                        xin.bbtt.flight.ScopeRouter.Scope.UNDERROOF_GOTO,
                        "minecraft:the_end".equals(movementSync.getRecoveryDimension()), false)
                        == xin.bbtt.flight.ScopeRouter.Route.SHADOW) {
            movementSync.getShadowFlightDiagnostics().submit(movementSync, controlSource, lowRoute, applied);
        }
        var envelope = lowAltitude ? xin.bbtt.physics.FlightControlAdmission.prepare(movementSync,
                this, controlSource, applied, lowRoute,
                () -> lifecycle.execute(movementSync, applied, equipmentAction)) : null;
        // Cancellation may happen while trajectory evaluation is running. Guard the actual writes too.
        runIfCurrent(() -> {
            if (isFinished()) return;
            controllingMode = xin.bbtt.flight.VanillaGlideMode.INSTANCE;
            if (envelope != null) movementSync.submitFlightControls(envelope);
            else {
                // A low-flight lease must not overwrite the new owner's direct controls
                // at the next physics boundary (for example when a target starts gliding).
                movementSync.revokeFlightControls(this);
                movementSync.claimFlightControlOwner(this, xin.bbtt.physics.FlightControlAdmission.Mode.DIRECT);
                lifecycle.execute(movementSync, applied, equipmentAction);
            }
            predictLowDecision(movementSync, state, applied);
        });
    }

    private void predictLowDecision(MovementSync sync, PhysicsState state, ElytraFlightController.Decision decision) {
        if (!lowAltitude) return;
        lastLowDecision = decision;
        lastLowPredictionBase = sync.getLastFlightTick();
        var frame = sync.getPlacementFrame();
        lastLowPredictionPhysicsTick = frame == null ? -1 : frame.tick();
        // Prove observed controls, not requested thrust: firework use may only be queued.
        state = new PhysicsState(sync.position.get(), sync.velocity.get(), sync.onGround.get(), sync.fallDistance.get());
        var actual = new ElytraFlightController.Decision(sync.yaw.get(), sync.pitch.get(), false, decision.phase());
        if (airbornePursuitPreview(extendedContext(sync, state, inventorySnapshot(sync), emergencyLanding),
                actual, flightConfiguration) != null) {
            lastLowAirborneProofDecisionTick = flightTicks;
            lastLowAirborneProofPhysicsTick = lastLowPredictionPhysicsTick;
        }
        lastLowPrediction = new xin.bbtt.physics.GlidingPhysics(actual.yaw(), actual.pitch(),
                sync.hasAttachedFirework(), xin.bbtt.physics.PlayerInput.NONE,
                sync.getMovementParameters()).step(sync.getWorld(), state,
                        PlayerPose.HALF_WIDTH, PlayerPose.GLIDING.height());
    }

    private void diagnoseLowFlight(MovementSync sync, PhysicsState state) {
        if (!lowAltitude) return;
        var trace = sync.getLastFlightTick();
        boolean collision = trace != null && (trace.collidedX() || trace.collidedZ());
        boolean inCorridor = lowRoute != null && lowRoute.contains(state.position(), state.position());
        if (collision || lowRoute != null && !inCorridor && flightTicks % 20 == 0) {
            var projection = lowRoute == null ? null : forwardRouteProjection(lowRoute, state.position());
            MovementSync.getLogger().warn("Low flight corridor diagnostic: decisionTick={}, observedPhysicsTick={}, predictionPhysicsTick={}, lastAirborneProofPhysicsTick={}, position={}, velocity={}, lastPhysicsTraceIdentity={}, predictionBaseTraceIdentity={}, physicsAdvancedSinceDecision={}, actualPhysicsControls={}, waypointIndex={}, routeAgeDecisionTicks={}, inCorridor={}, routeProjection={}, routeDirection={}, lastDecision={}, lastAirborneProofDecisionTick={}, predictedNext={} (frame and trace sampled independently; no one-step deviation asserted)",
                    flightTicks, sync.getPlacementFrame() == null ? null : sync.getPlacementFrame().tick(),
                    lastLowPredictionPhysicsTick, lastLowAirborneProofPhysicsTick,
                    state.position(), state.velocity(), trace == null ? null : System.identityHashCode(trace),
                    lastLowPredictionBase == null ? null : System.identityHashCode(lastLowPredictionBase),
                    trace != lastLowPredictionBase, trace, lowRoute == null ? null : lowRoute.index(),
                    lowRoute == null ? null : flightTicks - lowRouteAcceptedTick, inCorridor,
                    projection == null ? null : projection.point(), projection == null ? null : projection.direction(),
                    lastLowDecision, lastLowAirborneProofDecisionTick, lastLowPrediction);
        }
    }

    /** Vanilla competes in ranking but executes through the retained lifecycle, never a recursive child. */
    private boolean startTransition(MovementSync sync, PhysicsState state,
                                    xin.bbtt.flight.FlightTransitions.Kind kind) {
        var context = extendedContext(sync, state, inventorySnapshot(sync), emergencyLanding);
        boolean hasPlugin = flightConfiguration.modes().stream().anyMatch(mode ->
                !(mode instanceof xin.bbtt.flight.VanillaGlideMode) && mode.isAvailable(context));
        if (!hasPlugin) return false;
        var selected = xin.bbtt.flight.FlightTransitions.select(flightConfiguration, context, kind);
        if (selected == null || selected.mode() instanceof xin.bbtt.flight.VanillaGlideMode) return false;
        if (!runIfCurrent(() -> {
            if (isFinished()) return;
            sync.revokeFlightControls(this);
            transition = selected;
            transitionKind = kind;
            sync.claimFlightControlOwner(this, xin.bbtt.physics.FlightControlAdmission.Mode.TRANSITION);
            if (selected.movement() instanceof NavigationBoundMovement bound) bound.bindNavigationRequest(generation);
            selected.movement().init();
        })) setFinished(true);
        return true;
    }

    /** Extensions never fall through to unchecked vanilla controls when their safety rules reject all candidates. */
    private boolean tickExtended(MovementSync sync, PhysicsState state,
                                 xin.bbtt.inventory.InventoryManager.ElytraAction equipmentAction,
                                 ElytraFlightController.Decision vanillaDecision) {
        var inventory = inventorySnapshot(sync);
        var context = extendedContext(sync, state, inventory, emergencyLanding);
        // An unavailable registration must not change even emergencyHold's exact controls.
        var vanillaPolicy = new xin.bbtt.flight.FlightConfiguration(flightConfiguration.modes().stream()
                .filter(mode -> mode instanceof xin.bbtt.flight.VanillaGlideMode).toList(),
                flightConfiguration.costs(), flightConfiguration.damageRules(), flightConfiguration.cruiseDamageFirst());
        if (vanillaDecision != null && vanillaPolicy.isLegacy()) {
            boolean pluginAvailable = false;
            for (var mode : flightConfiguration.modes()) {
                if (!(mode instanceof xin.bbtt.flight.VanillaGlideMode) && mode.isAvailable(context)) {
                    pluginAvailable = true;
                    break;
                }
            }
            if (!pluginAvailable) return false;
        }
        var configuration = flightConfiguration;
        xin.bbtt.flight.FlightMode landingOwner = null;
        if (vanillaDecision != null && emergencyLanding) {
            var decision = vanillaDecision;
            landingOwner = new xin.bbtt.flight.FlightMode() {
                @Override public java.util.List<xin.bbtt.flight.FlightAction.Glide> candidates(xin.bbtt.flight.FlightContext c) {
                    return java.util.List.of(new xin.bbtt.flight.FlightAction.Glide(decision.yaw(), decision.pitch(), decision.firework()));
                }
                @Override public xin.bbtt.flight.Trajectory predict(xin.bbtt.flight.FlightContext c, xin.bbtt.flight.FlightAction a) {
                    return xin.bbtt.flight.VanillaGlideMode.INSTANCE.predict(c, a);
                }
                @Override public java.util.List<xin.bbtt.flight.Trajectory> recover(xin.bbtt.flight.FlightContext c,
                        xin.bbtt.flight.FlightAction a, xin.bbtt.flight.Trajectory main) {
                    return xin.bbtt.flight.VanillaGlideMode.INSTANCE.recover(c, a, main);
                }
                @Override public void execute(xin.bbtt.flight.FlightContext c, xin.bbtt.flight.FlightAction a, MovementSync client) {
                    lifecycle.execute(client, decision, equipmentAction);
                }
            };
            var owner = landingOwner;
            configuration = new xin.bbtt.flight.FlightConfiguration(flightConfiguration.modes().stream()
                    .map(mode -> mode instanceof xin.bbtt.flight.VanillaGlideMode ? owner : mode).toList(),
                    flightConfiguration.costs(), flightConfiguration.damageRules(), flightConfiguration.cruiseDamageFirst());
        }
        xin.bbtt.flight.FlightSelector.Selection selected;
        try {
            selected = configuration.select(context);
        } catch (IllegalStateException unavailable) {
            if (emergencyLanding) {
                // The legacy controller deliberately retains emergencyHold when terrain is unknown.
                // Do not let an available but nonviable plugin remove that last-resort steering.
                // Custom policy must still reject candidates rather than bypass its safety rules.
                if (vanillaDecision != null && vanillaPolicy.isLegacy()) return false;
                runIfCurrent(() -> finish(false));
                return true;
            }
            if (vanillaDecision != null) {
                emergencyLanding = true;
                var controller = new ElytraFlightController(sync.getMovementParameters(),
                        context.damage(), context.health());
                ElytraFlightController.Decision landing;
                boolean attached = sync.hasAttachedFirework();
                try {
                    landing = controller.forceLand(sync.getWorld(), state, sync.yaw.get(), sync.pitch.get(),
                            attached, lifecycle.rocketCooldown() == 0
                                    ? sync.inventoryManager.getHotbarFireworkFlightDurations() : new int[0],
                            arrivalRadius, sync.getLandingMemory(), landingSearch);
                } catch (IllegalStateException noLanding) {
                    landing = controller.emergencyHold(sync.getWorld(), state, sync.yaw.get(), sync.pitch.get(), attached);
                }
                // Rebuild arbitration around forceLand, never generic emergency vanilla candidates.
                if (!tickExtended(sync, state, equipmentAction, landing)) {
                    var fallback = landing;
                    runIfCurrent(() -> {
                        if (isFinished()) return;
                        sync.revokeFlightControls(this);
                        controllingMode = xin.bbtt.flight.VanillaGlideMode.INSTANCE;
                        sync.claimFlightControlOwner(this, xin.bbtt.physics.FlightControlAdmission.Mode.DIRECT);
                        lifecycle.execute(sync, fallback, equipmentAction);
                    });
                }
                return true;
            }
            // Plugin-only configurations retry their owners without acquiring vanilla controls.
            context = extendedContext(sync, state, inventory, true);
            try {
                selected = configuration.select(context);
            } catch (IllegalStateException noEmergencyCandidate) {
                runIfCurrent(() -> finish(false));
                return true;
            }
        }
        var appliedContext = context;
        var applied = selected;
        var vanillaLandingOwner = landingOwner;
        runIfCurrent(() -> {
            if (isFinished()) return;
            // Arbitration transfers control to direct vanilla/plugin execution, including
            // the synthetic vanilla landing owner. Retire any earlier low-flight lease.
            sync.revokeFlightControls(this);
            if (appliedContext.emergency()) emergencyLanding = true;
            controllingMode = applied.mode() == vanillaLandingOwner
                    ? xin.bbtt.flight.VanillaGlideMode.INSTANCE : applied.mode();
            sync.claimFlightControlOwner(this, controllingMode instanceof xin.bbtt.flight.VanillaGlideMode
                    ? xin.bbtt.physics.FlightControlAdmission.Mode.DIRECT
                    : xin.bbtt.physics.FlightControlAdmission.Mode.EXTENSION);
            if (applied.mode() instanceof xin.bbtt.flight.VanillaGlideMode) {
                var glide = (xin.bbtt.flight.FlightAction.Glide) applied.action();
                // Standard execution must retain the existing equipment wait and rocket cooldown latch.
                lifecycle.execute(sync, new ElytraFlightController.Decision(glide.yaw(), glide.pitch(),
                        glide.firework(), emergencyLanding ? ElytraFlightController.Phase.FORCED_LANDING
                                : ElytraFlightController.Phase.CRUISE), equipmentAction);
            } else {
                applied.mode().execute(appliedContext, applied.action(), sync);
            }
        });
        return true;
    }

    private static java.util.Map<String, Integer> inventorySnapshot(MovementSync sync) {
        var inventory = new java.util.HashMap<String, Integer>();
        var stacks = sync.inventoryManager.getInventory();
        if (stacks != null) for (var stack : stacks) {
            if (stack == null || stack.getAmount() <= 0) continue;
            var item = xin.bbtt.inventory.ItemRegistry.Instance.getItem(stack.getId());
            if (item != null) inventory.merge("minecraft:" + item.getName(), stack.getAmount(), Integer::sum);
        }
        return inventory;
    }

    private xin.bbtt.flight.FlightContext extendedContext(MovementSync sync, PhysicsState state,
                                                         java.util.Map<String, Integer> inventory,
                                                         boolean emergency) {
        return new xin.bbtt.flight.FlightContext(sync.getWorld(), state, sync.getMovementParameters(),
                xin.bbtt.physics.DamageParameters.fromPlayer(sync.inventoryManager,
                        sync.getMovementParameterState().effectsSnapshot()),
                sync.getMovementParameterState().health(), emergency ? target.aim(state) : steeringTarget().aim(state), sync.yaw.get(), sync.pitch.get(),
                lifecycle.rocketCooldown() == 0 ? sync.countHotbarFireworks() : 0,
                sync.hasAttachedFirework(), arrivalRadius,
                emergency, inventory);
    }

    /** Restrict local vanilla controls with registered damage rules, without global cost arbitration. */
    static boolean lowDecisionSafe(xin.bbtt.flight.FlightContext context, ElytraFlightController.Decision decision,
                                   xin.bbtt.flight.FlightConfiguration configuration) {
        return lowDecisionSafe(context, decision, configuration, new xin.bbtt.physics.HazardRecovery.Context(
                java.util.stream.IntStream.range(0, context.fireworks()).map(i -> 1).toArray(),
                0, context.attached(), null));
    }

    private xin.bbtt.physics.HazardRecovery.Context recoveryContext(MovementSync sync) {
        boolean attached = sync.hasAttachedFirework();
        return new xin.bbtt.physics.HazardRecovery.Context(sync.inventoryManager.getHotbarFireworkFlightDurations(),
                lifecycle.rocketCooldown(), attached, sync.getLandingMemory(),
                lifecycle.confirmedBoostTicks(sync, attached));
    }

    static boolean lowDecisionSafe(xin.bbtt.flight.FlightContext context, ElytraFlightController.Decision decision,
            xin.bbtt.flight.FlightConfiguration configuration, xin.bbtt.physics.HazardRecovery.Context recovery) {
        if (decision.firework() && (recovery.attached() || recovery.cooldownTicks() > 0
                || recovery.rocketFlightDurations().length == 0)) return false;
        var action = new xin.bbtt.flight.FlightAction.Glide(decision.yaw(), decision.pitch(), decision.firework());
        var physics = new xin.bbtt.physics.GlidingPhysics(action.yaw(), action.pitch(),
                context.attached() || action.firework(), xin.bbtt.physics.PlayerInput.NONE, context.movement());
        var state = context.state();
        var results = new java.util.ArrayList<xin.bbtt.physics.PhysicsResult>();
        var proofBudget = new xin.bbtt.physics.HazardRecovery.Budget(
                xin.bbtt.physics.HazardRecovery.DECISION_STEP_BUDGET);
        // Share the work cap across successors, not a new 24,000-step cap per tick.
        // Six ticks matches a local planner edge; longer high-altitude predictions reject corridors.
        for (int tick = 0; tick < 6; tick++) {
            var result = physics.step(context.world(), state, PlayerPose.HALF_WIDTH, PlayerPose.GLIDING.height());
            // Zero-damage wall contact still invalidates the executable corridor.
            if (result.collidedX() || result.collidedZ()) return false;
            results.add(result);
            state = new PhysicsState(result.position(), result.velocity(), result.onGround(), result.fallDistance(), result.pose());
            if (!xin.bbtt.physics.HazardRecovery.assess(context.world(), state, context.movement(),
                    recovery.afterTicks(tick + 1, decision.firework()), proofBudget).admissible()) return false;
            if (result.onGround() || result.collidedX() || result.collidedZ()) break;
        }
        return new xin.bbtt.flight.FlightSelector(configuration).safety(context,
                xin.bbtt.flight.VanillaGlideMode.INSTANCE, action,
                new xin.bbtt.flight.Trajectory(context.state(), results)).damageClass()
                == xin.bbtt.flight.FlightSelector.DamageClass.SAFE;
    }

    /** Immediate loaded danger beneath the body; no global landing search. */
    static boolean harmBelow(xin.bbtt.world.World world, PhysicsState state) {
        var p = state.position();
        for (int x = (int) Math.floor(p.x - PlayerPose.HALF_WIDTH);
                x <= (int) Math.floor(p.x + PlayerPose.HALF_WIDTH); x++) {
            for (int z = (int) Math.floor(p.z - PlayerPose.HALF_WIDTH);
                    z <= (int) Math.floor(p.z + PlayerPose.HALF_WIDTH); z++) {
                if (!world.chunkLoaded(x >> 4, z >> 4)) continue;
                for (int y = (int) Math.floor(p.y); y >= xin.bbtt.world.World.getMinWorldY(); y--) {
                    String name = world.getBlockNameAt(new Vector3d(x, y, z));
                    if (name == null) continue;
                    if (name.startsWith("minecraft:")) name = name.substring(10);
                    if (name.equals("lava") || name.equals("fire") || name.equals("soul_fire")
                            || name.equals("magma_block") || name.equals("cactus")
                            || name.equals("campfire") || name.equals("soul_campfire")) return true;
                    if (world.isBoxColliding(x, y, z, x + 1, y + 1, z + 1)) break;
                }
            }
        }
        return false;
    }

    /** Emergency controls are the first step of a proven terminal supported landing. */
    static ElytraFlightController.Decision lowHazardDecision(xin.bbtt.flight.FlightContext context,
            xin.bbtt.flight.FlightConfiguration configuration) {
        return lowHazardDecision(context, configuration, new xin.bbtt.physics.HazardRecovery.Context(
                java.util.stream.IntStream.range(0, context.fireworks()).map(i -> 1).toArray(),
                0, context.attached(), null));
    }

    static ElytraFlightController.Decision lowHazardDecision(xin.bbtt.flight.FlightContext context,
            xin.bbtt.flight.FlightConfiguration configuration, xin.bbtt.physics.HazardRecovery.Context recovery) {
        var report = xin.bbtt.physics.HazardRecovery.assessToward(context.world(), context.state(),
                context.movement(), recovery, context.target(),
                candidate -> recoveryRulesSafe(context, configuration, recovery, candidate));
        // The recovery proof handles vanilla collision/hazard safety. Registered damage rules
        // still veto the executable prefix; an airborne prefix alone is never a landing proof.
        var decision = report.decision();
        return decision != null && recoveryRulesSafe(context, configuration, recovery, decision) ? decision : null;
    }

    private static boolean recoveryRulesSafe(xin.bbtt.flight.FlightContext context,
            xin.bbtt.flight.FlightConfiguration configuration, xin.bbtt.physics.HazardRecovery.Context recovery,
            ElytraFlightController.Decision decision) {
        var action = new xin.bbtt.flight.FlightAction.Glide(decision.yaw(), decision.pitch(), decision.firework());
        var next = new xin.bbtt.physics.GlidingPhysics(decision.yaw(), decision.pitch(),
                recovery.attached() || decision.firework(), xin.bbtt.physics.PlayerInput.NONE, context.movement())
                .step(context.world(), context.state(), PlayerPose.HALF_WIDTH, PlayerPose.GLIDING.height());
        for (var rule : configuration.damageRules()) {
            var damage = rule.damage(context, action, context.state(), next);
            if (!Double.isFinite(damage.raw()) || !Double.isFinite(damage.reduced())
                    || damage.raw() > 0 || damage.reduced() > 0) return false;
        }
        return true;
    }

    record RouteProjection(Vector3d point, Vector3d direction, Vector3d aim) {}

    /** Nearest remaining segment, never a segment behind the movement-owned cursor. */
    static RouteProjection forwardRouteProjection(xin.bbtt.physics.WaypointFlightTarget route, Vector3d position) {
        var points = route.waypoints();
        RouteProjection best = null;
        double distance = Double.POSITIVE_INFINITY;
        for (int i = Math.max(1, route.index()); i < points.size(); i++) {
            var start = points.get(i - 1);
            var delta = new Vector3d(points.get(i)).sub(start);
            double length = delta.length();
            if (length < 1e-8) continue;
            var direction = new Vector3d(delta).div(length);
            double along = Math.max(0, Math.min(length, new Vector3d(position).sub(start).dot(direction)));
            var point = new Vector3d(start).fma(along, direction);
            double candidateDistance = point.distanceSquared(position);
            if (candidateDistance < distance) {
                distance = candidateDistance;
                best = new RouteProjection(point, direction,
                        new Vector3d(start).fma(Math.min(length, along + 6), direction));
            }
        }
        return best;
    }

    private ElytraFlightController.Decision routeRejoinDecision(xin.bbtt.flight.FlightContext context, MovementSync sync) {
        if (emergencyLanding || lowRoute == null) return null;
        return lowRouteRejoin(context, lowRoute, flightConfiguration, recoveryContext(sync));
    }

    /** Geometry supplies an aim only. Admission requires live swept airborne and recovery proofs. */
    static ElytraFlightController.Decision lowRouteRejoin(xin.bbtt.flight.FlightContext context,
            xin.bbtt.physics.WaypointFlightTarget route, xin.bbtt.flight.FlightConfiguration configuration,
            xin.bbtt.physics.HazardRecovery.Context recovery) {
        var projection = forwardRouteProjection(route, context.state().position());
        if (projection == null) return null;
        var aim = projection.aim();
        float heading = (float) Math.toDegrees(Math.atan2(context.state().position().x - aim.x,
                aim.z - context.state().position().z));
        double bestCost = context.state().position().distanceSquared(aim);
        ElytraFlightController.Decision best = null;
        for (boolean rocket : new boolean[] {false, true}) {
            if (rocket && (recovery.attached() || recovery.cooldownTicks() > 0
                    || recovery.rocketFlightDurations().length == 0)) continue;
            for (float yaw : new float[] {heading, context.yaw(), heading - 45, heading + 45}) {
                for (float pitch : new float[] {-55, -30, -10, 0, 20, 40}) {
                    var candidate = new ElytraFlightController.Decision(yaw, pitch, rocket,
                            ElytraFlightController.Phase.AVOIDANCE);
                    var end = airbornePursuitPreview(context, candidate, configuration);
                    if (end == null || new Vector3d(end.position()).sub(context.state().position())
                            .dot(projection.direction()) < -1e-6) continue;
                    double cost = end.position().distanceSquared(aim);
                    if (cost >= bestCost || !lowDecisionSafe(context, candidate, configuration, recovery)) continue;
                    best = candidate;
                    bestCost = cost;
                }
            }
        }
        return best;
    }

    private boolean lowPursuit() {
        return lowAltitude && !emergencyLanding
                && target instanceof xin.bbtt.physics.EntityFlightTarget entity && !entity.gliding();
    }

    /** A safe landing label is not an airborne proof; validate the actual swept trajectory. */
    static ElytraFlightController.Decision retainAirbornePursuit(xin.bbtt.flight.FlightContext context,
            ElytraFlightController.Decision selected, Vector3d liveAim,
            xin.bbtt.flight.FlightConfiguration configuration) {
        return airbornePursuitPreview(context, selected, configuration) != null
                ? selected : localPursuitDecision(context, liveAim, configuration);
    }

    /** Ground launch corridor aim for a moving target: keepDistance must not pull
     * an early low-EMA velocity estimate behind the standing bot and reverse launch yaw. */
    static Vector3d launchAim(xin.bbtt.physics.FlightTarget target, PhysicsState state) {
        var aim = new xin.bbtt.physics.LocalLookaheadSolver.MovingTarget(
                xin.bbtt.physics.WaypointFlightTarget.pursuitAim(target, state), target.velocity())
                .predict(PURSUIT_PREDICTION_TICKS);
        var velocity = target.velocity();
        double speed = Math.hypot(velocity.x, velocity.z);
        if (speed > 0) {
            var toTarget = new Vector3d(target.position()).sub(state.position());
            var toAim = new Vector3d(aim).sub(state.position());
            if (toAim.x * velocity.x + toAim.z * velocity.z <= 0
                    || Math.hypot(toAim.x, toAim.z) < Math.hypot(toTarget.x, toTarget.z) + 12) {
                double forward = Math.max(52, PURSUIT_PREDICTION_TICKS * speed);
                return new Vector3d(target.position()).add(
                        velocity.x / speed * forward,
                        velocity.y * PURSUIT_PREDICTION_TICKS,
                        velocity.z / speed * forward);
            }
        }
        return aim;
    }

    static boolean canRevertToPreviousLowRoute(xin.bbtt.physics.WaypointFlightTarget previous,
            Vector3d position) {
        return previous != null && previous.contains(position, position)
                && !previous.passedEndpoint(position);
    }

    static boolean preparedLaunchEligible(boolean localFollow, boolean staticTravel, boolean directLaunch,
            boolean hasLowRoute, boolean lowPursuitRouteStale, boolean sameRoute,
            xin.bbtt.inventory.InventoryManager.ElytraAction equipmentAction) {
        return (localFollow || staticTravel)
                && (directLaunch || localFollow && hasLowRoute || !lowPursuitRouteStale && sameRoute)
                && equipmentAction != xin.bbtt.inventory.InventoryManager.ElytraAction.WAITING;
    }

    /** Publish only when the current physical lease cannot cover another planning turn. */
    private void publishPursuitBridge(MovementSync sync,
            xin.bbtt.physics.FlightControlAdmission.Source source, PhysicsState state) {
        var ownership = sync.flightControlOwnership();
        // Prepare the handoff while the fixed reserve still has maneuvering room.
        // Waiting for its last tick can make every airborne continuation impossible.
        if (ownership.active() && ownership.remainingExecutableTicks() > PURSUIT_BRIDGE_PROOF_TICKS) return;
        var context = extendedContext(sync, state, inventorySnapshot(sync), false);
        var aim = xin.bbtt.physics.WaypointFlightTarget.pursuitAim(target, state);
        var decision = localPursuitDecision(context, aim, flightConfiguration, false);
        if (decision == null) return;
        var proof = airbornePursuitProof(context, decision, flightConfiguration);
        if (proof == null || proof.steps().size() != PURSUIT_BRIDGE_PROOF_TICKS) return;
        var prefix = proof.steps().subList(0, PURSUIT_BRIDGE_PREFIX_TICKS);
        var reserve = proof.steps().subList(PURSUIT_BRIDGE_PREFIX_TICKS,
                PURSUIT_BRIDGE_PREFIX_TICKS + PURSUIT_BRIDGE_RESERVE_TICKS);
        var handoff = proof.steps().subList(PURSUIT_BRIDGE_PREFIX_TICKS
                + PURSUIT_BRIDGE_RESERVE_TICKS, PURSUIT_BRIDGE_PROOF_TICKS);
        var envelope = xin.bbtt.physics.FlightControlAdmission.createPrefix(this, source,
                prefix, reserve, handoff, proof.corridor(), () -> {}, true);
        runIfCurrent(() -> sync.submitFallbackFlightControls(envelope));
    }

    /** Bounded local pursuit when a rolling corridor is absent or exhausted. Never a landing request. */
    static ElytraFlightController.Decision localPursuitDecision(xin.bbtt.flight.FlightContext context,
            Vector3d liveAim, xin.bbtt.flight.FlightConfiguration configuration) {
        return localPursuitDecision(context, liveAim, configuration, true);
    }

    private static ElytraFlightController.Decision localPursuitDecision(
            xin.bbtt.flight.FlightContext context, Vector3d liveAim,
            xin.bbtt.flight.FlightConfiguration configuration, boolean allowRocket) {
        float heading = (float) Math.toDegrees(Math.atan2(context.state().position().x - liveAim.x,
                liveAim.z - context.state().position().z));
        ElytraFlightController.Decision best = null;
        double bestCost = Double.POSITIVE_INFINITY;
        for (boolean rocket : new boolean[] {false, true}) {
            if (rocket && (!allowRocket || context.attached() || context.fireworks() == 0)) continue;
            for (float yaw : new float[] {heading, context.yaw(), heading - 45, heading + 45,
                    heading - 90, heading + 90, heading + 180}) {
                for (float pitch : new float[] {-55, -30, -10, 0, 20, 40}) {
                    var candidate = new ElytraFlightController.Decision(yaw, pitch, rocket,
                            ElytraFlightController.Phase.AVOIDANCE);
                    var end = airbornePursuitPreview(context, candidate, configuration);
                    if (end == null) continue;
                    // Pursue from a small airborne offset instead of rewarding either
                    // touchdown or an unbounded climb above a ground target.
                    double desiredAltitude = liveAim.y + 4;
                    double horizontalDistance = Math.hypot(end.position().x - liveAim.x,
                            end.position().z - liveAim.z);
                    double sinkingCost = context.state().position().y < desiredAltitude
                            ? Math.max(0, -end.velocity().y) * 25 : 0;
                    double cost = Math.hypot(horizontalDistance, end.position().y - desiredAltitude)
                            + sinkingCost + (rocket ? 2 : 0) + Math.abs(pitch - context.pitch()) * .002;
                    if (cost < bestCost) { bestCost = cost; best = candidate; }
                }
            }
        }
        return best;
    }

    private static final int PURSUIT_BRIDGE_PREFIX_TICKS = 5;
    private static final int PURSUIT_BRIDGE_RESERVE_TICKS = 6;
    private static final int PURSUIT_BRIDGE_PROOF_TICKS = PURSUIT_BRIDGE_PREFIX_TICKS
            + PURSUIT_BRIDGE_RESERVE_TICKS + 1;

    record AirbornePursuitProof(List<xin.bbtt.physics.FlightControlAdmission.Step> steps,
                                xin.bbtt.physics.WaypointFlightTarget corridor,
                                PhysicsState end) {
        AirbornePursuitProof { steps = List.copyOf(steps); }
    }

    /** Exact fixed-control body sweep. Existing thrust may expire before any tick. */
    static AirbornePursuitProof airbornePursuitProof(xin.bbtt.flight.FlightContext context,
            ElytraFlightController.Decision decision,
            xin.bbtt.flight.FlightConfiguration configuration) {
        if (decision.firework() || context.state().onGround()) return null;
        int maximumPoweredTicks = context.attached() ? PURSUIT_BRIDGE_PROOF_TICKS : 0;
        var paths = new java.util.ArrayList<List<Vector3d>>(maximumPoweredTicks + 1);
        List<xin.bbtt.physics.FlightControlAdmission.Step> nominalSteps = List.of();
        PhysicsState nominalEnd = context.state();
        for (int poweredTicks = 0; poweredTicks <= maximumPoweredTicks; poweredTicks++) {
            var branch = airbornePursuitBranch(context, decision, configuration, poweredTicks,
                    PURSUIT_BRIDGE_PROOF_TICKS);
            if (branch == null) return null;
            paths.add(branch.path());
            if (poweredTicks == maximumPoweredTicks) {
                nominalSteps = branch.steps();
                nominalEnd = branch.end();
            }
        }
        return new AirbornePursuitProof(nominalSteps,
                xin.bbtt.physics.WaypointFlightTarget.pursuitExecutionWitness(paths, context.target()),
                nominalEnd);
    }

    private record AirbornePursuitBranch(List<xin.bbtt.physics.FlightControlAdmission.Step> steps,
                                         List<Vector3d> path, PhysicsState end) {}

    private static AirbornePursuitBranch airbornePursuitBranch(
            xin.bbtt.flight.FlightContext context, ElytraFlightController.Decision decision,
            xin.bbtt.flight.FlightConfiguration configuration, int poweredTicks, int ticks) {
        var action = new xin.bbtt.flight.FlightAction.Glide(decision.yaw(), decision.pitch(), false);
        var state = context.state();
        var steps = new java.util.ArrayList<xin.bbtt.physics.FlightControlAdmission.Step>(ticks);
        var path = new java.util.ArrayList<Vector3d>(ticks + 1);
        path.add(state.position());
        for (int tick = 0; tick < ticks; tick++) {
            var result = new xin.bbtt.physics.GlidingPhysics(action.yaw(), action.pitch(),
                    tick < poweredTicks, xin.bbtt.physics.PlayerInput.NONE, context.movement())
                    .step(context.world(), state, PlayerPose.HALF_WIDTH, PlayerPose.GLIDING.height());
            if (result.onGround() || result.collidedX() || result.collidedZ()
                    || !xin.bbtt.physics.PublicFlightBridge.known(context, state, result)) return null;
            var from = state.position();
            var to = result.position();
            if (context.world().isBoxColliding(Math.min(from.x, to.x) - PlayerPose.HALF_WIDTH,
                    Math.min(from.y, to.y), Math.min(from.z, to.z) - PlayerPose.HALF_WIDTH,
                    Math.max(from.x, to.x) + PlayerPose.HALF_WIDTH,
                    Math.max(from.y, to.y) + PlayerPose.GLIDING.height(),
                    Math.max(from.z, to.z) + PlayerPose.HALF_WIDTH)) return null;
            for (int x = (int) Math.floor(Math.min(from.x, to.x) - PlayerPose.HALF_WIDTH);
                    x <= (int) Math.floor(Math.max(from.x, to.x) + PlayerPose.HALF_WIDTH); x++) {
                for (int y = (int) Math.floor(Math.min(from.y, to.y));
                        y <= (int) Math.floor(Math.max(from.y, to.y) + PlayerPose.GLIDING.height()); y++) {
                    for (int z = (int) Math.floor(Math.min(from.z, to.z) - PlayerPose.HALF_WIDTH);
                            z <= (int) Math.floor(Math.max(from.z, to.z) + PlayerPose.HALF_WIDTH); z++) {
                        String block = context.world().getBlockNameAt(new Vector3d(x, y, z));
                        if (block.equals("water") || block.equals("minecraft:water")
                                || block.equals("bubble_column")
                                || block.equals("minecraft:bubble_column")) return null;
                    }
                }
            }
            if (xin.bbtt.physics.PublicFlightBridge.hazard(context, state, result, true).raw() > 0
                    || xin.bbtt.physics.PublicFlightBridge.hazard(context, state, result, false).raw() > 0)
                return null;
            for (var rule : configuration.damageRules()) {
                var damage = rule.damage(context, action, state, result);
                if (!Double.isFinite(damage.raw()) || !Double.isFinite(damage.reduced())
                        || damage.raw() > 0 || damage.reduced() > 0) return null;
            }
            steps.add(new xin.bbtt.physics.FlightControlAdmission.Step(decision, state));
            state = new PhysicsState(to, result.velocity(), false, result.fallDistance(), result.pose());
            path.add(state.position());
        }
        return new AirbornePursuitBranch(List.copyOf(steps), List.copyOf(path), state);
    }

    /** Selection preview; a new rocket must be safe both rejected and continuously powered. */
    static PhysicsState airbornePursuitPreview(xin.bbtt.flight.FlightContext context,
            ElytraFlightController.Decision decision, xin.bbtt.flight.FlightConfiguration configuration) {
        if (!decision.firework()) {
            var proof = airbornePursuitProof(context, decision, configuration);
            return proof == null ? null : proof.end();
        }
        if (context.attached() || context.state().onGround()) return null;
        var rejected = airbornePursuitBranch(context, decision, configuration, 0,
                PURSUIT_BRIDGE_PROOF_TICKS);
        var powered = airbornePursuitBranch(context, decision, configuration,
                PURSUIT_BRIDGE_PROOF_TICKS, PURSUIT_BRIDGE_PROOF_TICKS);
        return rejected == null || powered == null ? null : powered.end();
    }

    private void updateLowRoute(MovementSync sync, PhysicsState state) {
        if (flightConfiguration.modes().stream().noneMatch(mode -> mode instanceof xin.bbtt.flight.VanillaGlideMode)) return;
        // Fresh open-air pursuit keeps the shared clearance owner until its physical
        // handoff. Geometry pursuit starts afterwards, not by cancelling that climb.
        if (localClimbEnabled(sync) && target instanceof xin.bbtt.physics.EntityFlightTarget entity
                && entity.gliding()) return;
        if (updateAirborneCapture(sync, state)) return;
        boolean required = target instanceof xin.bbtt.physics.EntityFlightTarget entity
                ? !entity.gliding() || localFollowEnabled(sync)
                : xin.bbtt.listeners.RegistryDataListener.hasCeiling()
                && !xin.bbtt.physics.CeilingCollision.isAboveRoof(sync.getWorld(), state.position());
        if (!required) {
            if (target instanceof xin.bbtt.physics.EntityFlightTarget entity && entity.gliding()) {
                lowAltitude = false;
                preparedLaunch = null;
                localGoto.invalidateRoute(sync, this);
                lowRoute = null;
                lowRouteDestination = null;
                lowPursuitRouteStale = false;
                if (lowPlan != null) lowPlan.cancel(false);
                lowPlan = null;
            }
            if (!lowAltitude) return;
        }
        lowAltitude = true;
        if (emergencyLanding && !lowEmergencyRoute) {
            preparedLaunch = null;
            localGoto.invalidateRoute(sync, this);
            lowRoute = null;
            lowRouteDestination = null;
            lowPursuitRouteStale = false;
            if (lowPlan != null) lowPlan.cancel(false);
            lowPlan = null;
            lowEmergencyRoute = true;
            lowPlanTicks = 0;
        }
        boolean pursuit = !emergencyLanding && target instanceof xin.bbtt.physics.EntityFlightTarget;
        var planningResources = recoveryContext(sync);
        Vector3d pursuitObservation = pursuit
                ? xin.bbtt.physics.WaypointFlightTarget.pursuitAim(target, state) : null;
        int predictionTicks = pursuitPredictionTicks(planningResources);
        Vector3d endpoint = pursuit
                ? new Vector3d(pursuitObservation).fma(predictionTicks, target.velocity())
                : target.aim(state);
        if (heldReplan != null && !pursuit) {
            var held = heldReplan;
            if (flightTicks > heldReplanUntil || held.route().passedEndpoint(state.position())) {
                heldReplan = null;
                forwardDenied = true; // The held corridor was never entered.
            }
            else runIfCurrent(() -> {
                if (!isFinished() && acceptLowRoute(sync, state, held, endpoint, lowPlanPredictionTicks, false)) {
                    MovementSync.getLogger().info("Low-altitude replan bound after hold: tick={} position={}",
                            flightTicks, state.position());
                    heldReplan = null;
                }
            });
        }
        if (lowPlan != null && lowPlan.isDone()) {
            var result = lowPlan.getNow(null);
            if (!pursuit && lowPlan instanceof LowAltitudeFlightPlan.PlanFuture planned)
                MovementSync.getLogger().info("Low-altitude replan: tick={} waited={} ticks/{} ms status={} detail={} route={}",
                        flightTicks, flightTicks - lowPlanSubmittedTick, (System.nanoTime() - lowPlanSubmittedNanos) / 1_000_000,
                        planned.status(), planned.detail(),
                        result == null ? null : result.route().waypoints().size() + (result.route().partial() ? " partial" : ""));
            if (!pursuit) lastPlanningLatencyTicks = flightTicks - lowPlanSubmittedTick;
            // Only the planner's own answer establishes that no forward corridor exists.
            if (!pursuit && lowPlan instanceof LowAltitudeFlightPlan.PlanFuture planned
                    && planned.status() == LowAltitudeFlightPlan.Status.NO_CORRIDOR) forwardDenied = true;
            int resultPredictionTicks = lowPlanPredictionTicks;
            Vector3d resultEndpoint = pursuit
                    ? new Vector3d(pursuitObservation).fma(resultPredictionTicks, target.velocity()) : endpoint;
            lowPlan = null;
            replanAccepted = false;
            runIfCurrent(() -> {
                if (isFinished()) return;
                replanAccepted = acceptLowRoute(sync, state, result, resultEndpoint, resultPredictionTicks, pursuit);
            });
            // The body moved while the worker searched: keep a still-forward static result and
            // retry binding as the body enters its corridor, instead of discarding it.
            heldReplan = !pursuit && !replanAccepted && forwardMayReplaceReturn() && result != null
                    && result.route().terrainValidated()
                    && !result.route().passedEndpoint(state.position()) ? result : null;
            heldReplanUntil = flightTicks + HELD_REPLAN_TICKS;
            // A finished answer that can neither bind nor be held does not extend the route.
            if (!pursuit && !replanAccepted && heldReplan == null) forwardDenied = true;
            if (!pursuit && result != null && !replanAccepted)
                MovementSync.getLogger().info("Low-altitude replan not bound: tick={} position={} destinationShift={} routeStart={} returning={} terrainValidated={} contains={} reconciles={} passedEndpoint={}",
                        flightTicks, state.position(), Math.sqrt(result.destination().distanceSquared(resultEndpoint)),
                        result.route().waypoints().get(0), reserveReturnSite != null, result.route().terrainValidated(),
                        result.route().contains(state.position(), state.position()),
                        result.route().reconcile(sync.getWorld(), state), result.route().passedEndpoint(state.position()));
        }
        // Resource changes alter the next planning horizon, not observed target drift.
        // Compare each route against the horizon that produced its destination.
        Vector3d routeEndpoint = endpoint;
        if (pursuit) routeEndpoint = lowRoutePredictionTicks < 0 ? target.aim(state)
                : new Vector3d(pursuitObservation).fma(lowRoutePredictionTicks, target.velocity());
        boolean stalePursuitRoute = pursuit && lowRoute != null
                && needsPursuitReplan(lowRoute, lowRouteDestination, state, routeEndpoint);
        if (stalePursuitRoute && !lowPursuitRouteStale) {
            // Replanning does not license steering back toward an obsolete terminal
            // waypoint. Revoke only future publication/fallback rights; admission
            // continues revalidating any finite prefix already accepted from it.
            // Keep preparedLaunch intact until deployment consumes it on the first
            // airborne tick so target motion during the takeoff jump never drops launch.
            localGoto.invalidateRoute(sync, this);
            lowPursuitRouteStale = true;
        }
        if (lowPlan == null && !state.onGround() && sync.isGliding()
                && (lowPlanTicks++ % 20 == 0 || stalePursuitRoute
                        || !pursuit && !emergencyLanding && lowRoute != null
                        && lowRoute.goal().distanceSquared(endpoint)
                                > FIXED_ROUTE_DESTINATION_DISTANCE_SQUARED)) {
            lowPlanPredictionTicks = predictionTicks;
            lowPlanSubmittedTick = flightTicks;
            lowPlanSubmittedNanos = System.nanoTime();
            lowPlan = emergencyLanding ? LowAltitudeFlightPlan.emergency(sync.getWorld(), state,
                    sync.getMovementParameters(), planningResources)
                    : pursuit && target instanceof xin.bbtt.physics.EntityFlightTarget entity && !entity.gliding()
                            ? LowAltitudeFlightPlan.pursuit(sync.getWorld(), state, endpoint,
                                    sync.getMovementParameters(), true, planningResources)
                    : LowAltitudeFlightPlan.submit(sync.getWorld(), planningOrigin(sync, state, planningResources), endpoint,
                            sync.getMovementParameters(), true, planningResources);
        }
    }

    /** Search from where the body will be when the worker answers: the last observed latency
     * under the admitted episode's remaining controls (then its last attitude), powered only
     * for the confirmed boost. An unsafe or grounded extrapolation keeps the live state. */
    private PhysicsState planningOrigin(MovementSync sync, PhysicsState state,
            xin.bbtt.physics.HazardRecovery.Context resources) {
        int lead = Math.min(MAX_PLANNING_LEAD_TICKS, Math.max(0, lastPlanningLatencyTicks));
        var parameters = sync.getMovementParameters();
        var controls = sync.remainingFlightControls();
        float yaw = sync.yaw.get(), pitch = sync.pitch.get();
        long boost = resources.attached() ? resources.guaranteedBoostTicks() : 0;
        PhysicsState predicted = state;
        for (int tick = 0; tick < lead; tick++) {
            if (tick < controls.size()) {
                yaw = controls.get(tick).yaw();
                pitch = controls.get(tick).pitch();
            }
            var next = new xin.bbtt.physics.GlidingPhysics(yaw, pitch, tick < boost,
                    xin.bbtt.physics.PlayerInput.NONE, parameters).step(sync.getWorld(), predicted,
                    xin.bbtt.physics.PlayerPose.HALF_WIDTH, xin.bbtt.physics.PlayerPose.GLIDING.height());
            if (next.onGround() || next.collidedX() || next.collidedZ()
                    || !xin.bbtt.physics.FlightHazards.safeTravel(sync.getWorld(), predicted, next)) return state;
            predicted = LowAltitudeFlightPlan.state(next);
        }
        return predicted;
    }

    /** Legacy waypoint lists have no corridor certificate to reconcile;
     * planner-backed routes must bind their cursor to the actual body.
     * A worker may legitimately take several moving-target ticks. Publish a
     * still-forward result only when its certified geometry reconciles to the live
     * body and remains within the same endpoint freshness bound used for replanning. */
    private boolean acceptLowRoute(MovementSync sync, PhysicsState state, LowAltitudeFlightPlan.Result result,
            Vector3d resultEndpoint, int resultPredictionTicks, boolean pursuit) {
        // A proven or fuel-triggered return owns steering until it lands. A return started only
        // because the forward route ran out yields to a forward route while it has no proven episode.
        if (!forwardMayReplaceReturn()) return false;
        double freshnessDistanceSquared = pursuit
                ? PURSUIT_RESULT_FRESHNESS_DISTANCE_SQUARED
                : FIXED_ROUTE_DESTINATION_DISTANCE_SQUARED;
        if (result != null && (emergencyLanding
                || result.destination().distanceSquared(resultEndpoint)
                        <= freshnessDistanceSquared)
                && (!result.route().terrainValidated() || result.route().reconcile(sync.getWorld(), state))
                && !result.route().passedEndpoint(state.position())
                && (!pursuit || !passedPursuitEndpoint(result.route(), state.position()))) {
            preparedLaunch = null;
            var executing = localGoto.latest();
            // A geometric replacement may demand a manoeuvre the controller cannot fly
            // from here; keep the route it was executing until the new one is proven.
            previousLowRoute = !pursuit && lowRoute != null && executing != null
                    && executing.status() == xin.bbtt.flight.LocalGotoController.Status.SAFE_PREFIX
                    ? lowRoute : null;
            lowRouteAcceptedPhysicsTick = sync.physicsTickVersion();
            localGoto.observeRoute(sync, this, result.route());
            lowRoute = result.route();
            lowRouteDestination = new Vector3d(result.destination());
            lowRoutePredictionTicks = resultPredictionTicks;
            lowPursuitRouteStale = false;
            lowRouteAcceptedTick = flightTicks;
            forwardDenied = false;
            // Match deployment's refresh phase; an accepted route starts a new cycle.
            lowPlanTicks = 1;
            if (lowRoute.pursuit()) lowRoute.follow(target, result.destination());
            if (reserveReturnSite != null) abandonExhaustionReturn(sync, state);
            return true;
        }
        return false;
    }

    private boolean forwardMayReplaceReturn() {
        return reserveReturnSite == null || exhaustionReturn && !returnEpisodeSubmitted;
    }

    /** The forward route was extended before any return episode was proven: resume it. A fuel
     * shortfall re-installs its own return through the reserve monitor on the next tick. */
    private void abandonExhaustionReturn(MovementSync sync, PhysicsState state) {
        MovementSync.getLogger().info("Planned return abandoned: forward route extended at tick={} position={} site={}",
                flightTicks, state.position(), reserveReturnSite);
        reserveReturnSite = null;
        reserveReturnPath = null;
        exhaustionReturn = false;
        lastReturnPreviewTick = Long.MIN_VALUE;
        sync.invalidateForwardFlightEmergency(this);
    }

    static int pursuitPredictionTicks(xin.bbtt.physics.HazardRecovery.Context resources) {
        int[] flights = resources.rocketFlightDurations();
        if (flights.length == 0) return PURSUIT_PREDICTION_TICKS;
        // Geometry must already cover the next episode when cooldown ends. Resource
        // readiness controls dispatch, not the route's source-relative prediction window.
        return Math.max(PURSUIT_PREDICTION_TICKS,
                xin.bbtt.physics.FireworkSchedule.lifetimeBounds(flights[0]).maximumPoweredTicks() + 2);
    }

    private boolean updateAirborneCapture(MovementSync sync, PhysicsState state) {
        Vector3d goal = xin.bbtt.physics.WaypointFlightTarget.pursuitAim(target, state)
                .fma(PURSUIT_PREDICTION_TICKS, target.velocity());
        boolean capture = localFollowEnabled(sync)
                && target instanceof xin.bbtt.physics.EntityFlightTarget entity && entity.gliding()
                && entity.pursuitSpeed() * PURSUIT_PREDICTION_TICKS <= PlayerPose.HALF_WIDTH
                && xin.bbtt.physics.LocalAirRoute.visible(sync.getWorld(), state.position(), goal,
                        PlayerPose.GLIDING)
                && (capturingAirborneTarget || canCaptureAirborneTarget(sync.getWorld(), state, lowRoute, goal));
        if (!capture) {
            if (capturingAirborneTarget) localGoto.invalidateRoute(sync, this);
            capturingAirborneTarget = false;
            airborneCaptureRoute = null;
            return false;
        }
        // The body is the proof's live source, not navigation intent. Rebuilding this
        // anchor every frame cancels slower rocket proofs before they can publish.
        // Ignore only a sub-body-width endpoint tail; visibility and every physical
        // branch are still checked against the current world and body.
        if (airborneCaptureRoute == null || airborneCaptureRoute.goal().distanceSquared(goal)
                > PlayerPose.HALF_WIDTH * PlayerPose.HALF_WIDTH)
            airborneCaptureRoute = new xin.bbtt.physics.WaypointFlightTarget(
                    List.of(state.position(), goal), goal, false);
        capturingAirborneTarget = true;
        if (lowPlan != null) lowPlan.cancel(false);
        lowPlan = null;
        return true;
    }

    /** An air endpoint ends the approach geometry, not the airborne pursuit. The local
     * controller must replace it with an independently proved execution witness. */
    static boolean canCaptureAirborneTarget(xin.bbtt.world.World world, PhysicsState state,
            xin.bbtt.physics.WaypointFlightTarget route, Vector3d goal) {
        if (route == null || route.partial() || route.index() != route.waypoints().size() - 1
                || !route.contains(state.position(), state.position())) return false;
        var lookahead = new xin.bbtt.physics.LocalAirRoute(route).lookahead(world, state);
        return lookahead.stream().anyMatch(point -> point.distanceSquared(route.position()) < 1.0e-8)
                && xin.bbtt.physics.LocalAirRoute.visible(world, state.position(), goal, PlayerPose.GLIDING);
    }

    static boolean needsPursuitReplan(xin.bbtt.physics.WaypointFlightTarget route,
            Vector3d routeDestination, PhysicsState state, Vector3d endpoint) {
        return route == null || routeDestination == null
                || !route.contains(state.position(), state.position())
                || route.passedEndpoint(state.position())
                || passedPursuitEndpoint(route, state.position())
                || routeDestination.distanceSquared(endpoint) > PURSUIT_REPLAN_DISTANCE_SQUARED;
    }

    private static boolean passedPursuitEndpoint(xin.bbtt.physics.WaypointFlightTarget route,
            Vector3d position) {
        var points = route.waypoints();
        if (points.size() < 2 || route.index() != points.size() - 1) return false;
        var endpoint = points.get(points.size() - 1);
        var direction = new Vector3d(endpoint).sub(points.get(points.size() - 2));
        // Pursuit progress is horizontal; clearance height must not keep an obsolete
        // endpoint ahead of a bot that has already passed it above a descending route.
        return (position.x - endpoint.x) * direction.x + (position.z - endpoint.z) * direction.z > 0;
    }

    void projectRoofTarget(MovementSync sync) {
        if (targetBelowRoof || safeLandingLeg || !(target instanceof xin.bbtt.physics.FixedFlightTarget)
                || !xin.bbtt.listeners.RegistryDataListener.hasCeiling()) return;
        var world = sync.getWorld();
        var position = sync.position.get();
        if (roofGoal == null) roofGoal = target;
        var goal = roofGoal.position();
        // Collision geometry, not logical_height, defines the roof surface. Unknown
        // columns are deferred until loaded; never invent a landing at the target Y.
        if (!xin.bbtt.physics.CeilingCollision.isAboveRoof(world, position)) return;
        var top = xin.bbtt.physics.CeilingCollision.roofTop(world, goal.x, goal.z);
        if (top.isEmpty()) {
            // Until the target column loads, approach no lower than the roof under us:
            // descending toward a goal Y that may lie below the roof ends on the roof early.
            double roof = xin.bbtt.physics.CeilingCollision.roofTop(world, position.x, position.z).orElse(goal.y);
            if (roof > goal.y && target.position().y < roof)
                target = new xin.bbtt.physics.FixedFlightTarget(new Vector3d(goal.x, roof, goal.z));
            return;
        }
        if (top.getAsDouble() <= goal.y) {
            target = roofGoal;
            return;
        }
        Vector3d best = null;
        double distance = Double.POSITIVE_INFINITY;
        // Use the existing arrival radius as the search extent, with block-centre
        // samples; landingSite retains the standard support/clearance/hazard rules.
        int radius = (int) Math.ceil(arrivalRadius);
        for (int dx = -radius; dx <= radius; dx++) {
            for (int dz = -radius; dz <= radius; dz++) {
                double squared = (double) dx * dx + (double) dz * dz;
                if (squared > arrivalRadius * arrivalRadius || squared >= distance) continue;
                var site = ElytraFlightController.landingSite(world, goal.x + dx, goal.z + dz,
                        xin.bbtt.world.World.getMaxWorldY() + 1.0);
                if (site != null && site.y >= top.getAsDouble()) {
                    best = site;
                    distance = squared;
                }
            }
        }
        if (best != null) {
            target = new xin.bbtt.physics.FixedFlightTarget(best);
            targetBelowRoof = true;
        }
    }

    /** Physically still on the ground, without the safe-support condition of a completed stop. */
    private static boolean stationaryOnGround(MovementSync sync) {
        var velocity = sync.velocity.get();
        return sync.onGround.get() && !sync.isGliding() && !sync.hasAttachedFirework()
                && velocity.x == 0 && velocity.z == 0 && velocity.y <= 0;
    }

    static boolean hazardousGroundHandoff(MovementSync sync) {
        var p = sync.position.get();
        for (int x = -1; x <= 1; x++) for (int z = -1; z <= 1; z++) {
            if (harmBelow(sync.getWorld(), new PhysicsState(new Vector3d(p).add(x, 0, z),
                    new Vector3d(), false))) return true;
        }
        return false;
    }

    /** Nongliding safety continuation; proof work stays outside the navigation lock. */
    private void tickNonglidingLanding(MovementSync sync) {
        boolean stopped = GroundedFlightStop.stopped(sync);
        var command = stopped ? null : xin.bbtt.physics.GroundHazardExit.prove(sync.getWorld(),
                new PhysicsState(sync.position.get(), sync.velocity.get(), sync.onGround.get(),
                        sync.fallDistance.get()), sync.getMovementParameters());
        runIfCurrent(() -> {
            if (isFinished() || sync.isGliding()) return;
            if (stopped && GroundedFlightStop.stopped(sync)) {
                sync.clearInput();
                setFinished(true);
                return;
            }
            if (command != null) {
                sync.clearInput();
                sync.setYawToward(command.yaw());
                sync.setInput(command.input());
            } else {
                // Missing proof is not permission to abandon an airborne body.
                GroundedFlightStop.hold(sync);
            }
        });
    }

    private void finish(boolean arrived) {
        preparedLaunch = null;
        if (pendingLaunch != null) { pendingLaunch.cancel(false); pendingLaunch = null; }
        arrived = arrived && !unsupportedGoalRejected;
        // A rejected steering candidate is not a physical stop for cancellation.
        if (independentLanding && !GroundedFlightStop.stopped(MovementSync.INSTANCE)) return;
        completion = arrived ? Completion.NORMAL : Completion.FAILED;
        if (MovementSync.INSTANCE.onGround.get() && hazardousGroundHandoff(MovementSync.INSTANCE))
            GroundedFlightStop.hold(MovementSync.INSTANCE);
        completedPlannedReturn = reserveReturnSite != null && MovementSync.INSTANCE.onGround.get()
                && xin.bbtt.physics.FlightHazards.safeLanding(MovementSync.INSTANCE.getWorld(),
                        MovementSync.INSTANCE.position.get());
        localGoto.close();
        completedAboveRoof = arrived && targetBelowRoof;
        setFinished(true);
        if (arrived) {
            MovementSync.getLogger().info(LangManager.get("movementsync.command.elytra.fly.arrived"));
            MovementSync.getLogger().info("Flight leg state: position={}, onGround={}, gliding={}; navigation arrival remains subject to supported 3D completion",
                    MovementSync.INSTANCE.position.get(), MovementSync.INSTANCE.onGround.get(), MovementSync.INSTANCE.isGliding());
        } else {
            MovementSync.getLogger().info(LangManager.get("movementsync.command.elytra.fly.failed"));
        }
        if (!arrived) {
            Vector3d position = MovementSync.INSTANCE.position.get();
            MovementSync.getLogger().info("Flight failed: remaining horizontal distance={} blocks, arrival radius={} blocks",
                    Math.hypot(position.x - target.position().x, position.z - target.position().z), arrivalRadius);
        }
    }

    @Override
    public long getTime() {
        return -1;
    }

    @Override
    public void onStop() {
        preparedLaunch = null;
        if (pendingLaunch != null) { pendingLaunch.cancel(false); pendingLaunch = null; }
        localGoto.close();
        MovementSync.INSTANCE.revokeFlightControls(this);
        // Cancelling steering must not fabricate a landing or switch off airborne physics.
        if (MovementSync.INSTANCE.onGround.get() && hazardousGroundHandoff(MovementSync.INSTANCE))
            GroundedFlightStop.hold(MovementSync.INSTANCE);
        setFinished(true);
        if (lowPlan != null) lowPlan.cancel(false);
        if (transition != null) {
            var active = transition;
            transition = null;
            active.movement().onStop();
        }
    }
}
