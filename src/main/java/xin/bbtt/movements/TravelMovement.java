package xin.bbtt.movements;

import org.joml.Vector3d;
import org.joml.Vector3i;
import xin.bbtt.MovementSync;
import xin.bbtt.mcbot.LangManager;
import xin.bbtt.movement.Movement;
import xin.bbtt.pathfinding.DStarLite;
import xin.bbtt.pathfinding.Node;
import xin.bbtt.pathfinding.PathStep;
import xin.bbtt.pathfinding.StandablePositionResolver;
import xin.bbtt.world.World;

import java.util.Comparator;
import java.util.ArrayList;
import java.util.List;

/** A single navigation generation owns all legs, including landing before ground fallback. */
public final class TravelMovement extends Movement {
    public static final double FLIGHT_DISTANCE_THRESHOLD = 96;
    static final double GROUND_EQUIVALENT_BLOCKS_PER_SECOND = 5.6;
    static final int TAKEOFF_SEARCH_RADIUS = 16;
    static final int MAX_TAKEOFF_PATH_ATTEMPTS = 16;

    interface Legs {
        List<PathStep> plan(Vector3i destination);
        default double walkingCost(List<PathStep> path) {
            double cost = 0;
            for (int i = 1; i < path.size(); i++) {
                Node previous = path.get(i - 1).getNode();
                Node current = path.get(i).getNode();
                double dx = current.x - previous.x;
                double dy = current.y - previous.y;
                double dz = current.z - previous.z;
                cost += Math.sqrt(dx * dx + dy * dy + dz * dz);
            }
            return cost;
        }
        default double flightCost(Vector3i destination) { return Double.POSITIVE_INFINITY; }
        Movement walk(List<PathStep> path, Vector3i destination, boolean intermediate);
        Movement flight();
        default xin.bbtt.inventory.InventoryManager.ElytraAction prepareFlight() {
            return xin.bbtt.inventory.InventoryManager.ElytraAction.READY;
        }
        default boolean hasFlightBudget() { return true; }
    }

    private final Legs legs;
    private final xin.bbtt.flight.FlightConfiguration flightConfiguration;
    private enum Stage { PREPARE, APPROACH, RELOCATE, TAKEOFF, FLIGHT, LAND, WALK }
    private final Vector3i goal;
    private final long generation;
    private final boolean allowFlight;
    private final boolean routeCostMode;
    private final boolean injectedLegs;
    private boolean fly;
    private boolean routeSelected;
    private boolean flightRetryBlocked;
    private Vector3d flightStartPosition;
    /** A flight that landed short on safe support may start fresh legs from there, a bounded number of times. */
    private static final int MAX_RELAUNCHES = 3;
    private static final double RELAUNCH_MIN_PROGRESS = 16;
    private int relaunches;
    /** A takeoff that came straight back down can simply be tried again, a bounded number of times. */
    private static final int MAX_TAKEOFF_RETRIES = 2;
    private int takeoffRetries;
    /** The current preparation retries a takeoff from where the last one came straight down. */
    private boolean retryingTakeoff;
    private boolean relaunchSettling;
    private int relaunchSettleTicks;
    /** Where flight was last attempted or rejected; a stalled walk retries only from elsewhere. */
    private Vector3d lastLaunchAttempt;
    private double lastWalkingCost = Double.POSITIVE_INFINITY;
    /** Route selection found a walking route all the way to the goal; flight only won on cost. */
    private boolean completeWalkingRoute;
    private DStarLite.PathResult initialWalkingRoute;
    private Stage stage = Stage.PREPARE;
    private volatile Movement child;
    private volatile boolean stopped;
    private boolean takeoffForLanding;
    private LowAltitudeFlightPlan.PlanFuture lowPlan;
    private String lowFlightFailure;
    private volatile java.util.concurrent.CompletableFuture<InlandLaunchSearch.Result> relocation;
    private boolean relocationAttempted;
    private String originalDeploymentFailure;
    private Float relocatedYaw;
    private int relocationSettleTicks;
    private xin.bbtt.physics.PlayerInput waitingInput;

    /** No child owns the controls while preparation/planning runs. Sneak also brakes at ledges. */
    private void holdForPlanning(MovementSync sync) {
        sync.runIfNavigationRequestCurrent(generation, () -> {
            if (stopped || finished || child != null) return;
            sync.clearInput(); // Also discard a queued one-shot jump from the previous leg.
            waitingInput = new xin.bbtt.physics.PlayerInput(false, false, false, false,
                    false, sync.onGround.get(), false);
            sync.setInput(waitingInput);
        });
    }

    private void releasePlanningInput(MovementSync sync) {
        GroundedFlightStop.release(sync, waitingInput);
        waitingInput = null;
    }

    String lowFlightFailure() { return lowFlightFailure; }

    private boolean rejectLowFlight(String reason) {
        lowFlightFailure = reason;
        lastLaunchAttempt = new Vector3d(MovementSync.INSTANCE.position.get());
        MovementSync.INSTANCE.runIfNavigationRequestCurrent(generation, () ->
                MovementSync.getLogger().info("Travel: under-roof flight preparation failed: {}; falling back to walking", reason));
        return false;
    }

    /** Flight proximity is not arrival: the final ground leg must reach the requested elevation. */
    private boolean atSupportedGoal(MovementSync sync) {
        Vector3d position = sync.position.get();
        boolean supported = sync.onGround.get()
                || xin.bbtt.pathfinding.EnvironmentalTraversal.inWater(sync.getWorld(), position)
                || xin.bbtt.pathfinding.EnvironmentalTraversal.climbing(sync.getWorld(), position);
        return supported && !sync.isGliding()
                && Math.abs(position.x - (goal.x + .5)) < .5
                && Math.abs(position.z - (goal.z + .5)) < .5
                && Math.abs(position.y - goal.y) < 1;
    }

    private void abortTravel(MovementSync sync, String reason) {
        sync.runIfNavigationRequestCurrent(generation, () -> {
            MovementSync.getLogger().info("Travel: navigation aborted: {}", reason);
            sync.abandonNavigationRequest(generation, reason);
            releasePlanningInput(MovementSync.INSTANCE);
            finished = true;
        });
    }

    public TravelMovement(Vector3i goal, long generation, boolean allowFlight) {
        this(goal, generation, allowFlight, null,
                new xin.bbtt.flight.FlightContextBuilder().addStandard(), true);
    }

    public TravelMovement(Vector3i goal, long generation, boolean allowFlight,
                          xin.bbtt.flight.FlightContextBuilder builder) {
        this(goal, generation, allowFlight, null, builder, true);
    }

    public TravelMovement(Vector3i goal, long generation, boolean allowFlight,
                          xin.bbtt.flight.FlightContextBuilder builder,
                          DStarLite.PathResult initialWalkingRoute) {
        this(goal, generation, allowFlight, null, builder, true);
        this.initialWalkingRoute = initialWalkingRoute;
    }

    TravelMovement(Vector3i goal, long generation, boolean fly, Legs legs) {
        this(goal, generation, fly, legs,
                new xin.bbtt.flight.FlightContextBuilder().addStandard(), false);
    }

    TravelMovement(Vector3i goal, long generation, boolean fly, Legs legs,
                   xin.bbtt.flight.FlightContextBuilder builder) {
        this(goal, generation, fly, legs, builder, false);
    }

    TravelMovement(Vector3i goal, long generation, boolean allowFlight, Legs legs,
                   xin.bbtt.flight.FlightContextBuilder builder, boolean routeCostMode) {
        this.flightConfiguration = builder.build();
        this.goal = new Vector3i(goal);
        this.generation = generation;
        this.allowFlight = allowFlight;
        this.routeCostMode = routeCostMode;
        this.injectedLegs = legs != null;
        this.fly = allowFlight;
        this.legs = legs == null ? new Legs() {
            @Override public List<PathStep> plan(Vector3i destination) { return pathTo(destination); }
            @Override public double walkingCost(List<PathStep> path) { return lastWalkingCost; }
            @Override public double flightCost(Vector3i destination) {
                MovementSync sync = MovementSync.INSTANCE;
                boolean pluginFlight = hasPluginTakeoff();
                if (!pluginFlight && (!sync.hasEquippedElytra() || !hasFlightBudget()
                        || !sync.isGliding() && sync.countHotbarFireworks() == 0))
                    return Double.POSITIVE_INFINITY;
                Vector3d position = sync.position.get();
                double distance = Math.hypot(position.x - (destination.x + .5),
                        position.z - (destination.z + .5));
                // Convert predicted flight time to DStarLite's block-effort scale using
                // ordinary vanilla sprint speed; the estimate includes landing reserve.
                return xin.bbtt.physics.ElytraDurability.estimateFlightSeconds(distance)
                        * GROUND_EQUIVALENT_BLOCKS_PER_SECOND;
            }
            @Override public Movement walk(List<PathStep> path, Vector3i destination, boolean intermediate) {
                PathMovement movement = new PathMovement(path, -1, digs(path), destination, -1, generation)
                        .yieldingUnexpectedFalls().runningChildrenInline().limitingDigs(DIG_BLOCKS_PER_LEG);
                return intermediate ? movement.asIntermediateLeg(TravelMovement.this.goal) : movement;
            }
            @Override public xin.bbtt.inventory.InventoryManager.ElytraAction prepareFlight() {
                return VanillaGlideLifecycle.prepareFlight(MovementSync.INSTANCE);
            }
            @Override public boolean hasFlightBudget() {
                return VanillaGlideLifecycle.hasFlightBudget(MovementSync.INSTANCE, TravelMovement.this.goal);
            }
            @Override public Movement flight() {
                Vector3i destination = TravelMovement.this.goal;
                var snapshot = new xin.bbtt.flight.FlightContextBuilder()
                        .cruiseDamageFirst(flightConfiguration.cruiseDamageFirst());
                flightConfiguration.modes().forEach(snapshot::addMode);
                flightConfiguration.costs().forEach(snapshot::addCostTerm);
                flightConfiguration.damageRules().forEach(snapshot::addDamageRule);
                return new ElytraFlyMovement(new Vector3d(destination.x + 0.5, destination.y, destination.z + 0.5),
                        generation, snapshot);
            }
        } : legs;
    }

    public static boolean shouldFly(double distance, boolean elytra, boolean fireworks,
                                    boolean walk, boolean gliding) {
        return VanillaGlideLifecycle.shouldFly(distance, elytra, fireworks, walk, gliding);
    }

    public static boolean shouldFly(double distance, xin.bbtt.physics.ElytraDurability durability,
                                    boolean fireworks, boolean walk, boolean gliding) {
        return VanillaGlideLifecycle.shouldFly(distance, durability, fireworks, walk, gliding);
    }

    /** A 3x3 launch column reserves clear sky and lateral room for the climb. */
    public static boolean isOpen(World world, Vector3d feet) {
        for (int x = (int) Math.floor(feet.x - 1.5); x <= (int) Math.floor(feet.x + 1.5); x++) {
            for (int z = (int) Math.floor(feet.z - 1.5); z <= (int) Math.floor(feet.z + 1.5); z++) {
                if (!world.chunkLoaded(x >> 4, z >> 4)) return false;
            }
        }
        return !world.isBoxColliding(feet.x - 1.5, feet.y + 0.01, feet.z - 1.5,
                feet.x + 1.5, World.getMaxWorldY() + 1.0, feet.z + 1.5);
    }

    @Override
    public void init() { holdForPlanning(MovementSync.INSTANCE); }

    private boolean selectRouteByCost(MovementSync sync) {
        if (!routeCostMode || routeSelected) return false;
        DStarLite.PathResult initial = initialWalkingRoute;
        initialWalkingRoute = null;
        List<PathStep> walking = initial == null ? legs.plan(goal) : initial.path();
        if (stopped || finished || !sync.isNavigationRequestCurrent(generation)) return true;
        boolean completeWalking = initial == null
                ? !walking.isEmpty() && walking.get(walking.size() - 1).getNode().equals(new Node(goal))
                : initial.complete();
        double walkingCost = completeWalking
                ? initial == null ? legs.walkingCost(walking) : initial.cost()
                : Double.POSITIVE_INFINITY;
        double flightCost = allowFlight && !flightRetryBlocked
                ? candidateFlightCost() : Double.POSITIVE_INFINITY;
        if (!completeWalking && !Double.isFinite(flightCost) && allowFlight
                && !injectedLegs && lowFlightFailure == null) {
            String reason = !sync.hasEquippedElytra()
                    ? "equipment unavailable or unsafe"
                    : !legs.hasFlightBudget()
                    ? "insufficient flight equipment budget"
                    : "insufficient fireworks to start flight";
            rejectLowFlight(reason);
        }
        fly = Double.isFinite(flightCost) && flightCost < walkingCost;
        completeWalkingRoute = Double.isFinite(walkingCost);
        routeSelected = true;
        MovementSync.getLogger().info("Travel: route costs walking={}, flight={}; selected={}",
                walkingCost, flightCost, fly ? "flight" : "walking");
        if (fly) {
            if (injectedLegs) {
                startFlight();
                return true;
            }
            return false;
        }
        if (!walking.isEmpty()) {
            stage = Stage.WALK;
            startChild(legs.walk(walking, goal, false));
            return true;
        }
        abortTravel(sync, "no walking or flight route to destination");
        return true;
    }

    private double candidateFlightCost() {
        try {
            return legs.flightCost(goal);
        } catch (RuntimeException exception) {
            lowFlightFailure = "flight candidate preview failed: " + exception.getMessage();
            MovementSync.getLogger().warn("Travel: {}; treating flight as unavailable",
                    lowFlightFailure, exception);
            return Double.POSITIVE_INFINITY;
        }
    }

    /** Used by the command's synchronous first-route validation. */
    public boolean hasFiniteFlightCandidate() {
        return allowFlight && Double.isFinite(candidateFlightCost());
    }

    @Override
    public void onTick() {
        try {
            tickTravel();
        } catch (RuntimeException exception) {
            MovementSync.getLogger().error("Travel: route planning failed", exception);
            abortTravel(MovementSync.INSTANCE, "route planning failed: " + exception.getMessage());
        }
    }

    private void tickTravel() {
        // Not under the navigation lock: path planning and flight previews here can be slow,
        // and cancellation must not wait for them. Children guard their own writes.
        MovementSync movementSync = MovementSync.INSTANCE;
        if (stopped || finished || !movementSync.isNavigationRequestCurrent(generation)) return;
        Movement currentChild = child;
        if (currentChild != null) {
            releasePlanningInput(movementSync);
            if (currentChild instanceof PathMovement walk && stage == Stage.WALK
                    && (walk.waitingForRoute() && relaunchFromStalledWalk(movementSync)
                            || relaunchFromLongWalk(movementSync, walk))) {
                child = null;
                currentChild.onStop();
                return;
            }
            currentChild.onTick();
            if (!currentChild.isFinished()) return;
            child = null;
            currentChild.onStop();
            if (stopped || finished || !movementSync.isNavigationRequestCurrent(generation)) return;
            // A reserve return is a safe abort, not a new departure toward the original goal.
            // Never turn a returned lava crossing into an ocean walking search.
            if (currentChild instanceof ElytraFlyMovement flight && flight.completedPlannedReturn()) {
                // A safe return still failed the requested flight; retain an explicit outcome
                // before aborting, since the normal landed-flight fallback is bypassed.
                // Landing on the known site is a pause, not proof the goal is unreachable.
                if (relaunchAfterShortLanding(movementSync, true)) return;
                lowFlightFailure = "planned reserve return completed on known support";
                abortTravel(movementSync, lowFlightFailure);
                return;
            }
            if (currentChild instanceof ElytraFlyMovement flight && flight.completedAboveRoof()) {
                movementSync.runIfNavigationRequestCurrent(generation, () -> {
                    MovementSync.getLogger().info(LangManager.get("movementsync.command.goto.target_below_roof"));
                    movementSync.abandonNavigationRequest(generation, "target below roof is unreachable from roof landing");
                    releasePlanningInput(MovementSync.INSTANCE);
            finished = true;
                });
                return;
            }
            // Touching down within the flight's arrival radius but on the wrong block height
            // (a ledge beside the goal) is a short walk, not a failed navigation.
            if (currentChild instanceof ElytraFlyMovement flight
                    && flight.completion() == ElytraFlyMovement.Completion.FAILED
                    && !(movementSync.onGround.get() && Math.hypot(movementSync.position.get().x - (goal.x + .5),
                            movementSync.position.get().z - (goal.z + .5)) <= TAKEOFF_SEARCH_RADIUS)) {
                if (!relaunchAfterShortLanding(movementSync, false) && !retryFailedTakeoff(movementSync)
                        && !walkAfterFailedLeg(movementSync))
                    abortTravel(movementSync, "flight leg failed before destination arrival");
                return;
            }
            if (currentChild instanceof PathMovement path
                    && path.completion() == PathMovement.Completion.FAILED) {
                abortTravel(movementSync, "walking leg failed: " + path.failureReason());
                return;
            }
            if (currentChild instanceof PathMovement path
                    && path.completion() == PathMovement.Completion.DIG_LIMIT) {
                // A leg that dug its allowance has moved the body somewhere new: try flight from
                // there first, otherwise dig on with a fresh leg toward the goal.
                if (relaunchAfterDigging(movementSync)) return;
                List<PathStep> next = legs.plan(goal);
                if (stopped || finished || !movementSync.isNavigationRequestCurrent(generation)) return;
                if (next.size() > 1) {
                    MovementSync.getLogger().info("Travel: dig allowance spent at {}; digging on", movementSync.position.get());
                    stage = Stage.WALK;
                    startChild(legs.walk(next, goal, false));
                } else abortTravel(movementSync, "digging route exhausted");
                return;
            }
            if (currentChild instanceof PathMovement path
                    && path.completion() == PathMovement.Completion.UNEXPECTED_FALL) {
                stage = Stage.PREPARE;
            } else if (stage == Stage.WALK) {
                if (atSupportedGoal(movementSync)) {
                    movementSync.runIfNavigationRequestCurrent(generation, () -> {
                        movementSync.setActiveGoal(null);
                        releasePlanningInput(MovementSync.INSTANCE);
            finished = true;
                    });
                } else abortTravel(movementSync, "walking leg ended before supported 3D arrival");
                return;
            }
            holdForPlanning(movementSync);
            if (stage == Stage.TAKEOFF) {
                if (takeoffForLanding) {
                    stage = Stage.LAND;
                    startChild(extendedLanding());
                } else beginFlight(legs.flight());
                return;
            }
            if (stage == Stage.RELOCATE) {
                stage = Stage.PREPARE;
                relocationSettleTicks = 0;
                return; // Brake to an observed stop before taking a fresh full proof.
            }
            if (stage == Stage.APPROACH && isOpen(movementSync.getWorld(), movementSync.position.get())) {
                startFlight();
                return;
            }
            if (routeCostMode && stage == Stage.FLIGHT
                    && !atSupportedGoal(movementSync)) {
                Vector3d start = flightStartPosition;
                Vector3d now = movementSync.position.get();
                // A failed deployment must not immediately win the same unchanged comparison.
                flightRetryBlocked = start != null
                        && Math.hypot(now.x - start.x, now.z - start.z) < 4;
                routeSelected = false;
                fly = false;
                stage = Stage.PREPARE;
            }
            if (currentChild instanceof ElytraFlyMovement && !atSupportedGoal(movementSync)
                    && xin.bbtt.listeners.RegistryDataListener.hasCeiling()
                    && !isOpen(movementSync.getWorld(), movementSync.position.get())
                    && movementSync.countHotbarFireworks() == 0) {
                rejectLowFlight("insufficient fireworks to continue; landed on known support");
            }
            if (stage != Stage.PREPARE) stage = Stage.LAND;
        }
        if (relaunchSettling) {
            holdForPlanning(movementSync);
            // A body that touched down and slid off its ledge is falling, not gliding: a launch
            // proof made in the air fails at once and would spend the next relaunch too.
            boolean falling = !movementSync.onGround.get() && !movementSync.isGliding()
                    && movementSync.velocity.get().y < 0
                    && !xin.bbtt.pathfinding.EnvironmentalTraversal.inWater(movementSync.getWorld(), movementSync.position.get())
                    && !xin.bbtt.pathfinding.EnvironmentalTraversal.climbing(movementSync.getWorld(), movementSync.position.get());
            if (falling || (movementSync.onGround.get() || movementSync.isGliding())
                    && !GroundedFlightStop.stopped(movementSync)) {
                if (++relaunchSettleTicks > 100)
                    abortTravel(movementSync, "flight leg failed before destination arrival");
                return; // The fresh launch proof starts from an observed stop.
            }
            relaunchSettling = false;
        }
        holdForPlanning(movementSync);
        boolean environmental = xin.bbtt.pathfinding.EnvironmentalTraversal.inWater(
                movementSync.getWorld(), movementSync.position.get())
                || xin.bbtt.pathfinding.EnvironmentalTraversal.climbing(
                        movementSync.getWorld(), movementSync.position.get());
        if (stage == Stage.PREPARE && (movementSync.onGround.get() || environmental)
                && selectRouteByCost(movementSync)) return;
        boolean belowRoof = xin.bbtt.listeners.RegistryDataListener.hasCeiling()
                && !isOpen(movementSync.getWorld(), movementSync.position.get());
        if ((belowRoof || relocationAttempted) && stage == Stage.PREPARE) {
            if (fly && !environmental && prepareLowFlight(movementSync)) return;
            stage = Stage.LAND;
            if (!movementSync.onGround.get() && !environmental) {
                startChild(extendedLanding());
                return;
            }
        }
        if (!belowRoof && !flightConfiguration.isLegacy()) {
            // Still compare the real vanilla preview when plugins are registered. If all
            // plugins decline transitions, retain legacy preparation/approach behavior.
            if (hasPluginTransition()) {
                if (tickExtended(movementSync, environmental)) return;
            } else if (stage == Stage.PREPARE && (fly || !movementSync.onGround.get())
                    && startTransition(xin.bbtt.flight.FlightTransitions.Kind.TAKEOFF, !fly)) return;
        }
        if (stage == Stage.PREPARE) {
            if (fly && movementSync.isGliding()) {
                if (belowRoof) {
                    stage = Stage.LAND;
                    startChild(extendedLanding());
                    return;
                }
                startFlight();
                return;
            }
            if (!movementSync.onGround.get() && !environmental) {
                if (VanillaGlideLifecycle.eligibleForAirborneTakeoff(movementSync)) {
                    boolean cruise = fly && !belowRoof && legs.hasFlightBudget();
                    ElytraFlyMovement flight = new ElytraFlyMovement(
                            new Vector3d(goal.x + 0.5, goal.y, goal.z + 0.5), generation);
                    MovementSync.getLogger().info("Travel: airborne takeoff, cruise={}", cruise);
                    beginFlight(cruise ? flight : flight.forSafeLanding());
                }
                return;
            }
            if (fly && !environmental && isOpen(movementSync.getWorld(), movementSync.position.get())) {
                startFlight();
                return;
            }
            if (fly && !environmental && approachTakeoff()) return;
            if (stopped || finished || !movementSync.isNavigationRequestCurrent(generation)) return;
            stage = Stage.LAND;
        }
        if (stage == Stage.LAND && !environmental && movementSync.onGround.get()
                && ElytraFlyMovement.hazardousGroundHandoff(movementSync)
                && (movementSync.isGliding() || movementSync.velocity.get().x != 0
                    || movementSync.velocity.get().z != 0)
                && !GroundedFlightStop.stopped(movementSync)) {
            // Keep flight control alive while metadata still selects glide physics.
            if (movementSync.isGliding()) startChild(extendedLanding());
            return;
        }
        if (stage == Stage.LAND && (ElytraFlyMovement.touchingWater()
                || (movementSync.onGround.get() || environmental) && !movementSync.isGliding())) {
            stage = Stage.WALK;
            List<PathStep> path = legs.plan(goal);
            if (stopped || finished || !movementSync.isNavigationRequestCurrent(generation)) return;
            if (path.isEmpty()) {
                movementSync.runIfNavigationRequestCurrent(generation, () -> {
                    MovementSync.getLogger().info(LangManager.get("movementsync.command.goto.no_path", goal.x, goal.y, goal.z));
                    movementSync.abandonNavigationRequest(generation, "no walking path to destination");
                    releasePlanningInput(MovementSync.INSTANCE);
            finished = true;
                });
                return;
            }
            startChild(legs.walk(path, goal, false));
        }
    }

    /** Planning never owns navigation locks; publication rechecks the owning generation. */
    private boolean prepareLowFlight(MovementSync sync) {
        // A walking interruption must not retry a rejected edge launch in this request.
        if (lowFlightFailure != null) return false;
        holdForPlanning(sync);
        if (relocation != null) {
            if (!relocation.isDone()) return true;
            var candidate = relocation.isCancelled() ? null : relocation.getNow(null);
            relocation = null;
            if (candidate == null || candidate.origin().distanceSquared(sync.position.get()) > .25)
                return rejectLowFlight(originalDeploymentFailure);
            if (stopped || finished || !sync.isNavigationRequestCurrent(generation)) return true;
            relocatedYaw = candidate.yaw();
            if (candidate.path().size() <= 1) {
                relocationSettleTicks = 0;
                return true;
            }
            stage = Stage.RELOCATE;
            startChild(legs.walk(candidate.path(), candidate.destination(), true));
            return true;
        }
        if (relocatedYaw != null && !GroundedFlightStop.stopped(sync)) {
            if (++relocationSettleTicks > 100) return rejectLowFlight(originalDeploymentFailure);
            return true;
        }
        if (flightConfiguration.modes().stream().noneMatch(mode -> mode instanceof xin.bbtt.flight.VanillaGlideMode))
            return rejectLowFlight("vanilla glide mode disabled");
        if (!LowAltitudeFlightPlan.admissible(sync.position.get(), new Vector3d(goal.x + .5, goal.y, goal.z + .5)))
            return rejectLowFlight("invalid route coordinates");
        var equipment = legs.prepareFlight();
        if (equipment == xin.bbtt.inventory.InventoryManager.ElytraAction.WAITING) return true;
        if (equipment == xin.bbtt.inventory.InventoryManager.ElytraAction.LAND || !sync.hasEquippedElytra())
            return rejectLowFlight("equipment unavailable or unsafe");
        if (!legs.hasFlightBudget()) return rejectLowFlight("insufficient flight equipment budget");
        if (lowPlan == null) {
            if (relocatedYaw != null) {
                lowPlan = LowAltitudeFlightPlan.travelHeading(sync.getWorld(),
                        new xin.bbtt.physics.PhysicsState(sync.position.get(), sync.velocity.get(), sync.onGround.get(), sync.fallDistance.get()),
                        new Vector3d(goal.x + .5, goal.y, goal.z + .5), sync.getMovementParameters(),
                        new xin.bbtt.physics.HazardRecovery.Context(sync.inventoryManager.getHotbarFireworkFlightDurations(),
                                0, sync.hasAttachedFirework(), sync.getLandingMemory()), relocatedYaw,
                        retryingTakeoff);
                return true;
            }
            lowPlan = LowAltitudeFlightPlan.travel(sync.getWorld(),
                    new xin.bbtt.physics.PhysicsState(sync.position.get(), sync.velocity.get(), sync.onGround.get(), sync.fallDistance.get()),
                    new Vector3d(goal.x + .5, goal.y, goal.z + .5), sync.getMovementParameters(), sync.isGliding(),
                    new xin.bbtt.physics.HazardRecovery.Context(sync.inventoryManager.getHotbarFireworkFlightDurations(),
                            0, sync.hasAttachedFirework(), sync.getLandingMemory()),
                    // A retried takeoff must not repeat a deployment without launch controls:
                    // without them it rejects here and the relocation search looks for a launch.
                    retryingTakeoff);
            return true;
        }
        if (!lowPlan.isDone()) return true;
        var result = lowPlan.getNow(null);
        var status = lowPlan.status();
        var detail = lowPlan.detail();
        lowPlan = null;
        if (result == null) {
            String reason = detail == null ? lowPlanFailure(status) : detail;
            if (status == LowAltitudeFlightPlan.Status.DEPLOYMENT_REJECTED && !relocationAttempted
                    && sync.onGround.get() && !sync.isGliding()) {
                relocationAttempted = true;
                originalDeploymentFailure = reason;
                relocation = InlandLaunchSearch.submit(sync.getWorld(), sync.position.get(),
                        new Vector3d(goal.x + .5, goal.y, goal.z + .5), sync.getMovementParameters(),
                        new xin.bbtt.physics.HazardRecovery.Context(sync.inventoryManager.getHotbarFireworkFlightDurations(),
                                0, sync.hasAttachedFirework(), sync.getLandingMemory()), legs::plan);
                if (stopped || finished || !sync.isNavigationRequestCurrent(generation)) relocation.cancel(true);
                return true;
            }
            return rejectLowFlight(originalDeploymentFailure == null ? reason : originalDeploymentFailure);
        }
        if (result.origin().distanceSquared(sync.position.get()) > .25)
            return rejectLowFlight("launch position changed during planning");
        if (!LowAltitudeFlightPlan.usableLaunch(sync.getWorld(),
                new xin.bbtt.physics.PhysicsState(sync.position.get(), sync.velocity.get(), sync.onGround.get(), sync.fallDistance.get()),
                new Vector3d(goal.x + .5, goal.y, goal.z + .5), sync.getMovementParameters(),
                new xin.bbtt.physics.HazardRecovery.Context(sync.inventoryManager.getHotbarFireworkFlightDurations(),
                        0, sync.hasAttachedFirework(), sync.getLandingMemory()), result, status)) {
            String reason = "insufficient known-landing return reserve";
            if (!relocationAttempted && sync.onGround.get() && !sync.isGliding()
                    && sync.countHotbarFireworks() > 0) {
                relocationAttempted = true;
                originalDeploymentFailure = reason;
                relocation = InlandLaunchSearch.submit(sync.getWorld(), sync.position.get(),
                        new Vector3d(goal.x + .5, goal.y, goal.z + .5), sync.getMovementParameters(),
                        new xin.bbtt.physics.HazardRecovery.Context(sync.inventoryManager.getHotbarFireworkFlightDurations(),
                                0, sync.hasAttachedFirework(), sync.getLandingMemory()), legs::plan);
                if (stopped || finished || !sync.isNavigationRequestCurrent(generation)) relocation.cancel(true);
                return true;
            }
            return rejectLowFlight(originalDeploymentFailure == null ? reason : originalDeploymentFailure);
        }
        if (result.destination().distanceSquared(new Vector3d(goal.x + .5, goal.y, goal.z + .5)) > .01)
            return rejectLowFlight("route destination changed");
        sync.runIfNavigationRequestCurrent(generation, () -> {
            if (stopped || finished) return;
            var movement = legs.flight();
            if (!(movement instanceof ElytraFlyMovement flight)) return;
            flight.withLowAltitudePlan(result);
            beginFlight(flight);
        });
        return child != null;
    }

    static String lowPlanFailure(LowAltitudeFlightPlan.Status status) {
        return switch (status) {
            case DEPLOYMENT_REJECTED -> "deployment blocked or unsafe";
            case NO_CORRIDOR -> "no safe corridor within geometric search budget";
            case INVALID_COORDINATES -> "invalid route coordinates";
            case BUSY -> "flight planner busy";
            case CANCELLED -> "flight planning cancelled";
            case FAILED -> "flight planner failed";
            default -> "flight planner returned no route (" + status + ")";
        };
    }

    /** Returns false to hand this tick to the vanilla preparation below. */
    private boolean tickExtended(MovementSync sync, boolean environmental) {
        boolean supported = sync.onGround.get() || environmental;
        if (stage == Stage.PREPARE) {
            if ((fly || !supported) && startTransition(xin.bbtt.flight.FlightTransitions.Kind.TAKEOFF, !fly)) return true;
            // The vanilla preview needs open sky here. With no winner, an equipped elytra still
            // gets the vanilla walk to an open launch spot instead of walking the whole route.
            if (fly && supported && !environmental && sync.hasEquippedElytra()) return false;
            stage = Stage.LAND;
        }
        if (stage == Stage.LAND && !supported) {
            if (!startTransition(xin.bbtt.flight.FlightTransitions.Kind.LANDING, true)) {
                // No transition is not permission to disable flight: retain mode-owned airborne control.
                stage = Stage.LAND;
                startChild(extendedLanding());
            }
            return true;
        }
        if (stage == Stage.LAND && supported) {
            if (!environmental && ElytraFlyMovement.hazardousGroundHandoff(sync)
                    && !GroundedFlightStop.stopped(sync)) {
                if (sync.isGliding()) startChild(extendedLanding());
                return true;
            }
            stage = Stage.WALK;
            List<PathStep> path = legs.plan(goal);
            if (stopped || finished || !sync.isNavigationRequestCurrent(generation)) return true;
            if (path.isEmpty()) {
                sync.abandonNavigationRequest(generation, "no walking path to destination");
                releasePlanningInput(MovementSync.INSTANCE);
            finished = true;
            } else startChild(legs.walk(path, goal, false));
        }
        return true;
    }

    private Movement extendedLanding() {
        Movement movement = legs.flight();
        return movement instanceof ElytraFlyMovement flight ? flight.forSafeLanding() : movement;
    }

    private boolean hasPluginTakeoff() {
        var context = transitionContext(false);
        for (var mode : flightConfiguration.modes()) {
            if (mode instanceof xin.bbtt.flight.VanillaGlideMode) continue;
            var configuration = new xin.bbtt.flight.FlightConfiguration(List.of(mode),
                    flightConfiguration.costs(), flightConfiguration.damageRules(),
                    flightConfiguration.cruiseDamageFirst());
            if (xin.bbtt.flight.FlightTransitions.select(configuration, context,
                    xin.bbtt.flight.FlightTransitions.Kind.TAKEOFF) != null) return true;
        }
        return false;
    }

    private boolean hasPluginTransition() {
        var context = transitionContext(!fly);
        for (var mode : flightConfiguration.modes()) {
            if (mode instanceof xin.bbtt.flight.VanillaGlideMode || !mode.isAvailable(context)) continue;
            if (mode.previewTakeoff(context) != null || mode.previewLanding(context) != null) return true;
        }
        return false;
    }

    private xin.bbtt.flight.FlightContext transitionContext(boolean emergency) {
        MovementSync sync = MovementSync.INSTANCE;
        var inventory = new java.util.HashMap<String, Integer>();
        var stacks = sync.inventoryManager.getInventory();
        if (stacks != null) for (var stack : stacks) {
            if (stack == null) continue;
            var item = xin.bbtt.inventory.ItemRegistry.Instance.getItem(stack.getId());
            if (item != null) inventory.merge("minecraft:" + item.getName(), stack.getAmount(), Integer::sum);
        }
        return new xin.bbtt.flight.FlightContext(sync.getWorld(),
                new xin.bbtt.physics.PhysicsState(sync.position.get(), sync.velocity.get(),
                        sync.onGround.get(), sync.fallDistance.get()), sync.getMovementParameters(),
                xin.bbtt.physics.DamageParameters.fromPlayer(sync.inventoryManager,
                        sync.getMovementParameterState().effectsSnapshot()),
                sync.getMovementParameterState().health(), new Vector3d(goal.x + .5, goal.y, goal.z + .5),
                sync.yaw.get(), sync.pitch.get(), sync.countHotbarFireworks(), sync.hasAttachedFirework(),
                ElytraFlyMovement.DEFAULT_ARRIVAL_RADIUS, emergency, inventory);
    }

    private boolean startTransition(xin.bbtt.flight.FlightTransitions.Kind kind, boolean emergency) {
        var context = transitionContext(emergency);
        var selected = xin.bbtt.flight.FlightTransitions.select(flightConfiguration, context, kind);
        if (selected == null) return false;
        takeoffForLanding = emergency || selected.mode() instanceof xin.bbtt.flight.VanillaGlideMode
                && !MovementSync.INSTANCE.onGround.get() && !legs.hasFlightBudget();
        stage = kind == xin.bbtt.flight.FlightTransitions.Kind.TAKEOFF ? Stage.TAKEOFF : Stage.LAND;
        startChild(selected.movement());
        return true;
    }

    /**
     * A flight, or the planned return ending it, that came down measurably
     * closer to the goal than the leg's launch has not shown that the goal is unreachable: start
     * a fresh, fully proven leg from there instead of abandoning the request. A failed takeoff
     * or a return to the leg's own launch support still aborts.
     */
    private boolean relaunchAfterShortLanding(MovementSync sync, boolean returned) {
        Vector3d start = flightStartPosition, now = sync.position.get();
        if (!routeCostMode || !allowFlight || relaunches >= MAX_RELAUNCHES || start == null) return false;
        // Glide metadata may still be set at touchdown, or clear before it: the relaunch waits
        // for an observed stop on the ground, and an airborne body first gets a safe landing.
        // Progress toward the goal, not displacement: a return to the leg's own launch support
        // has learned nothing new, and relaunching from it would repeat the same leg.
        double gx = goal.x + .5, gz = goal.z + .5;
        if (Math.hypot(gx - start.x, gz - start.z) - Math.hypot(gx - now.x, gz - now.z)
                < RELAUNCH_MIN_PROGRESS) return false;
        if (sync.countHotbarFireworks() == 0) return false;
        MovementSync.getLogger().info("Travel: flight {} at {}, {} blocks nearer the goal; relaunching ({}/{})",
                returned ? "returned to known support" : "landed short", now,
                Math.round(Math.hypot(gx - start.x, gz - start.z) - Math.hypot(gx - now.x, gz - now.z)),
                relaunches + 1, MAX_RELAUNCHES);
        restartFlightPreparation(sync);
        return true;
    }

    /**
     * A flight leg that came back down without getting anywhere (the rocket was not lit in time
     * after deployment, say) is a failed takeoff, not evidence against the route: the bounded
     * retry starts a fresh launch from where the body stopped. It keeps the relaunch budget.
     */
    private boolean retryFailedTakeoff(MovementSync sync) {
        Vector3d start = flightStartPosition, now = sync.position.get();
        if (!routeCostMode || !allowFlight || start == null || takeoffRetries >= MAX_TAKEOFF_RETRIES) return false;
        if (Math.hypot(now.x - start.x, now.z - start.z) >= RELAUNCH_MIN_PROGRESS) return false;
        if (sync.countHotbarFireworks() == 0) return false;
        takeoffRetries++;
        MovementSync.getLogger().info("Travel: takeoff failed at {}; retrying the launch ({}/{})",
                now, takeoffRetries, MAX_TAKEOFF_RETRIES);
        restartFlightPreparation(sync);
        retryingTakeoff = true;
        relaunches--; // A retried takeoff is not a relaunch from a new landing.
        return true;
    }

    /**
     * A leg that came down on the ground without progress (a takeoff that never got the rocket
     * lit, say) has not made the goal unreachable when route selection also found a complete
     * walking route: flight only won the cost comparison. Walk, as the comparison's runner-up.
     */
    private boolean walkAfterFailedLeg(MovementSync sync) {
        if (!routeCostMode || !completeWalkingRoute || !sync.onGround.get()) return false;
        MovementSync.getLogger().info("Travel: flight leg made no progress at {}; walking the complete walking route instead",
                sync.position.get());
        lastLaunchAttempt = new Vector3d(sync.position.get());
        fly = false;
        stage = Stage.LAND;
        return true;
    }

    static final double WALK_RELAUNCH_DISTANCE = 24;
    static final double WALK_RELAUNCH_MIN_GOAL_DISTANCE = 48;

    /**
     * A long fallback walk after flight preparation failed under a cramped ceiling should
     * retry flight once the bot has walked out into new terrain far from the goal, instead
     * of trudging hundreds of blocks on foot.
     */
    private boolean relaunchFromLongWalk(MovementSync sync, PathMovement walk) {
        Vector3d now = sync.position.get(), last = lastLaunchAttempt;
        if (!routeCostMode || !allowFlight || relaunches >= MAX_RELAUNCHES) return false;
        if (lowFlightFailure == null || last == null || walk.hasInlineChild()) return false;
        if (Math.hypot(now.x - last.x, now.z - last.z) < WALK_RELAUNCH_DISTANCE) return false;
        if (Math.hypot(goal.x + .5 - now.x, goal.z + .5 - now.z) <= WALK_RELAUNCH_MIN_GOAL_DISTANCE)
            return false;
        if (!sync.onGround.get() || sync.isGliding() || Math.abs(sync.velocity.get().y) >= .1) return false;
        if (!xin.bbtt.physics.FlightHazards.safeLanding(sync.getWorld(), now)) return false;
        if (!sync.hasEquippedElytra() || sync.countHotbarFireworks() == 0 || !legs.hasFlightBudget())
            return false;
        MovementSync.getLogger().info("Travel: fallback walk reached {}; retrying flight ({}/{})",
                now, relaunches + 1, MAX_RELAUNCHES);
        restartFlightPreparation(sync);
        return true;
    }

    /**
     * A walking fallback that has run out of route, standing still on safe support away from
     * where flight last failed, is the next chance to take off: try a fresh launch proof here.
     */
    private boolean relaunchFromStalledWalk(MovementSync sync) {
        Vector3d now = sync.position.get(), last = lastLaunchAttempt;
        if (!routeCostMode || !allowFlight || relaunches >= MAX_RELAUNCHES) return false;
        if (flightStartPosition == null && lowFlightFailure == null) return false;
        if (last != null && Math.hypot(now.x - last.x, now.z - last.z) < RELAUNCH_MIN_PROGRESS) return false;
        if (!GroundedFlightStop.stopped(sync) || !sync.hasEquippedElytra()
                || sync.countHotbarFireworks() == 0) return false;
        MovementSync.getLogger().info("Travel: walking found no route at {}; retrying flight ({}/{})",
                now, relaunches + 1, MAX_RELAUNCHES);
        restartFlightPreparation(sync);
        return true;
    }

    private void restartFlightPreparation(MovementSync sync) {
        relaunches++;
        retryingTakeoff = false;
        lastLaunchAttempt = new Vector3d(sync.position.get());
        stage = Stage.PREPARE;
        routeSelected = true;
        fly = allowFlight;
        flightRetryBlocked = false;
        takeoffForLanding = false;
        lowFlightFailure = null;
        relocationAttempted = false;
        relocatedYaw = null;
        originalDeploymentFailure = null;
        relocationSettleTicks = 0;
        relaunchSettling = true;
        relaunchSettleTicks = 0;
        holdForPlanning(sync);
    }

    private void startFlight() {
        MovementSync sync = MovementSync.INSTANCE;
        if (!sync.isGliding()) {
            var preparation = legs.prepareFlight();
            if (preparation == xin.bbtt.inventory.InventoryManager.ElytraAction.WAITING) {
                stage = Stage.PREPARE;
                return;
            }
            if (preparation == xin.bbtt.inventory.InventoryManager.ElytraAction.LAND || !legs.hasFlightBudget()) {
                stage = Stage.LAND;
                return;
            }
        }
        MovementSync.getLogger().info("Travel: flight to {}", goal);
        beginFlight(legs.flight());
    }

    private void beginFlight(Movement movement) {
        flightStartPosition = new Vector3d(MovementSync.INSTANCE.position.get());
        stage = Stage.FLIGHT;
        startChild(movement);
    }

    private void startChild(Movement movement) {
        MovementSync.INSTANCE.runIfNavigationRequestCurrent(generation, () -> {
            if (stopped || finished) return;
            // Even the final walking leg is subordinate: only this owner may clear
            // the static goal, after observing supported, non-gliding 3D arrival.
            if (movement instanceof PathMovement path) path.asIntermediateLeg(goal);
            child = movement;
            child.init();
        });
    }

    private List<PathStep> pathTo(Vector3i destination) {
        Vector3d position = MovementSync.INSTANCE.position.get();
        Node start = new Node((int) Math.floor(position.x), StandablePositionResolver.nodeY(position.y), (int) Math.floor(position.z));
        Node target = new Node(destination.x, destination.y, destination.z);
        int walkingBudget = walkingSearchBudget(destination, goal);
        DStarLite.PathResult result = new DStarLite(start, target, MovementSync.INSTANCE.getWorld()).findRoute(walkingBudget);
        if (destination.equals(goal) && needsDigFallback(start, target, result) && digFallback()) {
            // Enclosed by walls and lava, a ledge has no walking route at all: dig out. DIG edges
            // cost 100 more per opening, so this search still prefers any route that needs none.
            DStarLite.PathResult dug = new DStarLite(start, target,
                    new xin.bbtt.pathfinding.DefaultPathfindingContext(MovementSync.INSTANCE.getWorld(), true))
                    .findRoute(DIG_SEARCH_BUDGET);
            if (dug.complete() || dug.path().size() > result.path().size()) {
                MovementSync.getLogger().info("Travel: no walking route from {}; digging route complete={} steps={} digs={}",
                        start, dug.complete(), dug.path().size(), dug.path().stream()
                                .filter(step -> step.getType() == xin.bbtt.pathfinding.BuiltinMovementType.DIG).count());
                result = dug;
            }
        }
        List<PathStep> path = result.path();
        boolean complete = result.complete();
        int cut = digCutoff(path);
        if (cut < path.size()) {
            // Digging is a way out of an enclosure, not a tunnel to the goal: walk to the last
            // allowed opening; a stalled walk relaunches from there.
            path = List.copyOf(path.subList(0, cut));
            complete = false;
        }
        lastWalkingCost = complete ? result.cost() : Double.POSITIVE_INFINITY;
        return path;
    }

    private static final int GOAL_WALK_SEARCH_BUDGET = 5000;
    private static final int RELOCATION_WALK_SEARCH_BUDGET = 400;
    private static final int DIG_SEARCH_BUDGET = 20000;

    static int walkingSearchBudget(Vector3i destination, Vector3i goal) {
        return destination.equals(goal) ? GOAL_WALK_SEARCH_BUDGET : RELOCATION_WALK_SEARCH_BUDGET;
    }
    /** Blocks one walking leg may break (about a dozen body-high openings) before flight is reconsidered. */
    static final int DIG_BLOCKS_PER_LEG = 24;

    /** After a digging leg: a fresh launch attempt from the new position, within the relaunch budget. */
    private boolean relaunchAfterDigging(MovementSync sync) {
        Vector3d now = sync.position.get(), last = lastLaunchAttempt;
        if (!routeCostMode || !allowFlight || relaunches >= MAX_RELAUNCHES) return false;
        if (last != null && Math.hypot(now.x - last.x, now.z - last.z) < RELAUNCH_MIN_PROGRESS) return false;
        if (!sync.hasEquippedElytra() || sync.countHotbarFireworks() == 0) return false;
        MovementSync.getLogger().info("Travel: dug through to {}; retrying flight ({}/{})",
                now, relaunches + 1, MAX_RELAUNCHES);
        restartFlightPreparation(sync);
        return true;
    }
    static final int MAX_DIG_STEPS = 12;

    /** The path length up to (excluding) its first dig step beyond {@link #MAX_DIG_STEPS}. */
    static int digCutoff(List<PathStep> path) {
        int digs = 0;
        for (int i = 0; i < path.size(); i++)
            if (path.get(i).getType() == xin.bbtt.pathfinding.BuiltinMovementType.DIG && ++digs > MAX_DIG_STEPS) return i;
        return path.size();
    }

    /** Digging is a way out once flight has been tried here, not a route choice made up front. */
    private boolean digFallback() {
        return routeCostMode && (lowFlightFailure != null || flightStartPosition != null);
    }

    /** Only run the expensive digging search when plain walking is actually blocked or enclosed,
     * not when a budget-capped search toward a distant goal already advances far on foot. */
    static boolean needsDigFallback(Node start, Node target, DStarLite.PathResult result) {
        if (result == null || result.complete()) return false;
        if (result.path().size() <= 1) return true;
        if (result.diagnostics() != null
                && result.diagnostics().termination() == DStarLite.Termination.EXHAUSTED) return true;
        Node end = result.path().get(result.path().size() - 1).getNode();
        double startDist = Math.hypot(target.x - start.x, target.z - start.z);
        double endDist = Math.hypot(target.x - end.x, target.z - end.z);
        double moved = Math.hypot(end.x - start.x, end.z - start.z);
        return startDist - endDist < RELAUNCH_MIN_PROGRESS || moved < RELAUNCH_MIN_PROGRESS;
    }

    private static boolean digs(List<PathStep> path) {
        return path.stream().anyMatch(step -> step.getType() == xin.bbtt.pathfinding.BuiltinMovementType.DIG);
    }

    private boolean approachTakeoff() {
        MovementSync movementSync = MovementSync.INSTANCE;
        World world = movementSync.getWorld();
        Vector3d position = new Vector3d(movementSync.position.get());
        List<Vector3i> candidates = new ArrayList<>();
        int originX = (int) Math.floor(position.x);
        int originY = StandablePositionResolver.nodeY(position.y);
        int originZ = (int) Math.floor(position.z);
        // Bounded local search; unloaded chunks are never assumed to be empty sky.
        for (int x = originX - TAKEOFF_SEARCH_RADIUS; x <= originX + TAKEOFF_SEARCH_RADIUS; x++) {
            for (int z = originZ - TAKEOFF_SEARCH_RADIUS; z <= originZ + TAKEOFF_SEARCH_RADIUS; z++) {
                if (!world.chunkLoaded(x >> 4, z >> 4)) continue;
                for (int y = originY - 1; y <= originY + 1; y++) {
                    candidates.add(new Vector3i(x, y, z));
                }
            }
        }
        MovementSync.getLogger().info("Travel: checking {} takeoff candidates", candidates.size());
        candidates.sort(Comparator.comparingDouble(candidate -> position.distanceSquared(
                candidate.x + 0.5, candidate.y, candidate.z + 0.5)));
        int pathAttempts = 0;
        for (Vector3i candidate : candidates) {
            if (stopped || finished || !movementSync.isNavigationRequestCurrent(generation)) return false;
            var feet = StandablePositionResolver.feetY(world, candidate.x, candidate.y, candidate.z);
            if (feet.isEmpty() || !isOpen(world, new Vector3d(candidate.x + 0.5, feet.getAsDouble(), candidate.z + 0.5))) continue;
            // Path arrival permits a half-block offset; reserve that margin around the launch column.
            if (world.isBoxColliding(candidate.x - 1.5, feet.getAsDouble() + 0.01, candidate.z - 1.5,
                    candidate.x + 2.5, World.getMaxWorldY() + 1.0, candidate.z + 2.5)) continue;
            MovementSync.getLogger().info("Travel: planning takeoff approach to {}", candidate);
            // Each search expands up to 5000 nodes, so also bound total planning work.
            if (pathAttempts++ >= MAX_TAKEOFF_PATH_ATTEMPTS) return false;
            List<PathStep> path = legs.plan(candidate);
            if (stopped || finished || !movementSync.isNavigationRequestCurrent(generation)) return false;
            if (path.size() <= 1 || !path.get(path.size() - 1).getNode().equals(new Node(candidate.x, candidate.y, candidate.z))) continue;
            stage = Stage.APPROACH;
            startChild(legs.walk(path, candidate, true));
            return true;
        }
        return false;
    }

    public void requestRepath() {
        if (child instanceof PathMovement path) path.requestRepath();
    }

    public void requestRepath(int x, int y, int z) {
        if (child instanceof PathMovement path) path.requestRepath(x, y, z);
    }

    @Override
    public long getTime() { return -1; }

    @Override
    public void onStop() {
        stopped = true;
        finished = true;
        if (lowPlan != null) lowPlan.cancel(false);
        var search = relocation;
        if (search != null) search.cancel(true);
        Movement currentChild = child;
        child = null;
        if (currentChild != null) currentChild.onStop();
        releasePlanningInput(MovementSync.INSTANCE);
    }
}
