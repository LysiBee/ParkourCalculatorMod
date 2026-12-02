package de.legoshi.parkourcalc.core.autosolver;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ForkJoinPool;
import java.util.concurrent.RecursiveAction;
import java.util.concurrent.atomic.AtomicBoolean;

public final class TickSearch {

    public interface Progress {
        void report(int cycle, int tick, int routes, long expanded);
    }

    public interface FrontierSink {
        void publish(List<SolverState> states, int tick);
    }

    public static final class Config {
        public int beam = 320;
        public int maxTicks = 320;
        public int yawCandidates = 8;
        public int extraGoalTicks = 12;
        public int topRoutes = 5;
        public long deadlineNanos = 0L;
        public Progress progress;
        public FrontierSink frontierSink;
    }

    public static final class Result {
        public final List<Route> routes = new ArrayList<Route>();
        public int ticks;
        public long expanded;
        public int deepestTick;
    }

    private static final int[] DIRS = new int[] {
            InputMask.W, InputMask.W | InputMask.A, InputMask.W | InputMask.D,
            InputMask.A, InputMask.D, InputMask.S, InputMask.S | InputMask.A,
            InputMask.S | InputMask.D, 0
    };
    private static final int[] GROUND_MASKS = new int[DIRS.length * 8];
    private static final int[] SPRINT_GROUND_MASKS = new int[DIRS.length * 4];
    private static final int[] AIR_MASKS = new int[DIRS.length * 4];

    static {
        int i = 0;
        for (int dir : DIRS) {
            for (int s = 0; s < 2; s++) {
                for (int j = 0; j < 2; j++) {
                    for (int sn = 0; sn < 2; sn++) {
                        GROUND_MASKS[i++] = dir | (s == 1 ? InputMask.SPRINT : 0)
                                | (j == 1 ? InputMask.JUMP : 0) | (sn == 1 ? InputMask.SNEAK : 0);
                    }
                }
            }
        }
        i = 0;
        for (int dir : DIRS) {
            for (int j = 0; j < 2; j++) {
                for (int sn = 0; sn < 2; sn++) {
                    SPRINT_GROUND_MASKS[i++] = dir | InputMask.SPRINT
                            | (j == 1 ? InputMask.JUMP : 0) | (sn == 1 ? InputMask.SNEAK : 0);
                }
            }
        }
        i = 0;
        for (int dir : DIRS) {
            for (int j = 0; j < 2; j++) {
                for (int sn = 0; sn < 2; sn++) {
                    AIR_MASKS[i++] = dir | (j == 1 ? InputMask.JUMP : 0) | (sn == 1 ? InputMask.SNEAK : 0);
                }
            }
        }
    }

    private static final int CHUNK = 8;

    private TickSearch() {
    }

    public static Result run(SolverState start, WorldSnapshot world, Goal goal, GuidanceField guide,
                             PhysicsProfile profile, Config cfg, ForkJoinPool pool,
                             RouteGuide routeGuide, AtomicBoolean cancel) {
        Result result = new Result();
        List<SearchNode> history = new ArrayList<SearchNode>();
        List<Integer> layer = new ArrayList<Integer>();
        SearchNode root = new SearchNode(start.copy(), -1, 0, start.yaw, 0, 0.0, 0L);
        history.add(root);
        layer.add(0);
        int goalTick = -1;
        List<Solution> solutions = new ArrayList<Solution>();

        for (int tick = 1; tick <= cfg.maxTicks; tick++) {
            if (cancel != null && cancel.get()) break;
            if (cfg.deadlineNanos > 0L && System.nanoTime() > cfg.deadlineNanos) break;
            int chunks = (layer.size() + CHUNK - 1) / CHUNK;
            Slice slice = new Slice(chunks);
            pool.invoke(new ChunkTask(slice, 0, chunks, history, layer, world, goal, guide, profile, cfg, tick, routeGuide));
            NicheTable merged = new NicheTable();
            for (int c = 0; c < chunks; c++) {
                if (slice.tables[c] != null) merged.merge(slice.tables[c]);
                result.expanded += slice.expanded[c];
                if (slice.solutions[c] != null) solutions.addAll(slice.solutions[c]);
            }
            List<SearchNode> selected = merged.ranked(cfg.beam);
            if (selected.isEmpty()) break;
            layer = new ArrayList<Integer>(selected.size());
            for (SearchNode node : selected) {
                history.add(node);
                layer.add(history.size() - 1);
            }
            result.deepestTick = tick;
            if (cfg.progress != null) cfg.progress.report(0, tick, solutions.size(), result.expanded);
            if (cfg.frontierSink != null && (tick & 1) == 0) {
                List<SolverState> frontier = new ArrayList<SolverState>(selected.size());
                for (int i = 0; i < selected.size(); i++) frontier.add(selected.get(i).state.copy());
                cfg.frontierSink.publish(frontier, tick);
            }
            if (!solutions.isEmpty() && goalTick < 0) goalTick = tick;
            if (goalTick > 0 && tick >= goalTick + cfg.extraGoalTicks) break;
        }

        result.ticks = goalTick;
        if (!solutions.isEmpty()) {
            Collections.sort(solutions, new Comparator<Solution>() {
                @Override
                public int compare(Solution a, Solution b) {
                    int byTick = Integer.compare(a.tick, b.tick);
                    if (byTick != 0) return byTick;
                    return Double.compare(b.margin, a.margin);
                }
            });
            Set<String> signatures = new HashSet<String>();
            for (Solution sol : solutions) {
                if (result.routes.size() >= cfg.topRoutes) break;
                Route route = build(history, sol, start);
                String signature = signature(route, world, profile);
                if (!signatures.add(signature)) continue;
                route.setRank(result.routes.size());
                result.routes.add(route);
            }
        }
        return result;
    }

    private static Route build(List<SearchNode> history, Solution sol, SolverState start) {
        List<int[]> steps = new ArrayList<int[]>();
        List<Float> yaws = new ArrayList<Float>();
        int idx = sol.parent;
        while (idx > 0) {
            SearchNode node = history.get(idx);
            steps.add(new int[] {node.mask});
            yaws.add(node.yaw);
            idx = node.parent;
        }
        Collections.reverse(steps);
        Collections.reverse(yaws);
        int n = steps.size() + 1;
        int[] masks = new int[n];
        float[] yawArr = new float[n];
        for (int i = 0; i < steps.size(); i++) {
            masks[i] = steps.get(i)[0];
            yawArr[i] = yaws.get(i);
        }
        masks[n - 1] = sol.mask;
        yawArr[n - 1] = sol.yaw;
        return new Route(start.copy(), masks, yawArr);
    }

    private static String signature(Route route, WorldSnapshot world, PhysicsProfile profile) {
        Physics physics = new Physics(profile);
        SolverState[] states = route.replay(physics, world);
        StringBuilder sb = new StringBuilder();
        sb.append(route.ticks()).append(':');
        for (int q = 1; q <= 4; q++) {
            int idx = Math.min(states.length - 1, states.length * q / 5);
            sb.append(Math.round(states[idx].x * 2.0)).append(',');
            sb.append(Math.round(states[idx].y * 2.0)).append(',');
            sb.append(Math.round(states[idx].z * 2.0)).append(';');
        }
        return sb.toString();
    }

    private static final class Solution {
        final int parent;
        final int mask;
        final float yaw;
        final int tick;
        final double margin;

        Solution(int parent, int mask, float yaw, int tick, double margin) {
            this.parent = parent;
            this.mask = mask;
            this.yaw = yaw;
            this.tick = tick;
            this.margin = margin;
        }
    }

    private static final class Slice {
        final NicheTable[] tables;
        final List<Solution>[] solutions;
        final long[] expanded;

        @SuppressWarnings("unchecked")
        Slice(int chunks) {
            tables = new NicheTable[chunks];
            solutions = new List[chunks];
            expanded = new long[chunks];
        }
    }

    private static final class ChunkTask extends RecursiveAction {

        private final Slice slice;
        private final int lo;
        private final int hi;
        private final List<SearchNode> history;
        private final List<Integer> layer;
        private final WorldSnapshot world;
        private final Goal goal;
        private final GuidanceField guide;
        private final PhysicsProfile profile;
        private final Config cfg;
        private final int tick;
        private final RouteGuide routeGuide;

        ChunkTask(Slice slice, int lo, int hi, List<SearchNode> history, List<Integer> layer,
                  WorldSnapshot world, Goal goal, GuidanceField guide, PhysicsProfile profile,
                  Config cfg, int tick, RouteGuide routeGuide) {
            this.slice = slice;
            this.lo = lo;
            this.hi = hi;
            this.history = history;
            this.layer = layer;
            this.world = world;
            this.goal = goal;
            this.guide = guide;
            this.profile = profile;
            this.cfg = cfg;
            this.tick = tick;
            this.routeGuide = routeGuide;
        }

        @Override
        protected void compute() {
            if (hi - lo <= 2) {
                for (int chunk = lo; chunk < hi; chunk++) {
                    process(chunk);
                }
                return;
            }
            int mid = (lo + hi) >>> 1;
            invokeAll(new ChunkTask(slice, lo, mid, history, layer, world, goal, guide, profile, cfg, tick, routeGuide),
                    new ChunkTask(slice, mid, hi, history, layer, world, goal, guide, profile, cfg, tick, routeGuide));
        }

        private void process(int chunk) {
            int from = chunk * CHUNK;
            int to = Math.min(layer.size(), from + CHUNK);
            if (from >= to) return;
            Physics physics = new Physics(profile);
            CollisionScratch hashScratch = new CollisionScratch();
            SolverState work = new SolverState();
            NicheTable table = new NicheTable();
            LongOpenSet seen = new LongOpenSet((to - from) * 640);
            List<Solution> found = new ArrayList<Solution>();
            long count = 0L;
            float[] yaws = new float[Math.max(4, cfg.yawCandidates + 3)];
            for (int i = from; i < to; i++) {
                SearchNode node = history.get(layer.get(i));
                int parentIndex = layer.get(i);
                int yawCount = fillYaws(node.state, yaws, goal, guide, cfg.yawCandidates,
                        routeGuide != null && routeGuide.matches(tick, node.state) ? routeGuide.yawAt(tick) : Float.NaN, profile.sine262);
            int[] masks = (node.state.onGround && node.state.sprinting) ? SPRINT_GROUND_MASKS
                    : node.state.onGround ? GROUND_MASKS : AIR_MASKS;
                for (int yi = 0; yi < yawCount; yi++) {
                    float yaw = yaws[yi];
                    for (int mi = 0; mi < masks.length; mi++) {
                        int mask = masks[mi];
                        if (!node.state.onGround) {
                            mask = (mask & ~InputMask.SPRINT) | (node.state.sprinting ? InputMask.SPRINT : 0);
                        }
                        work.set(node.state);
                        physics.step(work, mask, yaw, world);
                        count++;
                        if (!world.contains(work.x, work.y, work.z)) continue;
                        int flags = world.flagsAt(WorldSnapshot.floor(work.x), WorldSnapshot.floor(work.y + 0.1),
                                WorldSnapshot.floor(work.z));
                        if ((flags & (WorldSnapshot.FLAG_WATER | WorldSnapshot.FLAG_LAVA | WorldSnapshot.FLAG_COBWEB)) != 0) continue;
                        long h = StateHash.hash(work, world, hashScratch);
                        if (!seen.add(h)) continue;
                        double score = score(work, goal, guide, routeGuide, tick);
                        long niche = StateHash.niche(work, guide);
                        table.offer(niche, score, work, parentIndex, mask, yaw, tick);
                        if (goal.reached(work)) {
                            found.add(new Solution(parentIndex, mask, yaw, tick, 1.0 / (1.0 + goal.distance(work.x, work.y, work.z))));
                        }
                if (goal.intersectsBox(work.x - 0.3, work.y, work.z - 0.3, work.x + 0.3,
                        work.y + (work.crouching ? 1.5 : 1.8), work.z + 0.3)) {
                    found.add(new Solution(parentIndex, mask, yaw, tick, 0.5));
                }
                    }
                }
            }
            slice.tables[chunk] = table;
            slice.solutions[chunk] = found;
            slice.expanded[chunk] = count;
        }
    }

    private static double score(SolverState s, Goal goal, GuidanceField guide, RouteGuide routeGuide, int tick) {
        double gd = guide.distanceAt(s.x, s.y, s.z);
        if (gd > 1.0E8) gd = goal.distance(s.x, s.y, s.z) * 8.0;
        double score = -gd - 0.25 * goal.distance(s.x, s.y, s.z) + 0.02 * s.horizontalSpeed();
        if (routeGuide != null && routeGuide.matches(tick, s)) score += 0.75;
        return score;
    }

    private static int fillYaws(SolverState s, float[] out, Goal goal, GuidanceField guide, int limit, float hint, boolean sine262) {
        int n = 0;
        float goalYaw = YawLattice.toward(s.x, s.z, goal.centerX(), goal.centerZ());
        float velYaw = YawLattice.ofVelocity(s.vx, s.vz);
        n = add(out, n, goalYaw, sine262);
        if (!Float.isNaN(hint)) n = add(out, n, hint, sine262);
        n = add(out, n, s.yaw, sine262);
        if (s.vx * s.vx + s.vz * s.vz > 1.0E-6) n = add(out, n, velYaw, sine262);
        float flow = guide.bestDirection(s.x, s.y, s.z);
        if (!Float.isNaN(flow)) n = add(out, n, flow, sine262);
        n = add(out, n, goalYaw + 45.0F, sine262);
        n = add(out, n, goalYaw - 45.0F, sine262);
        n = add(out, n, goalYaw + 22.5F, sine262);
        n = add(out, n, goalYaw - 22.5F, sine262);
        if (s.vx * s.vx + s.vz * s.vz > 1.0E-6) {
            n = add(out, n, velYaw + 22.5F, sine262);
            n = add(out, n, velYaw - 22.5F, sine262);
        }
        int count = Math.min(n, limit);
        return count;
    }

    private static int add(float[] out, int n, float yaw, boolean sine262) {
        float snapped = YawLattice.snap(YawLattice.wrap(yaw), sine262);
        for (int i = 0; i < n; i++) {
            if (YawLattice.bucket(out[i], sine262) == YawLattice.bucket(snapped, sine262)) return n;
        }
        if (n < out.length) out[n++] = snapped;
        return n;
    }
}