package de.legoshi.parkourcalc.core.autosolver;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ForkJoinPool;
import java.util.concurrent.atomic.AtomicBoolean;

public final class AutoSolver {

    public static final class Settings {
        public int threads = Math.max(1, Runtime.getRuntime().availableProcessors() - 1);
        public int cycles = 6;
        public int stallCycles = 2;
        public int beam = 320;
        public int maxTicks = 320;
        public int yawCandidates = 8;
        public int topRoutes = 5;
        public long budgetNanos = 0L;
        public boolean optimize = true;
    }

    public static final class Outcome {
        public final List<Route> routes = new ArrayList<Route>();
        public long expanded;
        public long nanos;
        public int cycles;
        public boolean cancelled;
        public boolean solved;
    }

    private AutoSolver() {
    }

    public static Outcome solve(SolverState start, WorldSnapshot world, Goal goal, PhysicsProfile profile,
                                Settings settings, TickSearch.Progress progress, TickSearch.FrontierSink sink, AtomicBoolean cancel) {
        long begin = System.nanoTime();
        Outcome outcome = new Outcome();
        GuidanceField guide = GuidanceField.build(world, goal);
        ForkJoinPool pool = new ForkJoinPool(Math.max(1, settings.threads));
        Physics check = new Physics(profile);
        Set<String> seen = new HashSet<String>();
        Route best = null;
        int stall = 0;
        try {
            for (int cycle = 0; cycle < settings.cycles; cycle++) {
                if (cancel != null && cancel.get()) {
                    outcome.cancelled = true;
                    break;
                }
                if (settings.budgetNanos > 0L && System.nanoTime() - begin > settings.budgetNanos) break;
                outcome.cycles = cycle + 1;
                TickSearch.Config cfg = new TickSearch.Config();
                cfg.beam = settings.beam + cycle * Math.max(16, settings.beam / 8);
                cfg.maxTicks = settings.maxTicks;
                cfg.yawCandidates = Math.min(12, settings.yawCandidates + cycle);
                cfg.topRoutes = settings.topRoutes;
                cfg.deadlineNanos = settings.budgetNanos > 0L ? begin + settings.budgetNanos : 0L;
                final int cycleIndex = cycle;
                final TickSearch.Progress p = progress;
                cfg.progress = new TickSearch.Progress() {
                    @Override
                    public void report(int ignoredCycle, int tick, int routes, long expanded) {
                        if (p != null) p.report(cycleIndex, tick, routes, expanded);
                    }
                };
                cfg.frontierSink = sink;
                RouteGuide routeGuide = best == null ? null : new RouteGuide(best, check, world);
                TickSearch.Result result = TickSearch.run(start, world, goal, guide, profile, cfg, pool, routeGuide, cancel);
                outcome.expanded += result.expanded;
                boolean improved = false;
                for (int i = 0; i < result.routes.size(); i++) {
                    Route route = result.routes.get(i);
                    if (settings.optimize) {
                        route = TrajectoryOptimizer.optimize(route, world, goal, profile,
                                new TrajectoryOptimizer.Settings(), cancel);
                    }
                    if (!goal.reached(route.end(check, world))) continue;
                    route.setRank(i);
                    String signature = signature(route, check, world);
                    if (!seen.add(signature)) continue;
                    outcome.routes.add(route);
                    improved = true;
                }
                Collections.sort(outcome.routes, new Comparator<Route>() {
                    @Override
                    public int compare(Route a, Route b) {
                        return Integer.compare(a.ticks(), b.ticks());
                    }
                });
                while (outcome.routes.size() > settings.topRoutes) {
                    outcome.routes.remove(outcome.routes.size() - 1);
                }
                if (!outcome.routes.isEmpty()) {
                    Route head = outcome.routes.get(0);
                    if (best == null || head.ticks() < best.ticks()) {
                        best = head;
                        improved = true;
                    }
                }
                stall = improved ? 0 : stall + 1;
                if (progress != null && !outcome.routes.isEmpty()) {
                    progress.report(cycle, outcome.routes.get(0).ticks(), outcome.routes.size(), outcome.expanded);
                }
                if (best != null && stall >= settings.stallCycles) break;
                if (best == null && result.deepestTick == 0) break;
            }
        } finally {
            pool.shutdownNow();
        }
        for (int i = 0; i < outcome.routes.size(); i++) outcome.routes.get(i).setRank(i);
        outcome.solved = !outcome.routes.isEmpty();
        outcome.nanos = System.nanoTime() - begin;
        return outcome;
    }

    private static String signature(Route route, Physics physics, WorldSnapshot world) {
        SolverState[] states = route.replay(physics, world);
        StringBuilder sb = new StringBuilder();
        sb.append(route.ticks()).append(':');
        for (int q = 1; q <= 4; q++) {
            int idx = Math.min(states.length - 1, states.length * q / 5);
            sb.append(Math.round(states[idx].x * 4.0)).append(',');
            sb.append(Math.round(states[idx].y * 4.0)).append(',');
            sb.append(Math.round(states[idx].z * 4.0)).append(';');
        }
        return sb.toString();
    }
}