package de.legoshi.parkourcalc.core.autosolver;

import java.util.concurrent.atomic.AtomicBoolean;

public final class TrajectoryOptimizer {

    public static final class Settings {
        public int passes = 4;
        public boolean removeTicks = true;
        public boolean tuneInputs = true;
        public float[] yawDeltas = new float[] {0.001F, -0.001F, 0.01F, -0.01F, 0.1F, -0.1F, 1.0F, -1.0F};
    }

    private static final int[] FLIPS = new int[] {InputMask.JUMP, InputMask.SPRINT, InputMask.SNEAK};
    private static final float[] ZERO_YAW = new float[0];
    private static final int[] ZERO_MASKS = new int[0];

    private TrajectoryOptimizer() {
    }

    public static Route optimize(Route route, WorldSnapshot world, Goal goal, PhysicsProfile profile,
                                 Settings settings, AtomicBoolean cancel) {
        Physics physics = new Physics(profile);
        Route current = route.copy();
        SolverState[] states = current.replay(physics, world);
        if (!goal.reached(states[states.length - 1])) return current;
        for (int pass = 0; pass < settings.passes; pass++) {
            if (cancel != null && cancel.get()) break;
            boolean improved = false;
            if (settings.removeTicks) {
                for (int i = current.ticks() - 1; i >= 0; i--) {
                    if (cancel != null && cancel.get()) break;
                    Route shorter = without(current, i);
                    if (reaches(shorter, states[i], i, physics, world, goal)) {
                        current = shorter;
                        states = current.replay(physics, world);
                        improved = true;
                        break;
                    }
                }
            }
            if (cancel != null && cancel.get()) break;
            if (settings.tuneInputs) {
                double best = quality(states[states.length - 1], goal);
                for (int i = 0; i < current.ticks(); i++) {
                    int mask = current.masks[i];
                    float yaw = current.yaws[i];
                    boolean changed = false;
                    for (int f = 0; f < FLIPS.length; f++) {
                        int candidate = mask ^ FLIPS[f];
                        double q = endpointQuality(current, states, i, candidate, yaw, physics, world, goal);
                        if (q >= 0.0 && q < best - 1.0E-9) {
                            best = q;
                            mask = candidate;
                            changed = true;
                        }
                    }
                    for (int d = 0; d < settings.yawDeltas.length; d++) {
                        float candidate = YawLattice.wrap(yaw + settings.yawDeltas[d]);
                        double q = endpointQuality(current, states, i, mask, candidate, physics, world, goal);
                        if (q >= 0.0 && q < best - 1.0E-9) {
                            best = q;
                            yaw = candidate;
                            changed = true;
                        }
                    }
                    if (changed) {
                        current.masks[i] = mask;
                        current.yaws[i] = yaw;
                        states = current.replay(physics, world);
                        improved = true;
                    }
                }
                if (!goal.reached(states[states.length - 1])) {
                    return route.copy();
                }
            }
            if (!improved) break;
        }
        return current;
    }

    private static double endpointQuality(Route route, SolverState[] states, int tick, int mask, float yaw,
                                          Physics physics, WorldSnapshot world, Goal goal) {
        SolverState s = states[tick].copy();
        physics.step(s, mask, yaw, world);
        for (int j = tick + 1; j < route.ticks(); j++) {
            physics.step(s, route.masks[j], route.yaws[j], world);
        }
        if (!goal.reached(s)) return -1.0;
        return quality(s, goal);
    }

    private static double quality(SolverState s, Goal goal) {
        double dx = s.x - goal.centerX();
        double dz = s.z - goal.centerZ();
        double dy = s.y - goal.y0;
        return Math.sqrt(dx * dx + dz * dz) + Math.abs(dy) * 0.5;
    }

    private static boolean reaches(Route route, SolverState from, int fromTick, Physics physics,
                                   WorldSnapshot world, Goal goal) {
        SolverState s = from.copy();
        for (int j = fromTick; j < route.ticks(); j++) {
            physics.step(s, route.masks[j], route.yaws[j], world);
        }
        return goal.reached(s);
    }

    private static Route without(Route route, int index) {
        int n = route.ticks() - 1;
        int[] masks = new int[n];
        float[] yaws = new float[n];
        int k = 0;
        for (int i = 0; i < route.ticks(); i++) {
            if (i == index) continue;
            masks[k] = route.masks[i];
            yaws[k] = route.yaws[i];
            k++;
        }
        Route r = new Route(route.start.copy(), masks, yaws);
        r.setRank(route.rank());
        return r;
    }
}
