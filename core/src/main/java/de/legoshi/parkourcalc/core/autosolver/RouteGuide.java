package de.legoshi.parkourcalc.core.autosolver;

public final class RouteGuide {

    public final double[] xs;
    public final double[] ys;
    public final double[] zs;
    public final int[] masks;
    public final float[] yaws;

    public RouteGuide(Route route, Physics physics, WorldSnapshot world) {
        SolverState[] states = route.replay(physics, world);
        xs = new double[states.length];
        ys = new double[states.length];
        zs = new double[states.length];
        for (int i = 0; i < states.length; i++) {
            xs[i] = states[i].x;
            ys[i] = states[i].y;
            zs[i] = states[i].z;
        }
        masks = route.masks;
        yaws = route.yaws;
    }

    public boolean matches(int tick, SolverState s) {
        if (tick <= 0 || tick >= xs.length) return false;
        double dx = s.x - xs[tick];
        double dy = s.y - ys[tick];
        double dz = s.z - zs[tick];
        return dx * dx + dy * dy + dz * dz < 0.01;
    }

    public int maskAt(int tick) {
        if (tick <= 0 || tick > masks.length) return 0;
        return masks[tick - 1];
    }

    public float yawAt(int tick) {
        if (tick <= 0 || tick > yaws.length) return 0.0F;
        return yaws[tick - 1];
    }

    public int length() {
        return masks.length;
    }
}
