package de.legoshi.parkourcalc.core.autosolver;

public final class Route {

    public final SolverState start;
    public final int[] masks;
    public final float[] yaws;
    private int rank;

    public Route(SolverState start, int[] masks, float[] yaws) {
        this.start = start;
        this.masks = masks;
        this.yaws = yaws;
    }

    public int ticks() {
        return masks.length;
    }

    public int rank() {
        return rank;
    }

    public void setRank(int rank) {
        this.rank = rank;
    }

    public Route copy() {
        Route r = new Route(start.copy(), masks.clone(), yaws.clone());
        r.rank = rank;
        return r;
    }

    public SolverState[] replay(Physics physics, WorldSnapshot world) {
        SolverState[] states = new SolverState[masks.length + 1];
        SolverState s = start.copy();
        states[0] = s.copy();
        for (int i = 0; i < masks.length; i++) {
            physics.step(s, masks[i], yaws[i], world);
            states[i + 1] = s.copy();
        }
        return states;
    }

    public SolverState end(Physics physics, WorldSnapshot world) {
        SolverState s = start.copy();
        for (int i = 0; i < masks.length; i++) {
            physics.step(s, masks[i], yaws[i], world);
        }
        return s;
    }
}
