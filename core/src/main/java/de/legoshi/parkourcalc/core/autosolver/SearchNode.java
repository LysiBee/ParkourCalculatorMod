package de.legoshi.parkourcalc.core.autosolver;

public final class SearchNode {

    public final SolverState state;
    public final int parent;
    public final int mask;
    public final float yaw;
    public final int depth;
    public final double score;
    public final long niche;

    public SearchNode(SolverState state, int parent, int mask, float yaw, int depth, double score, long niche) {
        this.state = state;
        this.parent = parent;
        this.mask = mask;
        this.yaw = yaw;
        this.depth = depth;
        this.score = score;
        this.niche = niche;
    }
}
