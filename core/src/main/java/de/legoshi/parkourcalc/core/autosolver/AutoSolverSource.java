package de.legoshi.parkourcalc.core.autosolver;

public interface AutoSolverSource {

boolean available();

SolverState playerState();

WorldSnapshot capture(double x0, double y0, double z0, double x1, double y1, double z1);

PhysicsProfile profile();
}