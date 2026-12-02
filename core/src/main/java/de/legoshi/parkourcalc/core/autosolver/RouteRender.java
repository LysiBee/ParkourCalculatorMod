package de.legoshi.parkourcalc.core.autosolver;

import de.legoshi.parkourcalc.core.ports.BoxRenderer;

import java.util.List;

public final class RouteRender {

private RouteRender() {
}

public static void goal(BoxRenderer lines, Goal goal, int argb) {
box(lines, goal.x0, goal.y0, goal.z0, goal.x1, goal.y1, goal.z1, argb);
}

public static void box(BoxRenderer lines, double x0, double y0, double z0, double x1, double y1, double z1, int argb) {
double[][] edges = new double[][] {
new double[] {x0, y0, z0, x1, y0, z0}, new double[] {x1, y0, z0, x1, y0, z1},
new double[] {x1, y0, z1, x0, y0, z1}, new double[] {x0, y0, z1, x0, y0, z0},
new double[] {x0, y1, z0, x1, y1, z0}, new double[] {x1, y1, z0, x1, y1, z1},
new double[] {x1, y1, z1, x0, y1, z1}, new double[] {x0, y1, z1, x0, y1, z0},
new double[] {x0, y0, z0, x0, y1, z0}, new double[] {x1, y0, z0, x1, y1, z0},
new double[] {x1, y0, z1, x1, y1, z1}, new double[] {x0, y0, z1, x0, y1, z1}};
for (int i = 0; i < edges.length; i++) {
double[] e = edges[i];
lines.drawLine(e[0], e[1], e[2], e[3], e[4], e[5], argb);
}
}

public static void route(BoxRenderer lines, Route route, Physics physics, WorldSnapshot world, int argb) {
if (route == null) return;
SolverState[] states = route.replay(physics, world);
for (int i = 1; i < states.length; i++) {
SolverState a = states[i - 1];
SolverState b = states[i];
lines.drawLine(a.x, a.y + 0.08, a.z, b.x, b.y + 0.08, b.z, argb);
}
}

public static void frontier(BoxRenderer lines, List<SolverState> states, int argb) {
for (int i = 0; i < states.size(); i++) {
SolverState s = states.get(i);
box(lines, s.x - 0.05, s.y + 0.02, s.z - 0.05, s.x + 0.05, s.y + 0.12, s.z + 0.05, argb);
}
}

public static void hitbox(BoxRenderer lines, SolverState s, double height, double halfWidth, int argb) {
box(lines, s.x - halfWidth, s.y, s.z - halfWidth, s.x + halfWidth, s.y + height, s.z + halfWidth, argb);
}
}
