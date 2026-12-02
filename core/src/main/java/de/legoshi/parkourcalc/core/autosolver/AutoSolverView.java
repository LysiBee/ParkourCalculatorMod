package de.legoshi.parkourcalc.core.autosolver;

import de.legoshi.parkourcalc.core.ports.BoxRenderer;

import java.util.List;

public final class AutoSolverView {

private static volatile AutoSolverSession session;
private static volatile Physics physics;
private static volatile WorldSnapshot world;
private static volatile Goal goal;
private static volatile Route shown;

private AutoSolverView() {
}

public static void bind(AutoSolverSession s, WorldSnapshot w, Goal g, Physics p) {
session = s;
world = w;
goal = g;
physics = p;
shown = null;
}

public static void unbind() {
session = null;
world = null;
goal = null;
physics = null;
shown = null;
}

public static AutoSolverSession session() {
return session;
}

public static void show(Route route) {
shown = route;
}

public static Route shown() {
return shown;
}

public static void draw(BoxRenderer lines, boolean frontierOn, boolean routesOn) {
AutoSolverSession s = session;
Physics p = physics;
WorldSnapshot w = world;
Goal g = goal;
if (s == null || p == null || w == null) return;
if (g != null) RouteRender.goal(lines, g, 0xFF37C9F4);
if (frontierOn) {
List<SolverState> f = s.frontier();
if (!f.isEmpty()) RouteRender.frontier(lines, f, 0x8841D1A3);
}
Route highlight = shown;
if (highlight != null) RouteRender.route(lines, highlight, p, w, 0xFFFFC24B);
if (!routesOn) return;
List<Route> routes = s.routes();
int[] colors = new int[] {0xFFFF4D6D, 0xFFF7B32B, 0xFF6AE86A, 0xFF4DA3FF, 0xFFB585FF};
for (int i = Math.min(routes.size(), colors.length) - 1; i >= 0; i--) {
if (routes.get(i) == highlight) continue;
RouteRender.route(lines, routes.get(i), p, w, colors[i]);
}
}
}
