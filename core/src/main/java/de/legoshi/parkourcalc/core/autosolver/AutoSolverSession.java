package de.legoshi.parkourcalc.core.autosolver;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

public final class AutoSolverSession {

public enum Status { IDLE, RUNNING, DONE, FAILED, CANCELLED }

public final AutoSolver.Settings settings = new AutoSolver.Settings();

private volatile Status status = Status.IDLE;
private volatile String message;
private volatile AutoSolver.Outcome outcome;
private volatile List<SolverState> frontier = Collections.emptyList();
private volatile int progressTick;
private volatile int progressRoutes;
private volatile long expanded;
private volatile int cycles;
private AtomicBoolean cancel = new AtomicBoolean(false);
private Thread worker;

public boolean start(SolverState start, WorldSnapshot world, Goal goal, PhysicsProfile profile) {
if (status == Status.RUNNING) return false;
final SolverState from = start.copy();
final WorldSnapshot snapshot = world;
final Goal target = goal;
final PhysicsProfile pr = profile;
final AutoSolver.Settings cfg = copySettings(settings);
final AtomicBoolean flag = new AtomicBoolean(false);
cancel = flag;
frontier = Collections.emptyList();
outcome = null;
progressTick = 0;
progressRoutes = 0;
expanded = 0L;
cycles = 0;
message = null;
status = Status.RUNNING;
TickSearch.Progress progress = new TickSearch.Progress() {
@Override
public void report(int cycle, int tick, int routes, long expandedCount) {
progressTick = tick;
progressRoutes = routes;
expanded = expandedCount;
cycles = cycle + 1;
}
};
TickSearch.FrontierSink sink = new TickSearch.FrontierSink() {
@Override
public void publish(List<SolverState> states, int tick) {
List<SolverState> copy = new ArrayList<SolverState>(states.size());
for (int i = 0; i < states.size(); i++) copy.add(states.get(i).copy());
frontier = copy;
}
};
worker = new Thread(new Runnable() {
@Override
public void run() {
runSolve(from, snapshot, target, pr, cfg, progress, sink, flag);
}
}, "parkourcalc-autosolver");
worker.setDaemon(true);
worker.start();
return true;
}

private void runSolve(SolverState from, WorldSnapshot snapshot, Goal target, PhysicsProfile pr,
AutoSolver.Settings cfg, TickSearch.Progress progress, TickSearch.FrontierSink sink, AtomicBoolean flag) {
try {
AutoSolver.Outcome result = AutoSolver.solve(from, snapshot, target, pr, cfg, progress, sink, flag);
outcome = result;
status = result.cancelled ? Status.CANCELLED : result.solved ? Status.DONE : Status.FAILED;
if (!result.solved && !result.cancelled) message = "no route found";
} catch (Throwable t) {
message = t.getClass().getSimpleName() + ": " + t.getMessage();
status = Status.FAILED;
}
}

public void cancel() {
cancel.set(true);
}

public Status status() {
return status;
}

public String message() {
return message;
}

public boolean running() {
return status == Status.RUNNING;
}

public AutoSolver.Outcome outcome() {
return outcome;
}

public List<SolverState> frontier() {
return frontier;
}

public List<Route> routes() {
AutoSolver.Outcome result = outcome;
return result == null ? Collections.<Route>emptyList() : result.routes;
}

public int progressTick() {
return progressTick;
}

public int progressRoutes() {
return progressRoutes;
}

public long expanded() {
return expanded;
}

public int cycles() {
return cycles;
}

public Route best() {
List<Route> list = routes();
return list.isEmpty() ? null : list.get(0);
}

private static AutoSolver.Settings copySettings(AutoSolver.Settings in) {
AutoSolver.Settings out = new AutoSolver.Settings();
out.threads = in.threads;
out.cycles = in.cycles;
out.stallCycles = in.stallCycles;
out.beam = in.beam;
out.maxTicks = in.maxTicks;
out.yawCandidates = in.yawCandidates;
out.topRoutes = in.topRoutes;
out.budgetNanos = in.budgetNanos;
out.optimize = in.optimize;
return out;
}
}
