package de.legoshi.parkourcalc.core.ui;

import de.legoshi.parkourcalc.core.autosolver.AutoSolverSession;
import de.legoshi.parkourcalc.core.autosolver.AutoSolverSource;
import de.legoshi.parkourcalc.core.autosolver.AutoSolverView;
import de.legoshi.parkourcalc.core.autosolver.Goal;
import de.legoshi.parkourcalc.core.autosolver.MacroExport;
import de.legoshi.parkourcalc.core.autosolver.Physics;
import de.legoshi.parkourcalc.core.autosolver.PhysicsProfile;
import de.legoshi.parkourcalc.core.autosolver.Route;
import de.legoshi.parkourcalc.core.autosolver.SolverState;
import de.legoshi.parkourcalc.core.autosolver.WorldSnapshot;
import de.legoshi.parkourcalc.core.imgui.RenderInterface;
import de.legoshi.parkourcalc.core.ui.theme.Controls;
import de.legoshi.parkourcalc.core.ui.theme.ThemeManager;
import imgui.ImGui;
import imgui.ImGuiIO;
import imgui.flag.ImGuiCond;
import imgui.flag.ImGuiWindowFlags;
import imgui.type.ImBoolean;
import imgui.type.ImFloat;
import imgui.type.ImInt;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public final class AutoSolverWindow implements RenderInterface {

private static final String WINDOW_ID = "###autoSolver";
private static final String TITLE = "Auto Solver";
private static final float WIN_W = 430f;
private static final float WIN_H = 420f;
private static final double CAPTURE_PAD = 6.0;
private static final double CAPTURE_CEIL = 24.0;

private final Settings settings;
private final InputData inputData;
private final Runnable onSettingsChanged;
private final Runnable onInputChanged;
private final AutoSolverSession session = new AutoSolverSession();
private final ImBoolean open = new ImBoolean(false);
private final ImFloat[] start = new ImFloat[7];
private final ImFloat[] goal = new ImFloat[6];
private final ImInt[] tuning = new ImInt[6];
private final ImBoolean optimize = new ImBoolean(true);
private final List<Route> routes = new ArrayList<Route>();
private AutoSolverSource source;
private String status = "";

public AutoSolverWindow(Settings settings, InputData inputData, Runnable onSettingsChanged, Runnable onInputChanged) {
this.settings = settings;
this.inputData = inputData;
this.onSettingsChanged = onSettingsChanged;
this.onInputChanged = onInputChanged;
for (int i = 0; i < start.length; i++) start[i] = new ImFloat(0.0F);
for (int i = 0; i < goal.length; i++) goal[i] = new ImFloat(0.0F);
goal[3].set(0.0F);
tuning[0] = new ImInt(0);
tuning[1] = new ImInt(320);
tuning[2] = new ImInt(320);
tuning[3] = new ImInt(8);
tuning[4] = new ImInt(5);
tuning[5] = new ImInt(6);
goal[0].set(0.0F);
goal[1].set(0.0F);
goal[2].set(0.0F);
goal[3].set(1.0F);
goal[4].set(1.0F);
goal[5].set(1.0F);
}

public void setSource(AutoSolverSource source) {
this.source = source;
}

public AutoSolverSession session() {
return session;
}

@Override
public void render(ImGuiIO io) {
open.set(settings.viewAutoSolver);
if (!open.get()) return;
float scale = ThemeManager.uiScale();
ImGui.setNextWindowSize(WIN_W * scale, WIN_H * scale, ImGuiCond.FirstUseEver);
int flags = ImGuiWindowFlags.NoCollapse;
ThemeManager.pushHeaderChrome();
boolean visible = ImGui.begin(WINDOW_ID, open, flags);
if (visible) ThemeManager.drawModalTitle(TITLE);
ThemeManager.popHeaderChrome();
if (visible) body();
ImGui.end();
if (settings.viewAutoSolver != open.get()) {
settings.viewAutoSolver = open.get();
onSettingsChanged.run();
}
}

private void body() {
boolean available = source != null && source.available();
if (!available) ImGui.textWrapped("No world access yet. Enter a singleplayer world and reopen this window.");
if (Controls.secondaryButton("Sync start from player")) syncStart();
if (!available) Controls.disabledButton("Run");
else if (session.running()) Controls.disabledButton("Running");
else if (Controls.primaryButton("Run solver")) run();
ImGui.sameLine();
if (session.running()) {
if (Controls.dangerButton("Cancel")) session.cancel();
} else if (Controls.secondaryButton("Clear view")) {
AutoSolverView.unbind();
routes.clear();
status = "";
}
ImGui.spacing();
startFields();
ImGui.spacing();
goalFields();
ImGui.spacing();
tuningFields();
ImGui.spacing();
statusLine();
resultList();
}

private void startFields() {
ImGui.text("Start state");
ImGui.pushItemWidth(88.0F);
ImGui.inputFloat("x", start[0]);
ImGui.sameLine();
ImGui.inputFloat("y", start[1]);
ImGui.sameLine();
ImGui.inputFloat("z", start[2]);
ImGui.inputFloat("vx", start[3]);
ImGui.sameLine();
ImGui.inputFloat("vy", start[4]);
ImGui.sameLine();
ImGui.inputFloat("vz", start[5]);
ImGui.inputFloat("yaw", start[6]);
ImGui.popItemWidth();
}

private void goalFields() {
ImGui.text("Goal box");
ImGui.pushItemWidth(88.0F);
ImGui.inputFloat("min x", goal[0]);
ImGui.sameLine();
ImGui.inputFloat("min y", goal[1]);
ImGui.sameLine();
ImGui.inputFloat("min z", goal[2]);
ImGui.inputFloat("max x", goal[3]);
ImGui.sameLine();
ImGui.inputFloat("max y", goal[4]);
ImGui.sameLine();
ImGui.inputFloat("max z", goal[5]);
ImGui.popItemWidth();
}

private void tuningFields() {
ImGui.text("Search");
ImGui.pushItemWidth(120.0F);
ImGui.inputInt("threads", tuning[0]);
ImGui.sameLine();
ImGui.inputInt("beam", tuning[1]);
ImGui.inputInt("max ticks", tuning[2]);
ImGui.sameLine();
ImGui.inputInt("yaw candidates", tuning[3]);
ImGui.inputInt("routes", tuning[4]);
ImGui.sameLine();
ImGui.inputInt("cycles", tuning[5]);
ImGui.popItemWidth();
if (Controls.checkbox("Trajectory optimizer", optimize.get())) optimize.set(!optimize.get());
if (tuning[0].get() <= 0) tuning[0].set(Math.max(1, Runtime.getRuntime().availableProcessors() - 1));
}

private void statusLine() {
String text = status;
if (session.running()) {
text = String.format(Locale.ROOT, "running: tick %d, %d routes, %d states, cycle %d",
session.progressTick(), session.progressRoutes(), session.expanded(), session.cycles());
} else if (text.isEmpty() && session.status() != AutoSolverSession.Status.IDLE) {
text = session.status().name().toLowerCase(Locale.ROOT);
String msg = session.message();
if (msg != null) text = text + " (" + msg + ")";
}
if (!text.isEmpty()) ImGui.textWrapped(text);
}

private void resultList() {
List<Route> latest = session.routes();
if (!latest.isEmpty()) {
routes.clear();
routes.addAll(latest);
}
if (routes.isEmpty()) return;
ImGui.spacing();
ImGui.text("Routes");
for (int i = 0; i < routes.size(); i++) {
Route route = routes.get(i);
ImGui.text(String.format(Locale.ROOT, "#%d  %d ticks", i + 1, route.ticks()));
ImGui.sameLine();
if (Controls.secondaryButton("Show##" + i)) AutoSolverView.show(route);
ImGui.sameLine();
if (Controls.secondaryButton("Load##" + i)) load(route);
}
}

private void load(Route route) {
MacroExport.apply(route, inputData);
onInputChanged.run();
status = "loaded " + route.ticks() + " ticks into the input table";
}

private void syncStart() {
if (source == null || !source.available()) return;
SolverState s = source.playerState();
start[0].set((float) s.x);
start[1].set((float) s.y);
start[2].set((float) s.z);
start[3].set((float) s.vx);
start[4].set((float) s.vy);
start[5].set((float) s.vz);
start[6].set(s.yaw);
}

private void run() {
if (source == null || !source.available()) return;
SolverState from = new SolverState();
from.x = start[0].get();
from.y = start[1].get();
from.z = start[2].get();
from.vx = start[3].get();
from.vy = start[4].get();
from.vz = start[5].get();
from.yaw = start[6].get();
from.onGround = Math.abs(from.vy) < 1.0E-7;
Goal target = new Goal(goal[0].get(), goal[1].get(), goal[2].get(), goal[3].get(), goal[4].get(), goal[5].get());
        double minX = Math.min(from.x, target.x0) - CAPTURE_PAD;
        double minY = Math.min(from.y, target.y0) - CAPTURE_PAD;
        double minZ = Math.min(from.z, target.z0) - CAPTURE_PAD;
        double maxX = Math.max(from.x, target.x1) + CAPTURE_PAD;
        double maxY = Math.max(from.y, target.y1) + CAPTURE_CEIL;
        double maxZ = Math.max(from.z, target.z1) + CAPTURE_PAD;
        WorldSnapshot world = source.capture(minX, minY, minZ, maxX, maxY, maxZ);
if (world == null) {
status = "could not capture the world";
return;
}
PhysicsProfile profile = source.profile();
session.settings.threads = tuning[0].get();
session.settings.beam = tuning[1].get();
session.settings.maxTicks = tuning[2].get();
session.settings.yawCandidates = tuning[3].get();
session.settings.topRoutes = tuning[4].get();
session.settings.cycles = tuning[5].get();
session.settings.optimize = optimize.get();
routes.clear();
status = "";
if (!session.start(from, world, target, profile)) return;
AutoSolverView.bind(session, world, target, new Physics(profile));
}
}