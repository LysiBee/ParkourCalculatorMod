package de.legoshi.parkourcalc.autosolver;

import de.legoshi.parkourcalc.core.autosolver.AutoSolver;
import de.legoshi.parkourcalc.core.autosolver.Goal;
import de.legoshi.parkourcalc.core.autosolver.InputMask;
import de.legoshi.parkourcalc.core.autosolver.MacroExport;
import de.legoshi.parkourcalc.core.autosolver.Physics;
import de.legoshi.parkourcalc.core.autosolver.PhysicsProfile;
import de.legoshi.parkourcalc.core.autosolver.Route;
import de.legoshi.parkourcalc.core.autosolver.SolverState;
import de.legoshi.parkourcalc.core.autosolver.WorldSnapshot;
import de.legoshi.parkourcalc.core.ui.InputData;
import org.junit.Test;

import java.util.concurrent.atomic.AtomicBoolean;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class AutoSolverPhysicsTest {

private static WorldSnapshot floor(int sizeX, int sizeZ) {
WorldSnapshot.Builder b = WorldSnapshot.builder(-sizeX, -4, -sizeZ, sizeX * 2 + 1, 12, sizeZ * 2 + 1);
for (int z = -sizeZ; z <= sizeZ; z++) {
for (int x = -sizeX; x <= sizeX; x++) {
b.collisionBox(x, -1.0, z, x + 1.0, 0.0, z + 1.0);
}
}
return b.build();
}

private static SolverState grounded() {
SolverState s = new SolverState();
s.x = 0.5;
s.y = 0.0;
s.z = 0.5;
s.onGround = true;
return s;
}

@Test
public void freeFallAccumulatesVanillaGravity() {
WorldSnapshot world = WorldSnapshot.builder(0, 0, 0, 4, 64, 4).build();
SolverState s = grounded();
Physics physics = new Physics(PhysicsProfile.modern());
physics.step(s, 0, 0.0F, world);
assertFalse(s.onGround);
assertEquals(-0.0784, s.vy, 1.0E-12);
assertEquals(0.0, s.y, 1.0E-12);
physics.step(s, 0, 0.0F, world);
assertEquals(-0.155232, s.vy, 1.0E-12);
assertEquals(-0.0784, s.y, 1.0E-12);
}

@Test
public void sprintJumpHeightMatchesVanilla() {
WorldSnapshot world = floor(8, 8);
SolverState s = grounded();
Physics physics = new Physics(PhysicsProfile.modern());
double best = 0.0;
physics.step(s, InputMask.W | InputMask.SPRINT | InputMask.JUMP, 0.0F, world);
assertTrue(s.vy > 0.0);
for (int i = 0; i < 40 && !(i > 0 && s.onGround); i++) {
best = Math.max(best, s.y);
physics.step(s, InputMask.W | InputMask.SPRINT | InputMask.JUMP, 0.0F, world);
best = Math.max(best, s.y);
}
assertEquals(1.2522, best, 2.0E-4);
assertTrue(s.onGround);
}

@Test
public void flatSprintSettlesAtVanillaTerminalSpeed() {
WorldSnapshot world = floor(64, 16);
SolverState s = grounded();
Physics physics = new Physics(PhysicsProfile.modern());
double startZ = s.z;
for (int i = 0; i < 60; i++) {
physics.step(s, InputMask.W | InputMask.SPRINT, 0.0F, world);
if (i % 10 == 0) System.out.println("i=" + i + " y=" + s.y + " z=" + s.z + " vy=" + s.vy + " onGround=" + s.onGround + " sprint=" + s.sprinting + " vh=" + s.horizontalSpeed());
}
assertTrue(s.sprinting);
assertEquals(0.15321679421194379, s.horizontalSpeed(), 1.0E-12);
assertEquals(0.28061, (s.z - startZ) / 60.0, 1.0E-2);
assertEquals(-0.0784, s.vy, 1.0E-12);
assertTrue(s.z > 0.5);
assertEquals(0.5, s.x, 1.0E-9);
}

@Test
public void stepUpLiftsOntoAdjacentSlab() {
WorldSnapshot.Builder b = WorldSnapshot.builder(0, -4, 0, 8, 12, 48);
for (int z = 0; z < 48; z++) {
for (int x = 0; x < 8; x++) {
b.collisionBox(x, -1.0, z, x + 1.0, 0.0, z + 1.0);
}
}
for (int z = 2; z < 48; z++) {
for (int x = 0; x < 8; x++) {
b.collisionBox(x, 0.0, z, x + 1.0, 0.5, z + 1.0);
}
}
WorldSnapshot world = b.build();
SolverState s = grounded();
s.z = 0.5;
Physics physics = new Physics(PhysicsProfile.modern());
boolean lifted = false;
for (int i = 0; i < 40 && !lifted; i++) {
physics.step(s, InputMask.W | InputMask.SPRINT, 0.0F, world);
lifted = s.y > 0.49;
}
assertTrue(lifted);
assertEquals(0.5, s.y, 1.0E-9);
}

@Test
    public void solvesSprintJumpGap() {
        WorldSnapshot.Builder b = WorldSnapshot.builder(-4, -4, -4, 16, 12, 40);
        for (int z = -4; z < 36; z++) {
            if (z >= 1 && z < 5) continue;
            for (int x = -4; x < 12; x++) {
                b.collisionBox(x, -1.0, z, x + 1.0, 0.0, z + 1.0);
            }
        }
        WorldSnapshot world = b.build();
        WorldSnapshot.Builder w = WorldSnapshot.builder(-4, -4, -4, 16, 12, 40);
        for (int z = -4; z < 36; z++) {
            for (int x = -4; x < 12; x++) {
                w.collisionBox(x, -1.0, z, x + 1.0, 0.0, z + 1.0);
            }
        }
        SolverState start = grounded();
        Physics warm = new Physics(PhysicsProfile.modern());
        for (int i = 0; i < 20; i++) warm.step(start, InputMask.W | InputMask.SPRINT, 0.0F, w.build());
        start.z = 0.5;
        Goal goal = new Goal(-1.0, 0.0, 5.0, 2.0, 1.8, 8.0);
        AutoSolver.Settings settings = new AutoSolver.Settings();
        settings.threads = 4;
        settings.cycles = 4;
        settings.beam = 320;
        settings.maxTicks = 48;
        settings.topRoutes = 3;
        long begin = System.nanoTime();
        AutoSolver.Outcome outcome = AutoSolver.solve(start, world, goal, PhysicsProfile.modern(), settings,
                null, null, new AtomicBoolean(false));
        long ms = (System.nanoTime() - begin) / 1_000_000L;
        System.out.println("gap solve ms=" + ms + " expanded=" + outcome.expanded + " routes=" + outcome.routes.size()
                + " ticks=" + (outcome.routes.isEmpty() ? -1 : outcome.routes.get(0).ticks()));
        assertTrue(outcome.solved);
        Route best = outcome.routes.get(0);
        assertTrue(goal.reached(best.end(new Physics(PhysicsProfile.modern()), world)));
        assertTrue(best.ticks() <= 24);
    }

public void solvesFlatGapCapture() {
int gapEnd = 3;
WorldSnapshot.Builder b = WorldSnapshot.builder(-2, -4, -2, 32, 12, 40);
for (int z = -2; z < 38; z++) {
for (int x = -2; x < 30; x++) {
if (z >= 0 && z < gapEnd) continue;
b.collisionBox(x, -1.0, z, x + 1.0, 0.0, z + 1.0);
}
}
WorldSnapshot world = b.build();
SolverState start = grounded();
start.z = 1.0 - 0.39;
Goal goal = new Goal(-1.0, 0.0, 3.6, 6.0, 1.8, 8.0);
AutoSolver.Settings settings = new AutoSolver.Settings();
settings.threads = 2;
settings.cycles = 3;
settings.beam = 160;
settings.maxTicks = 40;
settings.topRoutes = 3;
AutoSolver.Outcome outcome = AutoSolver.solve(start, world, goal, PhysicsProfile.modern(), settings, null, null, new AtomicBoolean(false));
assertTrue(outcome.solved);
Route best = outcome.routes.get(0);
assertTrue(best.ticks() > 0);
Physics physics = new Physics(PhysicsProfile.modern());
assertTrue(goal.reached(best.end(physics, world)));
InputData data = MacroExport.toInputData(best);
assertEquals(best.ticks(), data.size());
assertEquals(Float.valueOf(best.yaws[0]), data.get(0).getYaw());
assertEquals(isSet(best.masks[0]), data.get(0).isKeyActive(de.legoshi.parkourcalc.core.ui.InputRow.Key.JUMP));
}

private static boolean isSet(int mask) {
return (mask & InputMask.JUMP) != 0;
}
}