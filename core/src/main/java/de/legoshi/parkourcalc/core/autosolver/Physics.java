package de.legoshi.parkourcalc.core.autosolver;

import de.legoshi.parkourcalc.core.anglesolver.solver.Constants;
import de.legoshi.parkourcalc.core.anglesolver.solver.McSineTable;

public final class Physics {

    private static final double GRAVITY = 0.08;
    private static final double Y_DRAG = 0.98;
    private static final double EPS = 1.0E-7;
    private static final float BLOCK_SPEED_FACTOR = 0.54600006F;
    private static final double MODERN_FLUID_GRAVITY = 0.005;
    private static final double WATER_DRAG = 0.8;
    private static final double LAVA_DRAG = 0.5;
    private static final double FLUID_JUMP_BOOST = 0.04;
    private static final double WEB_XZ = 0.25;
    private static final double WEB_Y = 0.05;
    private static final double LADDER_CAP = 0.15;
    private static final double CLIMB_SPEED = 0.2;
    private static final double LAVA_SCALE = 1.0E-8;
    private static final double DEPTH_STRIDER = 0.0;
    private static final double WATER_JUMP_BOOST = 0.03999999910593033;

    private final PhysicsProfile profile;
    private CollisionScratch scratch = new CollisionScratch();
    private final CollisionScratch collideScratch = new CollisionScratch();
    private final double[] stepResult = new double[3];
    private WorldSnapshot world;
    private SolverState state;
    private float stateYaw;
    private double bx0;
    private double by0;
    private double bz0;
    private double bx1;
    private double by1;
    private double bz1;
    private double rdx;
    private double rdy;
    private double rdz;
    private double inputX;
    private double inputZ;
    private boolean stepFound;
    private final double[] flowBuf = new double[2];
    private double fluidHeight;
    private boolean jumpPressed;

    public Physics(PhysicsProfile profile) {
        this.profile = profile;
    }

    public PhysicsProfile profile() {
        return profile;
    }

    public void step(SolverState s, int keys, float yaw, WorldSnapshot w) {
        world = w;
        state = s;
        stateYaw = yaw;
        s.yaw = yaw;
        s.prevY = s.y;
        jumpPressed = InputMask.has(keys, InputMask.JUMP);
        fluidHeight = 0.0F;
        double tdx = s.vx;
        double tdy = s.vy;
        double tdz = s.vz;
        if (s.collidedVertically && s.vy < 0.0) {
            tdy = 0.0;
            s.collidedVertically = false;
        }
        int flags = w.flagsBelow(s.x, s.y, s.z, scratch);
        boolean water = (flags & WorldSnapshot.FLAG_WATER) != 0;
        boolean lava = (flags & WorldSnapshot.FLAG_LAVA) != 0;
        boolean fluid = water || lava;
        if (fluid) {
            fluidHeight = water ? w.fluidHeightBelow(s.x, s.y, s.z, scratch) : 0.0;
            if (water) waterMovement(s, tdx, tdy, tdz);
            else {
                lavaMovement(s, tdx, tdy, tdz);
                fluidHeight = 0.5;
                }
            move(s, keys, false, true);
            if (water) {
                double reach = s.crouching ? 0.8 : 1.8;
                double top = s.y + reach;
                if (w.waterPush(s.x, s.y, s.z, s.vx, s.vy, s.vz, s.crouching, top, scratch, flowBuf)) {
                    s.vx += flowBuf[0];
                    s.vz += flowBuf[1];
                }
            } else {
                int bx = WorldSnapshot.floor(s.x);
                int bz = WorldSnapshot.floor(s.z);
                double flowX = 0.0;
                double flowZ = 0.0;
                for (int dx = -1; dx <= 1; dx++) {
                    for (int dz = -1; dz <= 1; dz++) {
                        int f = w.fluidAt(bx + dx, WorldSnapshot.floor(s.y), bz + dz);
                        if ((f & WorldSnapshot.FLAG_LAVA) == 0) continue;
                        double cx = s.x < bx + dx + 0.5 ? bx + dx + 0.5 - s.x : (s.x > bx + dx + 1.5 ? s.x - (bx + dx + 1.5) : 0.0);
                        double cz = s.z < bz + dz + 0.5 ? bz + dz + 0.5 - s.z : (s.z > bz + dz + 1.5 ? s.z - (bz + dz + 1.5) : 0.0);
                        double len = cx * cx + cz * cz;
                        if (len > 0.0) {
                            flowX += cx / Math.sqrt(len);
                            flowZ += cz / Math.sqrt(len);
                        }
                    }
                }
                s.vx += flowX * LAVA_SCALE;
                s.vz += flowZ * LAVA_SCALE;
            }
            s.vx *= 0.99;
            s.vz *= 0.99;
            return;
        }

        int mode = w.modeBelow(s.x, s.y, s.z, scratch);
        if (mode != 0) {
            double webX = -0.25;
            double webY = -0.05;
            double webZ = -0.25;
            if (mode == 2) {
                webX = -(tdx * 0.25);
                webY = -(tdy * 0.05);
                webZ = -(tdz * 0.25);
            }
            s.vx = tdx + (webX - tdx) * 0.5;
            s.vy = tdy + (webY - tdy) * 0.5;
            s.vz = tdz + (webZ - tdz) * 0.5;
                move(s, keys, mode != 1, false);
            if (mode == 1) climbPostMove(s, keys);
            s.vx *= 0.99;
            s.vz *= 0.99;
            return;
        }

        if (profile.combinedInertia) {
            if (s.vx * s.vx + s.vz * s.vz < 9.0E-6) {
                s.vx = 0.0;
                s.vz = 0.0;
            }
        } else {
            if (Math.abs(s.vx) < 0.003) s.vx = 0.0;
            if (Math.abs(s.vz) < 0.003) s.vz = 0.0;
        }
        if (Math.abs(s.vy) < 0.003) s.vy = 0.0;

        int forward = InputMask.forward(keys);
        int strafe = InputMask.strafe(keys);
        boolean jump = InputMask.has(keys, InputMask.JUMP);
        boolean sneak = InputMask.has(keys, InputMask.SNEAK);
        boolean sprintKey = InputMask.has(keys, InputMask.SPRINT);

        boolean crouchNow = sneak || !w.fits(s.x, s.y, s.z, profile.standHeight, profile.halfWidth, scratch);
        boolean movedSlowly = s.crouching;

        if (s.sprintTriggerTime > 0) s.sprintTriggerTime--;
        if (movedSlowly || forward < 0) s.sprintTriggerTime = 0;
        if (!s.sprinting && forward > 0 && !crouchNow) {
            if (sprintKey) {
                s.sprinting = true;
            } else if (s.sprintTriggerTime > 0) {
                s.sprinting = true;
            }
        }
        if (s.sprinting) {
            boolean stop = forward <= 0 || crouchNow || (s.horizontalCollision && !s.minorCollision);
            if (stop) s.sprinting = false;
        }

        if (jump && s.onGround && s.jumpCooldown == 0) {
            s.vy = Math.max(profile.jumpVelocity, s.vy);
            if (s.sprinting) {
                float rad = yaw * (float) (Math.PI / 180.0);
                if (profile.floatSprintBoost) {
                    s.vx += -(double) (sin(rad) * 0.2F);
                    s.vz += (double) (cos(rad) * 0.2F);
                } else {
                    s.vx += -(double) sin(rad) * 0.2;
                    s.vz += (double) cos(rad) * 0.2;
                }
            }
            s.jumpCooldown = 10;
        } else if (s.jumpCooldown > 0) {
            s.jumpCooldown--;
        }

        float slip = w.frictionBelow(s.x, s.y, s.z, scratch);
        float f4;
        float accel;
        if (s.onGround) {
            f4 = slip * 0.91F;
            float ground = 0.21600002F / (slip * slip * slip);
            accel = Constants.attrValueF(0, 0, s.sprinting) * ground;
        } else {
            f4 = 0.91F;
            accel = s.sprinting ? Constants.AIR_SPEED_F : Constants.AIR_SPEED_NO_SPRINT_F;
        }

        float fwd = (float) forward * 0.98F;
        float str = (float) strafe * 0.98F;
        if (movedSlowly) {
            fwd *= 0.3F;
            str *= 0.3F;
        }
        inputX = str;
        inputZ = fwd;
        double lenSq = (double) str * (double) str + (double) fwd * (double) fwd;
        if (lenSq >= 1.0E-7) {
            double len = lenSq > 1.0 ? Math.sqrt(lenSq) : 1.0;
            double sw = (double) str / len * (double) accel;
            double fw = (double) fwd / len * (double) accel;
            float rad = yaw * (float) (Math.PI / 180.0);
            double sin = sin(rad);
            double cos = cos(rad);
            s.vx += sw * cos - fw * sin;
            s.vz += fw * cos + sw * sin;
        }

        s.crouching = crouchNow;
        move(s, keys, sneak, false);
        postMove(s, f4);
    }

    private void postMove(SolverState s, float f4) {
        if (fluidHeight > 0.0) {
            boolean onGround = s.onGround;
            if (!onGround && Math.abs(s.vy - 0.005) >= 0.003 && Math.abs(s.vy - CLIMB_SPEED) < 0.003) {
                s.vy = fluidHeight < 0.3 ? 0.005 : CLIMB_SPEED;
            }
            s.horizontalCollision = s.horizontalCollision || s.minorCollision;
        }
        s.collidedVertically = s.vy != 0.0 && s.y == s.prevY;
        if (s.collidedVertically) {
            s.vy = 0.0;
        }
        s.minorCollisionPrev = s.minorCollision;
        friction(s, f4);
    }

    private boolean blockInBox() {
        return !world.fits(state.x, state.y, state.z, profile.standHeight, profile.halfWidth, scratch);
    }

    private void waterMovement(SolverState s, double tdx, double tdy, double tdz) {
        boolean sprinting = s.sprinting;
        double yd = (double) tdy * WATER_DRAG;
        if (!sprinting) yd -= MODERN_FLUID_GRAVITY;
        double dx = (double) tdx * (sprinting ? 0.9 : WATER_DRAG);
        double dz = (double) tdz * (sprinting ? 0.9 : WATER_DRAG);
        if (jumpPressed && blockInBox()) {
            float rad = stateYaw * (float) (Math.PI / 180.0);
            dx += -(double) sin(rad) * 0.04;
            dz += (double) cos(rad) * 0.04;
        }
        s.vx = dx;
        s.vy = yd;
        s.vz = dz;
    }

    private void lavaMovement(SolverState s, double tdx, double tdy, double tdz) {
        double yd = (double) tdy * LAVA_DRAG;
        double dx = (double) tdx * LAVA_DRAG;
        double dz = (double) tdz * LAVA_DRAG;
        if (jumpPressed && blockInBox()) {
            float rad = stateYaw * (float) (Math.PI / 180.0);
            dx += -(double) sin(rad) * 0.2;
            dz += (double) cos(rad) * 0.2;
        }
        s.vx = dx;
        s.vy = yd - MODERN_FLUID_GRAVITY;
        s.vz = dz;
    }

    private void climbPostMove(SolverState s, int keys) {
        if (InputMask.has(keys, InputMask.JUMP) && s.y == s.prevY) {
            s.vy = CLIMB_SPEED;
        }
    }

    private void move(SolverState s, int keys, boolean sneak, boolean inFluid) {
        boolean jump = InputMask.has(keys, InputMask.JUMP);
        double dx = s.vx;
        double dy = s.vy;
        double dz = s.vz;
        double h = s.crouching ? profile.crouchHeight : profile.standHeight;
        bx0 = s.x - profile.halfWidth;
        by0 = s.y;
        bz0 = s.z - profile.halfWidth;
        bx1 = s.x + profile.halfWidth;
        by1 = s.y + h;
        bz1 = s.z + profile.halfWidth;

        if (profile.sneakEdge && sneak && s.onGround && dy <= 0.0) {
            double stepX = Math.signum(dx) * 0.05;
            while (dx != 0.0 && canFallAtLeast(dx, 0.0)) {
                if (Math.abs(dx) <= 0.05) {
                    dx = 0.0;
                    break;
                }
                dx -= stepX;
            }
            double stepZ = Math.signum(dz) * 0.05;
            while (dz != 0.0 && canFallAtLeast(0.0, dz)) {
                if (Math.abs(dz) <= 0.05) {
                    dz = 0.0;
                    break;
                }
                dz -= stepZ;
            }
            while (dx != 0.0 && dz != 0.0 && canFallAtLeast(dx, dz)) {
                dx = Math.abs(dx) <= 0.05 ? 0.0 : dx - stepX;
                dz = Math.abs(dz) <= 0.05 ? 0.0 : dz - stepZ;
            }
        }

        double reqX = dx;
        double reqY = dy;
        double reqZ = dz;
        collectScan(dx, dy, dz);
        collide(dx, dy, dz);
        collideScratch.copyFrom(scratch);
        double colX = rdx;
        double colY = rdy;
        double colZ = rdz;

        boolean xColl = reqX != colX;
        boolean zColl = reqZ != colZ;
        boolean yColl = reqY != colY;
        boolean down = yColl && reqY < 0.0;
        if (inFluid) {
            s.minorCollision = xColl || zColl;
            s.vy = dy;
            s.y += colY;
            s.x += colX;
            s.z += colZ;
                        return;
        }
        if ((down || s.onGround) && (xColl || zColl)) {
            if (stepUp(reqX, reqY, reqZ, colX, colY, colZ, down)) {
                colX = stepResult[0];
                colY = stepResult[1];
                colZ = stepResult[2];
            }
        }

        double sq = colX * colX + colY * colY + colZ * colZ;
        double reqSq = reqX * reqX + reqY * reqY + reqZ * reqZ;
        boolean moved = false;
        if (sq > EPS || reqSq - sq < EPS) {
            s.x += colX;
            s.y += colY;
            s.z += colZ;
            moved = true;
        }

        xColl = reqX != colX;
        zColl = reqZ != colZ;
        s.horizontalCollision = xColl || zColl;
        s.onGround = (reqY != colY) && reqY < 0.0;
        s.minorCollision = false;
        s.minorCollision = false;
        if (s.horizontalCollision) {
            s.vx = xColl ? 0.0 : s.vx;
            s.vz = zColl ? 0.0 : s.vz;
            s.minorCollision = isMinor(colX, colZ);
            s.minorCollision = s.minorCollision;
        }

        float speedFactor = world.speedFactorBelow(s.x, s.y, s.z, scratch);
        if (speedFactor != 1.0F) {
            s.vx *= speedFactor;
            s.vz *= speedFactor;
        }

    }

    private void friction(SolverState s, float f4) {
        s.vx *= f4;
        s.vz *= f4;
        s.vy = (s.vy - GRAVITY) * Y_DRAG;
    }

    private void collectScan(double dx, double dy, double dz) {
        double pad = profile.maxUpStep + 1.0E-3;
        world.collect(bx0 - Math.abs(dx) - pad, by0 - Math.abs(dy) - pad, bz0 - Math.abs(dz) - pad,
                bx1 + Math.abs(dx) + pad, by1 + Math.abs(dy) + pad, bz1 + Math.abs(dz) + pad, scratch);
    }

    private void collide(double mdx, double mdy, double mdz) {
        double dx = mdx;
        double dy = mdy;
        double dz = mdz;
        if (dy != 0.0) {
            dy = clip(1, dy);
            if (dy != 0.0) {
                by0 += dy;
                by1 += dy;
            }
        }
        if (Math.abs(dx) < Math.abs(dz)) {
            if (dz != 0.0) {
                dz = clip(2, dz);
                if (dz != 0.0) {
                    bz0 += dz;
                    bz1 += dz;
                }
            }
            if (dx != 0.0) dx = clip(0, dx);
        } else {
            if (dx != 0.0) {
                dx = clip(0, dx);
                if (dx != 0.0) {
                    bx0 += dx;
                    bx1 += dx;
                }
            }
            if (dz != 0.0) dz = clip(2, dz);
        }
        rdx = dx;
        rdy = dy;
        rdz = dz;
    }

    private double clip(int axis, double movement) {
        if (Math.abs(movement) < EPS) return 0.0;
        double minA = axis == 0 ? bx0 : axis == 1 ? by0 : bz0;
        double maxA = axis == 0 ? bx1 : axis == 1 ? by1 : bz1;
        int a1 = axis == 0 ? 1 : 0;
        int a2 = axis == 2 ? 1 : 2;
        double o1min = a1 == 0 ? bx0 : by0;
        double o1max = a1 == 0 ? bx1 : by1;
        double o2min = a2 == 0 ? bx0 : a2 == 1 ? by0 : bz0;
        double o2max = a2 == 0 ? bx1 : a2 == 1 ? by1 : bz1;
        for (int i = 0; i < scratch.size; i++) {
            int id = scratch.ids[i];
            if (!(world.max(id, a1) > o1min + EPS && world.min(id, a1) < o1max - EPS)) continue;
            if (!(world.max(id, a2) > o2min + EPS && world.min(id, a2) < o2max - EPS)) continue;
            if (movement > 0.0) {
                double gap = world.min(id, axis) - maxA;
                if (gap >= -EPS && gap < movement) movement = Math.max(0.0, gap);
            } else {
                double gap = world.max(id, axis) - minA;
                if (gap <= EPS && gap > movement) movement = Math.min(0.0, gap);
            }
        }
        return movement;
    }

    private boolean stepUp(double dx, double dy, double dz, double colX, double colY, double colZ, boolean down) {
        double ox0 = bx0;
        double oy0 = by0;
        double oz0 = bz0;
        double ox1 = bx1;
        double oy1 = by1;
        double oz1 = bz1;
        double sx0 = ox0;
        double sy0 = down ? oy0 + colY : oy0;
        double sz0 = oz0;
        double sx1 = ox1;
        double sy1 = down ? oy1 + colY : oy1;
        double sz1 = oz1;
        double scanY0 = sy0 - (down ? 0.0 : 1.0E-5);
        double scanX0 = sx0 + Math.min(0.0, dx);
        double scanX1 = sx1 + Math.max(0.0, dx);
        double scanZ0 = sz0 + Math.min(0.0, dz);
        double scanZ1 = sz1 + Math.max(0.0, dz);
        double scanY1 = sy1 + profile.maxUpStep;
        world.collect(scanX0, scanY0, scanZ0, scanX1, scanY1, scanZ1, scratch);
        scratch.heightCount = 0;
        float colYF = (float) colY;
        for (int i = 0; i < scratch.size; i++) {
            int id = scratch.ids[i];
            addHeight((float) (world.min(id, 1) - sy0), colYF);
            addHeight((float) (world.max(id, 1) - sy0), colYF);
        }
        sortHeights();
        double bestSq = colX * colX + colZ * colZ;
        stepFound = false;
        double[] heights = scratch.heights;
        int heightCount = scratch.heightCount;
        CollisionScratch outer = scratch;
        scratch = collideScratch;
        for (int i = 0; i < heightCount && !stepFound; i++) {
            double height = heights[i];
            bx0 = sx0;
            by0 = sy0;
            bz0 = sz0;
            bx1 = sx1;
            by1 = sy1;
            bz1 = sz1;
            collide(dx, height, dz);
            double stepSq = rdx * rdx + rdz * rdz;
            if (stepSq > bestSq) {
                double d = oy0 - sy0;
                stepResult[0] = rdx;
                stepResult[1] = rdy - d;
                stepResult[2] = rdz;
                stepFound = true;
                break;
            }
        }
        scratch = outer;
        bx0 = ox0;
        by0 = oy0;
        bz0 = oz0;
        bx1 = ox1;
        by1 = oy1;
        bz1 = oz1;
        return stepFound;
    }

    private void addHeight(float height, float collisionY) {
        if (height < 0.0F || height > (float) profile.maxUpStep || height == collisionY) return;
        for (int i = 0; i < scratch.heightCount; i++) {
            if (scratch.heights[i] == (double) height) return;
        }
        scratch.addHeight(height);
    }

    private void sortHeights() {
        for (int i = 1; i < scratch.heightCount; i++) {
            double v = scratch.heights[i];
            int j = i - 1;
            while (j >= 0 && scratch.heights[j] > v) {
                scratch.heights[j + 1] = scratch.heights[j];
                j--;
            }
            scratch.heights[j + 1] = v;
        }
    }

    private boolean isMinor(double colX, double colZ) {
        float rad = stateYaw * (float) (Math.PI / 180.0);
        double sin = sin(rad);
        double cos = cos(rad);
        double gx = inputX * cos - inputZ * sin;
        double gz = inputZ * cos + inputX * sin;
        double aLenSq = gx * gx + gz * gz;
        double mLenSq = colX * colX + colZ * colZ;
        if (aLenSq < 1.0E-5 || mLenSq < 1.0E-5) return false;
        double dot = gx * colX + gz * colZ;
        double ratio = dot / Math.sqrt(aLenSq * mLenSq);
        if (ratio > 1.0) ratio = 1.0;
        if (ratio < -1.0) ratio = -1.0;
        return Math.acos(ratio) < 0.13962634F;
    }

    private boolean canFallAtLeast(double dx, double dz) {
        world.collect(bx0 + dx, by0 - profile.maxUpStep - 1.0E-5, bz0 + dz,
                bx1 + dx, by0, bz1 + dz, scratch);
        for (int i = 0; i < scratch.size; i++) {
            int id = scratch.ids[i];
            if (world.max(id, 0) > bx0 + dx && world.min(id, 0) < bx1 + dx
                    && world.max(id, 1) > by0 - profile.maxUpStep - 1.0E-5 && world.min(id, 1) < by0
                    && world.max(id, 2) > bz0 + dz && world.min(id, 2) < bz1 + dz) {
                return false;
            }
        }
        return true;
    }

    private float sin(float rad) {
        return profile.sine262 ? McSineTable.sinStep262(rad) : McSineTable.sinStep(rad);
    }

    private float cos(float rad) {
        return profile.sine262 ? McSineTable.cosStep262(rad) : McSineTable.cosStep(rad);
    }
}