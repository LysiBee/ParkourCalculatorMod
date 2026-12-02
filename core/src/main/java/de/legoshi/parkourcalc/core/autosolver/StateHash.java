package de.legoshi.parkourcalc.core.autosolver;

public final class StateHash {

    private static final long MIX = -7046029254386353131L;

    private StateHash() {
    }

    public static long hash(SolverState s, WorldSnapshot world, CollisionScratch scratch) {
        boolean edge = world.nearEdge(s.x, s.y, s.z, 0.3, s.crouching ? 1.5 : 1.8, scratch);
        double res = edge ? 0.001 : 0.02;
        long h = mix(quant(s.x, res));
        h = mix(h ^ quant(s.y, res));
        h = mix(h ^ quant(s.z, res));
        double vres = edge ? 0.0005 : 0.01;
        h = mix(h ^ quant(s.vx, vres));
        h = mix(h ^ quant(s.vy, edge ? 0.0005 : 0.005));
        h = mix(h ^ quant(s.vz, vres));
        int sector = (int) Math.floor((Math.toDegrees(Math.atan2(s.vx, s.vz)) + 180.0) / 22.5);
        if (sector > 15) sector = 0;
        long flags = (s.onGround ? 1 : 0) | (s.sprinting ? 2 : 0) | (s.crouching ? 4 : 0);
        flags |= ((long) (s.jumpCooldown > 0 ? 1 : 0) << 3);
        flags |= ((long) (sector & 15) << 4);
        h = mix(h ^ flags);
        return h;
    }

    public static long niche(SolverState s, GuidanceField guide) {
        double speed = Math.sqrt(s.vx * s.vx + s.vz * s.vz);
        int speedBin = (int) (speed * 2.0);
        if (speedBin > 7) speedBin = 7;
        int quadrant = (int) Math.floor((Math.toDegrees(Math.atan2(s.vx, s.vz)) + 180.0) / 45.0);
        if (quadrant > 7) quadrant = 0;
        long behavior = speedBin | ((long) quadrant << 3) | ((s.onGround ? 1L : 0L) << 6)
                | ((s.sprinting ? 1L : 0L) << 7) | ((s.crouching ? 1L : 0L) << 8);
        return (guide.cellKey(s.x, s.y, s.z) << 12) ^ behavior;
    }

    private static long quant(double v, double res) {
        return (long) Math.floor(v / res + 0.5);
    }

    private static long mix(long v) {
        long z = v * MIX;
        z ^= z >>> 33;
        z *= -49064778989728563L;
        z ^= z >>> 33;
        z *= -4265267296055464877L;
        z ^= z >>> 33;
        return z;
    }
}
