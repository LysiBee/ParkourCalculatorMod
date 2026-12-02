package de.legoshi.parkourcalc.core.autosolver;

import de.legoshi.parkourcalc.core.anglesolver.solver.McSineTable;

public final class YawLattice {

    private static final double DEG = Math.PI / 180.0;
    private static final int BUCKETS = McSineTable.SIZE;

    private YawLattice() {
    }

    public static int bucket(float yawDeg, boolean sine262) {
        float rad = yawDeg * (float) (Math.PI / 180.0);
        if (sine262) {
            return (int) ((long) ((double) rad * McSineTable.INDEX_FROM_RAD_262) & 65535L);
        }
        return (int) (rad * McSineTable.INDEX_FROM_RAD) & McSineTable.MASK;
    }

    public static float bucketYaw(int bucket, boolean sine262) {
        int b = bucket & (BUCKETS - 1);
        if (sine262) {
            double rad = (b + 0.5) / McSineTable.INDEX_FROM_RAD_262;
            return (float) (rad / DEG);
        }
        double rad = (b + 0.5) / (double) McSineTable.INDEX_FROM_RAD;
        return (float) (rad / DEG);
    }

    public static float snap(float yawDeg, boolean sine262) {
        return bucketYaw(bucket(yawDeg, sine262), sine262);
    }

    public static float wrap(float yawDeg) {
        float y = yawDeg % 360.0F;
        if (y >= 180.0F) y -= 360.0F;
        if (y < -180.0F) y += 360.0F;
        return y;
    }

    public static float toward(double fromX, double fromZ, double toX, double toZ) {
        double dx = toX - fromX;
        double dz = toZ - fromZ;
        if (Math.abs(dx) < 1.0E-9 && Math.abs(dz) < 1.0E-9) return 0.0F;
        return (float) Math.toDegrees(Math.atan2(-dx, dz));
    }

    public static float ofVelocity(double vx, double vz) {
        if (vx * vx + vz * vz < 1.0E-12) return 0.0F;
        return (float) Math.toDegrees(Math.atan2(-vx, vz));
    }

    public static float[] build(float center, float spread, int steps, boolean sine262) {
        float[] out = new float[steps * 2 + 1];
        int i = 0;
        out[i++] = snap(center, sine262);
        for (int k = 1; k <= steps; k++) {
            float delta = spread * k / steps;
            out[i++] = snap(wrap(center + delta), sine262);
            out[i++] = snap(wrap(center - delta), sine262);
        }
        return out;
    }
}
