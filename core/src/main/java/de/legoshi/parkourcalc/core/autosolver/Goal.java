package de.legoshi.parkourcalc.core.autosolver;

public final class Goal {

    public final double x0;
    public final double y0;
    public final double z0;
    public final double x1;
    public final double y1;
    public final double z1;

    public Goal(double x0, double y0, double z0, double x1, double y1, double z1) {
        this.x0 = Math.min(x0, x1);
        this.y0 = Math.min(y0, y1);
        this.z0 = Math.min(z0, z1);
        this.x1 = Math.max(x0, x1);
        this.y1 = Math.max(y0, y1);
        this.z1 = Math.max(z0, z1);
    }

    public static Goal block(int x, int y, int z) {
        return new Goal(x, y, z, x + 1.0, y + 2.0, z + 1.0);
    }

    public boolean reached(SolverState s) {
        double bottom = s.crouching ? 1.5 : 1.8;
        return s.x + 0.3 >= x0 && s.x - 0.3 <= x1
                && s.y + bottom >= y0 && s.y <= y1
                && s.z + 0.3 >= z0 && s.z - 0.3 <= z1;
    }

    public boolean intersectsBox(double x0, double y0, double z0, double bx1, double by1, double bz1) {
        return x0 <= this.x1 && bx1 >= this.x0 && y0 <= this.y1 && by1 >= this.y0 && z0 <= this.z1 && bz1 >= this.z0;
    }

    public double distance(double x, double y, double z) {
        double dx = x < x0 ? x0 - x : x > x1 ? x - x1 : 0.0;
        double dy = y < y0 ? y0 - y : y > y1 ? y - y1 : 0.0;
        double dz = z < z0 ? z0 - z : z > z1 ? z - z1 : 0.0;
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }

    public double centerX() {
        return (x0 + x1) * 0.5;
    }

    public double centerY() {
        return (y0 + y1) * 0.5;
    }

    public double centerZ() {
        return (z0 + z1) * 0.5;
    }
}
