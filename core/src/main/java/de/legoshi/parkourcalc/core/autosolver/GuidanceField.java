package de.legoshi.parkourcalc.core.autosolver;

public final class GuidanceField {

    private static final int UNREACHABLE = 1 << 20;

    private final int minX;
    private final int minY;
    private final int minZ;
    private final int sizeX;
    private final int sizeY;
    private final int sizeZ;
    private final int[] dist;

    private GuidanceField(int minX, int minY, int minZ, int sizeX, int sizeY, int sizeZ, int[] dist) {
        this.minX = minX;
        this.minY = minY;
        this.minZ = minZ;
        this.sizeX = sizeX;
        this.sizeY = sizeY;
        this.sizeZ = sizeZ;
        this.dist = dist;
    }

    public static GuidanceField build(WorldSnapshot world, Goal goal) {
        int sx = world.sizeX();
        int sy = world.sizeY();
        int sz = world.sizeZ();
        int n = sx * sy * sz;
        int[] dist = new int[n];
        int[] queue = new int[n];
        java.util.Arrays.fill(dist, UNREACHABLE);
        int head = 0;
        int tail = 0;

        int gx0 = clamp(WorldSnapshot.floor(goal.x0) - world.minX(), 0, sx - 1);
        int gx1 = clamp(WorldSnapshot.floor(goal.x1) - world.minX(), 0, sx - 1);
        int gy0 = clamp(WorldSnapshot.floor(goal.y0) - world.minY(), 0, sy - 1);
        int gy1 = clamp(WorldSnapshot.floor(goal.y1) - world.minY(), 0, sy - 1);
        int gz0 = clamp(WorldSnapshot.floor(goal.z0) - world.minZ(), 0, sz - 1);
        int gz1 = clamp(WorldSnapshot.floor(goal.z1) - world.minZ(), 0, sz - 1);
        for (int y = gy0 - 1; y <= gy1; y++) {
            if (y < 0 || y >= sy) continue;
            for (int z = gz0 - 1; z <= gz1 + 1; z++) {
                if (z < 0 || z >= sz) continue;
                for (int x = gx0 - 1; x <= gx1 + 1; x++) {
                    if (x < 0 || x >= sx) continue;
                    int idx = (y * sz + z) * sx + x;
                    if (dist[idx] == 0) continue;
                    dist[idx] = 0;
                    queue[tail++] = idx;
                }
            }
        }

        CollisionScratch scratch = new CollisionScratch();
        int[] offsets = new int[8 * 6 * 3];
        int cursor = 0;
        for (int dy = -4; dy <= 1; dy++) {
            for (int dz = -1; dz <= 1; dz++) {
                for (int dx = -1; dx <= 1; dx++) {
                    if (dx == 0 && dz == 0) continue;
                    offsets[cursor++] = dx;
                    offsets[cursor++] = dy;
                    offsets[cursor++] = dz;
                }
            }
        }
        int stride = 3;
        while (head < tail) {
            int idx = queue[head++];
            int x = idx % sx;
            int z = (idx / sx) % sz;
            int y = idx / (sx * sz);
            int next = dist[idx] + 1;
            for (int o = 0; o < offsets.length; o += stride) {
                int nx = x + offsets[o];
                int ny = y + offsets[o + 1];
                int nz = z + offsets[o + 2];
                if (nx < 0 || ny < 0 || nz < 0 || nx >= sx || ny >= sy || nz >= sz) continue;
                int nidx = (ny * sz + nz) * sx + nx;
                if (dist[nidx] != UNREACHABLE) continue;
                if (!walkable(world, nx, ny, nz, scratch)) continue;
                dist[nidx] = next;
                queue[tail++] = nidx;
            }
        }

        return new GuidanceField(world.minX(), world.minY(), world.minZ(), sx, sy, sz, dist);
    }

    private static boolean walkable(WorldSnapshot world, int cx, int cy, int cz, CollisionScratch scratch) {
        double px = world.minX() + cx + 0.5;
        double pz = world.minZ() + cz + 0.5;
        double py = world.minY() + cy;
        if (world.fits(px, py, pz, 1.8, 0.3, scratch) && supported(world, px, py, pz, scratch)) return true;
        return world.fits(px, py + 0.5, pz, 1.8, 0.3, scratch) && supported(world, px, py + 0.5, pz, scratch);
    }

    private static boolean supported(WorldSnapshot world, double px, double py, double pz, CollisionScratch scratch) {
        world.collect(px - 0.25, py - 0.6, pz - 0.25, px + 0.25, py + 1.0E-4, pz + 0.25, scratch);
        return scratch.size > 0;
    }

    public float distanceAt(double x, double y, double z) {
        int cx = clamp(WorldSnapshot.floor(x) - minX, 0, sizeX - 1);
        int cy = clamp(WorldSnapshot.floor(y) - minY, 0, sizeY - 1);
        int cz = clamp(WorldSnapshot.floor(z) - minZ, 0, sizeZ - 1);
        int d = dist[(cy * sizeZ + cz) * sizeX + cx];
        if (d >= UNREACHABLE) return 1.0E9F;
        return d;
    }

    public long cellKey(double x, double y, double z) {
        int cx = clamp(WorldSnapshot.floor(x) - minX, 0, sizeX - 1);
        int cy = clamp(WorldSnapshot.floor(y) - minY, 0, sizeY - 1);
        int cz = clamp(WorldSnapshot.floor(z) - minZ, 0, sizeZ - 1);
        return ((long) cy << 42) | ((long) cz << 21) | cx;
    }

    public float bestDirection(double x, double y, double z) {
        int cx = clamp(WorldSnapshot.floor(x) - minX, 0, sizeX - 1);
        int cy = clamp(WorldSnapshot.floor(y) - minY, 0, sizeY - 1);
        int cz = clamp(WorldSnapshot.floor(z) - minZ, 0, sizeZ - 1);
        int bestD = dist[(cy * sizeZ + cz) * sizeX + cx];
        int bx = 0;
        int bz = 0;
        boolean found = false;
        for (int dy = -1; dy <= 1; dy++) {
            for (int dz = -2; dz <= 2; dz++) {
                for (int dx = -2; dx <= 2; dx++) {
                    if (dx == 0 && dz == 0 && dy == 0) continue;
                    int ax = cx + dx;
                    int ay = cy + dy;
                    int az = cz + dz;
                    if (ax < 0 || ay < 0 || az < 0 || ax >= sizeX || ay >= sizeY || az >= sizeZ) continue;
                    int d = dist[(ay * sizeZ + az) * sizeX + ax];
                    if (d < bestD) {
                        bestD = d;
                        bx = dx;
                        bz = dz;
                        found = true;
                    }
                }
            }
        }
        if (!found) return Float.NaN;
        return (float) Math.toDegrees(Math.atan2(-bx, bz));
    }

    private static int clamp(int v, int lo, int hi) {
        return v < lo ? lo : v > hi ? hi : v;
    }
}