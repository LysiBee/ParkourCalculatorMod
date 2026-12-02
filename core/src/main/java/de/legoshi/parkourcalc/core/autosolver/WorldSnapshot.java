package de.legoshi.parkourcalc.core.autosolver;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public final class WorldSnapshot {

    public static final int FLAG_CLIMBABLE = 1;
    public static final int FLAG_WATER = 2;
    public static final int FLAG_LAVA = 4;
    public static final int FLAG_COBWEB = 8;

    private final int minX;
    private final int minY;
    private final int minZ;
    private final int sizeX;
    private final int sizeY;
    private final int sizeZ;
    private final float[] friction;
    private final float[] speedFactor;
    private final byte[] flags;
    private final byte[] fluid;
    private final double[] cx0;
    private final double[] cy0;
    private final double[] cz0;
    private final double[] cx1;
    private final double[] cy1;
    private final double[] cz1;
    private final int[] cbx;
    private final int[] cby;
    private final int[] cbz;
    private final int cubeCount;
    private final Map<Long, int[]> sections;
    private final int[] cubeIds;

    private WorldSnapshot(Builder b) {
        this.minX = b.minX;
        this.minY = b.minY;
        this.minZ = b.minZ;
        this.sizeX = b.sizeX;
        this.sizeY = b.sizeY;
        this.sizeZ = b.sizeZ;
        this.friction = b.friction;
        this.speedFactor = b.speedFactor;
        this.flags = b.flags;
        this.fluid = b.fluid;
        this.cubeCount = b.cubes.size();
        this.cx0 = new double[cubeCount];
        this.cy0 = new double[cubeCount];
        this.cz0 = new double[cubeCount];
        this.cx1 = new double[cubeCount];
        this.cy1 = new double[cubeCount];
        this.cz1 = new double[cubeCount];
        this.cbx = new int[cubeCount];
        this.cby = new int[cubeCount];
        this.cbz = new int[cubeCount];
        Map<Long, List<Integer>> buckets = new HashMap<Long, List<Integer>>();
        for (int i = 0; i < cubeCount; i++) {
            double[] c = b.cubes.get(i);
            cx0[i] = c[0];
            cy0[i] = c[1];
            cz0[i] = c[2];
            cx1[i] = c[3];
            cy1[i] = c[4];
            cz1[i] = c[5];
            cbx[i] = (int) c[6];
            cby[i] = (int) c[7];
            cbz[i] = (int) c[8];
            long key = sectionKey(floor(c[0]) >> 4, floor(c[1]) >> 4, floor(c[2]) >> 4);
            List<Integer> list = buckets.get(key);
            if (list == null) {
                list = new ArrayList<Integer>();
                buckets.put(key, list);
            }
            list.add(i);
        }
        this.sections = new HashMap<Long, int[]>(buckets.size() * 2);
        this.cubeIds = new int[cubeCount];
        int offset = 0;
        for (Map.Entry<Long, List<Integer>> e : buckets.entrySet()) {
            List<Integer> list = e.getValue();
            int[] arr = new int[list.size()];
            for (int i = 0; i < arr.length; i++) {
                arr[i] = list.get(i);
                cubeIds[offset + i] = arr[i];
            }
            sections.put(e.getKey(), new int[] {offset, arr.length});
            offset += arr.length;
        }
    }

    public static WorldSnapshot sample(WorldSampler sampler) {
        Builder b = new Builder(sampler.minX(), sampler.minY(), sampler.minZ(),
                sampler.sizeX(), sampler.sizeY(), sampler.sizeZ());
        for (int y = b.minY; y < b.minY + b.sizeY; y++) {
            for (int z = b.minZ; z < b.minZ + b.sizeZ; z++) {
                for (int x = b.minX; x < b.minX + b.sizeX; x++) {
                    sampler.sampleBlock(x, y, z, b.consumer);
                }
            }
        }
        return b.build();
    }

    public static Builder builder(int minX, int minY, int minZ, int sizeX, int sizeY, int sizeZ) {
        return new Builder(minX, minY, minZ, sizeX, sizeY, sizeZ);
    }

    private static long sectionKey(int sx, int sy, int sz) {
        return ((long) (sy & 0x1FFFFF) << 42) | ((long) (sz & 0x1FFFFF) << 21) | (sx & 0x1FFFFF);
    }

    public int minX() { return minX; }
    public int minY() { return minY; }
    public int minZ() { return minZ; }
    public int sizeX() { return sizeX; }
    public int sizeY() { return sizeY; }
    public int sizeZ() { return sizeZ; }
    public int maxX() { return minX + sizeX - 1; }
    public int maxY() { return minY + sizeY - 1; }
    public int maxZ() { return minZ + sizeZ - 1; }

    public boolean contains(double x, double y, double z) {
        return x >= minX && x < minX + sizeX && y >= minY && y < minY + sizeY && z >= minZ && z < minZ + sizeZ;
    }

    public int flagsAt(int x, int y, int z) {
        if (x < minX || y < minY || z < minZ || x >= minX + sizeX || y >= minY + sizeY || z >= minZ + sizeZ) return 0;
        return flags[index(x, y, z)] & 0xFF;
    }

    public float frictionAt(int x, int y, int z) {
        if (x < minX || y < minY || z < minZ || x >= minX + sizeX || y >= minY + sizeY || z >= minZ + sizeZ) return 0.6F;
        return friction[index(x, y, z)];
    }

    public float speedFactorAt(int x, int y, int z) {
        if (x < minX || y < minY || z < minZ || x >= minX + sizeX || y >= minY + sizeY || z >= minZ + sizeZ) return 1.0F;
        return speedFactor[index(x, y, z)];
    }

    public float frictionBelow(double x, double y, double z, CollisionScratch sc) {
        double hw = 0.3;
        collect(x - hw, y - 0.76, z - hw, x + hw, y + 1.0E-4, z + hw, sc);
        int best = -1;
        double bestTop = -Double.MAX_VALUE;
        for (int i = 0; i < sc.size; i++) {
            int id = sc.ids[i];
            double top = cy1[id];
            if (top <= y + 1.0E-4 && top > bestTop) {
                bestTop = top;
                best = id;
            }
        }
        if (best >= 0) return frictionAt(cbx[best], cby[best], cbz[best]);
        return frictionAt(floor(x), floor(y - 1.0E-4), floor(z));
    }

    public float speedFactorBelow(double x, double y, double z, CollisionScratch sc) {
        double hw = 0.3;
        collect(x - hw, y - 0.76, z - hw, x + hw, y + 1.0E-4, z + hw, sc);
        int best = -1;
        double bestTop = -Double.MAX_VALUE;
        for (int i = 0; i < sc.size; i++) {
            int id = sc.ids[i];
            double top = cy1[id];
            if (top <= y + 1.0E-4 && top > bestTop) {
                bestTop = top;
                best = id;
            }
        }
        if (best >= 0) return speedFactorAt(cbx[best], cby[best], cbz[best]);
        return 1.0F;
    }

    public boolean fits(double x, double y, double z, double height, double halfWidth, CollisionScratch sc) {
        collect(x - halfWidth, y, z - halfWidth, x + halfWidth, y + height, z + halfWidth, sc);
        double eps = 1.0E-7;
        for (int i = 0; i < sc.size; i++) {
            int id = sc.ids[i];
            if (cx1[id] > x - halfWidth + eps && cx0[id] < x + halfWidth - eps
                    && cy1[id] > y + eps && cy0[id] < y + height - eps
                    && cz1[id] > z - halfWidth + eps && cz0[id] < z + halfWidth - eps) {
                return false;
            }
        }
        return true;
    }

    public boolean anyFlagInBox(double x0, double y0, double z0, double x1, double y1, double z1, int flag, CollisionScratch sc) {
        int bx0 = floor(x0);
        int by0 = floor(y0);
        int bz0 = floor(z0);
        int bx1 = floor(x1);
        int by1 = floor(y1);
        int bz1 = floor(z1);
        for (int y = by0; y <= by1; y++) {
            for (int z = bz0; z <= bz1; z++) {
                for (int x = bx0; x <= bx1; x++) {
                    if ((flagsAt(x, y, z) & flag) != 0) return true;
                }
            }
        }
        return false;
    }

    public boolean nearEdge(double x, double y, double z, double halfWidth, double height, CollisionScratch sc) {
        collect(x - halfWidth - 0.02, y - 0.02, z - halfWidth - 0.02,
                x + halfWidth + 0.02, y + height + 0.02, z + halfWidth + 0.02, sc);
        for (int i = 0; i < sc.size; i++) {
            int id = sc.ids[i];
            if (cy1[id] <= y + 0.02 || cy0[id] >= y + height - 0.02) continue;
            double gx = Math.max(0.0, Math.max(x - halfWidth - cx1[id], cx0[id] - (x + halfWidth)));
            double gz = Math.max(0.0, Math.max(z - halfWidth - cz1[id], cz0[id] - (z + halfWidth)));
            if (gx < 0.02 && gz < 0.02) return true;
        }
        collect(x - halfWidth, y - 1.0E-3, z - halfWidth, x + halfWidth, y + 1.0E-3, z + halfWidth, sc);
        boolean[] covered = new boolean[4];
        int coveredCount = 0;
        for (int i = 0; i < sc.size; i++) {
            int id = sc.ids[i];
            if (cy1[id] < y - 1.0E-3 || cy0[id] > y + 1.0E-3) continue;
            double loX = cx0[id] - 1.0E-3;
            double hiX = cx1[id] + 1.0E-3;
            double loZ = cz0[id] - 1.0E-3;
            double hiZ = cz1[id] + 1.0E-3;
            if (!covered[0] && x - halfWidth >= loX && x - halfWidth <= hiX && z - halfWidth >= loZ && z - halfWidth <= hiZ) {
                covered[0] = true;
                coveredCount++;
            }
            if (!covered[1] && x + halfWidth >= loX && x + halfWidth <= hiX && z - halfWidth >= loZ && z - halfWidth <= hiZ) {
                covered[1] = true;
                coveredCount++;
            }
            if (!covered[2] && x - halfWidth >= loX && x - halfWidth <= hiX && z + halfWidth >= loZ && z + halfWidth <= hiZ) {
                covered[2] = true;
                coveredCount++;
            }
            if (!covered[3] && x + halfWidth >= loX && x + halfWidth <= hiX && z + halfWidth >= loZ && z + halfWidth <= hiZ) {
                covered[3] = true;
                coveredCount++;
            }
        }
        return coveredCount > 0 && coveredCount < 4;
    }

    public void collect(double qx0, double qy0, double qz0, double qx1, double qy1, double qz1, CollisionScratch out) {
        out.reset();
        int sx0 = floor(qx0) >> 4;
        int sx1 = floor(qx1) >> 4;
        int sy0 = floor(qy0) >> 4;
        int sy1 = floor(qy1) >> 4;
        int sz0 = floor(qz0) >> 4;
        int sz1 = floor(qz1) >> 4;
        for (int sy = sy0; sy <= sy1; sy++) {
            for (int sz = sz0; sz <= sz1; sz++) {
                for (int sx = sx0; sx <= sx1; sx++) {
                    int[] bucket = sections.get(sectionKey(sx, sy, sz));
                    if (bucket == null) continue;
                    int end = bucket[0] + bucket[1];
                    for (int i = bucket[0]; i < end; i++) {
                        int id = cubeIds[i];
                        if (cx1[id] <= qx0 || cx0[id] >= qx1) continue;
                        if (cy1[id] <= qy0 || cy0[id] >= qy1) continue;
                        if (cz1[id] <= qz0 || cz0[id] >= qz1) continue;
                        out.addId(id);
                    }
                }
            }
        }
    }

    public int fluidAt(int x, int y, int z) {
        if (x < minX || y < minY || z < minZ || x >= minX + sizeX || y >= minY + sizeY || z >= minZ + sizeZ) return 0;
        return fluid[index(x, y, z)] & 0xFF;
    }

    public float fluidLevelAt(int x, int y, int z) {
        if (x < minX || y < minY || z < minZ || x >= minX + sizeX || y >= minY + sizeY || z >= minZ + sizeZ) return 0.0F;
        int f = fluid[index(x, y, z)] & 0xFF;
        return (f & 0x80) != 0 ? 1.0F : (f & 0x7F) / 9.0F;
    }

    public int modeAt(int x, int y, int z) {
        if (x < minX || y < minY || z < minZ || x >= minX + sizeX || y >= minY + sizeY || z >= minZ + sizeZ) return 0;
        return modeAt(index(x, y, z));
    }

    private int modeAt(int i) {
        int f = flags[i] & 0xFF;
        if ((f & FLAG_CLIMBABLE) != 0) return 1;
        if ((f & FLAG_COBWEB) != 0) return 2;
        return 0;
    }

    public int flagsBelow(double x, double y, double z, CollisionScratch sc) {
        int f = 0;
        int cx = floor(x);
        int cy = floor(y);
        int cz = floor(z);
        for (int dy = 0; dy <= 1; dy++) {
            for (int dz = -1; dz <= 1; dz++) {
                for (int dx = -1; dx <= 1; dx++) {
                    f |= flagsAt(cx + dx, cy + dy, cz + dz);
                }
            }
        }
        return f;
    }

    public int modeBelow(double x, double y, double z, CollisionScratch sc) {
        int cx = floor(x);
        int cy = floor(y);
        int cz = floor(z);
        for (int dy = 0; dy <= 1; dy++) {
            for (int dz = -1; dz <= 1; dz++) {
                for (int dx = -1; dx <= 1; dx++) {
                    int m = modeAt(cx + dx, cy + dy, cz + dz);
                    if (m != 0) return m;
                }
            }
        }
        return 0;
    }

    public float fluidHeightBelow(double x, double y, double z, CollisionScratch sc) {
        int cx = floor(x);
        int cy = floor(y);
        int cz = floor(z);
        float best = 0.0F;
        for (int dy = 0; dy <= 1; dy++) {
            for (int dz = -1; dz <= 1; dz++) {
                for (int dx = -1; dx <= 1; dx++) {
                    int bx = cx + dx;
                    int by = cy + dy;
                    int bz = cz + dz;
                    int f = fluidAt(bx, by, bz);
                    if ((f & FLAG_WATER) == 0) continue;
                    float h = (f & 0x80) != 0 ? 1.0F : (f & 0x7F) / 9.0F;
                    double atY;
                    double bx0 = bx;
                    double bx1 = bx + 1.0;
                    double bz0 = bz;
                    double bz1 = bz + 1.0;
                    double clampedX = x < bx0 ? bx0 : x > bx1 ? bx1 : x;
                    double clampedZ = z < bz0 ? bz0 : z > bz1 ? bz1 : z;
                    if (by != cy) {
                        if (by != cy - 1) continue;
                        atY = by + 1.0;
                        if (y <= atY) continue;
                    } else {
                        atY = by + h;
                    }
                    double rx = bx0 + 0.5 - clampedX;
                    double rz = bz0 + 0.5 - clampedZ;
                    if (rx * rx + rz * rz < 0.49) {
                        double depthRelative = atY - y;
                        if (depthRelative < 0.0) depthRelative = 0.0;
                        double total = depthRelative + 0.8888888888888888;
                        double fluidHeight = 1.0 / (total * total + 1.0) / 2.0 + 0.5;
                        if (fluidHeight > best) best = (float) fluidHeight;
                    }
                }
            }
        }
        return best;
    }

    public void waterFlow(double x, double y, double z, double[] flow, CollisionScratch sc) {
        flow[0] = 0.0;
        flow[1] = 0.0;
        flow[2] = 0.0;
        int cx = floor(x);
        int cy = floor(y);
        int cz = floor(z);
        for (int dy = 0; dy < 4; dy++) {
            for (int dz = -1; dz <= 1; dz++) {
                for (int dx = -1; dx <= 1; dx++) {
                    int bx = cx + dx;
                    int by = cy + dy;
                    int bz = cz + dz;
                    int f = fluidAt(bx, by, bz);
                    if ((f & FLAG_WATER) == 0) continue;
                    double d0 = Math.abs(x - (bx + 0.5));
                    double d1 = Math.abs(z - (bz + 0.5));
                    double d2 = Math.abs(y - (by + 0.5));
                    if (d0 < 0.4 && d1 < 0.4 && d2 < 0.4) {
                        double wgt = (0.4 - d0) * (0.4 - d1) * (0.4 - d2);
                        double j = (bx + 0.5) - x;
                        double k = (bz + 0.5) - z;
                        double len = j * j + k * k;
                        if (len > 0.0) {
                            j *= 1.0 / Math.sqrt(len);
                            k *= 1.0 / Math.sqrt(len);
                        }
                        j *= wgt * 0.014;
                        k *= wgt * 0.014;
                        flow[0] += j;
                        flow[2] += k;
                    }
                }
            }
        }
        flow[1] = (double) (float) y;
    }

    public boolean waterPush(double x, double y, double z, double vx, double vy, double vz,
            boolean crouching, double reachTop, CollisionScratch sc, double[] out) {
        boolean found = false;
        double flowX = 0.0;
        double flowZ = 0.0;
        double minX = x - 0.3;
        double maxX = x + 0.3;
        double minZ = z - 0.3;
        double maxZ = z + 0.3;
        double minY = y - 0.2 - 0.7;
        double maxY = reachTop + 0.7;
        int bx0 = floor(minX - 0.001);
        int bx1 = floor(maxX + 0.001);
        int by0 = floor(minY - 0.001);
        int by1 = floor(maxY + 0.001);
        int bz0 = floor(minZ - 0.001);
        int bz1 = floor(maxZ + 0.001);
        for (int by = by0; by <= by1; by++) {
            for (int bz = bz0; bz <= bz1; bz++) {
                for (int bx = bx0; bx <= bx1; bx++) {
                    int f = fluidAt(bx, by, bz);
                    if ((f & FLAG_WATER) == 0) continue;
                    double top = (f & 0x80) != 0 ? 1.0 : (f & 0x7F) / 9.0;
                    double topY = by + top;
                    if (topY < minY || topY > maxY) continue;
                    double overlap = Math.min(maxX, bx + 1.0) - Math.max(minX, bx);
                    double overlapZ = Math.min(maxZ, bz + 1.0) - Math.max(minZ, bz);
                    if (overlap <= 0.0 || overlapZ <= 0.0) continue;
                    found = true;
                    double px = Math.max(0.0, Math.max(minX - bx, bx + 1.0 - maxX));
                    double pz = Math.max(0.0, Math.max(minZ - bz, bz + 1.0 - maxZ));
                    double len = px * px + pz * pz;
                    if (len > 0.0) {
                        double s = 0.014 / Math.sqrt(len);
                        px *= s;
                        pz *= s;
                    }
                    double weight = overlap * overlapZ;
                    flowX += px * weight;
                    flowZ += pz * weight;
                }
            }
        }
        if (!found) return false;
        int cx = floor(x);
        int cz = floor(z);
        double mz = vz;
        if (vz == 0.0) mz = 1.0E-4;
        double mx = vx;
        if (vx == 0.0) mx = 1.0E-4;
        int edgeZ = mz > 0.0 ? floor(z + 0.3 - mz) : floor(z - 0.3 - mz);
        int edgeX = mx > 0.0 ? floor(x + 0.3 - mx) : floor(x - 0.3 - mx);
        int steps = 0;
        while (edgeX != cx && steps++ < 4) {
            if (solidAt(edgeX, floor(y), cz) || solidAt(edgeX, floor(y) + 1, cz)) break;
            edgeX = mx > 0.0 ? edgeX + 1 : edgeX - 1;
        }
        steps = 0;
        while (edgeZ != cz && steps++ < 4) {
            if (solidAt(cx, floor(y), edgeZ) || solidAt(cx, floor(y) + 1, edgeZ)) break;
            edgeZ = mz > 0.0 ? edgeZ + 1 : edgeZ - 1;
        }
        boolean blockedX = edgeX != cx && (solidAt(edgeX, floor(y), floor(z - 0.3)) || solidAt(edgeX, floor(y), floor(z + 0.3)));
        boolean blockedZ = edgeZ != cz && (solidAt(floor(x - 0.3), floor(y), edgeZ) || solidAt(floor(x + 0.3), floor(y), edgeZ));
        out[0] = blockedX ? 0.0 : flowX;
        out[1] = blockedZ ? 0.0 : flowZ;
        return true;
    }

    private boolean solidAt(int x, int y, int z) {
        CollisionScratch s = new CollisionScratch();
        collect(x, y, z, x + 1.0, y + 1.0, z + 1.0, s);
        for (int i = 0; i < s.size; i++) {
            int id = s.ids[i];
            if (cx1[id] >= x + 1.0 - 1.0E-7 && cx0[id] <= x + 1.0E-7
                && cy1[id] >= y + 1.0 - 1.0E-7 && cy0[id] <= y + 1.0E-7
                && cz1[id] >= z + 1.0 - 1.0E-7 && cz0[id] <= z + 1.0E-7) {
                return true;
            }
        }
        return false;
    }

    double min(int id, int axis) {
        return axis == 0 ? cx0[id] : axis == 1 ? cy0[id] : cz0[id];
    }

    double max(int id, int axis) {
        return axis == 0 ? cx1[id] : axis == 1 ? cy1[id] : cz1[id];
    }

    int cubeCount() {
        return cubeCount;
    }

    private int index(int x, int y, int z) {
        return ((y - minY) * sizeZ + (z - minZ)) * sizeX + (x - minX);
    }

    static int floor(double v) {
        int i = (int) v;
        return v < (double) i ? i - 1 : i;
    }

    public static final class Builder {

        private final int minX;
        private final int minY;
        private final int minZ;
        private final int sizeX;
        private final int sizeY;
        private final int sizeZ;
        private final float[] friction;
        private final float[] speedFactor;
        private final byte[] flags;
        private final byte[] fluid;
    private final List<double[]> cubes = new ArrayList<double[]>();
        private final WorldSampler.BlockConsumer consumer = new WorldSampler.BlockConsumer() {
            @Override
            public void accept(double x0, double y0, double z0, double x1, double y1, double z1,
                               float blockFriction, float blockSpeed, int blockFlags) {
                int bx = floor(x0);
                int by = floor(y0);
                int bz = floor(z0);
                if (inBounds(bx, by, bz)) {
                    int i = indexOf(bx, by, bz);
                    friction[i] = blockFriction;
                    speedFactor[i] = blockSpeed;
                    flags[i] = (byte) blockFlags;
                }
                if (x1 - x0 > 1.0E-7 && y1 - y0 > 1.0E-7 && z1 - z0 > 1.0E-7) {
                    cubes.add(new double[] {x0, y0, z0, x1, y1, z1, bx, by, bz});
                }
            }
        };

        Builder(int minX, int minY, int minZ, int sizeX, int sizeY, int sizeZ) {
            this.minX = minX;
            this.minY = minY;
            this.minZ = minZ;
            this.sizeX = Math.max(1, sizeX);
            this.sizeY = Math.max(1, sizeY);
            this.sizeZ = Math.max(1, sizeZ);
            this.friction = new float[this.sizeX * this.sizeY * this.sizeZ];
            this.speedFactor = new float[this.friction.length];
            this.flags = new byte[this.friction.length];
        this.fluid = new byte[this.friction.length];
            Arrays.fill(friction, 0.6F);
            Arrays.fill(speedFactor, 1.0F);
        }

        public void fluid(int x, int y, int z, float level, boolean water) {
        if (!inBounds(x, y, z)) return;
        int l = level >= 8.0F / 9.0F ? 0x80 : (int) (level * 9.0F);
        if (l > 0x7F) l = 0x7F;
        fluid[indexOf(x, y, z)] = (byte) ((water ? FLAG_WATER : FLAG_LAVA) | (l & 0x7F));
    }

    public void block(int x, int y, int z, float blockFriction, float blockSpeed, int blockFlags) {
            if (!inBounds(x, y, z)) return;
            int i = indexOf(x, y, z);
            friction[i] = blockFriction;
            speedFactor[i] = blockSpeed;
            flags[i] = (byte) blockFlags;
        }

        public void collisionBox(double x0, double y0, double z0, double x1, double y1, double z1) {
            cubes.add(new double[] {x0, y0, z0, x1, y1, z1, floor(x0), floor(y0), floor(z0)});
        }

        public WorldSnapshot build() {
            return new WorldSnapshot(this);
        }

        private boolean inBounds(int x, int y, int z) {
            return x >= minX && y >= minY && z >= minZ && x < minX + sizeX && y < minY + sizeY && z < minZ + sizeZ;
        }

        private int indexOf(int x, int y, int z) {
            return ((y - minY) * sizeZ + (z - minZ)) * sizeX + (x - minX);
        }
    }
}