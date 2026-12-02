package de.legoshi.parkourcalc.core.autosolver;

public final class CollisionScratch {

    int[] ids = new int[256];
    int size;
    double[] heights = new double[16];
    int heightCount;

    public void reset() {
        size = 0;
        heightCount = 0;
    }

    void addId(int id) {
        if (size == ids.length) {
            int[] grown = new int[ids.length * 2];
            System.arraycopy(ids, 0, grown, 0, ids.length);
            ids = grown;
        }
        ids[size++] = id;
    }

    void addHeight(double height) {
        if (heightCount == heights.length) {
            double[] grown = new double[heights.length * 2];
            System.arraycopy(heights, 0, grown, 0, heights.length);
            heights = grown;
        }
        heights[heightCount++] = height;
    }
    public void copyFrom(CollisionScratch o) {
        size = o.size;
        System.arraycopy(o.ids, 0, ids, 0, o.size);
    }
}
