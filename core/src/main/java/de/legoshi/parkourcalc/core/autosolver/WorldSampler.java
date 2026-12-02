package de.legoshi.parkourcalc.core.autosolver;

public interface WorldSampler {

    int minX();

    int minY();

    int minZ();

    int sizeX();

    int sizeY();

    int sizeZ();

    void sampleBlock(int x, int y, int z, BlockConsumer consumer);

    interface BlockConsumer {
        void accept(double x0, double y0, double z0, double x1, double y1, double z1, float friction, float speedFactor, int flags);
    }
}
