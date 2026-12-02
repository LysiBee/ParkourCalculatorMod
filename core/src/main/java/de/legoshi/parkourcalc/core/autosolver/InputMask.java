package de.legoshi.parkourcalc.core.autosolver;

public final class InputMask {

    public static final int W = 1;
    public static final int A = 2;
    public static final int S = 4;
    public static final int D = 8;
    public static final int JUMP = 16;
    public static final int SNEAK = 32;
    public static final int SPRINT = 64;
    public static final int ALL = 127;

    private InputMask() {
    }

    public static boolean has(int mask, int key) {
        return (mask & key) != 0;
    }

    public static int forward(int mask) {
        int f = has(mask, W) ? 1 : 0;
        if (has(mask, S)) f--;
        return f;
    }

    public static int strafe(int mask) {
        int s = has(mask, D) ? 1 : 0;
        if (has(mask, A)) s--;
        return s;
    }
}
