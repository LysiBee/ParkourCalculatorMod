package de.legoshi.parkourcalc.core.autosolver;

public final class LongOpenSet {

    private long[] table;
    private int size;

    public LongOpenSet(int expected) {
        int capacity = 16;
        while (capacity < expected * 2) capacity <<= 1;
        table = new long[capacity];
    }

    public boolean add(long value) {
        long v = value == 0L ? 1L : value;
        if ((size + 1) * 2 > table.length) grow();
        return insert(v);
    }

    public int size() {
        return size;
    }

    private boolean insert(long v) {
        int mask = table.length - 1;
        int i = (int) (v ^ (v >>> 32)) & mask;
        while (table[i] != 0L) {
            if (table[i] == v) return false;
            i = (i + 1) & mask;
        }
        table[i] = v;
        size++;
        return true;
    }

    private void grow() {
        long[] old = table;
        table = new long[old.length * 2];
        size = 0;
        for (long v : old) {
            if (v != 0L) insert(v);
        }
    }
}
