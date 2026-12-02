package de.legoshi.parkourcalc.core.autosolver;

import de.legoshi.parkourcalc.core.McVersion;

public final class PhysicsProfile {

    public final boolean modern;
    public final boolean combinedInertia;
    public final boolean sine262;
    public final boolean floatSprintBoost;
    public final boolean sneakEdge;
    public final double maxUpStep;
    public final double halfWidth;
    public final double standHeight;
    public final double crouchHeight;
    public final double jumpVelocity;
    public final double gravity;

    public PhysicsProfile(boolean modern, boolean combinedInertia, boolean sine262, boolean floatSprintBoost,
                          boolean sneakEdge, double maxUpStep, double halfWidth, double standHeight,
                          double crouchHeight, double jumpVelocity, double gravity) {
        this.modern = modern;
        this.combinedInertia = combinedInertia;
        this.sine262 = sine262;
        this.floatSprintBoost = floatSprintBoost;
        this.sneakEdge = sneakEdge;
        this.maxUpStep = maxUpStep;
        this.halfWidth = halfWidth;
        this.standHeight = standHeight;
        this.crouchHeight = crouchHeight;
        this.jumpVelocity = jumpVelocity;
        this.gravity = gravity;
    }

    public static PhysicsProfile forVersion(String mcVersion) {
        boolean modern = !(mcVersion != null && (mcVersion.startsWith("1.8") || mcVersion.startsWith("1.12")));
        boolean perAxisModern = McVersion.atMost(mcVersion, 21, 4) && McVersion.atLeast(mcVersion, 9, 0);
        boolean combined = modern && !perAxisModern;
        boolean sine262 = McVersion.isYearVersioned(mcVersion) || (mcVersion != null && mcVersion.startsWith("26."));
        boolean floatBoost = McVersion.atMost(mcVersion, 20, 4);
        return new PhysicsProfile(modern, combined, sine262, floatBoost, true, 0.6, 0.3, 1.8, 1.5, 0.42, 0.08);
    }

    public static PhysicsProfile modern() {
        return new PhysicsProfile(true, true, true, false, true, 0.6, 0.3, 1.8, 1.5, 0.42, 0.08);
    }
}
