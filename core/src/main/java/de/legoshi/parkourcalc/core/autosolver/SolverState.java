package de.legoshi.parkourcalc.core.autosolver;

public final class SolverState {

    public double x;
    public double y;
    public double z;
    public double vx;
    public double vy;
    public double vz;
    public float yaw;
    public boolean onGround;
    public boolean sprinting;
    public boolean crouching;
    public boolean horizontalCollision;
    public boolean minorCollision;
    public int jumpCooldown;
    public int sprintTriggerTime;
    public boolean collidedVertically;
    public boolean minorCollisionPrev;
    public double prevY;

    public SolverState copy() {
        SolverState s = new SolverState();
        s.set(this);
        return s;
    }

    public void set(SolverState o) {
        x = o.x;
        y = o.y;
        z = o.z;
        vx = o.vx;
        vy = o.vy;
        vz = o.vz;
        yaw = o.yaw;
        onGround = o.onGround;
        sprinting = o.sprinting;
        crouching = o.crouching;
        horizontalCollision = o.horizontalCollision;
        minorCollision = o.minorCollision;
        jumpCooldown = o.jumpCooldown;
        sprintTriggerTime = o.sprintTriggerTime;
        collidedVertically = o.collidedVertically;
        prevY = o.prevY;
    }

    public double horizontalSpeedSq() {
        return vx * vx + vz * vz;
    }

    public double horizontalSpeed() {
        return Math.sqrt(vx * vx + vz * vz);
    }
}