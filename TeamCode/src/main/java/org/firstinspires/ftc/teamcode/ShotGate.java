package org.firstinspires.ftc.teamcode;

/** Проверка готовности к броску по нескольким свежим кадрам и измеренной скорости. */
public final class ShotGate {
    private static final long STABLE_NS = 350_000_000L;
    private static final long MAX_FRAME_AGE_NS = 250_000_000L;
    private long stableSince = -1;
    private long lastFrame = -1;
    private int frameCount;
    private int lastId = -1;

    public boolean update(long now, int id, long frameTime, boolean enabled,
                          boolean aimAligned, boolean driveInputIdle,
                          double measuredSpeed, double desiredSpeed, double speedTolerance) {
        boolean fresh = frameTime > 0 && now >= frameTime && now - frameTime <= MAX_FRAME_AGE_NS;
        boolean speedReady = Double.isFinite(measuredSpeed) && Double.isFinite(desiredSpeed)
                && Double.isFinite(speedTolerance) && desiredSpeed > 0 && speedTolerance >= 0
                && speedTolerance < desiredSpeed
                && Math.abs(measuredSpeed - desiredSpeed) <= speedTolerance;
        if (!enabled || !aimAligned || !driveInputIdle || !fresh || !speedReady || id < 0) {
            reset();
            return false;
        }
        if (id != lastId || (lastFrame >= 0 && (frameTime < lastFrame
                || frameTime - lastFrame > MAX_FRAME_AGE_NS))) reset();
        if (stableSince < 0) stableSince = now;
        if (frameTime != lastFrame) frameCount++;
        lastId = id;
        lastFrame = frameTime;
        return now - stableSince >= STABLE_NS && frameCount >= 3;
    }

    public void reset() {
        stableSince = -1;
        lastFrame = -1;
        frameCount = 0;
        lastId = -1;
    }
}
