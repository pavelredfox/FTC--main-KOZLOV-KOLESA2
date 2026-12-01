package org.firstinspires.ftc.teamcode;

/** Compare against a fixed anchor, not just the previous frame (detect slow drift). */
public final class TargetStability {
    private AprilTagCamera.Target anchor;
    public void reset() { anchor = null; }
    public boolean update(AprilTagCamera.Target t, long now, double meters, double degrees) {
        if (t == null || !t.isFresh(now) || !Double.isFinite(meters) || meters <= 0
                || !Double.isFinite(degrees) || degrees <= 0) { reset(); return false; }
        if (anchor == null || anchor.id != t.id || t.frameTimeNs < anchor.frameTimeNs
                || !within(anchor, t, meters, degrees)) { anchor = t; return false; }
        return true;
    }
    static boolean within(AprilTagCamera.Target a, AprilTagCamera.Target b, double meters, double degrees) {
        return Math.hypot(Math.hypot(a.rightMeters - b.rightMeters, a.forwardMeters - b.forwardMeters),
                    a.upMeters - b.upMeters) <= meters
                && Math.abs(Ballistics.angleDifference(a.yaw, b.yaw)) <= degrees
                && Math.abs(Ballistics.angleDifference(a.pitch, b.pitch)) <= degrees
                && Math.abs(Ballistics.angleDifference(a.roll, b.roll)) <= degrees;
    }
}
