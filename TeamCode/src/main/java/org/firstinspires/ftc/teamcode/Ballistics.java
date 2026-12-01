package org.firstinspires.ftc.teamcode;

/** Ideal projectile model: meters, seconds, fixed elevation above a level floor. */
public final class Ballistics {
    private Ballistics() { }
    public static final double G = 9.80665;
    public static final class Arc {
        public final double speed, flightSeconds, verticalSpeedAtTarget, apexHeight;
        private Arc(double speed, double time, double vz, double apex) {
            this.speed = speed; flightSeconds = time; verticalSpeedAtTarget = vz; apexHeight = apex;
        }
    }
    /** Null for unreachable goals or goals reached on ascent / at the apex. */
    public static Arc descendingArc(double range, double height, double angleDegrees) {
        if (!Double.isFinite(range) || range <= 0 || !Double.isFinite(height)
                || !Double.isFinite(angleDegrees) || angleDegrees <= 0 || angleDegrees >= 90) return null;
        double angle = Math.toRadians(angleDegrees), c = Math.cos(angle), s = Math.sin(angle);
        double drop = range * Math.tan(angle) - height;
        if (drop <= 0) return null;
        double v = Math.sqrt(G * range * range / (2 * c * c * drop));
        double time = range / (v * c), vz = v * s - G * time;
        double apex = v * v * s * s / (2 * G);
        if (!Double.isFinite(v) || !Double.isFinite(time) || !Double.isFinite(apex) || vz >= -1e-6)
            return null;
        return new Arc(v, time, vz, apex);
    }
    /** Camera to muzzle-level axes: roll, pitch up, yaw right, then translation.
     * Offsets: camera center relative to muzzle, in level turret axes (right/forward/up).
     * Robot must be level; IMU compensation is not implemented. */
    public static double[] cameraToMuzzle(double x, double y, double z,
            double yawDeg, double pitchDeg, double rollDeg, double dx, double dy, double dz) {
        double r = Math.toRadians(rollDeg), p = Math.toRadians(pitchDeg), a = Math.toRadians(yawDeg);
        double xr = x * Math.cos(r) + z * Math.sin(r), zr = -x * Math.sin(r) + z * Math.cos(r);
        double yp = y * Math.cos(p) - zr * Math.sin(p), zp = y * Math.sin(p) + zr * Math.cos(p);
        return new double[]{xr * Math.cos(a) + yp * Math.sin(a) + dx,
                -xr * Math.sin(a) + yp * Math.cos(a) + dy, zp + dz};
    }
    static double angleDifference(double a, double b) { return Math.IEEEremainder(a - b, 360); }
}
