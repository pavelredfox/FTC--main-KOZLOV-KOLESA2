package org.firstinspires.ftc.teamcode;

/** Geometry + ideal ballistics + empirically calibrated motor-speed conversion. */
public final class ShotPlanner {
    private ShotPlanner() { }
    public static final class Settings {
        public double angle = 78;
        public double cameraYaw = Double.NaN, cameraPitch = Double.NaN, cameraRoll = Double.NaN;
        public double cameraRight = Double.NaN, cameraForward = Double.NaN, cameraUp = Double.NaN;
        public double minRange = Double.NaN, maxRange = Double.NaN;
        public double minHeight = Double.NaN, maxHeight = Double.NaN;
        public double ticksPerMps = Double.NaN, ticksOffset = Double.NaN;
        public double minTicks = Double.NaN, maxTicks = Double.NaN;
        // Observed SDK cluster angles in a physically tested scoring position.
        public double goalYaw = Double.NaN, goalPitch = Double.NaN, goalRoll = Double.NaN;
        public double poseTolerance = Double.NaN;
        public boolean valid() {
            for (double value : new double[]{angle, cameraYaw, cameraPitch, cameraRoll,
                    cameraRight, cameraForward, cameraUp, minRange, maxRange, minHeight,
                    maxHeight, ticksPerMps, ticksOffset, minTicks, maxTicks,
                    goalYaw, goalPitch, goalRoll, poseTolerance})
                if (!Double.isFinite(value)) return false;
            return angle > 0 && angle < 90 && Math.abs(cameraYaw) < 90
                    && Math.abs(cameraPitch) < 90 && Math.abs(cameraRoll) < 45
                    && minRange > 0 && maxRange > minRange && maxHeight > minHeight
                    && ticksPerMps > 0 && ticksOffset >= 0 && minTicks > 0 && maxTicks > minTicks
                    && Math.abs(goalYaw) <= 180 && Math.abs(goalPitch) <= 180
                    && poseTolerance > 0 && poseTolerance < 45
                    && Math.abs(goalRoll) + poseTolerance < 90;
        }
    }
    public static final class Plan {
        public final boolean valid;
        public final String reason;
        public final double right, forward, height, range, yawError, ticks;
        public final Ballistics.Arc arc;
        private Plan(String reason, double[] xyz, double ticks, Ballistics.Arc arc) {
            valid = reason.isEmpty(); this.reason = reason;
            right = xyz[0]; forward = xyz[1]; height = xyz[2];
            range = Math.hypot(right, forward);
            yawError = Math.toDegrees(Math.atan2(right, forward));
            this.ticks = ticks; this.arc = arc;
        }
    }
    public static Plan solve(AprilTagCamera.Target target, long now, Settings s,
                             CameraConfig.Alliance alliance) {
        double[] xyz = {Double.NaN, Double.NaN, Double.NaN};
        if (target == null || !target.isFresh(now)) return new Plan("No fresh CELL pose", xyz, 0, null);
        if (!target.belongsTo(alliance)) return new Plan("Select own alliance CELL", xyz, 0, null);
        if (!target.upright()) return new Plan("CELL upside down", xyz, 0, null);
        if (s == null || !s.valid()) return new Plan("Fill trajectory calibration", xyz, 0, null);
        xyz = Ballistics.cameraToMuzzle(target.rightMeters, target.forwardMeters, target.upMeters,
                s.cameraYaw, s.cameraPitch, s.cameraRoll, s.cameraRight, s.cameraForward, s.cameraUp);
        for (double value : xyz) if (!Double.isFinite(value))
            return new Plan("Invalid muzzle transform", xyz, 0, null);
        if (xyz[1] <= 0) return new Plan("Opening behind muzzle", xyz, 0, null);
        double range = Math.hypot(xyz[0], xyz[1]);
        if (range < s.minRange || range > s.maxRange || xyz[2] < s.minHeight || xyz[2] > s.maxHeight)
            return new Plan("Outside tested distance/height: reposition robot", xyz, 0, null);
        if (Math.abs(Ballistics.angleDifference(target.yaw, s.goalYaw)) > s.poseTolerance
                || Math.abs(Ballistics.angleDifference(target.pitch, s.goalPitch)) > s.poseTolerance
                || Math.abs(Ballistics.angleDifference(target.roll, s.goalRoll)) > s.poseTolerance)
            return new Plan("CELL pose outside tested envelope", xyz, 0, null);
        Ballistics.Arc arc = Ballistics.descendingArc(range, xyz[2], s.angle);
        if (arc == null) return new Plan("No descending arc: reposition robot", xyz, 0, null);
        double ticks = s.ticksOffset + s.ticksPerMps * arc.speed;
        // Never clamp: clamping changes the trajectory and may send the ball into the rim.
        if (!Double.isFinite(ticks) || ticks < s.minTicks || ticks > s.maxTicks)
            return new Plan("Required motor speed outside tested limits", xyz, 0, arc);
        return new Plan("", xyz, ticks, arc);
    }
}
