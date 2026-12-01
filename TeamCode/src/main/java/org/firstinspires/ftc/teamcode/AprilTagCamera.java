package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.*;

/** SDK 12 BIOBUZZ cluster pose origin: approximately the CELL opening center. */
public final class AprilTagCamera implements AutoCloseable {
    public static final long MAX_FRAME_AGE_NS = 250_000_000L;
    private final AprilTagProcessor processor;
    private final VisionPortal portal;
    private List<Target> targets = Collections.emptyList();

    public static final class Target {
        /** Internal cluster key (30/34/38/42), NOT a detected single tag ID. */
        public final int id;
        public final String name;
        public final long frameTimeNs;
        public final int percentVisible;
        /** Camera coordinates in meters: right, forward, up. No pixel coordinates. */
        public final double rightMeters, forwardMeters, upMeters, distanceMeters;
        public final double yaw, pitch, roll;
        public Target(String name, AprilTagPoseFtc pose, int percentVisible, long frameTimeNs) {
            this.name = name;
            this.id = clusterKey(name);
            this.frameTimeNs = frameTimeNs;
            this.percentVisible = percentVisible;
            rightMeters = pose == null ? Double.NaN : pose.x;
            forwardMeters = pose == null ? Double.NaN : pose.y;
            upMeters = pose == null ? Double.NaN : pose.z;
            yaw = pose == null ? Double.NaN : pose.yaw;
            pitch = pose == null ? Double.NaN : pose.pitch;
            roll = pose == null ? Double.NaN : pose.roll;
            distanceMeters = distanceMeters(pose);
        }
        public boolean isFresh(long now) {
            long age = now - frameTimeNs;
            return frameTimeNs > 0 && age >= 0 && age <= MAX_FRAME_AGE_NS && id >= 0
                    && Double.isFinite(distanceMeters) && Double.isFinite(yaw)
                    && Double.isFinite(pitch) && Double.isFinite(roll)
                    && percentVisible >= 25 && percentVisible <= 100;
        }
        public boolean hasDistance(long now) { return isFresh(now); }
        public boolean belongsTo(CameraConfig.Alliance alliance) {
            return alliance == CameraConfig.Alliance.RED && (id == 30 || id == 34)
                    || alliance == CameraConfig.Alliance.BLUE && (id == 38 || id == 42);
        }
        // FIRST heuristic requires upright camera looking in launch direction.
        // This alone does not prove clearance; use calibrated mount/pose envelopes.
        public boolean upright() { return Double.isFinite(roll) && Math.abs(roll) < 90; }
    }
    static int clusterKey(String name) {
        if ("RED SCORING".equals(name)) return 30;
        if ("RED AUDIENCE".equals(name)) return 34;
        if ("BLUE AUDIENCE".equals(name)) return 38;
        if ("BLUE SCORING".equals(name)) return 42;
        return -1;
    }
    public AprilTagCamera(WebcamName webcam) {
        CameraConfig.checkIntrinsics();
        AprilTagProcessor.Builder builder = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(CameraConfig.tagLibrary())
                .setOutputUnits(DistanceUnit.METER, AngleUnit.DEGREES)
                .setDrawTagOutline(true).setDrawTagID(true);
        if (CameraConfig.USE_CUSTOM_INTRINSICS)
            builder.setLensIntrinsics(CameraConfig.FX, CameraConfig.FY, CameraConfig.CX, CameraConfig.CY);
        processor = builder.build();
        portal = new VisionPortal.Builder().setCamera(webcam).addProcessor(processor).build();
    }
    static Target fromDetection(AprilTagDetection detection, long now) {
        if (!(detection instanceof AprilTagClusterDetection)) return null;
        AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
        if (cluster.metadata == null || cluster.distanceUnit != DistanceUnit.METER) return null;
        Target target = new Target(cluster.metadata.name, cluster.ftcPose,
                cluster.percentClusterFound, cluster.frameAcquisitionNanoTime);
        return target.isFresh(now) ? target : null;
    }
    public void update(long now) {
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            targets = Collections.emptyList(); return;
        }
        List<AprilTagDetection> fresh = processor.getFreshDetections();
        if (fresh != null) {
            List<Target> next = new ArrayList<>();
            for (AprilTagDetection detection : fresh) {
                Target target = fromDetection(detection, now);
                if (target != null) next.add(target);
            }
            Collections.sort(next, new Comparator<Target>() {
                @Override public int compare(Target a, Target b) { return Integer.compare(a.id, b.id); }
            });
            targets = next;
        }
        List<Target> current = new ArrayList<>();
        for (Target target : targets) if (target.isFresh(now)) current.add(target);
        targets = current;
    }
    public List<Target> getTargets() { return Collections.unmodifiableList(targets); }
    public Target find(int selectedId) {
        for (Target target : targets) if (target.id == selectedId) return target;
        return null; // Do not switch CELL when a selected target disappears.
    }
    public String getState() { return portal.getCameraState().toString(); }
    public String calibrationStatus() {
        return CameraConfig.CALIBRATION_VERIFIED ? "Calibration verified"
                : "ESTIMATE: camera calibration not verified";
    }
    static double distanceMeters(AprilTagPoseFtc pose) {
        if (pose == null || !Double.isFinite(pose.x) || !Double.isFinite(pose.y)
                || !Double.isFinite(pose.z) || pose.y <= 0) return Double.NaN;
        double distance = Math.hypot(Math.hypot(pose.x, pose.y), pose.z);
        return Double.isFinite(distance) && distance > 0 ? distance : Double.NaN;
    }
    @Override public void close() { portal.close(); }
}
