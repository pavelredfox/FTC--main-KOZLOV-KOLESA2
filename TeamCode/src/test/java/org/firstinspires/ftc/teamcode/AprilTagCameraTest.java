package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.vision.apriltag.*;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public final class AprilTagCameraTest {
    static final long NOW = 1_000_000_000L;
    static AprilTagPoseFtc pose(double x, double y, double z, double roll) {
        return new AprilTagPoseFtc(x, y, z, 0, 0, roll, 999, 0, 0);
    }
    static AprilTagCamera.Target target(double x, double y, double z, double roll, long time) {
        return new AprilTagCamera.Target("RED SCORING", pose(x,y,z,roll), 100, time);
    }
    static void check(boolean ok, String message) { if (!ok) throw new AssertionError(message); }
    public static void main(String[] args) {
        AprilTagLibrary library = CameraConfig.tagLibrary();
        check(library.getAllClusters().length == 4, "Four official clusters");
        String[] names = {"RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING"};
        for (int id = 30; id <= 45; id++) {
            AprilTagClusterMetadata metadata = library.lookupCluster(id);
            check(metadata != null && metadata.name.equals(names[(id-30)/4]), "Cluster mapping ID " + id);
            AprilTagClusterDetection detection = new AprilTagClusterDetection(25, metadata,
                    DistanceUnit.METER, pose(0, 2, 1, 0), null, null, NOW);
            AprilTagCamera.Target t = AprilTagCamera.fromDetection(detection, NOW);
            check(t != null && t.id == 30 + 4 * ((id-30)/4), "Cluster origin/selection");
            check(AprilTagCamera.fromDetection(detection, NOW + 250_000_001L) == null, "Expiry");
        }
        check(AprilTagCamera.fromDetection(null, NOW) == null, "Null detection");
        AprilTagClusterDetection inches = new AprilTagClusterDetection(100, library.lookupCluster(30),
                DistanceUnit.INCH, pose(0, 2, 1, 0), null, null, NOW);
        check(AprilTagCamera.fromDetection(inches, NOW) == null, "Never treat inches as meters");
        AprilTagCamera.Target t = target(0,2,1,0,NOW);
        check(t.belongsTo(CameraConfig.Alliance.RED) && !t.belongsTo(CameraConfig.Alliance.BLUE)
                && !t.belongsTo(CameraConfig.Alliance.UNSET), "Alliance");
        check(!target(0,2,1,90,NOW).upright() && !target(0,2,1,-120,NOW).upright(), "Flipped CELL");
        check(t.isFresh(NOW) && !t.isFresh(NOW-1) && !t.isFresh(NOW+250_000_001L), "Timestamp");
        check(!target(Double.NaN,2,1,0,NOW).isFresh(NOW), "NaN");
        check(!new AprilTagCamera.Target("unknown",pose(0,2,1,0),100,NOW).isFresh(NOW), "Unknown");
        check(!new AprilTagCamera.Target("RED SCORING",pose(0,2,1,0),0,NOW).isFresh(NOW), "No visible tags");
        System.out.println("PASS: official 16-tag/4-cluster mapping, SDK adapter, alliance, orientation, timestamps");
    }
}
