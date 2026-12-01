package org.firstinspires.ftc.teamcode;

public final class AprilTagDistanceTest {
    static void near(double a, double b) {
        if (!Double.isFinite(a) || Math.abs(a-b)>1e-9) throw new AssertionError(a+" != "+b);
    }
    public static void main(String[] args) {
        near(CameraConfig.TAG_SIDE_METERS, .08255);
        near(AprilTagCamera.distanceMeters(AprilTagCameraTest.pose(3,4,12,0)), 13);
        near(AprilTagCamera.distanceMeters(AprilTagCameraTest.pose(-3,4,-12,0)), 13);
        if (!Double.isNaN(AprilTagCamera.distanceMeters(null))) throw new AssertionError("Missing pose");
        if (!Double.isNaN(AprilTagCamera.distanceMeters(AprilTagCameraTest.pose(0,-2,1,0))))
            throw new AssertionError("Behind camera");
        if (!Double.isNaN(AprilTagCamera.distanceMeters(AprilTagCameraTest.pose(0,2,Double.NaN,0))))
            throw new AssertionError("Invalid height");
        System.out.println("PASS: full 3D opening distance, sign, missing/invalid pose");
    }
}