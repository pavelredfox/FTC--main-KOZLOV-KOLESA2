package org.firstinspires.ftc.teamcode;

public final class ShotPlannerTest {
    static ShotPlanner.Settings settings() {
        ShotPlanner.Settings s = new ShotPlanner.Settings();
        s.cameraYaw=0; s.cameraPitch=0; s.cameraRoll=0;
        s.cameraRight=0; s.cameraForward=0; s.cameraUp=0;
        s.minRange=.5; s.maxRange=3; s.minHeight=-.5; s.maxHeight=2;
        s.ticksPerMps=100; s.ticksOffset=10; s.minTicks=100; s.maxTicks=2000;
        s.goalYaw=0; s.goalPitch=0; s.goalRoll=0; s.poseTolerance=10;
        return s; // Synthetic test values, NOT robot calibration.
    }
    static ShotPlanner.Plan plan(AprilTagCamera.Target t, ShotPlanner.Settings s) {
        return ShotPlanner.solve(t,AprilTagCameraTest.NOW,s,CameraConfig.Alliance.RED);
    }
    static void check(boolean b) { if(!b) throw new AssertionError(); }
    public static void main(String[] args) {
        long now=AprilTagCameraTest.NOW;
        AprilTagCamera.Target t=AprilTagCameraTest.target(0,2,1,0,now);
        ShotPlanner.Settings s=settings();
        ShotPlanner.Plan p=plan(t,s);
        check(p.valid && p.arc.verticalSpeedAtTarget<0);
        BallisticsTest.near(p.ticks,10+100*p.arc.speed);
        check(!ShotPlanner.solve(t,now,s,CameraConfig.Alliance.BLUE).valid);
        check(!ShotPlanner.solve(t,now,s,CameraConfig.Alliance.UNSET).valid);
        check(!plan(AprilTagCameraTest.target(0,2,1,170,now),s).valid);
        check(!plan(AprilTagCameraTest.target(0,2,1,11,now),s).valid);
        check(!plan(AprilTagCameraTest.target(0,4,1,0,now),s).valid);
        check(!plan(AprilTagCameraTest.target(0,2,3,0,now),s).valid);
        check(!ShotPlanner.solve(t,now+250_000_001L,s,CameraConfig.Alliance.RED).valid);
        s.maxTicks=200; check(!plan(t,s).valid); // Reject, never clamp.
        s=settings(); s.cameraRight=.1; p=plan(t,s);
        check(p.valid && p.yawError>0); // Muzzle parallax affects horizontal aim.
        s.cameraForward=-3; check(!plan(t,s).valid);
        check(!new ShotPlanner.Settings().valid());
        check(!ShooterConfig.valid()); // Distribution must remain uncalibrated.
        System.out.println("PASS: planner gates, parallax, motor bounds, defaults disabled");
    }
}