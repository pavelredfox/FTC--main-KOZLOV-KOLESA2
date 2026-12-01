package org.firstinspires.ftc.teamcode;

import org.junit.Test;

/** Runs the robot's hardware-independent checks through the standard Gradle test task. */
public final class RobotRegressionTest {
    @Test public void mecanum() { MecanumMathTest.main(new String[0]); }
    @Test public void clusterCamera() { AprilTagCameraTest.main(new String[0]); }
    @Test public void distance() { AprilTagDistanceTest.main(new String[0]); }
    @Test public void ballistics() { BallisticsTest.main(new String[0]); }
    @Test public void servoAim() { ServoAimTest.main(new String[0]); }
    @Test public void triggerCycle() { ServoTriggerCycleTest.main(new String[0]); }
    @Test public void shotGate() { ShotGateTest.main(new String[0]); }
    @Test public void shotPlanner() { ShotPlannerTest.main(new String[0]); }
    @Test public void targetStability() { TargetStabilityTest.main(new String[0]); }
}
