package org.firstinspires.ftc.teamcode;

public final class TargetStabilityTest {
    static void check(boolean b) { if(!b) throw new AssertionError(); }
    public static void main(String[] args) {
        long t=1_000_000_000L;
        TargetStability stability=new TargetStability();
        ShotGate gate=new ShotGate();
        boolean ready=false;
        for (int i=0;i<6;i++) {
            long now=t+i*100_000_000L;
            AprilTagCamera.Target target=AprilTagCameraTest.target(0,2,1,0,now);
            boolean stable=stability.update(target,now,.02,2);
            if(!stable) gate.reset();
            ready=gate.update(now,30,now,stable,true,true,500,500,25);
            if(i<5) check(!ready);
        }
        check(ready);
        long now=t+600_000_000L;
        check(!stability.update(AprilTagCameraTest.target(0,2,1,3,now),now,.02,2));
        stability.reset();
        check(!stability.update(AprilTagCameraTest.target(0,2,1,0,now),now,.02,2));
        check(stability.update(AprilTagCameraTest.target(.015,2,1,0,now+1),now+1,.02,2));
        check(!stability.update(AprilTagCameraTest.target(.03,2,1,0,now+2),now+2,.02,2));
        check(!stability.update(null,now,.02,2));
        check(!stability.update(AprilTagCameraTest.target(0,2,1,0,now),now,.02,2));
        System.out.println("PASS: stable multi-frame readiness, rotating CELL, cumulative drift, lost target");
    }
}