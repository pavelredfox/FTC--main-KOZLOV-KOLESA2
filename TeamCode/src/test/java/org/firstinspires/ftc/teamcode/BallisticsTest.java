package org.firstinspires.ftc.teamcode;

public final class BallisticsTest {
    static void near(double a, double b) {
        if (!Double.isFinite(a) || Math.abs(a-b)>1e-8) throw new AssertionError(a+" != "+b);
    }
    public static void main(String[] args) {
        near(ShooterConfig.LAUNCH_ANGLE_DEG, 78);
        // Independent integration reconstructs height at target and descending velocity.
        for (double d : new double[]{.5,1,2,3}) for (double h : new double[]{-.2,.1,.6}) {
            Ballistics.Arc a = Ballistics.descendingArc(d,h,78);
            if (a == null) throw new AssertionError("Expected descending trajectory");
            double vx = a.speed*Math.cos(Math.toRadians(78)), vz = a.speed*Math.sin(Math.toRadians(78));
            near(vx*a.flightSeconds,d);
            near(vz*a.flightSeconds-.5*Ballistics.G*a.flightSeconds*a.flightSeconds,h);
            if (a.verticalSpeedAtTarget >= 0 || a.apexHeight < h) throw new AssertionError("Not descending");
        }
        if (Ballistics.descendingArc(1,3,78)!=null) throw new AssertionError("Ascending arrival");
        if (Ballistics.descendingArc(1,5,78)!=null) throw new AssertionError("Above launch line");
        if (Ballistics.descendingArc(0,1,78)!=null || Ballistics.descendingArc(1,1,90)!=null
                || Ballistics.descendingArc(1,Double.NaN,78)!=null) throw new AssertionError("Invalid");
        double apexH = Math.tan(Math.toRadians(78))/2;
        if (Ballistics.descendingArc(1,apexH,78)!=null) throw new AssertionError("Apex is not descent");
        double[] v=Ballistics.cameraToMuzzle(0,2,0,0,30,0,.1,.2,.3);
        near(v[0],.1); near(v[1],Math.sqrt(3)+.2); near(v[2],1.3);
        v=Ballistics.cameraToMuzzle(0,2,0,90,0,0,0,0,0);
        near(v[0],2); near(v[1],0);
        v=Ballistics.cameraToMuzzle(1,0,0,0,0,90,0,0,0);
        near(v[0],0); near(v[2],-1);
        near(Ballistics.angleDifference(-179,179),2);
        System.out.println("PASS: 78-degree trajectory integration, descending-only, singularities, mount rotation/offset");
    }
}