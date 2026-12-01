package org.firstinspires.ftc.teamcode;

public final class ShotGateTest {
    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }
    private static boolean update(ShotGate gate, long ms, long frameMs, int id,
                                  boolean enabled, boolean aligned, boolean idle, double speed) {
        return gate.update(ms * 1_000_000L, id, frameMs * 1_000_000L,
                enabled, aligned, idle, speed, 1000, 50);
    }
    private static ShotGate ready() {
        ShotGate gate = new ShotGate();
        for (int ms = 1000; ms < 1400; ms += 100) {
            check(!update(gate, ms, ms, 7, true, true, true, 1000), "Ready too early");
        }
        check(update(gate, 1400, 1400, 7, true, true, true, 1000), "Never became ready");
        return gate;
    }
    public static void main(String[] args) {
        ShotGate gate = ready();
        check(!update(gate, 1500, 1500, 8, true, true, true, 1000), "ID change did not reset");
        gate = ready();
        check(!update(gate, 1700, 1400, 7, true, true, true, 1000), "Old frame accepted");
        gate = ready();
        check(!update(gate, 1500, 1500, 7, false, true, true, 1000), "Release did not reset");
        gate = ready();
        check(!update(gate, 1500, 1500, 7, true, false, true, 1000), "Lost alignment accepted");
        gate = ready();
        check(!update(gate, 1500, 1500, 7, true, true, false, 1000), "Driving accepted");
        gate = ready();
        check(!update(gate, 1500, 1500, 7, true, true, true, 0), "Stopped flywheel accepted");
        gate = ready();
        check(!update(gate, 1500, 1500, 7, true, true, true, -1000), "Wrong speed direction accepted");
        gate = ready();
        check(!update(gate, 1500, 1500, 7, true, true, true, Double.NaN), "NaN accepted");
        gate = new ShotGate();
        for (int ms = 1000; ms <= 1500; ms += 10) {
            check(!update(gate, ms, 1000, 7, true, true, true, 1000), "Repeated frame made ready");
        }
        gate = ready();
        check(!gate.update(1500000000L, 7, 1500000000L, true, true, true, 0, 0, 50), "Unconfigured RPM");
        System.out.println("PASS: stable aim/RPM, fresh frames, ID changes, release, motion, RPM drop, invalid speed");
    }
}
