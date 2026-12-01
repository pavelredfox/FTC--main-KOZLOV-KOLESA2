package org.firstinspires.ftc.teamcode;

public final class ServoTriggerCycleTest {
    private static void check(boolean ok, String message) { if (!ok) throw new AssertionError(message); }
    private static ServoTriggerCycle readyCycle() {
        ServoTriggerCycle c = new ServoTriggerCycle(200, 350, 600);
        c.reset(0, false);
        c.update(350, false, false, false);
        c.update(950, false, false, false);
        check(c.state() == ServoTriggerCycle.State.IDLE, "Initial return not completed");
        return c;
    }
    public static void main(String[] args) {
        ServoTriggerCycle c = readyCycle();
        c.update(1000, true, false, true);
        c.update(1500, true, true, true);
        check(!c.pressing(), "Queued an early button press");
        c.update(1600, false, true, true);
        c.update(1700, true, true, true);
        check(c.pressing(), "Did not press on valid edge");
        c.update(1800, true, false, true);
        check(c.pressing(), "RPM drop aborted a started shot");
        c.update(1900, true, false, true);
        check(c.state() == ServoTriggerCycle.State.RETURN, "No timed release");
        c.update(2000, true, false, false);
        check(c.state() == ServoTriggerCycle.State.RETURN, "Release should finish without aiming");
        c.update(2250, true, false, false);
        check(c.state() == ServoTriggerCycle.State.COOLDOWN, "No return settling interval");
        c.update(2850, true, true, true);
        c.update(3000, true, true, true);
        check(c.state() == ServoTriggerCycle.State.IDLE, "Holding A repeated shot");

        c = readyCycle();
        c.update(1000, true, true, true);
        c.update(1050, true, true, false);
        check(c.state() == ServoTriggerCycle.State.FAULT && !c.pressing(), "Cancel did not release");
        c.update(1100, true, true, true);
        check(c.state() == ServoTriggerCycle.State.FAULT, "Fault recovered automatically");
        c.reset(1200, true);
        c.update(1550, true, true, true);
        c.update(2150, true, true, true);
        c.update(2200, true, true, true);
        check(!c.pressing(), "Held button fired after reset");
        System.out.println("PASS: servo press/release timing, one-shot edge, no queue, cooldown, cancel, reset");
    }
}
