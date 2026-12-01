package org.firstinspires.ftc.teamcode;

import java.util.Random;

public final class ServoAimTest {
    private static void near(double actual, double expected) {
        if (!Double.isFinite(actual) || Math.abs(actual - expected) > 1e-9) throw new AssertionError(actual + " != " + expected);
    }
    public static void main(String[] args) {
        near(ServoAim.nextPosition(.5, 100, .05, 1, .002, .2, .2, .8), .51);
        near(ServoAim.nextPosition(.5, 100, .05, -1, .002, .2, .2, .8), .49);
        near(ServoAim.nextPosition(.8, 100, .05, 1, .002, .2, .2, .8), .8);
        near(ServoAim.nextPosition(.2, -100, .05, 1, .002, .2, .2, .8), .2);
        near(ServoAim.nextPosition(.5, 100, 10, 1, .002, .2, .2, .8), .51);
        near(ServoAim.nextPosition(.5, 100, -1, 1, .002, .2, .2, .8), .5);
        Random random = new Random(42);
        double position = .5;
        for (int i = 0; i < 10000; i++) {
            double next = ServoAim.nextPosition(position, random.nextDouble() * 2000 - 1000,
                    random.nextDouble(), 1, .002, .2, .2, .8);
            if (next < .2 || next > .8 || Math.abs(next - position) > .010000001) throw new AssertionError("Servo limit");
            position = next;
        }
        System.out.println("PASS: servo tracking direction, speed limit, travel bounds, 10000 commands");
    }
}
