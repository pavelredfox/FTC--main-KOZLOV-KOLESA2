package org.firstinspires.ftc.teamcode;

import java.util.Random;

/** Запускается обычной Java без FTC и без подключения к роботу. */
public final class MecanumMathTest {
    private static void near(double actual, double expected) {
        if (Math.abs(actual - expected) > 1e-10 || !Double.isFinite(actual)) {
            throw new AssertionError("Expected " + expected + ", got " + actual);
        }
    }

    private static void wheels(double f, double r, double c, double limit, double... expected) {
        double[] actual = MecanumMath.mix(f, r, c, limit);
        for (int i = 0; i < 4; i++) near(actual[i], expected[i]);
    }

    public static void main(String[] args) {
        wheels(0, 0, 0, 1, 0, 0, 0, 0);
        wheels(1, 0, 0, 1, 1, 1, 1, 1);
        wheels(-1, 0, 0, 1, -1, -1, -1, -1);
        wheels(0, 1, 0, 1, 1, -1, -1, 1);
        wheels(0, -1, 0, 1, -1, 1, 1, -1);
        wheels(0, 0, 1, 1, 1, -1, 1, -1);
        wheels(0, 0, -1, 1, -1, 1, -1, 1);
        wheels(1, 1, 0, 1, 1, 0, 0, 1);
        wheels(1, 0, 0, .2, .2, .2, .2, .2);
        wheels(1, 1, 1, 0, 0, 0, 0, 0);
        wheels(Double.NaN, 1, 1, 1, 0, 0, 0, 0);
        wheels(1, Double.POSITIVE_INFINITY, 1, 1, 0, 0, 0, 0);
        near(MecanumMath.deadzone(0.05), 0);
        near(MecanumMath.deadzone(-0.06), 0);
        near(MecanumMath.deadzone(1), 1);
        near(MecanumMath.deadzone(-1), -1);
        near(MecanumMath.deadzone(Double.NaN), 0);

        Random random = new Random(42);
        for (int n = 0; n < 10000; n++) {
            double f = 2 * random.nextDouble() - 1;
            double r = 2 * random.nextDouble() - 1;
            double c = 2 * random.nextDouble() - 1;
            double limit = random.nextDouble();
            double[] p = MecanumMath.mix(f, r, c, limit);
            double[] opposite = MecanumMath.mix(-f, -r, -c, limit);
            for (int i = 0; i < 4; i++) {
                if (Math.abs(p[i]) > limit + 1e-10) throw new AssertionError("Power limit");
                near(p[i], -opposite[i]);
            }
            // Обратное преобразование: после нормирования соотношение осей сохраняется.
            double actualF = (p[0] + p[1] + p[2] + p[3]) / 4;
            double actualR = (p[0] - p[1] - p[2] + p[3]) / 4;
            double actualC = (p[0] - p[1] + p[2] - p[3]) / 4;
            near(actualF * r, actualR * f);
            near(actualF * c, actualC * f);
            near(actualR * c, actualC * r);
        }
        System.out.println("PASS: directions, diagonal, stop, deadzone, invalid inputs, 10000 mixed commands");
    }
}
