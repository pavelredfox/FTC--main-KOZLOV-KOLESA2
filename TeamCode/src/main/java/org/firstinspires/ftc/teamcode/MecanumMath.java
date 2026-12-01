package org.firstinspires.ftc.teamcode;

/** Расчёт мощности четырёх mecanum-колёс; не зависит от FTC SDK. */
public final class MecanumMath {
    private MecanumMath() { }

    public static double deadzone(double value) {
        final double threshold = 0.06;
        if (!Double.isFinite(value)) return 0.0;
        value = Math.max(-1.0, Math.min(1.0, value));
        if (Math.abs(value) <= threshold) return 0.0;
        return Math.copySign((Math.abs(value) - threshold) / (1.0 - threshold), value);
    }

    /**
     * forward: вперёд +; right: вправо +; clockwise: по часовой стрелке +.
     * Все входы в [-1, 1], limit в [0, 1]. Ролики колёс образуют X сверху.
     * Выход: переднее левое, переднее правое, заднее левое, заднее правое.
     * Положительная мощность означает вращение колеса для движения вперёд.
     */
    public static double[] mix(double forward, double right, double clockwise, double limit) {
        if (!Double.isFinite(forward) || !Double.isFinite(right)
                || !Double.isFinite(clockwise) || !Double.isFinite(limit)) {
            return new double[4];
        }
        forward = Math.max(-1.0, Math.min(1.0, forward));
        right = Math.max(-1.0, Math.min(1.0, right));
        clockwise = Math.max(-1.0, Math.min(1.0, clockwise));
        limit = Math.max(0.0, Math.min(1.0, limit));

        double[] powers = {
            forward + right + clockwise,
            forward - right - clockwise,
            forward - right + clockwise,
            forward + right - clockwise
        };
        double divisor = 1.0;
        for (double power : powers) divisor = Math.max(divisor, Math.abs(power));
        for (int i = 0; i < powers.length; i++) powers[i] = powers[i] / divisor * limit;
        return powers;
    }
}
