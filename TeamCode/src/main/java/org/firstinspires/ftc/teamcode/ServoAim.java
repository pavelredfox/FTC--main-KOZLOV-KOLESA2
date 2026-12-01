package org.firstinspires.ftc.teamcode;

/** Ограниченный по диапазону и скорости шаг позиционного серво. */
public final class ServoAim {
    private ServoAim() { }
    public static double nextPosition(double current, double error, double dt, double sign,
                                      double gain, double maxRate, double min, double max) {
        double rate = Math.max(-maxRate, Math.min(maxRate, error * gain * sign));
        return Math.max(min, Math.min(max, current + rate * Math.max(0, Math.min(0.05, dt))));
    }
}
