package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/** Настройки позиционных сервоприводов и броскового мотора с энкодером. */
public final class ShooterConfig {
    private ShooterConfig() { }

    // Включить после измерения и проверки значений ниже на механизме.
    public static final boolean CALIBRATED = false;
    public static final DcMotorSimple.Direction FLYWHEEL_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final Servo.Direction TURRET_DIRECTION = Servo.Direction.FORWARD;
    public static final Servo.Direction TRIGGER_DIRECTION = Servo.Direction.FORWARD;

    // User-approved initial model: 90 - 12 = 78 degrees ABOVE HORIZONTAL.
    public static final double LAUNCH_ANGLE_DEG = 78.0;
    // Measured camera mount relative to muzzle, with robot level. Meters/degrees.
    public static final double CAMERA_YAW_DEG = Double.NaN, CAMERA_PITCH_DEG = Double.NaN;
    public static final double CAMERA_ROLL_DEG = Double.NaN;
    public static final double CAMERA_RIGHT_M = Double.NaN, CAMERA_FORWARD_M = Double.NaN;
    public static final double CAMERA_UP_M = Double.NaN;
    // Empirically tested envelope INCLUDING ball/rim clearance, not just tag visibility.
    public static final double MIN_RANGE_M = Double.NaN, MAX_RANGE_M = Double.NaN;
    public static final double MIN_HEIGHT_M = Double.NaN, MAX_HEIGHT_M = Double.NaN;
    public static final double GOAL_YAW_DEG = Double.NaN, GOAL_PITCH_DEG = Double.NaN;
    public static final double GOAL_ROLL_DEG = Double.NaN, GOAL_POSE_TOLERANCE_DEG = Double.NaN;
    // Fit from real throws: encoder ticks/s = OFFSET + PER_MPS * ideal launch speed.
    // This is not a wheel circumference calculation; it includes losses empirically.
    public static final double FLYWHEEL_TICKS_PER_MPS = Double.NaN, FLYWHEEL_TICKS_OFFSET = Double.NaN;
    public static final double MIN_FLYWHEEL_TPS = Double.NaN, MAX_FLYWHEEL_TPS = Double.NaN;
    public static final double SPEED_TOLERANCE_FRACTION = 0.05;

    // Все позиции серво в диапазоне 0..1; фактические механические границы измерить.
    public static final double TURRET_MIN_POSITION = Double.NaN;
    public static final double TURRET_MAX_POSITION = Double.NaN;
    public static final double TURRET_START_POSITION = Double.NaN;
    // Цель справа от прицела должна вызывать движение камеры вправо.
    public static final double TURRET_TRACKING_SIGN = 1;
    public static final double TURRET_GAIN_PER_DEGREE_SECOND = 0.01;
    public static final double TURRET_MAX_POSITION_PER_SECOND = 0.20;

    public static final double TRIGGER_REST_POSITION = Double.NaN;
    public static final double TRIGGER_FIRE_POSITION = Double.NaN;
    // Начальные времена для настройки; физическое положение курка не измеряется.
    public static final long TRIGGER_PRESS_NS = 200_000_000L;
    public static final long TRIGGER_RETURN_NS = 350_000_000L;
    public static final long SHOT_COOLDOWN_NS = 600_000_000L;

    // Initial control tolerances; verify with actual camera and launcher.
    public static final double AIM_TOLERANCE_DEG = 1.0;
    public static final double TARGET_STABILITY_M = 0.02, TARGET_STABILITY_DEG = 2.0;

    public static ShotPlanner.Settings trajectory() {
        ShotPlanner.Settings s = new ShotPlanner.Settings();
        s.angle = LAUNCH_ANGLE_DEG;
        s.cameraYaw = CAMERA_YAW_DEG; s.cameraPitch = CAMERA_PITCH_DEG; s.cameraRoll = CAMERA_ROLL_DEG;
        s.cameraRight = CAMERA_RIGHT_M; s.cameraForward = CAMERA_FORWARD_M; s.cameraUp = CAMERA_UP_M;
        s.minRange = MIN_RANGE_M; s.maxRange = MAX_RANGE_M;
        s.minHeight = MIN_HEIGHT_M; s.maxHeight = MAX_HEIGHT_M;
        s.goalYaw = GOAL_YAW_DEG; s.goalPitch = GOAL_PITCH_DEG; s.goalRoll = GOAL_ROLL_DEG;
        s.poseTolerance = GOAL_POSE_TOLERANCE_DEG;
        s.ticksPerMps = FLYWHEEL_TICKS_PER_MPS; s.ticksOffset = FLYWHEEL_TICKS_OFFSET;
        s.minTicks = MIN_FLYWHEEL_TPS; s.maxTicks = MAX_FLYWHEEL_TPS;
        return s;
    }

    private static boolean position(double value) {
        return Double.isFinite(value) && value >= 0 && value <= 1;
    }

    public static boolean valid() {
        return CALIBRATED && CameraConfig.CALIBRATION_VERIFIED
                && CameraConfig.ALLIANCE != CameraConfig.Alliance.UNSET && trajectory().valid()
                && SPEED_TOLERANCE_FRACTION > 0 && SPEED_TOLERANCE_FRACTION < 1
                && position(TURRET_MIN_POSITION) && position(TURRET_MAX_POSITION)
                && position(TURRET_START_POSITION) && TURRET_MIN_POSITION < TURRET_MAX_POSITION
                && TURRET_START_POSITION >= TURRET_MIN_POSITION
                && TURRET_START_POSITION <= TURRET_MAX_POSITION
                && Math.abs(TURRET_TRACKING_SIGN) == 1
                && Double.isFinite(TURRET_GAIN_PER_DEGREE_SECOND) && TURRET_GAIN_PER_DEGREE_SECOND > 0
                && Double.isFinite(TURRET_MAX_POSITION_PER_SECOND)
                && TURRET_MAX_POSITION_PER_SECOND > 0 && TURRET_MAX_POSITION_PER_SECOND <= 1
                && position(TRIGGER_REST_POSITION) && position(TRIGGER_FIRE_POSITION)
                && Math.abs(TRIGGER_REST_POSITION - TRIGGER_FIRE_POSITION) > 0.001
                && TRIGGER_PRESS_NS > 0 && TRIGGER_RETURN_NS > 0 && SHOT_COOLDOWN_NS > 0
                && Double.isFinite(AIM_TOLERANCE_DEG) && AIM_TOLERANCE_DEG > 0 && AIM_TOLERANCE_DEG < 10
                && Double.isFinite(TARGET_STABILITY_M) && TARGET_STABILITY_M > 0
                && Double.isFinite(TARGET_STABILITY_DEG) && TARGET_STABILITY_DEG > 0;
    }
}
