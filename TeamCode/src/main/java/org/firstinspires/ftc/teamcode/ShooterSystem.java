package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** Позиционные серво башни/курка и бросковый мотор с энкодером. Не CRServo. */
public final class ShooterSystem {
    private DcMotorEx flywheel;
    private Servo turret, trigger;
    private ServoTriggerCycle cycle;
    private final ShotGate gate = new ShotGate();
    private final TargetStability stability = new TargetStability();
    private final ShotPlanner.Settings settings = ShooterConfig.trajectory();
    private ShotPlanner.Plan plan;
    private boolean previousReset;
    private String fault = "";
    private String status = "Fill ShooterConfig first";
    private double speed, desiredSpeed;
    private double errorX = Double.NaN;
    private double turretPosition = Double.NaN;
    private long lastUpdate = -1;
    private int activeShotTag = -1;

    public ShooterSystem(HardwareMap hardwareMap) {
        if (!ShooterConfig.valid()) return;
        try {
            flywheel = hardwareMap.get(DcMotorEx.class, "shooter");
            flywheel.setPower(0);
            turret = hardwareMap.get(Servo.class, "turret");
            trigger = hardwareMap.get(Servo.class, "trigger");
            flywheel.setDirection(ShooterConfig.FLYWHEEL_DIRECTION);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            turret.setDirection(ShooterConfig.TURRET_DIRECTION);
            trigger.setDirection(ShooterConfig.TRIGGER_DIRECTION);
            turretPosition = ShooterConfig.TURRET_START_POSITION;
            turret.setPosition(turretPosition);
            trigger.setPosition(ShooterConfig.TRIGGER_REST_POSITION);
            cycle = new ServoTriggerCycle(ShooterConfig.TRIGGER_PRESS_NS,
                    ShooterConfig.TRIGGER_RETURN_NS, ShooterConfig.SHOT_COOLDOWN_NS);
            cycle.reset(System.nanoTime(), false);
            status = "Hold LT to aim/spin; A when READY";
        } catch (RuntimeException error) {
            fault = "Hardware: " + error.getMessage();
            stop();
        }
    }

    public void update(long now, AprilTagCamera.Target target, boolean aimHeld,
                       boolean fire, boolean resetButton, boolean driveInputIdle) {
        boolean resetPressed = resetButton && !previousReset;
        previousReset = resetButton;
        plan = ShotPlanner.solve(target, now, settings, CameraConfig.ALLIANCE);
        errorX = plan.yawError;
        if (cycle == null) { if (!fault.isEmpty()) status = fault; return; }

        double dt = lastUpdate < 0 ? 0 : Math.max(0, Math.min(0.05, (now - lastUpdate) / 1e9));
        if (lastUpdate >= 0 && now - lastUpdate > 500_000_000L) {
            fault = "Control loop delay; release LT/A, press Y";
        }
        lastUpdate = now;
        if (resetPressed && !aimHeld && !fire && driveInputIdle) {
            stop();
            turretPosition = ShooterConfig.TURRET_START_POSITION;
            turret.setPosition(turretPosition);
            cycle.reset(now, fire);
            gate.reset();
            stability.reset();
            fault = "";
            activeShotTag = -1;
        }
        if (!fault.isEmpty()) {
            stop(); gate.reset(); stability.reset(); status = fault; return;
        }

        boolean visible = target != null && target.isFresh(now);
        boolean aimPossible = visible && target.belongsTo(CameraConfig.ALLIANCE)
                && target.upright() && Double.isFinite(errorX) && plan.forward > 0;
        boolean enabled = aimHeld && plan.valid;
        boolean aligned = aimPossible && Math.abs(errorX) <= ShooterConfig.AIM_TOLERANCE_DEG;
        boolean stable = false;
        if (enabled && aligned && driveInputIdle) {
            stable = stability.update(target, now, ShooterConfig.TARGET_STABILITY_M,
                    ShooterConfig.TARGET_STABILITY_DEG);
        } else stability.reset();
        if (!stable) gate.reset();

        // Freeze speed during trigger PRESS/RETURN. Loss of permission still stops the motor.
        if (!enabled) { desiredSpeed = 0; flywheel.setPower(0); }
        else {
            if (!cycle.busy()) desiredSpeed = plan.ticks;
            flywheel.setVelocity(desiredSpeed);
        }
        speed = flywheel.getVelocity();

        // Angular error to the opening, corrected for camera mount and muzzle offset.
        // Для позиционного Servo setPosition(0.5) — положение, не "мощность 50%".
        if (aimHeld && aimPossible && !cycle.busy() && !aligned) {
            turretPosition = ServoAim.nextPosition(turretPosition, errorX, dt,
                    ShooterConfig.TURRET_TRACKING_SIGN, ShooterConfig.TURRET_GAIN_PER_DEGREE_SECOND,
                    ShooterConfig.TURRET_MAX_POSITION_PER_SECOND,
                    ShooterConfig.TURRET_MIN_POSITION, ShooterConfig.TURRET_MAX_POSITION);
            turret.setPosition(turretPosition);
        }

        boolean ready = gate.update(now, visible ? target.id : -1, visible ? target.frameTimeNs : 0,
                enabled && stable && cycle.state() == ServoTriggerCycle.State.IDLE,
                aligned, driveInputIdle, speed, desiredSpeed,
                desiredSpeed * ShooterConfig.SPEED_TOLERANCE_FRACTION);
        boolean wasPressing = cycle.pressing();
        boolean sameTarget = !wasPressing || (visible && target.id == activeShotTag);
        // После начала броска падение RPM ожидаемо: оно не прерывает текущий импульс.
        cycle.update(now, fire, ready, enabled && stable && aligned && driveInputIdle && sameTarget);
        if (!wasPressing && cycle.pressing()) activeShotTag = target.id;
        if (cycle.state() == ServoTriggerCycle.State.FAULT) {
            fault = cycle.fault(); stop(); gate.reset(); status = fault; return;
        }
        trigger.setPosition(cycle.pressing()
                ? ShooterConfig.TRIGGER_FIRE_POSITION : ShooterConfig.TRIGGER_REST_POSITION);
        if (cycle.busy()) gate.reset();

        if (cycle.state() != ServoTriggerCycle.State.IDLE) status = cycle.state().toString();
        else if (!aimHeld) status = "Hold LT to aim/spin";
        else if (!visible) status = "Selected CELL not visible";
        else if (!plan.valid) status = plan.reason;
        else if (!driveInputIdle) status = "Release drive sticks before firing";
        else if (!aligned) status = "Aiming at CELL opening";
        else if (!stable) status = "CELL/camera moving: waiting";
        else status = ready ? "READY - press A once" : "Waiting for stable aim and RPM";
    }

    public String status() { return status; }
    public double speedTicksPerSecond() { return speed; }
    public double errorX() { return errorX; }
    public double desiredTicksPerSecond() { return desiredSpeed; }
    public ShotPlanner.Plan plan() { return plan; }
    public double turretPosition() { return turretPosition; }

    public void stop() {
        desiredSpeed = 0;
        // Башне не выдаётся новая цель; курок получает команду отпустить.
        try { if (flywheel != null) flywheel.setPower(0); }
        finally { if (trigger != null) trigger.setPosition(ShooterConfig.TRIGGER_REST_POSITION); }
    }
}
