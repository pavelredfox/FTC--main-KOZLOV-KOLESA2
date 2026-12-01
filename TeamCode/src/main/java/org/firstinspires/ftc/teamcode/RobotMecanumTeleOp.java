package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

/** Управление колёсной базой с четырьмя отдельными моторами через FTC / REV. */
@TeleOp(name = "Robot Mecanum", group = "Robot")
public class RobotMecanumTeleOp extends LinearOpMode {
    // Доли максимальной команды мощности, НЕ скорость в м/с.
    private static final double NORMAL_POWER = 0.50;
    private static final double SLOW_POWER = 0.20;
    private static final double FAST_POWER = 0.80;

    // Начальные настройки. Проверить каждое колесо с вывешенным шасси.
    // Если колесо при команде вперёд вращается назад, поменять его направление.
    private static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction BACK_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction BACK_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private AprilTagCamera camera;
    private ShooterSystem shooterSystem;
    private int selectedTagId = -1;

    @Override
    public void runOpMode() {
        try {
            // Имена должны точно совпадать с конфигурацией Robot Controller.
            frontLeft = hardwareMap.get(DcMotor.class, "front_left");
            frontRight = hardwareMap.get(DcMotor.class, "front_right");
            backLeft = hardwareMap.get(DcMotor.class, "back_left");
            backRight = hardwareMap.get(DcMotor.class, "back_right");

            configure(frontLeft, FRONT_LEFT_DIRECTION);
            configure(frontRight, FRONT_RIGHT_DIRECTION);
            configure(backLeft, BACK_LEFT_DIRECTION);
            configure(backRight, BACK_RIGHT_DIRECTION);
            shooterSystem = new ShooterSystem(hardwareMap);

            String cameraError = null;
            try {
                camera = new AprilTagCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
            } catch (RuntimeException error) {
                // Колёсная база остаётся доступной при отсутствии камеры.
                cameraError = error.getClass().getSimpleName() + ": " + error.getMessage();
            }

            telemetry.addLine("Ready: left stick = move; right stick X = turn");
            telemetry.addLine("LB = slow; RB = fast; B = stop this OpMode");
            telemetry.addLine("X = select next visible CELL cluster");
            telemetry.addData("Launch elevation", "%.1f deg above horizontal", ShooterConfig.LAUNCH_ANGLE_DEG);
            telemetry.addData("Alliance", CameraConfig.ALLIANCE);
            telemetry.addLine("Y = center/reset; hold LT = aim/spin; A = one shot when READY");
            telemetry.addData("Shooter", shooterSystem.status());
            telemetry.update();
            waitForStart();
            boolean previousX = gamepad1.x;

            while (opModeIsActive()) {
                // Остановка с фиксацией: отпускание B не возобновляет движение.
                if (gamepad1.b) {
                    shooterSystem.stop();
                    stopDrive();
                    telemetry.addLine("Stopped by B. Restart OpMode to drive again.");
                    telemetry.update();
                    requestOpModeStop();
                    break;
                }

                double forward = MecanumMath.deadzone(-gamepad1.left_stick_y);
                double right = MecanumMath.deadzone(gamepad1.left_stick_x);
                double clockwise = MecanumMath.deadzone(gamepad1.right_stick_x);
                // При одновременном нажатии обоих бамперов приоритет у медленного режима.
                double limit = gamepad1.left_bumper ? SLOW_POWER
                        : gamepad1.right_bumper ? FAST_POWER : NORMAL_POWER;
                double[] p = MecanumMath.mix(forward, right, clockwise, limit);

                if (camera != null) {
                    camera.update(System.nanoTime());
                    if (gamepad1.x && !previousX && !camera.getTargets().isEmpty()) {
                        int nextId = camera.getTargets().get(0).id;
                        for (AprilTagCamera.Target visible : camera.getTargets()) {
                            if (visible.id > selectedTagId) { nextId = visible.id; break; }
                        }
                        selectedTagId = nextId;
                    }
                    telemetry.addData("Camera", camera.getState());
                    telemetry.addData("Distance quality", camera.calibrationStatus());
                    telemetry.addData("Selected CELL key", selectedTagId < 0 ? "Press X" : selectedTagId);
                    for (AprilTagCamera.Target visible : camera.getTargets()) {
                        if (visible.hasDistance(System.nanoTime())) {
                            telemetry.addData(visible.name, "opening=%.2f m; visible=%d%%; Y/P/R=%.1f/%.1f/%.1f deg",
                                    visible.distanceMeters, visible.percentVisible, visible.yaw, visible.pitch, visible.roll);
                        } else {
                            telemetry.addData(visible.name, "distance unavailable");
                        }
                    }
                    AprilTagCamera.Target selected = camera.find(selectedTagId);
                    telemetry.addData("Target visible", selected != null);
                    if (selected != null && selected.hasDistance(System.nanoTime())) {
                        telemetry.addData("Camera to opening (3D)", "%.2f m / %.1f cm",
                                selected.distanceMeters, selected.distanceMeters * 100);
                        telemetry.addData("Selected camera-forward", "%.2f m", selected.forwardMeters);
                    } else telemetry.addData("Camera to opening (3D)", "Unavailable");
                } else {
                    telemetry.addData("Camera unavailable", cameraError);
                }
                previousX = gamepad1.x;

                boolean driveIdle = forward == 0 && right == 0 && clockwise == 0;
                shooterSystem.update(System.nanoTime(), camera == null ? null : camera.find(selectedTagId),
                        gamepad1.left_trigger > 0.5, gamepad1.a, gamepad1.y, driveIdle);

                frontLeft.setPower(p[0]);
                frontRight.setPower(p[1]);
                backLeft.setPower(p[2]);
                backRight.setPower(p[3]);

                telemetry.addData("Power limit", "%.0f%%", limit * 100.0);
                telemetry.addData("Front L / R", "%.2f / %.2f", p[0], p[1]);
                telemetry.addData("Back L / R", "%.2f / %.2f", p[2], p[3]);
                telemetry.addData("Shooter", shooterSystem.status());
                telemetry.addData("Launch elevation / alliance", "%.1f deg / %s", ShooterConfig.LAUNCH_ANGLE_DEG, CameraConfig.ALLIANCE);
                telemetry.addData("Flywheel ticks/s", "%.1f / %.1f", shooterSystem.speedTicksPerSecond(), shooterSystem.desiredTicksPerSecond());
                telemetry.addData("Aim error deg", "%.2f", shooterSystem.errorX());
                ShotPlanner.Plan plan = shooterSystem.plan();
                if (plan != null) {
                    telemetry.addData("Trajectory", plan.valid ? "Model valid / calibrated envelope" : plan.reason);
                    telemetry.addData("Muzzle to opening", "horizontal=%.2f m; height=%.2f m", plan.range, plan.height);
                    if (plan.arc != null) {
                        telemetry.addData("Ball model", "v=%.2f m/s; flight=%.2f s; apex=%.2f m above muzzle",
                                plan.arc.speed, plan.arc.flightSeconds, plan.arc.apexHeight);
                    }
                }
                telemetry.addData("Turret servo command", "%.3f", shooterSystem.turretPosition());
                telemetry.update();
                idle();
            }
        } finally {
            // Нулевая команда при обычном STOP, выходе из цикла или исключении.
            try { stopDrive(); }
            finally {
                try { if (shooterSystem != null) shooterSystem.stop(); }
                finally { if (camera != null) camera.close(); }
            }
        }
    }

    private void configure(DcMotor motor, DcMotorSimple.Direction direction) {
        motor.setPower(0.0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Для ручного управления энкодеры не требуются.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void stopDrive() {
        RuntimeException failure = null;
        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            try { if (motor != null) motor.setPower(0.0); }
            catch (RuntimeException error) { if (failure == null) failure = error; }
        }
        if (failure != null) throw failure;
    }
}
