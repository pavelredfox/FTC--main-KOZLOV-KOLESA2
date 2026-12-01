package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

@TeleOp(name = "Robot Mecanum TeleOp Kotlin", group = "Robot")
public class RobotMecanumTeleOpKotlin : LinearOpMode() {
    lateinit var frontleft: DcMotor
    lateinit var backleft: DcMotor
    lateinit var frontright: DcMotor
    lateinit var backright: DcMotor
    var reverse: Double = 1.0

    public fun stopRobot() {
        frontleft.power = 0.0
        backleft.power = 0.0
        frontright.power = 0.0
        backright.power = 0.0
    }
    public fun strafe(leftarrow: Int, rightarrow: Int){
        var dir = rightarrow - leftarrow
        frontleft.power = 0.7 * dir
        backleft.power = -0.7 * dir
        frontright.power = -0.7 * dir
        backright.power = 0.7 * dir
    }
    public fun driveforward(left: Double,right: Double) {
        val gmax = maxOf(left, right) * reverse
        frontleft.power = gmax
        backleft.power = gmax
        frontright.power = gmax
        backright.power = gmax
    }
    public fun turn(right: Double, left: Double) {
        var dir = right - left
        frontleft.power = dir
        backleft.power = dir
        frontright.power = -dir
        backright.power = -dir
    }
    public fun diagonal(x: Int, y: Int){
        if (x == 1 && y == 1) {
            frontleft.power = 0.7
            backright.power = 0.7
            frontright.power = 0.0
            backleft.power = 0.0
        }
        else if (x == -1 && y == -1) {
            frontleft.power = -0.7
            backright.power = -0.7
            frontright.power = 0.0
            backleft.power = 0.0
        }
        else if (x == 1 && y == -1) {
            frontright.power = -0.7
            backleft.power = -0.7
            frontleft.power = 0.0
            backright.power = 0.0
        }
        else if (x == -1 && y == 1) {
            frontright.power = 0.7
            backleft.power = 0.7
            frontleft.power = 0.0
            backright.power = 0.0
        }
    }
    override fun runOpMode() {
        frontleft = hardwareMap.get(DcMotor::class.java, "frontleft")
        backleft = hardwareMap.get(DcMotor::class.java, "backleft")
        frontright = hardwareMap.get(DcMotor::class.java, "frontright")
        backright = hardwareMap.get(DcMotor::class.java, "backright")

        frontright.direction = DcMotorSimple.Direction.REVERSE
        backright.direction = DcMotorSimple.Direction.REVERSE

        waitForStart()

        while(opModeIsActive()) {
            val left = gamepad1.left_trigger.toDouble()
            val right = gamepad1.right_trigger.toDouble()
            val leftarrow = if (gamepad1.dpad_left) 1 else 0
            val rightarrow = if (gamepad1.dpad_right) 1 else 0
            val uparrow = if (gamepad1.dpad_up) 1 else 0
            val downarrow = if (gamepad1.dpad_down) 1 else 0
            val xbutton = gamepad1.cross
            var prevx = false
            if (xbutton && !prevx) {
                reverse *= -1
            }
            prevx = xbutton
            if (leftarrow + rightarrow != 0 && uparrow + downarrow == 0) {
                strafe(leftarrow, rightarrow)
            }
            else if (leftarrow + rightarrow != 0 && uparrow + downarrow != 0) {
                diagonal(rightarrow - leftarrow, uparrow - downarrow)
            }
            else if (left != 0.0 && right != 0.0) {
                driveforward(left, right)
            }
            else if (left != 0.0 || right != 0.0) {
                turn(right, left)
            }
            else{
                stopRobot()
            }
        }
    }
}
//KOZLOV