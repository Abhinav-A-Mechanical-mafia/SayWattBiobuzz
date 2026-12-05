
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "Red Auto")
public class RedAuto extends LinearOpMode {
    public void move(int n){
        DcMotor frontLeftDrive = null;
        DcMotor backLeftDrive = null;
        DcMotor frontRightDrive = null;
        DcMotor backRightDrive= null;
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setTargetPosition(n);
        backRightDrive.setPower(0.5);
        backRightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        while (backRightDrive.isBusy()) {
            frontLeftDrive.setPower(0.5);
            backLeftDrive.setPower(0.5);
            frontRightDrive.setPower(0.5);
        }
        frontLeftDrive.setPower(0);
        backLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        sleep(400);
        while (gamepad1.y) {
            telemetry.addData("back left", backLeftDrive.getCurrentPosition());
            telemetry.addData("back right", backRightDrive.getCurrentPosition());
            telemetry.addData("front left", frontLeftDrive.getCurrentPosition());
            telemetry.addData("front right", frontRightDrive.getCurrentPosition());
            telemetry.update();
        }
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        telemetry.update();
    }

    public void moveBack(int n) {
        DcMotor frontLeftDrive = null;
        DcMotor backLeftDrive = null;
        DcMotor frontRightDrive = null;
        DcMotor backRightDrive = null;
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setTargetPosition(-n);
        backRightDrive.setPower(-0.5);
        backRightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        while (backRightDrive.isBusy()) {
            frontLeftDrive.setPower(-0.5);
            backLeftDrive.setPower(-0.5);
            frontRightDrive.setPower(-0.5);
        }
        frontLeftDrive.setPower(0);
        backLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        sleep(400);
        while (gamepad1.y) {
            telemetry.addData("back left", backLeftDrive.getCurrentPosition());
            telemetry.addData("back right", backRightDrive.getCurrentPosition());
            telemetry.addData("front left", frontLeftDrive.getCurrentPosition());
            telemetry.addData("front right", frontRightDrive.getCurrentPosition());
            telemetry.update();
        }
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        telemetry.update();
    }
    public void turnRight(int n) {
        DcMotor frontLeftDrive = null;
        DcMotor backLeftDrive = null;
        DcMotor frontRightDrive = null;
        DcMotor backRightDrive = null;
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setTargetPosition((n/90)*625);
        backRightDrive.setPower(0.5);
        backRightDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        while (backRightDrive.isBusy()) {
            frontLeftDrive.setPower(-0.5);
            backLeftDrive.setPower(-0.5);
            frontRightDrive.setPower(0.5);
        }
        frontLeftDrive.setPower(0);
        backLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        sleep(400);
        while (gamepad1.y) {
            telemetry.addData("back left", backLeftDrive.getCurrentPosition());
            telemetry.addData("back right", backRightDrive.getCurrentPosition());
            telemetry.addData("front left", frontLeftDrive.getCurrentPosition());
            telemetry.addData("front right", frontRightDrive.getCurrentPosition());
            telemetry.update();
        }
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        telemetry.update();
    }
    public void shoot(double shooterPower, int shootTime){
        DcMotor pollenShooter = null;
        Servo pollenGate = null;
        pollenShooter = hardwareMap.get(DcMotor.class, "pollen_shooter");
        pollenGate = hardwareMap.get(Servo.class, "pollen_gate");
        pollenGate.setDirection(Servo.Direction.FORWARD);
        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pollenGate.setPosition(0.3);
        pollenGate.setPosition(0.1);
        pollenShooter.setPower(shooterPower);
        sleep(shootTime);
        pollenShooter.setPower(0);
        pollenGate.setPosition(0.3);
        sleep(300);
    }
    public void intake(boolean n){
        DcMotor intakeMotorFirst = null;
        intakeMotorFirst = hardwareMap.get(DcMotor.class, "intake_first");
        intakeMotorFirst.setDirection(DcMotorSimple.Direction.REVERSE);
        if(n){
            intakeMotorFirst.setPower(-1);
        }else if(!n){
            intakeMotorFirst.setPower(0);
        }
    }
    public int inchToTick(double n){
        double x = n/45.45;
        int y = (int) Math.round(x);
        return y;
    }
    


    @Override
    public void runOpMode() {
        // Put initialization blocks here.
        waitForStart();
        if (opModeIsActive()) {
            while (opModeIsActive()) {
                /**
                 * Tutorial on how to use this code here!!!!!
                 * This code uses the intake part of the robot as forward, the shooter is backwards (I am not weird like Arnav).
                 * use the function move() to move the robot!
                 * move(n) will move the robot n ticks forward, ex: move(500) will move the robot 500 ticks
                 * 500 ticks = ~11 inches
                 * You can use the function inchToTick() to input the amount of inches you want the robot to move and get an amount of ticks out. Use this inside move().
                 * To move backward, use negative ticks
                 * turnRight() is a function that tells the robot to turn right an amount of degrees.
                 * NOTE: there is NO turnLeft()
                 * turnRight(n) would turn the robot right n degrees, assuming forward is the intake side.
                 * Next, there is the shoot() function.
                 * shoot(shooterPower, shootTime) shoots the pollen at shooterPower power, and for shootTime.
                 * UPDATE: shootTime is in milliseconds!!!
                 * Finally, there is the intake() function. intake(true) will turn on the intake, intake(false) turns it off.
                 * sleep(n) waits for n milliseconds (not my function, in built OnBot Java).
                 * This concludes the tutorial on how to use the code, feel free to email me about any questions or inaccuracies in the code at ftc-abhinava@novalabsrobotics.org
                 **/
                shoot(0.75, 5000);
                moveBack(inchToTick(5));
                turnRight(90);
                move(inchToTick(48));
                turnRight(-90);
                intake(true);
                move(inchToTick(5));
                sleep(4000);
                moveBack(inchToTick(5));
                turnRight(-90);
                move(inchToTick(48));
                turnRight(90);
                intake(false);
                move(inchToTick(5));
                shoot(0.75, 5000);
                moveBack(inchToTick(36));
                turnRight(-90);
                move(inchToTick(80));
                telemetry.addLine("End of Auto");
                sleep(4000);
                terminateOpModeNow();
            }
        }
    }
}