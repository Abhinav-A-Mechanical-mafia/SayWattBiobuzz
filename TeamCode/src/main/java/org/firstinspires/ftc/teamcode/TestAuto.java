
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Test Auto")
public class TestAuto extends LinearOpMode {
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
    public void shoot(int n){

    }



    /**
     * This sample contains the bare minimum Blocks for any regular OpMode. The 3 blue
     * Comment Blocks show where to place Initialization code (runs once, after touching the
     * DS INIT button, and before touching the DS Start arrow), Run code (runs once, after
     * touching Start), and Loop code (runs repeatedly while the OpMode is active, namely not
     * Stopped).
     */
    @Override
    public void runOpMode() {

        // Put initialization blocks here.
        waitForStart();
        if (opModeIsActive()) {
            while (opModeIsActive()) {
            move(400);
            move(-400);
            }
        }
    }
}