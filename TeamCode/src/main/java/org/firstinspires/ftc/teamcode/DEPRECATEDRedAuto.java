/* Copyright (c) 2017 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Arrays;

/** Collects pollen during a short encoder move, then shoots from a stop. */
@Autonomous(name = "Red Auto", group = "Robot")
public class DEPRECATEDRedAuto extends LinearOpMode {

    // Keep the existing encoder calibration for the test move.
    static final double COUNTS_PER_MOTOR_REV = 1440;
    static final double DRIVE_GEAR_REDUCTION = 1.0;
    static final double WHEEL_DIAMETER_INCHES = 4.0;
    static final double COUNTS_PER_INCH =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * 3.1415);
    static final double DRIVE_SPEED = 0.6;

    // Approximate mecanum turn radius from the robot's 17-inch track and 16.75-inch wheelbase.
    private static final double TURN_RADIUS_INCHES = (17.0 + 16.75) / 2.0;
    private static final double FALLBACK_TURN_TICKS_PER_REV = 537.7;
    private static final int TARGET_TOLERANCE_TICKS = 12;
    private static final int SMALL_MOVE_MAX_TICKS = 32;
    private static final double SMALL_MOVE_POWER = 0.30;
    private static final double SMALL_MOVE_TIMEOUT_SECONDS = 0.65;

    // Mechanism settings from TestDriveCode.
    private static double INTAKE_POWER = 1.0;
    private static double SHOOTER_POWER = 1.0;
    private static final double GATE_CLOSED = 0.3;
    private static final double GATE_OPEN = 0.13;
    private static final long SHOOTER_SPIN_UP_MS = 1000;
    private static final long FEED_TIME_MS = 1000;

    private final ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive;
    private DcMotor backLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backRightDrive;
    private DcMotor intakeMotorFirst;
    private DcMotor pollenShooter;
    private Servo pollenGate;

    @Override
    public void runOpMode() {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        intakeMotorFirst = hardwareMap.get(DcMotor.class, "intake_first");
        pollenShooter = hardwareMap.get(DcMotor.class, "pollen_shooter");
        pollenGate = hardwareMap.get(Servo.class, "pollen_gate");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        intakeMotorFirst.setDirection(DcMotorSimple.Direction.REVERSE);
        pollenShooter.setDirection(DcMotorSimple.Direction.FORWARD);
        pollenGate.setDirection(Servo.Direction.FORWARD);

        frontLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotorFirst.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotorFirst.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotorFirst.setPower(0);
        pollenShooter.setPower(0);
        pollenGate.setPosition(GATE_CLOSED);

        telemetry.addData("Status", "Ready to drive, collect, and shoot");
        telemetry.update();

        try {
            waitForStart();
            if (!opModeIsActive()) {
                return;
            }
            if(opModeIsActive()){
                telemetry.addData("Status", "Complete");
                telemetry.update();
                SHOOTER_POWER = 0.75;
                sleep(1000);
                pollenShooter.setPower(SHOOTER_POWER);
                pollenGate.setPosition(GATE_OPEN);
                sleep(5000);
                pollenGate.setPosition(GATE_CLOSED);
                pollenShooter.setPower(0);
                encoderDrive(1, -4, -4, 1.0);
                encoderDrive(SMALL_MOVE_POWER, 1.6, -1.6, 0.9); // idk atp 90 degrees
                encoderDrive(1, 40, 40, 5);
                sleep(2000);
//                encoderDrive(1, 40, 40, 6);
                encoderDrive(SMALL_MOVE_POWER, 1.6, -1.6, 0.9);
                intakeMotorFirst.setPower(-1);
                encoderDrive(1, 5, 5, 3.0);
                intakeMotorFirst.setPower(-1);
                sleep(3000);
                encoderDrive(1, -5, -5, 3.0);
                intakeMotorFirst.setPower(0);
                encoderDrive(SMALL_MOVE_POWER, 1.6, -1.6, 0.9);
                encoderDrive(1, 40, 40, 6);
                encoderDrive(SMALL_MOVE_POWER, -1.6, 1.6, 0.9); // 90 degrees
                encoderDrive(1, 5, 5, 3.0);
                pollenShooter.setPower(SHOOTER_POWER);
                pollenGate.setPosition(GATE_OPEN);
                sleep(5000);
                pollenShooter.setPower(0);

            }


        } finally {

        }
    }

    /** Runs a relative move until the wheels reach their targets, time runs out, or the OpMode stops. */
    public void encoderDrive(double speed, double leftInches, double rightInches, double timeoutS) {
        int leftTicks = (int) (leftInches * COUNTS_PER_INCH);
        int rightTicks = (int) (rightInches * COUNTS_PER_INCH);
        driveByTicks(speed, leftTicks, leftTicks, rightTicks, rightTicks, timeoutS);
    }

    private void turnInPlace(double clockwiseDegrees) {
        double wheelInches = Math.toRadians(clockwiseDegrees) * TURN_RADIUS_INCHES;
        driveByTicks(DRIVE_SPEED,
                turnTicks(frontLeftDrive, wheelInches), turnTicks(backLeftDrive, wheelInches),
                turnTicks(frontRightDrive, -wheelInches), turnTicks(backRightDrive, -wheelInches),
                3.0);
    }

    private static int turnTicks(DcMotor motor, double inches) {
        double ticksPerRev = motor.getMotorType().getTicksPerRev();
        if (!(ticksPerRev > 0 && Double.isFinite(ticksPerRev))) {
            ticksPerRev = FALLBACK_TURN_TICKS_PER_REV;
        }
        return (int) Math.round(inches * ticksPerRev * DRIVE_GEAR_REDUCTION
                / (Math.PI * WHEEL_DIAMETER_INCHES));
    }

    private void driveByTicks(double speed, int frontLeftTicks, int backLeftTicks,
                              int frontRightTicks, int backRightTicks, double timeoutS) {
        if (!opModeIsActive()) {
            return;
        }

        DcMotor[] wheels = {frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive};
        int[] ticks = {frontLeftTicks, backLeftTicks, frontRightTicks, backRightTicks};
        int[] starts = new int[wheels.length];
        int[] tolerances = new int[wheels.length];
        int[] remaining = new int[wheels.length];
        int largestMove = 0;
        for (int wheel = 0; wheel < wheels.length; wheel++) {
            starts[wheel] = wheels[wheel].getCurrentPosition();
            int distance = Math.abs(ticks[wheel]);
            largestMove = Math.max(largestMove, distance);
            // Scale the tolerance down for small moves so a few ticks cannot complete the move.
            tolerances[wheel] = distance == 0 ? TARGET_TOLERANCE_TICKS
                    : Math.min(TARGET_TOLERANCE_TICKS, distance / 8);
        }
        boolean smallMove = largestMove <= SMALL_MOVE_MAX_TICKS;
        double power = smallMove ? Math.min(Math.abs(speed), SMALL_MOVE_POWER) : Math.abs(speed);
        double timeout = smallMove ? Math.min(timeoutS, SMALL_MOVE_TIMEOUT_SECONDS) : timeoutS;

        String driveResult = "Timed out";
        try {
            for (int wheel = 0; wheel < wheels.length; wheel++) {
                setTarget(wheels[wheel], starts[wheel] + ticks[wheel], tolerances[wheel]);
                wheels[wheel].setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }
            runtime.reset();
            for (DcMotor wheel : wheels) {
                wheel.setPower(power);
            }
            while (opModeIsActive() && runtime.seconds() < timeout) {
                boolean reachedTargets = true;
                boolean reversed = false;
                for (int wheel = 0; wheel < wheels.length; wheel++) {
                    int moved = wheels[wheel].getCurrentPosition() - starts[wheel];
                    remaining[wheel] = ticks[wheel] - moved;
                    reachedTargets &= Math.abs(remaining[wheel]) <= tolerances[wheel];
                    reversed |= smallMove && Integer.signum(ticks[wheel]) * moved < -4;
                }
                if (reversed) {
                    driveResult = "Encoder moved opposite target";
                    break;
                }
                if (reachedTargets) {
                    driveResult = "Reached encoder targets";
                    break;
                }
                telemetry.addData("Ticks left (FL/BL/FR/BR)", Arrays.toString(remaining));
                telemetry.update();
                sleep(10);
            }
        } finally {
            for (DcMotor wheel : wheels) {
                wheel.setPower(0);
            }
            for (DcMotor wheel : wheels) {
                wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
        }
        if (opModeIsActive()) {
            int[] moved = new int[wheels.length];
            for (int wheel = 0; wheel < wheels.length; wheel++) {
                moved[wheel] = wheels[wheel].getCurrentPosition() - starts[wheel];
                remaining[wheel] = ticks[wheel] - moved[wheel];
            }
            telemetry.addData("Drive result", driveResult);
            telemetry.addData("Target ticks (FL/BL/FR/BR)", Arrays.toString(ticks));
            telemetry.addData("Moved ticks (FL/BL/FR/BR)", Arrays.toString(moved));
            telemetry.addData("Ticks left (FL/BL/FR/BR)", Arrays.toString(remaining));
            telemetry.update();
        }
        sleep(250);
    }

    private static void setTarget(DcMotor wheel, int target, int tolerance) {
        if (wheel instanceof DcMotorEx) {
            DcMotorEx motor = (DcMotorEx) wheel;
            int originalTolerance = motor.getTargetPositionTolerance();
            if (tolerance < originalTolerance) {
                // The SDK sends the tolerance with the target and keeps the setting for later calls.
                motor.setTargetPositionTolerance(tolerance);
                try {
                    motor.setTargetPosition(target);
                } finally {
                    motor.setTargetPositionTolerance(originalTolerance);
                }
                return;
            }
        }
        wheel.setTargetPosition(target);
    }
}
