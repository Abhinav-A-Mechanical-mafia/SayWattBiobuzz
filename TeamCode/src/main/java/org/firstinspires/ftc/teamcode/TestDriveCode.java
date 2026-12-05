    //region
    /* Copyright (c) 2021 FIRST. All rights reserved.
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
    //endregion
    
    package org.firstinspires.ftc.teamcode;
    
    import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
    import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
    import com.qualcomm.robotcore.hardware.CRServo;
    import com.qualcomm.robotcore.hardware.DcMotor;
    import com.qualcomm.robotcore.hardware.DcMotorSimple;
    import com.qualcomm.robotcore.hardware.Servo;
    import com.qualcomm.robotcore.util.ElapsedTime;
    import com.qualcomm.robotcore.hardware.DcMotorEx;


    //region
    /*
     * This file contains an example of a Linear "OpMode".
     * An OpMode is a 'program' that runs in either the autonomous or the teleop period of an FTC match.
     * The names of OpModes appear on the menu of the FTC Driver Station.
     * When a selection is made from the menu, the corresponding OpMode is executed.
     *
     * This particular OpMode illustrates driving a 4-motor Omni-Directional (or Holonomic) robot.
     * This code will work with either a Mecanum-Drive or an X-Drive train.
     * Both of these drives are illustrated at https://gm0.org/en/latest/docs/robot-design/drivetrains/holonomic.html
     * Note that a Mecanum drive must display an X roller-pattern when viewed from above.
     *
     * Also note that it is critical to set the correct rotation direction for each motor.  See details below.
     *
     * Holonomic drives provide the ability for the robot to move in three axes (directions) simultaneously.
     * Each motion axis is controlled by one Joystick axis.
     *
     * 1) Axial:    Driving forward and backward               Left-joystick Forward/Backward
     * 2) Lateral:  Strafing right and left                     Left-joystick Right and Left
     * 3) Yaw:      Rotating Clockwise and counter clockwise    Right-joystick Right and Left
     *
     * This code is written assuming that the right-side motors need to be reversed for the robot to drive forward.
     * When you first test your robot, if it moves backward when you push the left stick forward, then you must flip
     * the direction of all 4 motors (see code below).
     *
     * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
     * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
     */
    //endregionX
    @TeleOp(name="Drive Mode", group="Linear OpMode")
    public class TestDriveCode extends LinearOpMode {
    
        private ElapsedTime runtime = new ElapsedTime();
        //region
        private DcMotor frontLeftDrive = null;
        private DcMotor backLeftDrive = null;
        private DcMotor frontRightDrive = null;
        private DcMotor backRightDrive = null;
        private CRServo servoLeft = null;
        private CRServo servoRight = null;
        private DcMotor intakeMotorFirst = null;
        private DcMotorEx pollenShooter = null;
        private Servo pollenGate = null;
        //endregion
    
        @Override
        public void runOpMode() {
            double pollenShooterPower = 1.0;
    
            // Initialize the hardware variables. Note that the strings used here must correspond
            // to the names assigned during the robot configuration step on the DS or RC devices.
    
            frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
            backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
            frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
            backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
            servoLeft = hardwareMap.get(CRServo.class, "servo_left");
            servoRight = hardwareMap.get(CRServo.class, "servo_right");
            intakeMotorFirst = hardwareMap.get(DcMotor.class, "intake_first");
            pollenShooter = hardwareMap.get(DcMotorEx.class, "pollen_shooter");
            pollenGate = hardwareMap.get(Servo.class, "pollen_gate");
    //
    //        // ########################################################################################
    //        // !!!            IMPORTANT Drive Information. Test your motor directions.            !!!!!
    //        // ########################################################################################
    //        // Most robots need the motors on one side to be reversed to drive forward.
    //        // The motor reversals shown here are for a "direct drive" robot (the wheels turn the same direction as the motor shaft)
    //        // If your robot has additional gear reductions or uses a right-angled drive, it's important to ensure
    //        // that your motors are turning in the correct direction.  So, start out with the reversals here, BUT
    //        // when you first test your robot, push the left joystick forward and observe the direction the wheels turn.
    //        // Reverse the direction (flip FORWARD <-> REVERSE ) of any wheel that runs backward
    //        // Keep testing until ALL the wheels move the robot forward when you push the left joystick forward.
            frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
            backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
            frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
            backRightDrive.setDirection(DcMotor.Direction.FORWARD);
            intakeMotorFirst.setDirection(DcMotorSimple.Direction.REVERSE);
            pollenGate.setDirection(Servo.Direction.FORWARD);
    
            //Below makes sure that the robot brakes when the motor power is 0 instead of moving a bit
    
            frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intakeMotorFirst.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // Keeps normal percentage power (-1.0 to 1.0) while still reading the encoder
            pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);



            // Wait for the game to start (driver presses START)
            telemetry.addData("Status", "Initialized");
            telemetry.update();
            boolean previousRightBumper = false;
            boolean previousLeftBumper = false;
            boolean previousRightTrigger = false;
            boolean previousLeftTrigger = false;
    
            waitForStart();
            runtime.reset();
    
            // run until the end of the match (driver presses STOP)
            while (opModeIsActive()) {
                double max;
    
                // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
                //**This Code is meant to be here**
    //            double axial   = gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
                double yaw =  gamepad1.left_stick_x;
                double lateral     =  gamepad1.right_stick_x;
    
                double axialPower = 0;
                axialPower = (gamepad1.left_trigger - gamepad1.right_trigger);
    //
    //            double lateralPower = 0;
    //            if (gamepad1.dpad_right) lateralPower = 1.0;
    //            else if (gamepad1.dpad_left) lateralPower = -1.0;
    //
    //            double yawPower = 0;
    //            if (gamepad1.b) yawPower = 1.0;
    //            else if (gamepad1.x) yawPower = -1.0;
                double servoPower = 0;
                if(gamepad2.b){
                    servoPower = 1.0;
                }else{
                    servoPower = 0;
                }
                double IntakeFirstPower = 0;
                if(gamepad2.x){
                    IntakeFirstPower = 1.0;
                }else if(!gamepad2.x && !gamepad2.a) {
                    IntakeFirstPower = 0;
                }
                if(gamepad2.a){
                    IntakeFirstPower = -1.0;
                }else if(!gamepad2.x && !gamepad2.a) {
                IntakeFirstPower = 0;
            }
    
                double pollenShooterOn = 0;
                if(gamepad2.y){
                    pollenShooterOn = 1.0;
                }else{
                    pollenShooterOn = 0;
                }
                if (gamepad2.right_bumper && !previousRightBumper) {
                    pollenShooterPower = Math.min(1.0, pollenShooterPower + 0.05);
                }
    
                if (gamepad2.left_bumper && !previousLeftBumper) {
                    pollenShooterPower = Math.max(0.0, pollenShooterPower - 0.05);
                }
                if (gamepad2.right_trigger >= 0.1 && !previousRightTrigger) {
                    pollenShooterPower = Math.min(1.0, pollenShooterPower + 0.01);
                }

                if (gamepad2.left_trigger >=0.1 && !previousLeftTrigger) {
                    pollenShooterPower = Math.max(0.0, pollenShooterPower - 0.05);
                }
                double pollenAdvance = 0;
                if(gamepad2.dpad_up){
                    pollenAdvance = 0.1;
                }else {
                    pollenAdvance = 0.3;
                }

    
                previousRightBumper = gamepad2.right_bumper;
                previousLeftBumper = gamepad2.left_bumper;
                if(gamepad2.right_trigger >= 0.95){
                    previousRightTrigger = true;
                }
                if(gamepad2.right_trigger <= 0.95){
                    previousRightTrigger = false;
                }
                if(gamepad2.left_trigger >= 0.95){
                    previousLeftTrigger = true;
                }
                if(gamepad2.left_trigger <= 0.95){
                    previousLeftTrigger = false;
                }
    
    
                // Combine the joystick requests for each axis-motion to determine each wheel's power.
    //            // Set up a variable for each drive wheel to save the power level for telemetry.
    //            double frontLeftPower  = axialPower + lateralPower + yawPower;
    //            double frontRightPower = axialPower - lateralPower - yawPower;
    //            double backLeftPower   = axialPower - lateralPower + yawPower;
    //            double backRightPower  = axialPower + lateralPower - yawPower;
    
                double frontLeftPower  = axialPower + lateral + yaw;
                double frontRightPower = axialPower - lateral - yaw;
                double backLeftPower   = axialPower - lateral + yaw;
                double backRightPower  = axialPower + lateral - yaw;
    
                if(gamepad1.left_bumper){
                    frontLeftPower = frontLeftPower *0.5;
                    frontRightPower = frontLeftPower *0.5;
                    backLeftPower = backLeftPower * 0.5;
                    backRightPower = backRightPower *0.5;
                }
    
    
    
                max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
                max = Math.max(max, Math.abs(backLeftPower));
                max = Math.max(max, Math.abs(backRightPower));
    
                if (max > 1.0) {
                    frontLeftPower  /= max;
                    frontRightPower /= max;
                    backLeftPower   /= max;
                    backRightPower  /= max;
                }
    
                // This is test code:
                //
                // Uncomment the following code to test your motor directions.
                // Each button should make the corresponding motor run FORWARD.
                //   1) First get all the motors to take to correct positions on the robot
                //      by adjusting your Robot Configuration if necessary.
                //   2) Then make sure they run in the correct direction by modifying the
                //      the setDirection() calls above.
                // Once the correct motors move in the correct direction re-comment this code.
    
                /*
                frontLeftPower  = gamepad1.x ? 1.0 : 0.0;  // X gamepad
                backLeftPower   = gamepad1.a ? 1.0 : 0.0;  // A gamepad
                frontRightPower = gamepad1.y ? 1.0 : 0.0;  // Y gamepad
                backRightPower  = gamepad1.b ? 1.0 : 0.0;  // B gamepad
                */
    
                // Send calculated power to wheels
                frontLeftDrive.setPower(frontLeftPower);
                frontRightDrive.setPower(frontRightPower);
                backLeftDrive.setPower(backLeftPower);
                backRightDrive.setPower(backRightPower);
                servoLeft.setPower(-servoPower);
                servoRight.setPower(servoPower);
                intakeMotorFirst.setPower(-IntakeFirstPower);
                if(pollenShooterOn == 1.0){
                    pollenShooter.setPower(pollenShooterPower);
                }else if(pollenShooterOn == 0){
                    pollenShooter.setPower(0);
                }
                pollenGate.setPosition(pollenAdvance);
    
                // Show the elapsed game time and wheel power.
                telemetry.addData("Status", "Run Time: " + runtime.toString());
                telemetry.addData("Front left/Right", "%4.2f, %4.2f", frontLeftPower, frontRightPower);
                telemetry.addData("Back  left/Right", "%4.2f, %4.2f", backLeftPower, backRightPower);
                telemetry.addData("Pollen Shooter Power: ", pollenShooterPower);
                // Calculate actual RPM from the encoder
                double shooterVelocity = pollenShooter.getVelocity(); // ticks per second
                double shooterRPM = (shooterVelocity / 28) * 60.0;
                telemetry.addData("Actual Shooter Power: ", "%.0f%%", pollenShooter.getPower() * 100);
                telemetry.addData("Shooter RPM: ", "%.1f", shooterRPM);
                telemetry.addLine("Target RPM: 4150");
                telemetry.update();

                telemetry.update();
            }
        }}
