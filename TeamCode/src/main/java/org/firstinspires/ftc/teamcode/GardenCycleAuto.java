package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/** The two Garden starts are related by a half-turn of the entire field. */
abstract class GardenCycleAuto extends LinearOpMode {
    // All distances are measured to the center of the four drive wheels.
    // The end wall is the audience wall for Red and the scoring wall for Blue.
    // The side wall is the alliance's own wall.
    private static final double START_FROM_SIDE_WALL = 58.0;
    private static final double START_FROM_END_WALL = 9.5;
    private static final double STRAFE_FROM_END_WALL = 18.0;
    // Leave an inch of clearance when returning to the wall with encoders.
    private static final double RETURN_SHOT_FROM_END_WALL = START_FROM_END_WALL + 1.0;
    private static final double GARDEN_FROM_SIDE_WALL = 10.0;
    private static final double GARDEN_STOP_FROM_END_WALL = 11.0;
    private static final double PARK_LANE_FROM_SIDE_WALL = 31.0;
    private static final double PARK_FROM_END_WALL = 106.0;
    private static final double PARK_FROM_SIDE_WALL = 15.0;

    // Starter values for direct-drive goBILDA mecanum wheels.
    private static final double WHEEL_DIAMETER_INCHES = 96.0 / 25.4;
    private static final double FALLBACK_TICKS_PER_REV = 537.7;
    private static final double STRAFE_TICKS_SCALE = 1.05;
    private static final int TARGET_TOLERANCE_TICKS = 12;
    private static final int FRONT_RIGHT = 2;
    private static final double OTHER_WHEEL_POWER_SCALE = 0.90;
    private static final double DRIVE_POWER = 0.55;
    private static final double WALL_APPROACH_POWER = 0.30;
    private static final double COLLECTION_DRIVE_POWER = 0.28;
    private static final double AUTO_LIMIT_SECONDS = 29.5;

    private static final double INTAKE_POWER = 1.0;
    private static final double SHOOTER_POWER = 0.75;
    private static final double GATE_CLOSED = 0.5;
    private static final double GATE_OPEN = 1.0;
    private static final long SPIN_UP_MS = 1000;
    private static final long GATE_OPEN_MS = 5000;
    private static final long COLLECTION_SETTLE_MS = 350;

    private final String endWall;
    private final String sideWall;
    private final String gardenTile;
    private final String parkTile;
    private final ElapsedTime clock = new ElapsedTime();
    private final double[] ticksPerInch = new double[4];
    private final double[] wheelTargets = new double[4];
    private DcMotor[] wheels;
    private DcMotor intake;
    private DcMotor shooter;
    private Servo gate;
    private CRServo leftIntakeRoller;
    private CRServo rightIntakeRoller;

    GardenCycleAuto(String endWall, String sideWall, String gardenTile, String parkTile) {
        this.endWall = endWall;
        this.sideWall = sideWall;
        this.gardenTile = gardenTile;
        this.parkTile = parkTile;
    }

    @Override
    public final void runOpMode() {
        initializeHardware();
        telemetry.addData("Start", "Intake at %s wall, shooter toward Hive", endWall);
        telemetry.addData("Wheel center", "%.0f in from %s side wall", START_FROM_SIDE_WALL, sideWall);
        telemetry.addData("Route", "Preloads, Garden %s, Hive, park at %s", gardenTile, parkTile);
        telemetry.update();

        try {
            waitForStart();
            if (!opModeIsActive()) {
                return;
            }
            for (int wheel = 0; wheel < wheels.length; wheel++) {
                wheelTargets[wheel] = wheels[wheel].getCurrentPosition();
            }
            clock.reset();

            double backFromStart = STRAFE_FROM_END_WALL - START_FROM_END_WALL;
            double toReturnShot = STRAFE_FROM_END_WALL - RETURN_SHOT_FROM_END_WALL;
            double toGardenLane = START_FROM_SIDE_WALL - GARDEN_FROM_SIDE_WALL;
            double toPollenRow = STRAFE_FROM_END_WALL - GARDEN_STOP_FROM_END_WALL;

            if (!shootVolley("Preloads")
                    || !move("Back away from starting wall", -backFromStart, 0, DRIVE_POWER, 2.0)
                    || !move("Line up with Garden " + gardenTile, 0, toGardenLane, DRIVE_POWER, 4.0)
                    || !collectPollen(toPollenRow)
                    || !move("Back out of Garden", -toPollenRow, 0, DRIVE_POWER, 2.0)
                    || !move("Line up with starting spot", 0, -toGardenLane, DRIVE_POWER, 4.0)
                    || !move("Return to starting spot", toReturnShot, 0, WALL_APPROACH_POWER, 2.0)
                    || !shootVolley("Garden pollen")) {
                return;
            }

            // Travel outside the Hive frame before crossing toward the Loading Zone.
            if (move("Back away to park", -toReturnShot, 0, DRIVE_POWER, 2.0)
                    && move("Clear the Hive frame", 0, START_FROM_SIDE_WALL - PARK_LANE_FROM_SIDE_WALL,
                    DRIVE_POWER, 2.5)
                    && move("Back along side lane", STRAFE_FROM_END_WALL - PARK_FROM_END_WALL,
                    0, DRIVE_POWER, 6.0)
                    && move("Enter Loading Zone " + parkTile, 0, PARK_LANE_FROM_SIDE_WALL - PARK_FROM_SIDE_WALL,
                    DRIVE_POWER, 2.0)) {
                report("Loading Zone " + parkTile + " reached");
            }
        } finally {
            stopDrive();
            intake.setPower(0);
            leftIntakeRoller.setPower(0);
            rightIntakeRoller.setPower(0);
            gate.setPosition(GATE_CLOSED);
            shooter.setPower(0);
        }
    }

    private void initializeHardware() {
        wheels = new DcMotor[] {
                hardwareMap.get(DcMotor.class, "front_left_drive"),
                hardwareMap.get(DcMotor.class, "back_left_drive"),
                hardwareMap.get(DcMotor.class, "front_right_drive"),
                hardwareMap.get(DcMotor.class, "back_right_drive")
        };
        wheels[0].setDirection(Direction.REVERSE);
        wheels[1].setDirection(Direction.REVERSE);
        wheels[FRONT_RIGHT].setDirection(Direction.FORWARD);
        wheels[3].setDirection(Direction.FORWARD);
        for (int wheel = 0; wheel < wheels.length; wheel++) {
            DcMotor motor = wheels[wheel];
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            double ticksPerRev = motor.getMotorType().getTicksPerRev();
            if (!(ticksPerRev > 0 && Double.isFinite(ticksPerRev))) {
                ticksPerRev = FALLBACK_TICKS_PER_REV;
            }
            ticksPerInch[wheel] = ticksPerRev / (Math.PI * WHEEL_DIAMETER_INCHES);
        }

        leftIntakeRoller = hardwareMap.get(CRServo.class, "servo_left");
        rightIntakeRoller = hardwareMap.get(CRServo.class, "servo_right");
        intake = hardwareMap.get(DcMotor.class, "intake_first");
        shooter = hardwareMap.get(DcMotor.class, "pollen_shooter");
        gate = hardwareMap.get(Servo.class, "pollen_gate");
        intake.setDirection(Direction.REVERSE);
        shooter.setDirection(Direction.FORWARD);
        gate.setDirection(Servo.Direction.REVERSE);
        intake.setPower(0);
        shooter.setPower(0);
        leftIntakeRoller.setPower(0);
        rightIntakeRoller.setPower(0);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        gate.setPosition(GATE_CLOSED);
    }

    private boolean collectPollen(double distance) {
        // Match the intake motor and both roller commands on gamepad 2 A in TestDriveCode.
        intake.setPower(INTAKE_POWER);
        leftIntakeRoller.setPower(-1);
        rightIntakeRoller.setPower(1);
        try {
            return move("Collect from Garden " + gardenTile, distance, 0,
                    COLLECTION_DRIVE_POWER, 2.8) && pause(COLLECTION_SETTLE_MS);
        } finally {
            intake.setPower(0);
            leftIntakeRoller.setPower(0);
            rightIntakeRoller.setPower(0);
        }
    }

    private boolean shootVolley(String description) {
        if (!canContinue()) {
            return false;
        }
        report(description + " spin-up");
        shooter.setPower(SHOOTER_POWER);
        try {
            if (!pause(SPIN_UP_MS)) {
                return false;
            }
            report(description + " feed");
            gate.setPosition(GATE_OPEN);
            intake.setPower(INTAKE_POWER);
            return pause(GATE_OPEN_MS);
        } finally {
            intake.setPower(0);
            gate.setPosition(GATE_CLOSED);
            shooter.setPower(0);
        }
    }

    /** Forward is the intake end. Positive strafe goes to the robot's right. */
    private boolean move(String phase, double forward, double right, double power, double timeoutSeconds) {
        if (!canContinue()) {
            return false;
        }
        report(phase);
        double strafe = right * STRAFE_TICKS_SCALE;
        double[] wheelInches = {forward + strafe, forward - strafe, forward - strafe, forward + strafe};
        int[] targets = new int[4];
        for (int wheel = 0; wheel < wheels.length; wheel++) {
            // Keep target positions from the start so reversing a leg cancels its tick counts.
            wheelTargets[wheel] += wheelInches[wheel] * ticksPerInch[wheel];
            targets[wheel] = (int) Math.round(wheelTargets[wheel]);
        }

        double deadline = clock.seconds() + timeoutSeconds;
        try {
            for (int wheel = 0; wheel < wheels.length; wheel++) {
                wheels[wheel].setTargetPosition(targets[wheel]);
                wheels[wheel].setMode(DcMotor.RunMode.RUN_TO_POSITION);
                wheels[wheel].setPower(wheel == FRONT_RIGHT ? power : power * OTHER_WHEEL_POWER_SCALE);
            }
            while (canContinue() && clock.seconds() < deadline) {
                if (atTargets(targets)) {
                    return true;
                }
                sleep(10);
            }
            if (opModeIsActive()) {
                report((clock.seconds() >= AUTO_LIMIT_SECONDS ? "Auto time expired during " : "Drive timed out during ")
                        + phase);
            }
            return false;
        } finally {
            stopDrive();
        }
    }

    private boolean atTargets(int[] targets) {
        for (int wheel = 0; wheel < wheels.length; wheel++) {
            if (Math.abs(targets[wheel] - wheels[wheel].getCurrentPosition()) > TARGET_TOLERANCE_TICKS) {
                return false;
            }
        }
        return true;
    }

    private void stopDrive() {
        for (DcMotor wheel : wheels) {
            wheel.setPower(0);
        }
        for (DcMotor wheel : wheels) {
            wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private boolean pause(long milliseconds) {
        double deadline = clock.milliseconds() + milliseconds;
        while (canContinue() && clock.milliseconds() < deadline) {
            sleep(10);
        }
        return canContinue();
    }

    private boolean canContinue() {
        return opModeIsActive() && clock.seconds() < AUTO_LIMIT_SECONDS;
    }

    private void report(String phase) {
        telemetry.addData("Auto", phase);
        telemetry.addData("Seconds", "%.1f", clock.seconds());
        telemetry.update();
    }
}
