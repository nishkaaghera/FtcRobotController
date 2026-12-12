package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import static org.firstinspires.ftc.teamcode.NewTestRobotTeleOpMecanum.DEFAULT_FLOWER_LEFT_END_POS;
import static org.firstinspires.ftc.teamcode.NewTestRobotTeleOpMecanum.DEFAULT_FLOWER_LEFT_START_POS;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/*
 * This OpMode illustrates driving an autonomous path based on Gyro (IMU) heading and encoder counts.
 * All parameters are read dynamically from blackboard (configured in RobotConfigOpMode).
 */

@Autonomous(name = "Robot: New Auto Code A", group = "starterBot")
public class NewAutoCodeA extends LinearOpMode {

    /* Declare OpMode members. */
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private Servo flowerLeftServo = null;
    private IMU imu = null; // Control/Expansion Hub IMU
    private DcMotorEx pollenLauncherMotor = null;
    private DcMotorEx nectarLauncherMotor = null;
    private CRServo pollenLauncherServo = null;
    private Servo nectarLauncherServo = null;
    private Servo flowerServo = null;
    private double headingError = 0;

    // Configurable values (loaded from blackboard or defaults)
    private int pollenTargetVelocity;
    private int pollenMinVelocity;
    private double pollenTargetPower;
    private int flywheelWarmupMs;
    private double launchDurationSec;
    private double autoDriveSpeed;
    private double autoTurnSpeed;
    private double autoPDriveGain;
    private double autoPTurnGain;
    private double flowerLeftStartPos;
    private double flowerLeftEndPos;
    private Servo flowerRightServo = null;
    private double flowerRightStartPos;
    private double flowerRightEndPos;

    private double autoStage1TurnLeftConfig;
    private double autoStage1HoldTimeConfig;
    private double autoStage1DriveStraightConfig;
    private double autoStage2TurnLeftConfig;
    private double autoStage2DriveStraightConfig;

    public static final double POLLEN_MIN_POWER = 0.0;

    private double targetHeading = 0;
    private double driveSpeed = 0;
    private double turnSpeed = 0;
    private double leftSpeed = 0;
    private double rightSpeed = 0;
    private int leftTarget = 0;
    private int rightTarget = 0;

    static final double COUNTS_PER_MOTOR_REV = 537.7; // GoBILDA 312 RPM Yellow Jacket
    static final double DRIVE_GEAR_REDUCTION = 1.0;   // No External Gearing.
    static final double WHEEL_DIAMETER_INCHES = 4.9;  // Wheel circumference
    static final double COUNTS_PER_INCH = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES * Math.PI);
    public static final double DEFAULT_FLOWER_LEFT_START_POS = 0.31;
    public static final double DEFAULT_FLOWER_LEFT_END_POS = 0.0;
    public static final double DEFAULT_FLOWER_RIGHT_START_POS = 0.31;
    public static final double DEFAULT_FLOWER_RIGHT_END_POS = 0.0;
    static final double HEADING_THRESHOLD = 1.0;

    @Override
    public void runOpMode() {

        // Read configuration parameters safely from blackboard (or fallback defaults)
        pollenTargetVelocity = getBlackboardInt(RobotConfigOpMode.KEY_AUTO_POLLEN_TARGET_VELOCITY, 1900);
        pollenMinVelocity = getBlackboardInt(RobotConfigOpMode.KEY_AUTO_POLLEN_MIN_VELOCITY, 500);
        pollenTargetPower = getBlackboardDouble(RobotConfigOpMode.KEY_AUTO_POLLEN_TARGET_SERVO_POWER, 0.5);
        flywheelWarmupMs = getBlackboardInt(RobotConfigOpMode.KEY_AUTO_FLYWHEEL_WARMUP_MS, 2000);
        launchDurationSec = getBlackboardDouble(RobotConfigOpMode.KEY_AUTO_LAUNCH_DURATION_SEC, 4.0);
        autoDriveSpeed = getBlackboardDouble(RobotConfigOpMode.KEY_AUTO_DRIVE_SPEED, 0.4);
        autoTurnSpeed = getBlackboardDouble(RobotConfigOpMode.KEY_AUTO_TURN_SPEED, 0.2);
        autoPDriveGain = getBlackboardDouble(RobotConfigOpMode.KEY_AUTO_P_DRIVE_GAIN, 0.03);
        autoPTurnGain = getBlackboardDouble(RobotConfigOpMode.KEY_AUTO_P_TURN_GAIN, 0.02);

        autoStage1TurnLeftConfig = getBlackboardDouble(RobotConfigOpMode.KEY_AUTO_STAGE1_TURN_LEFT, 35.0);
        autoStage1HoldTimeConfig = getBlackboardDouble(RobotConfigOpMode.KEY_AUTO_STAGE1_HOLD_TIME, 0.5);
        autoStage1DriveStraightConfig = getBlackboardDouble(RobotConfigOpMode.KEY_AUTO_STAGE1_DRIVE_STRAIGHT, -80.0);
        autoStage2TurnLeftConfig = getBlackboardDouble(RobotConfigOpMode.KEY_AUTO_STAGE2_TURN_LEFT, 0.0);
        autoStage2DriveStraightConfig = getBlackboardDouble(RobotConfigOpMode.KEY_AUTO_STAGE2_DRIVE_STRAIGHT, -27.0);
        flowerLeftStartPos = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_FLOWER_LEFT_START_POS, DEFAULT_FLOWER_LEFT_START_POS);
        flowerLeftEndPos = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_FLOWER_LEFT_END_POS, DEFAULT_FLOWER_LEFT_END_POS);
        // Initialize drive system variables
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        pollenLauncherMotor = hardwareMap.get(DcMotorEx.class, "pollen_motor");
        pollenLauncherServo = hardwareMap.get(CRServo.class, "pollen_servo");
        flowerLeftServo = hardwareMap.get(Servo.class, "flower_left_servo");
        flowerRightServo = hardwareMap.get(Servo.class, "flower_right_servo");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection = RevHubOrientationOnRobot.UsbFacingDirection.RIGHT;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        leftFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);

        pollenLauncherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenLauncherMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        flowerRightServo.setPosition(flowerRightStartPos);

        pollenLauncherServo.setPower(POLLEN_MIN_POWER);
        pollenLauncherServo.setDirection(DcMotorSimple.Direction.REVERSE);
        flowerLeftStartPos = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_FLOWER_LEFT_START_POS, DEFAULT_FLOWER_LEFT_START_POS);
        flowerLeftEndPos = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_FLOWER_LEFT_END_POS, DEFAULT_FLOWER_LEFT_END_POS);
        flowerRightStartPos = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_FLOWER_RIGHT_START_POS, DEFAULT_FLOWER_RIGHT_START_POS);
        flowerRightEndPos = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_FLOWER_RIGHT_END_POS, DEFAULT_FLOWER_RIGHT_END_POS);


        // Wait for the game to start
        while (opModeInInit()) {
            telemetry.addData(">", "Robot Heading = %4.0f", getHeading());
            telemetry.addData("Configured Velocity", pollenTargetVelocity);
            telemetry.addData("Configured Power", pollenTargetPower);

            telemetry.update();
        }

        leftFrontDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        imu.resetYaw();
        flowerLeftServo.setPosition(flowerLeftStartPos);
        flowerRightServo.setPosition(flowerRightStartPos);
        pollenLauncherMotor.setVelocity(pollenTargetVelocity); // flywheel warming up
        sleep(flywheelWarmupMs);
        pollenLauncherServo.setPower(pollenTargetPower);
        launch(launchDurationSec); // feed for launch duration

        // Step 1: Stage 1 Turn Left & Drive
        turnToHeading(autoTurnSpeed, autoStage1TurnLeftConfig);
        holdHeading(autoTurnSpeed, autoStage1TurnLeftConfig, autoStage1HoldTimeConfig);
        driveStraight(autoDriveSpeed, autoStage1DriveStraightConfig, autoStage1TurnLeftConfig);

        // Step 2: Stage 2 Turn Left & Drive
        turnToHeading(autoTurnSpeed, autoStage2TurnLeftConfig);
        holdHeading(autoTurnSpeed, autoStage2TurnLeftConfig, autoStage1HoldTimeConfig);
        driveStraight(autoDriveSpeed, autoStage2DriveStraightConfig, autoStage2TurnLeftConfig);

        telemetry.addData("Path", "Complete");
        telemetry.update();
        sleep(1000);
    }

    public void driveStraight(double maxDriveSpeed, double distance, double heading) {
        if (opModeIsActive()) {
            int moveCounts = (int) (distance * COUNTS_PER_INCH);
            leftTarget = leftFrontDrive.getCurrentPosition() + moveCounts;
            rightTarget = rightFrontDrive.getCurrentPosition() + moveCounts;

            leftFrontDrive.setTargetPosition(leftTarget);
            rightFrontDrive.setTargetPosition(rightTarget);
            leftBackDrive.setTargetPosition(leftTarget);
            rightBackDrive.setTargetPosition(rightTarget);

            leftFrontDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            rightFrontDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            leftBackDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            rightBackDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            maxDriveSpeed = Math.abs(maxDriveSpeed);
            moveRobot(maxDriveSpeed, 0);

            while (opModeIsActive() &&
                    (leftFrontDrive.isBusy() && leftBackDrive.isBusy() &&
                            rightFrontDrive.isBusy() && rightBackDrive.isBusy())) {

                turnSpeed = getSteeringCorrection(heading, autoPDriveGain);

                if (distance < 0)
                    turnSpeed *= -1.0;

                moveRobot(driveSpeed, turnSpeed);
                sendTelemetry(true);
            }

            moveRobot(0, 0);
            leftFrontDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightFrontDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            leftBackDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightBackDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    public void turnToHeading(double maxTurnSpeed, double heading) {
        getSteeringCorrection(heading, autoPDriveGain);

        while (opModeIsActive() && (Math.abs(headingError) > HEADING_THRESHOLD)) {
            turnSpeed = getSteeringCorrection(heading, autoPTurnGain);
            turnSpeed = Range.clip(turnSpeed, -maxTurnSpeed, maxTurnSpeed);
            moveRobot(0, turnSpeed);
            sendTelemetry(false);
        }

        moveRobot(0, 0);
    }

    public void holdHeading(double maxTurnSpeed, double heading, double holdTime) {
        ElapsedTime holdTimer = new ElapsedTime();
        holdTimer.reset();

        while (opModeIsActive() && (holdTimer.time() < holdTime)) {
            turnSpeed = getSteeringCorrection(heading, autoPTurnGain);
            turnSpeed = Range.clip(turnSpeed, -maxTurnSpeed, maxTurnSpeed);
            moveRobot(0, turnSpeed);
            sendTelemetry(false);
        }

        moveRobot(0, 0);
    }

    public double getSteeringCorrection(double desiredHeading, double proportionalGain) {
        targetHeading = desiredHeading;
        headingError = targetHeading - getHeading();

        while (headingError > 180) headingError -= 360;
        while (headingError <= -180) headingError += 360;

        return Range.clip(headingError * proportionalGain, -1, 1);
    }

    public void moveRobot(double drive, double turn) {
        driveSpeed = drive;
        turnSpeed = turn;

        leftSpeed = drive - turn;
        rightSpeed = drive + turn;

        double max = Math.max(Math.abs(leftSpeed), Math.abs(rightSpeed));
        if (max > 1.0) {
            leftSpeed /= max;
            rightSpeed /= max;
        }

        leftFrontDrive.setPower(leftSpeed);
        rightFrontDrive.setPower(rightSpeed);
        leftBackDrive.setPower(leftSpeed);
        rightBackDrive.setPower(rightSpeed);
    }

    private void sendTelemetry(boolean straight) {
        if (straight) {
            telemetry.addData("Motion", "Drive Straight");
            telemetry.addData("Target Pos L:R", "%7d:%7d", leftTarget, rightTarget);
            telemetry.addData("Actual Pos L:R", "%7d:%7d", leftFrontDrive.getCurrentPosition(),
                    rightFrontDrive.getCurrentPosition());
        } else {
            telemetry.addData("Motion", "Turning");
        }

        telemetry.addData("Heading- Target : Current", "%5.2f : %5.0f", targetHeading, getHeading());
        telemetry.addData("Error  : Steer Pwr", "%5.1f : %5.1f", headingError, turnSpeed);
        telemetry.addData("Wheel Speeds L : R", "%5.2f : %5.2f", leftSpeed, rightSpeed);
        telemetry.update();
    }

    public double getHeading() {
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        return orientation.getYaw(AngleUnit.DEGREES);
    }

    private int getBlackboardInt(String key, int defaultValue) {
        Object val = blackboard.get(key);
        if (val instanceof Number) {
            return ((Number) val).intValue();
        }
        return defaultValue;
    }

    private double getBlackboardDouble(String key, double defaultValue) {
        Object val = blackboard.get(key);
        if (val instanceof Number) {
            return ((Number) val).doubleValue();
        }
        return defaultValue;
    }

    public void launch(double seconds) {
        pollenLauncherMotor.setVelocity(pollenTargetVelocity);
        telemetry.addData("Pollen Launcher velocity", "%.0f", pollenLauncherMotor.getVelocity());
        ElapsedTime launchTimer = new ElapsedTime();
        launchTimer.reset();

        while (opModeIsActive() && launchTimer.seconds() < seconds) {
            if (pollenLauncherMotor.getVelocity() >= pollenMinVelocity) {
                pollenLauncherServo.setPower(pollenTargetPower);
            } else {
                pollenLauncherServo.setPower(POLLEN_MIN_POWER);
            }
            telemetry.addData("Launch time", "%.1f / %.1f s", launchTimer.seconds(), seconds);
            telemetry.addData("Pollen Launcher", "%.0f", pollenLauncherMotor.getVelocity());
            telemetry.addData("Servo power", "%.1f", pollenLauncherServo.getPower());
            telemetry.update();
        }
        pollenLauncherServo.setPower(POLLEN_MIN_POWER);
        pollenLauncherMotor.setVelocity(0);
    }
}
