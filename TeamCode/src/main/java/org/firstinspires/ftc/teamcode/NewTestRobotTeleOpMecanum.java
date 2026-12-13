package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * This file includes a teleop (driver-controlled) file for the new test robot with Mecanum
 * Wheels for the 2026-2027 FIRST® Tech Challenge.
 * Parameters are read dynamically from blackboard (configured in RobotConfigOpMode).
 */

@TeleOp(name = "New Test Robot Teleop", group = "starterBot")
public class NewTestRobotTeleOpMecanum extends OpMode {

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx pollenLauncherMotor = null;
    private DcMotorEx nectarLauncherMotor = null;
    private DcMotor intake = null;
    private CRServo pollenLauncherServo = null;
    private Servo nectarLauncherServo = null;
    private Servo flowerLeftServo = null;
    private Servo flowerRightServo = null;

    // Nectar gate toggle state tracking (Button A)
    private boolean isNectarUp = false;
    private boolean lastButtonA = false;

    // Pollen launcher servo toggle state tracking (Button X)
    private boolean isPollenRunning = false;
    private boolean lastButtonX = false;

    // Flower servos toggle state tracking (Button B)
    private boolean isFlowerExtended = false;
    private boolean lastButtonB = false;

    // Configurable parameters (loaded from blackboard or fallback defaults)
    private double nectarDownPosition;
    private double nectarUpPosition;
    private double teleOpPollenPower;
    private double teleOpIntakeBoost;
    private int launcherMinVelocity;
    private int launcherTargetVelocityPollen;
    private int launcherTargetVelocity;

    // Flower servos configurable positions
    private double flowerLeftStartPos;
    private double flowerLeftEndPos;
    private double flowerRightStartPos;
    private double flowerRightEndPos;

    // Fallback constants
    public static final double DEFAULT_NECTAR_DOWN_POSITION = 0.0;
    public static final double DEFAULT_NECTAR_UP_POSITION = 0.3;
    public static final double DEFAULT_TELEOP_POLLEN_POWER = 1.0;
    public static final double DEFAULT_TELEOP_INTAKE_BOOST = 0.5;
    public static final int DEFAULT_LAUNCHER_MIN_VELOCITY = 1250;
    public static final int DEFAULT_LAUNCHER_TARGET_VELOCITY_POLLEN = 1900;
    public static final int DEFAULT_LAUNCHER_TARGET_VELOCITY = 1975;

    public static final double DEFAULT_FLOWER_LEFT_START_POS = 0.31;
    public static final double DEFAULT_FLOWER_LEFT_END_POS = 0.03;
    public static final double DEFAULT_FLOWER_RIGHT_START_POS = 0.0;
    public static final double DEFAULT_FLOWER_RIGHT_END_POS = 0.5;

    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    // Create a variable to set to the intake.
    double intakePower;
    double pollenPower = 0.0;

    @Override
    public void init() {
        // Load configurations safely from blackboard (or defaults)
        nectarDownPosition = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_NECTAR_DOWN_POSITION, DEFAULT_NECTAR_DOWN_POSITION);
        nectarUpPosition = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_NECTAR_UP_POSITION, DEFAULT_NECTAR_UP_POSITION);
        teleOpPollenPower = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_POLLEN_POWER, DEFAULT_TELEOP_POLLEN_POWER);
        teleOpIntakeBoost = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_INTAKE_BOOST, DEFAULT_TELEOP_INTAKE_BOOST);
        launcherMinVelocity = getBlackboardInt(RobotConfigOpMode.KEY_TELEOP_LAUNCHER_MIN_VELOCITY, DEFAULT_LAUNCHER_MIN_VELOCITY);
        launcherTargetVelocityPollen = getBlackboardInt(RobotConfigOpMode.KEY_TELEOP_TARGET_VELOCITY_POLLEN, DEFAULT_LAUNCHER_TARGET_VELOCITY_POLLEN);
        launcherTargetVelocity = getBlackboardInt(RobotConfigOpMode.KEY_TELEOP_TARGET_VELOCITY_NECTAR, DEFAULT_LAUNCHER_TARGET_VELOCITY);

        // Load Flower Servos configuration positions from blackboard
        flowerLeftStartPos = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_FLOWER_LEFT_START_POS, DEFAULT_FLOWER_LEFT_START_POS);
        flowerLeftEndPos = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_FLOWER_LEFT_END_POS, DEFAULT_FLOWER_LEFT_END_POS);
        flowerRightStartPos = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_FLOWER_RIGHT_START_POS, DEFAULT_FLOWER_RIGHT_START_POS);
        flowerRightEndPos = getBlackboardDouble(RobotConfigOpMode.KEY_TELEOP_FLOWER_RIGHT_END_POS, DEFAULT_FLOWER_RIGHT_END_POS);

        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        pollenLauncherMotor = hardwareMap.get(DcMotorEx.class, "pollen_motor");
        nectarLauncherMotor = hardwareMap.get(DcMotorEx.class, "nectar_motor");
        pollenLauncherServo = hardwareMap.get(CRServo.class, "pollen_servo");
        nectarLauncherServo = hardwareMap.get(Servo.class, "nectar_servo");

        flowerLeftServo = hardwareMap.get(Servo.class, "flower_left_servo");
        flowerRightServo = hardwareMap.get(Servo.class, "flower_right_servo");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        // Configure pollen and nectar launcher motors
        pollenLauncherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarLauncherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        pollenLauncherMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        nectarLauncherMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        nectarLauncherMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        pollenLauncherServo.setDirection(DcMotorSimple.Direction.REVERSE);

        // Set initial nectar launcher servo position to up
        nectarLauncherServo.setPosition(nectarUpPosition);
        isNectarUp = true;
        lastButtonA = false;

        // Set initial pollen launcher servo state to stopped
        isPollenRunning = false;
        lastButtonX = false;
        pollenPower = 0.0;

        // Set initial flower servos positions to start positions
        flowerLeftServo.setPosition(flowerLeftStartPos);
        flowerRightServo.setPosition(flowerRightStartPos);
        isFlowerExtended = false;
        lastButtonB = false;

        telemetry.addData("PollenLauncherServo", "Initialized power: (%.2f)", pollenLauncherServo.getPower());
        telemetry.addData("NectarLauncherServo", "Initialized position: (%.2f)", nectarLauncherServo.getPosition());
        telemetry.addData("FlowerLeftServo", "Initialized position: (%.2f)", flowerLeftServo.getPosition());
        telemetry.addData("FlowerRightServo", "Initialized position: (%.2f)", flowerRightServo.getPosition());
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        launch();

        // Single Button A Toggle: Press once -> nectarUpPosition, Press again -> nectarDownPosition
        // Restricting: nectarLauncherServo CANNOT be set to nectarDownPosition if nectarLauncherMotor is off!
        if (gamepad1.a && !lastButtonA) {
            if (!isNectarUp) {
                // Currently down, moving back to UP is always allowed
                isNectarUp = true;
                nectarLauncherServo.setPosition(nectarUpPosition);
            } else {
                // Currently UP, ONLY allow lowering to DOWN position if nectarLauncherMotor is running!
                if (gamepad1.right_bumper || nectarLauncherMotor.getVelocity() > 0) {
                    isNectarUp = false;
                    nectarLauncherServo.setPosition(nectarDownPosition);
                } else {
                    telemetry.addData("Nectar Safety", "Cannot lower Nectar Servo while Nectar Motor is OFF");
                }
            }
        }
        lastButtonA = gamepad1.a;

        // Single Button B Toggle for Flower Servos: Press once -> End Position, Press again -> Start Position
        if (gamepad1.b && !lastButtonB) {
            isFlowerExtended = !isFlowerExtended;
            if (isFlowerExtended) {
                flowerLeftServo.setPosition(flowerLeftEndPos);
                flowerRightServo.setPosition(flowerRightEndPos);
            } else {
                flowerLeftServo.setPosition(flowerLeftStartPos);
                flowerRightServo.setPosition(flowerRightStartPos);
            }
        }
        lastButtonB = gamepad1.b;

        intake.setPower(intakePower);

        telemetry.addData("Pollen Launcher Motor speed", pollenLauncherMotor.getVelocity());
        telemetry.addData("Nectar Launcher Motor speed", nectarLauncherMotor.getVelocity());
        telemetry.addData("Nectar Launcher Servo position", nectarLauncherServo.getPosition());
        telemetry.addData("Flower Left Servo position", flowerLeftServo.getPosition());
        telemetry.addData("Flower Right Servo position", flowerRightServo.getPosition());
        telemetry.addData("Pollen Launcher Servo power", pollenPower);
        telemetry.addData("intakePower", intakePower);
        telemetry.addData("Motors", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        telemetry.addData("Triggers", "left (%.2f), right (%.2f)", gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("gamepad", "left y: %.2f, left x: %.2f, right x: %.2f", gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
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

    void launch() {
        if (gamepad1.right_bumper) {
            pollenLauncherMotor.setVelocity(launcherTargetVelocityPollen);
            nectarLauncherMotor.setVelocity(launcherTargetVelocity);
        } else {
            pollenLauncherMotor.setVelocity(0);
            nectarLauncherMotor.setVelocity(0);

            // Safety Reset 1: If PollenLauncherMotor is off (velocity 0), stop PollenLauncherServo and reset state
            pollenPower = 0.0;
            isPollenRunning = false;

            // Safety Reset 2: If NectarLauncherMotor is off (velocity 0), set NectarLauncherServo to upPosition
            nectarLauncherServo.setPosition(nectarUpPosition);
            isNectarUp = true;
        }

        // Single Button X Toggle: Press once -> Power teleOpPollenPower (ON), Press again -> Power 0.0 (OFF)
        // Restricting: pollenLauncherServo CANNOT be set to teleOpPollenPower if pollenLauncherMotor is off!
        if (gamepad1.x && !lastButtonX) {
            if (isPollenRunning) {
                // Currently running, turning OFF is always allowed
                isPollenRunning = false;
                pollenPower = 0.0;
            } else {
                // Currently OFF, ONLY allow turning ON if pollenLauncherMotor is running!
                if (gamepad1.right_bumper || pollenLauncherMotor.getVelocity() > 0) {
                    isPollenRunning = true;
                    pollenPower = teleOpPollenPower;
                } else {
                    telemetry.addData("Pollen Safety", "Cannot start Pollen Servo while Pollen Motor is OFF");
                }
            }
        }
        lastButtonX = gamepad1.x;

        pollenLauncherServo.setPower(pollenPower);

        //if (gamepad1.right_bumper && pollenLauncherMotor.getVelocity() > launcherMinVelocity && nectarLauncherMotor.getVelocity() > launcherMinVelocity) {
           // intakePower += teleOpIntakeBoost;
        //}
    }
}
