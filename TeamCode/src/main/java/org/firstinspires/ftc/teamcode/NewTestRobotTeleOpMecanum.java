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
 * This file includes a teleop (driver-controlled) file for the new test robot with Mecanumd
 * Wheels for the 2026-2027 FIRST® Tech Challenge.
 */

@TeleOp(name = "New Test Robot Teleop", group = "starterBot")
public class NewTestRobotTeleOpMecanum extends OpMode {

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx leftLauncher = null;
    private DcMotorEx rightLauncher = null;
    private DcMotor intake = null;
    private CRServo windmillServo = null;
    private Servo gateServo = null;
    private Servo flowerServo = null;

    // Gate toggle state tracking (Button A)
    private boolean isGateRight = false;
    private boolean lastButtonA = false;

    // Windmill servo toggle state tracking (Button X)
    private boolean isWindmillRunning = false;
    private boolean lastButtonX = false;

    /*
     * These variables are used to control the velocity of the two launcher motors.
     */
    public final int LAUNCHER_TARGET_VELOCITY = 1900; // 3000 RPM

    public final int LAUNCHER_TARGET_VELOCITY_POLLEN = 1800; // 3000 RPM
    public final int LAUNCHER_MIN_VELOCITY = 1250;    // 3000 RPM

    // Gate positional servo constants (0.0 = left, 0.3 = right)
    public static final double GATE_LEFT_POSITION = 0.0;
    public static final double GATE_RIGHT_POSITION = 0.3;

    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    // Create a variable to set to the intake.
    double intakePower;
    double windmillPower = 0.0;

    @Override
    public void init() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        leftLauncher = hardwareMap.get(DcMotorEx.class, "left_launcher");
        rightLauncher = hardwareMap.get(DcMotorEx.class, "right_launcher");
        windmillServo = hardwareMap.get(CRServo.class, "LeftLauncher");
        gateServo = hardwareMap.get(Servo.class, "gateServo");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        // Configure left and right launchers
        leftLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        leftLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        rightLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        rightLauncher.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);

        // Set initial gate servo position to 0 degrees (left)
        gateServo.setPosition(GATE_LEFT_POSITION);
        isGateRight = false;
        lastButtonA = false;

        // Set initial windmill servo state to stopped
        isWindmillRunning = false;
        lastButtonX = false;
        windmillPower = 0.0;

        telemetry.addData("LeftLauncher", "Initialized: (%.2f)", windmillServo.getPower());
        telemetry.addData("GateServo", "Initialized: (%.2f)", gateServo.getPosition());
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        launch();

        // Single Button A Toggle: Press once -> GATE_RIGHT_POSITION, Press again -> GATE_LEFT_POSITION
        if (gamepad1.a && !lastButtonA) {
            isGateRight = !isGateRight;
            if (isGateRight) {
                gateServo.setPosition(GATE_RIGHT_POSITION);
            } else {
                gateServo.setPosition(GATE_LEFT_POSITION);
            }
        }
        lastButtonA = gamepad1.a;

        intake.setPower(intakePower);

        telemetry.addData("Left Launcher speed", leftLauncher.getVelocity());
        telemetry.addData("Right Launcher speed", rightLauncher.getVelocity());
        telemetry.addData("Gate Servo position", gateServo.getPosition());
        telemetry.addData("Windmill Servo power", windmillPower);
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

    void launch() {
        if (gamepad1.right_bumper) {
            leftLauncher.setVelocity(LAUNCHER_TARGET_VELOCITY_POLLEN);
            rightLauncher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        } else {
            leftLauncher.setVelocity(0);
            rightLauncher.setVelocity(0);
        }

        // Single Button X Toggle: Press once -> Power 1.0 (ON), Press again -> Power 0.0 (OFF)
        if (gamepad1.x && !lastButtonX) {
            isWindmillRunning = !isWindmillRunning;
            windmillPower = isWindmillRunning ? 1.0 : 0.0;
        }
        lastButtonX = gamepad1.x;

        windmillServo.setPower(windmillPower);

        if (gamepad1.right_bumper && leftLauncher.getVelocity() > LAUNCHER_MIN_VELOCITY && rightLauncher.getVelocity() > LAUNCHER_MIN_VELOCITY) {
            intakePower += 0.5;
        }
    }
}
