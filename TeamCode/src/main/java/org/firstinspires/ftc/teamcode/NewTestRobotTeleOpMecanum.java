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
    private Servo flowerServo = null;

    // Nectar gate toggle state tracking (Button A)
    private boolean isNectarUp = false;
    private boolean lastButtonA = false;

    // Pollen launcher servo toggle state tracking (Button X)
    private boolean isPollenRunning = false;
    private boolean lastButtonX = false;

    /*
     * These variables are used to control the velocity of the two launcher motors.
     */
    public final int LAUNCHER_TARGET_VELOCITY = 1900; // 3000 RPM
    public final int LAUNCHER_TARGET_VELOCITY_POLLEN = 1875; // 3000 RPM
    public final int LAUNCHER_MIN_VELOCITY = 1250;    // 3000 RPM

    // Nectar launcher positional servo constants (0.0 = down, 0.3 = up)
    public static final double NECTAR_DOWN_POSITION = 0.0;
    public static final double NECTAR_UP_POSITION = 0.8;

    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    // Create a variable to set to the intake.
    double intakePower;
    double pollenPower = 0.0;

    @Override
    public void init() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        pollenLauncherMotor = hardwareMap.get(DcMotorEx.class, "pollen_motor");
        nectarLauncherMotor = hardwareMap.get(DcMotorEx.class, "nectar_motor");
        pollenLauncherServo = hardwareMap.get(CRServo.class, "pollen_servo");
        nectarLauncherServo = hardwareMap.get(Servo.class, "nectar_servo");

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

        // Set initial nectar launcher servo position to down
        nectarLauncherServo.setPosition(NECTAR_DOWN_POSITION);
        isNectarUp = false;
        lastButtonA = false;

        // Set initial pollen launcher servo state to stopped
        isPollenRunning = false;
        lastButtonX = false;
        pollenPower = 0.0;

        telemetry.addData("PollenLauncherServo", "Initialized power: (%.2f)", pollenLauncherServo.getPower());
        telemetry.addData("NectarLauncherServo", "Initialized position: (%.2f)", nectarLauncherServo.getPosition());
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        launch();

        // Single Button A Toggle: Press once -> NECTAR_UP_POSITION, Press again -> NECTAR_DOWN_POSITION
        if (gamepad1.a && !lastButtonA) {
            isNectarUp = !isNectarUp;
            if (isNectarUp) {
                nectarLauncherServo.setPosition(NECTAR_UP_POSITION);
            } else {
                nectarLauncherServo.setPosition(NECTAR_DOWN_POSITION);
            }
        }
        lastButtonA = gamepad1.a;

        intake.setPower(intakePower);

        telemetry.addData("Pollen Launcher Motor speed", pollenLauncherMotor.getVelocity());
        telemetry.addData("Nectar Launcher Motor speed", nectarLauncherMotor.getVelocity());
        telemetry.addData("Nectar Launcher Servo position", nectarLauncherServo.getPosition());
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

    void launch() {
        if (gamepad1.right_bumper) {
            pollenLauncherMotor.setVelocity(LAUNCHER_TARGET_VELOCITY_POLLEN);
            nectarLauncherMotor.setVelocity(LAUNCHER_TARGET_VELOCITY);
        } else {
            pollenLauncherMotor.setVelocity(0);
            nectarLauncherMotor.setVelocity(0);
        }

        // Single Button X Toggle: Press once -> Power 1.0 (ON), Press again -> Power 0.0 (OFF)
        if (gamepad1.x && !lastButtonX) {
            isPollenRunning = !isPollenRunning;
            pollenPower = isPollenRunning ? 1.0 : 0.0;
        }
        lastButtonX = gamepad1.x;

        pollenLauncherServo.setPower(pollenPower);

        if (gamepad1.right_bumper && pollenLauncherMotor.getVelocity() > LAUNCHER_MIN_VELOCITY && nectarLauncherMotor.getVelocity() > LAUNCHER_MIN_VELOCITY) {
            intakePower += 0.5;
        }
    }
}
