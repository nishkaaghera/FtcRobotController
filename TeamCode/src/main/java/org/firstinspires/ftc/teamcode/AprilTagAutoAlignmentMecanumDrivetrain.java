package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.mechanisms.AprilTagWebcam;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

/*------------------------------------------------------------------------------------------
 * This class is the FULL auto-alignment class. It includes systems to check what id we are
 * facing and auto align to it. The id can vary from 30 - 45 (the current BioBuzz id's).
 * We will have to adjust the kP, kD, and stepSizes to work with our camera and bot.
 * ------------------------------------------------------------------------------------------*/

@TeleOp(name = "Biobuzz April Tag Detection", group = "aprilTagTest2")
public class AprilTagAutoAlignmentMecanumDrivetrain extends OpMode {

    private final AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();
    private final MecanumDrive drive = new MecanumDrive();

    //------------------------- PD Controller -------------------------

    double kP = 0.002;
    double error = 0;
    double lastError = 0;
    double goalX = 0; // Offset Here
    double angleTolerance = 0.2;
    double kD = 0.0001;
    double curTime = 0;
    double lastTime = 0;


    //-------------------------------- Driving Setup -------------------------
    double forward, strafe, rotate;

    //------------------------- Controller Based PD Tuning -------------------------


    double[] stepSizes = {1.0, 0.1, 0.001,0.0001};
    int stepIndex = 2;


    @Override
    public void init() {
        aprilTagWebcam.init(hardwareMap, telemetry);
        drive.init(hardwareMap, false);

        telemetry.addLine("Initialized");
    }


    public void start() {
        resetRuntime();
        curTime = getRuntime();
    }


    @Override
    public void loop() {
        //------------------------- Get Mecanum Drive Inputs -------------------------

        forward = -gamepad1.left_stick_y;
        strafe = gamepad1.left_stick_x;
        rotate = gamepad1.right_stick_x;

        //------------------------- Get Best Middle April Tag Info -------------------------

        aprilTagWebcam.update();
        // Priority selection: prefers middle tags (31, 32, 35, 36, 39, 40, 43, 44) over outer tags
        AprilTagDetection targetTag = aprilTagWebcam.getBestMiddleTargetTag(30, 45);

        //------------------------- Auto Align Logic -------------------------

        if (gamepad1.left_trigger > 0.3) {
            if (targetTag != null) {
                int tagId = targetTag.id;

                // Set goal angle offset based on detected tag ID (reduced for outer tags)
                if (tagId == 30 || tagId == 34 || tagId == 38 || tagId == 42) {
                    // Leftmost tags: subtle offset right
                    goalX = 0.3;
                    telemetry.addData("Alignment Strategy", "ID %d (Outer Left) -> Subtle Offset Right", tagId);
                } else if (tagId == 33 || tagId == 37 || tagId == 41 || tagId == 45) {
                    // Rightmost tags: subtle offset left
                    goalX = -0.3;
                    telemetry.addData("Alignment Strategy", "ID %d (Outer Right) -> Subtle Offset Left", tagId);
                } else if (tagId == 31 || tagId == 32 || tagId == 35 || tagId == 36 ||
                           tagId == 39 || tagId == 40 || tagId == 43 || tagId == 44) {
                    goalX = 0.0;
                    telemetry.addData("Alignment Strategy", "ID %d (MIDDLE TAG) -> Align Center", tagId);
                } else {
                    goalX = 0.0;
                }

                double bearing = 0;
                if (targetTag.ftcPose != null) {
                    bearing = targetTag.ftcPose.bearing;
                } else if (targetTag.center != null) {
                    // Fallback to 2D image center if ftcPose 3D pose is not computed
                    bearing = (targetTag.center.x - 320.0) * 0.09375;
                }
                error = goalX - bearing; // tx

                // Deadband Check: STOP when aligned to prevent continuous left/right oscillations!
                if (Math.abs(error) < angleTolerance) {
                    rotate = 0;
                    strafe = 0;
                    telemetry.addLine(">>> TARGET ALIGNED & LOCKED <<<");
                } else {
                    double pTerm = error * kP;

                    curTime = getRuntime();
                    double dT = curTime - lastTime;
                    double dTerm = (dT > 0) ? ((error - lastError) / dT) * kD : 0;

                    // Reduced micro-proportional rotation and strafe for subtle adjustments
                    rotate = Range.clip(pTerm + dTerm, -0.10, 0.10);
                    strafe = Range.clip(error * 0.010, -0.025, 0.025);

                    lastError = error;
                    lastTime = curTime;
                }
            } else {
                lastTime = getRuntime();
                lastError = 0;
            }
        } else {
            lastError = 0;
            lastTime = getRuntime();
        }

        //------------------------- Drive Motors! -------------------------

        drive.drive(forward, strafe, rotate);

        //------------------------- Update P And D On The Fly -------------------------
        // 'B' button cycles through the different step sizes for tuning precision
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length; // Modulo wraps the index back to 0.
        }

        // D-pad left/right adjusts the P gain.
        if (gamepad1.dpadLeftWasPressed()) {
            kP -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadRightWasPressed()) {
            kP += stepSizes[stepIndex];
        }

        // D-pad up/down adjusts the D gain.
        if (gamepad1.dpadUpWasPressed()) {
            kD += stepSizes[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()) {
            kD -= stepSizes[stepIndex];
        }

        // ------------ Telemetry -------------
        if (targetTag != null) {
            if (gamepad1.left_trigger > 0.3) {
                telemetry.addLine("AUTO ALIGN MODE");
            }
            aprilTagWebcam.displayDetectionTelemetry(targetTag);
            telemetry.addData("Error", error);
        } else {
            telemetry.addLine("MANUAL Rotate Mode (No Target)");
            aprilTagWebcam.displayDetectionTelemetry(null);
        }
        telemetry.addLine("-----------------------------");
        telemetry.addData("Tuning P", "%.4f (D-Pad L/R)", kP);
        telemetry.addData("Tuning D", "%.4f (D-Pad U/D)", kD);
        telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);

        // Push telemetry to Driver Station screen every frame during loop()
        telemetry.update();

    }
}
