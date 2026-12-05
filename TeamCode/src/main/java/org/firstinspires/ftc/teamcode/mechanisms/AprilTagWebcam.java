package org.firstinspires.ftc.teamcode.mechanisms;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

public class AprilTagWebcam {
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;

    private List<AprilTagDetection> detectedTags = new ArrayList<>();

    private Telemetry telemetry;

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        AprilTagLibrary.Builder libraryBuilder = new AprilTagLibrary.Builder();
        libraryBuilder.addTags(AprilTagGameDatabase.getCurrentGameTagLibrary());
        for (int i = 30; i <= 45; i++) {
            libraryBuilder.addTag(i, "BioBuzz Tag " + i, 3.0, DistanceUnit.INCH);
        }
        AprilTagLibrary customLibrary = libraryBuilder.build();

        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setTagLibrary(customLibrary)
                .setDrawTagID(false)
                .setDrawTagOutline(false)
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setNumThreads(4)
                .build();

        // Set decimation to 1.0f (no downsampling) for small 3" tags at 42" range
        aprilTagProcessor.setDecimation(1.0f);

        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hwMap.get(WebcamName.class, "Webcam 1"));
        builder.setStreamFormat(VisionPortal.StreamFormat.MJPEG);
        builder.setCameraResolution(new Size(800, 600)); // Supported high resolution in MJPEG mode
        builder.enableLiveView(false); // reduce latency

        builder.addProcessor(aprilTagProcessor);
        visionPortal = builder.build();

        setManualExposure(15, 200);
    }

    private void setManualExposure(int exposureMS, int gain) {
        if (visionPortal == null || visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData("Camera", "Waiting...");
            while (visionPortal != null && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                try { Thread.sleep(20); } catch (InterruptedException ignored) {}
            }
            telemetry.addData("Camera", "Ready!");
        }

        if (visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING) {
            try {
                ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
                GainControl gainControl = visionPortal.getCameraControl(GainControl.class);

                if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                    exposureControl.setMode(ExposureControl.Mode.Manual);
                    Thread.sleep(50);
                }

                exposureControl.setExposure((long)exposureMS, TimeUnit.MILLISECONDS);
                Thread.sleep(20);
                gainControl.setGain(gain);
                Thread.sleep(20);

            } catch (Exception e) {
                telemetry.addData("Camera Control Error", e.getMessage());
            }
        }
    }

    public void update() {
        if (aprilTagProcessor != null) {
            detectedTags = aprilTagProcessor.getDetections();
        }
    }

    public List<AprilTagDetection> getDetectedTags() {
        return detectedTags;
    }

    public void displayDetectionTelemetry(AprilTagDetection detectedId) {
        if (detectedId == null) {
            telemetry.addData("AprilTag Target", "No target in range");
            return;
        }
        if (detectedId.metadata != null) {
            telemetry.addLine(String.format("\n==== (ID %d) %s", detectedId.id, detectedId.metadata.name));
            if (detectedId.ftcPose != null) {
                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detectedId.ftcPose.x, detectedId.ftcPose.y, detectedId.ftcPose.z));
                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detectedId.ftcPose.pitch, detectedId.ftcPose.roll, detectedId.ftcPose.yaw));
                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detectedId.ftcPose.range, detectedId.ftcPose.bearing, detectedId.ftcPose.elevation));
            } else {
                telemetry.addLine("WARN: Metadata OK, but ftcPose is NULL");
            }
        } else {
            telemetry.addLine(String.format("\n==== (ID %d) Unknown Tag", detectedId.id));
            if (detectedId.center != null) {
                telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", detectedId.center.x, detectedId.center.y));
            }
        }
    }

    public AprilTagDetection getTagBySpecificId(int id) {
        for (AprilTagDetection detection : detectedTags) {
            if (detection.id == id){
                return detection;
            }
        }
        return null;
    }

    // Find any tag whose ID falls inclusively between minId and maxId
    public AprilTagDetection getTagInRange(int minId, int maxId) {
        for (AprilTagDetection detection : detectedTags) {
            if (detection.id >= minId && detection.id <= maxId) {
                return detection;
            }
        }
        return null;
    }

    // Find middle tag priority target in range [minId, maxId] (prefers 31, 32, 35, 36, 39, 40, 43, 44)
    public AprilTagDetection getBestMiddleTargetTag(int minId, int maxId) {
        if (detectedTags == null || detectedTags.isEmpty()) {
            return null;
        }

        List<AprilTagDetection> middleDetections = new ArrayList<>();
        List<AprilTagDetection> outerDetections = new ArrayList<>();

        for (AprilTagDetection tag : detectedTags) {
            if (tag.id >= minId && tag.id <= maxId) {
                int id = tag.id;
                // Middle tags: 31, 32, 35, 36, 39, 40, 43, 44
                if (id == 31 || id == 32 || id == 35 || id == 36 || id == 39 || id == 40 || id == 43 || id == 44) {
                    middleDetections.add(tag);
                } else {
                    outerDetections.add(tag);
                }
            }
        }

        // Priority 1: Pick middle tag closest to camera center (320 px)
        if (!middleDetections.isEmpty()) {
            AprilTagDetection bestTag = middleDetections.get(0);
            double minDist = (bestTag.center != null) ? Math.abs(bestTag.center.x - 320.0) : 9999.0;
            for (AprilTagDetection tag : middleDetections) {
                if (tag.center != null) {
                    double dist = Math.abs(tag.center.x - 320.0);
                    if (dist < minDist) {
                        minDist = dist;
                        bestTag = tag;
                    }
                }
            }
            return bestTag;
        }

        // Priority 2: Fall back to outer tag closest to camera center
        if (!outerDetections.isEmpty()) {
            AprilTagDetection bestTag = outerDetections.get(0);
            double minDist = (bestTag.center != null) ? Math.abs(bestTag.center.x - 320.0) : 9999.0;
            for (AprilTagDetection tag : outerDetections) {
                if (tag.center != null) {
                    double dist = Math.abs(tag.center.x - 320.0);
                    if (dist < minDist) {
                        minDist = dist;
                        bestTag = tag;
                    }
                }
            }
            return bestTag;
        }

        return null;
    }

    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
