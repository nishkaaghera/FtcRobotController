package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * Configuration OpMode to dynamically adjust and store all parameters in the FTC Blackboard.
 * Values edited here will be read and used by NewAutoCodeA, NewAutoB, and NewTestRobotTeleOpMecanum.
 */

@TeleOp(name = "Robot Configuration", group = "starterBot")
public class RobotConfigOpMode extends OpMode {

    // Config Keys for NewAutoCodeA (Autonomous A)
    public static final String KEY_AUTO_POLLEN_TARGET_VELOCITY = "AUTO_POLLEN_TARGET_VELOCITY";
    public static final String KEY_AUTO_POLLEN_MIN_VELOCITY = "AUTO_POLLEN_MIN_VELOCITY";
    public static final String KEY_AUTO_POLLEN_TARGET_SERVO_POWER = "AUTO_POLLEN_TARGET_SERVO_POWER";
    public static final String KEY_AUTO_FLYWHEEL_WARMUP_MS = "AUTO_FLYWHEEL_WARMUP_MS";
    public static final String KEY_AUTO_LAUNCH_DURATION_SEC = "AUTO_LAUNCH_DURATION_SEC";
    public static final String KEY_AUTO_DRIVE_SPEED = "AUTO_DRIVE_SPEED";
    public static final String KEY_AUTO_TURN_SPEED = "AUTO_TURN_SPEED";
    public static final String KEY_AUTO_P_DRIVE_GAIN = "AUTO_P_DRIVE_GAIN";
    public static final String KEY_AUTO_P_TURN_GAIN = "AUTO_P_TURN_GAIN";
    public static final String KEY_AUTO_STAGE1_TURN_LEFT = "AutoStage1TurnLeftConfig";
    public static final String KEY_AUTO_STAGE1_HOLD_TIME = "AutoStage1HoldTimeConfig";
    public static final String KEY_AUTO_STAGE1_DRIVE_STRAIGHT = "AutoStage1DriveStraightConfig";
    public static final String KEY_AUTO_STAGE2_TURN_LEFT = "AutoStage2TurnLeftConfig";
    public static final String KEY_AUTO_STAGE2_DRIVE_STRAIGHT = "AutoStage2DriveStraightConfig";

    // Config Keys for NewAutoB (Autonomous B)
    public static final String KEY_AUTO_B_STAGE1_DRIVE_STRAIGHT = "AUTO_B_STAGE1_DRIVE_STRAIGHT";
    public static final String KEY_AUTO_B_STAGE1_HEADING = "AUTO_B_STAGE1_HEADING";
    public static final String KEY_AUTO_B_STAGE2_TURN_LEFT = "AUTO_B_STAGE2_TURN_LEFT";
    public static final String KEY_AUTO_B_STAGE2_HOLD_TIME = "AUTO_B_STAGE2_HOLD_TIME";
    public static final String KEY_AUTO_B_STAGE3_DRIVE_STRAIGHT = "AUTO_B_STAGE3_DRIVE_STRAIGHT";
    public static final String KEY_AUTO_B_STAGE3_HEADING = "AUTO_B_STAGE3_HEADING";

    // Config Keys for NewTestRobotTeleOpMecanum (TeleOp)
    public static final String KEY_TELEOP_NECTAR_DOWN_POSITION = "TELEOP_NECTAR_DOWN_POSITION";
    public static final String KEY_TELEOP_NECTAR_UP_POSITION = "TELEOP_NECTAR_UP_POSITION";
    public static final String KEY_TELEOP_POLLEN_POWER = "TELEOP_POLLEN_POWER";
    public static final String KEY_TELEOP_INTAKE_BOOST = "TELEOP_INTAKE_BOOST";
    public static final String KEY_TELEOP_LAUNCHER_MIN_VELOCITY = "TELEOP_LAUNCHER_MIN_VELOCITY";
    public static final String KEY_TELEOP_TARGET_VELOCITY_POLLEN = "TELEOP_TARGET_VELOCITY_POLLEN";
    public static final String KEY_TELEOP_TARGET_VELOCITY_NECTAR = "TELEOP_TARGET_VELOCITY_NECTAR";

    // Config Keys for Flower Servos
    public static final String KEY_TELEOP_FLOWER_LEFT_START_POS = "TELEOP_FLOWER_LEFT_START_POS";
    public static final String KEY_TELEOP_FLOWER_LEFT_END_POS = "TELEOP_FLOWER_LEFT_END_POS";
    public static final String KEY_TELEOP_FLOWER_RIGHT_START_POS = "TELEOP_FLOWER_RIGHT_START_POS";
    public static final String KEY_TELEOP_FLOWER_RIGHT_END_POS = "TELEOP_FLOWER_RIGHT_END_POS";

    // Ordered Key List for Navigation
    private final String[] keys = {
            KEY_AUTO_POLLEN_TARGET_VELOCITY,
            KEY_AUTO_POLLEN_MIN_VELOCITY,
            KEY_AUTO_POLLEN_TARGET_SERVO_POWER,
            KEY_AUTO_FLYWHEEL_WARMUP_MS,
            KEY_AUTO_LAUNCH_DURATION_SEC,
            KEY_AUTO_DRIVE_SPEED,
            KEY_AUTO_TURN_SPEED,
            KEY_AUTO_P_DRIVE_GAIN,
            KEY_AUTO_P_TURN_GAIN,
            KEY_AUTO_STAGE1_TURN_LEFT,
            KEY_AUTO_STAGE1_HOLD_TIME,
            KEY_AUTO_STAGE1_DRIVE_STRAIGHT,
            KEY_AUTO_STAGE2_TURN_LEFT,
            KEY_AUTO_STAGE2_DRIVE_STRAIGHT,
            KEY_AUTO_B_STAGE1_DRIVE_STRAIGHT,
            KEY_AUTO_B_STAGE1_HEADING,
            KEY_AUTO_B_STAGE2_TURN_LEFT,
            KEY_AUTO_B_STAGE2_HOLD_TIME,
            KEY_AUTO_B_STAGE3_DRIVE_STRAIGHT,
            KEY_AUTO_B_STAGE3_HEADING,
            KEY_TELEOP_NECTAR_DOWN_POSITION,
            KEY_TELEOP_NECTAR_UP_POSITION,
            KEY_TELEOP_POLLEN_POWER,
            KEY_TELEOP_INTAKE_BOOST,
            KEY_TELEOP_LAUNCHER_MIN_VELOCITY,
            KEY_TELEOP_TARGET_VELOCITY_POLLEN,
            KEY_TELEOP_TARGET_VELOCITY_NECTAR,
            KEY_TELEOP_FLOWER_LEFT_START_POS,
            KEY_TELEOP_FLOWER_LEFT_END_POS,
            KEY_TELEOP_FLOWER_RIGHT_START_POS,
            KEY_TELEOP_FLOWER_RIGHT_END_POS
    };

    private int selectedIndex = 0;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;

    @Override
    public void init() {
        initBlackboardDefaults();
        telemetry.addLine("Robot Configuration Initialized.");
        telemetry.addLine("Press PLAY and use Gamepad D-Pad Up/Down to navigate, Left/Right to adjust values.");
    }

    private void initBlackboardDefaults() {
        getOrPut(KEY_AUTO_POLLEN_TARGET_VELOCITY, 1875);
        getOrPut(KEY_AUTO_POLLEN_MIN_VELOCITY, 500);
        getOrPut(KEY_AUTO_POLLEN_TARGET_SERVO_POWER, 0.5);
        getOrPut(KEY_AUTO_FLYWHEEL_WARMUP_MS, 2000);
        getOrPut(KEY_AUTO_LAUNCH_DURATION_SEC, 4.0);
        getOrPut(KEY_AUTO_DRIVE_SPEED, 0.4);
        getOrPut(KEY_AUTO_TURN_SPEED, 0.2);
        getOrPut(KEY_AUTO_P_DRIVE_GAIN, 0.03);
        getOrPut(KEY_AUTO_P_TURN_GAIN, 0.02);

        getOrPut(KEY_AUTO_STAGE1_TURN_LEFT, 30.0);
        getOrPut(KEY_AUTO_STAGE1_HOLD_TIME, 0.5);
        getOrPut(KEY_AUTO_STAGE1_DRIVE_STRAIGHT, -85.0);
        getOrPut(KEY_AUTO_STAGE2_TURN_LEFT, 0.0);
        getOrPut(KEY_AUTO_STAGE2_DRIVE_STRAIGHT, -20.0);

        getOrPut(KEY_AUTO_B_STAGE1_DRIVE_STRAIGHT, -15.0);
        getOrPut(KEY_AUTO_B_STAGE1_HEADING, 0.0);
        getOrPut(KEY_AUTO_B_STAGE2_TURN_LEFT, -90.0);
        getOrPut(KEY_AUTO_B_STAGE2_HOLD_TIME, 0.5);
        getOrPut(KEY_AUTO_B_STAGE3_DRIVE_STRAIGHT, -60.0);
        getOrPut(KEY_AUTO_B_STAGE3_HEADING, -90.0);

        getOrPut(KEY_TELEOP_NECTAR_DOWN_POSITION, 0.0);
        getOrPut(KEY_TELEOP_NECTAR_UP_POSITION, 0.3);
        getOrPut(KEY_TELEOP_POLLEN_POWER, 1.0);
        getOrPut(KEY_TELEOP_INTAKE_BOOST, 0.5);
        getOrPut(KEY_TELEOP_LAUNCHER_MIN_VELOCITY, 1250);
        getOrPut(KEY_TELEOP_TARGET_VELOCITY_POLLEN, 1875);
        getOrPut(KEY_TELEOP_TARGET_VELOCITY_NECTAR, 2025);

        getOrPut(KEY_TELEOP_FLOWER_LEFT_START_POS, 0.31);
        getOrPut(KEY_TELEOP_FLOWER_LEFT_END_POS, 0.035);
        getOrPut(KEY_TELEOP_FLOWER_RIGHT_START_POS, 0.0);
        getOrPut(KEY_TELEOP_FLOWER_RIGHT_END_POS, 0.5);
    }

    private Object getOrPut(String key, Object defaultValue) {
        Object val = blackboard.getOrDefault(key, defaultValue);
        blackboard.put(key, val);
        return val;
    }

    @Override
    public void loop() {
        // Gamepad D-Pad Navigation
        if (gamepad1.dpad_up && !lastDpadUp) {
            selectedIndex = (selectedIndex - 1 + keys.length) % keys.length;
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            selectedIndex = (selectedIndex + 1) % keys.length;
        }

        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        // Gamepad Value Adjustment
        if (gamepad1.dpad_right && !lastDpadRight) {
            adjustValue(keys[selectedIndex], 1);
        }
        if (gamepad1.dpad_left && !lastDpadLeft) {
            adjustValue(keys[selectedIndex], -1);
        }

        lastDpadRight = gamepad1.dpad_right;
        lastDpadLeft = gamepad1.dpad_left;

        // Telemetry Display
        telemetry.addLine("=== ROBOT CONFIGURATION EDITOR ===");
        telemetry.addLine("D-Pad Up/Down: Select | D-Pad Left/Right: Modify Value\n");

        for (int i = 0; i < keys.length; i++) {
            String key = keys[i];
            Object value = blackboard.get(key);
            String cursor = (i == selectedIndex) ? "-> " : "   ";
            telemetry.addData(cursor + key, value);
        }
    }

    private void adjustValue(String key, int dir) {
        Object val = blackboard.get(key);
        if (val instanceof Integer) {
            int current = (int) val;
            int step = 25;
            if (key.contains("WARMUP")) {
                step = 100;
            }
            blackboard.put(key, current + (dir * step));
        } else if (val instanceof Double) {
            double current = (double) val;
            double step = 0.05;
            if (key.contains("GAIN")) {
                step = 0.005;
            } else if (key.contains("POSITION") || key.contains("POS") || key.contains("POWER") || key.contains("TIME") || key.contains("SPEED") || key.contains("BOOST") || key.contains("SEC")) {
                step = 0.01;
            } else if (key.contains("Turn") || key.contains("Drive") || key.contains("HEADING")) {
                step = 1.0;
            }
            double updated = Math.round((current + (dir * step)) * 1000.0) / 1000.0;
            blackboard.put(key, updated);
        }
    }
}
