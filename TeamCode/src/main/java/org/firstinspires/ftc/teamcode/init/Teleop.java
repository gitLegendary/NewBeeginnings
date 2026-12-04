
package org.firstinspires.ftc.teamcode.init;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.action.mecanumdrive;
import org.firstinspires.ftc.teamcode.action.flywheelpid;

@TeleOp(name = "Teleop", group = "TeleOp")
public class Teleop extends OpMode {

    // Drivetrain
    private mecanumdrive drive = new mecanumdrive();

    // Flywheel
    private flywheelpid launcher = new flywheelpid();

    // Intake motors
    private DcMotor intakeLeft;
    private DcMotor intakeRight;

    // Flower servo
    private Servo flowerServo;

    // Servo position tracking
    private int flowerPosition = 0;
    private boolean previousA = false;

    // Servo positions
    private static final double FLOWER_RETRACTED = 1.0;
    private static final double FLOWER_EXTENDED_HALF = 0.15;
    private static final double FLOWER_EXTENDED = 0.0;

    // Launch servo
    private Servo launchServo;

    // Launch servo positions
    private static final double LAUNCH_EXTENDED = 0.25;
    private static final double LAUNCH_RETRACTED = 0.0;

    private boolean launchExtended = false;
    private boolean previousB = false;

    // Flywheel RPM adjustment
    private static final double RPM_INCREMENT = 100.0;

    // D-pad button tracking
    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;

    @Override
    public void init() {

        // Initialize drivetrain
        drive.init(this);

        // Initialize flywheel
        launcher.init(this);

        // Initialize intakes
        intakeLeft = hardwareMap.get(
                DcMotor.class, "Intake Left");
        intakeRight = hardwareMap.get(
                DcMotor.class, "Intake Right");

        // Initialize Flower servo
        flowerServo = hardwareMap.get(
                Servo.class, "Flower Servo");

        // Initialize Launch servo
        launchServo = hardwareMap.get(
                Servo.class, "Launch Servo"
        );

        // Set initial launch servo position
        launchServo.setPosition(LAUNCH_EXTENDED);
        launchExtended = false;

        // Set initial Flower servo position
        flowerServo.setPosition(FLOWER_RETRACTED);

        // Initialize intake motors
        intakeLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);
        intakeRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("TeleOp Initialized");
        telemetry.addLine("Gamepad 2 A: Toggle Flower Servo");
        telemetry.addLine("Gamepad 2 B: Toggle Launch Servo");
        telemetry.addLine("Gamepad 2 Bumpers: Control Intakes");
        telemetry.update();
    }

    @Override
    public void loop() {

        // =========================================
        // FIELD-CENTRIC DRIVETRAIN - GAMEPAD 1
        // =========================================

        drive.setFieldCentricPower(
                gamepad1.left_stick_x,
                gamepad1.left_stick_y,
                gamepad1.right_stick_x
        );

        // =========================================
        // FLOWER SERVO - GAMEPAD 2 A
        // =========================================

        if (gamepad2.a && !previousA) {

            flowerPosition++;

            if (flowerPosition > 2) {
                flowerPosition = 0;
            }

            if (flowerPosition == 0) {
                flowerServo.setPosition(FLOWER_RETRACTED);
            }
            else if (flowerPosition == 1) {
                flowerServo.setPosition(FLOWER_EXTENDED_HALF);
            }
            else {
                flowerServo.setPosition(FLOWER_EXTENDED);
            }
        }

        previousA = gamepad2.a;

        // =========================================
        // LAUNCH SERVO - GAMEPAD 2 B
        // =========================================

        if (gamepad2.b && !previousB) {

            launchExtended = !launchExtended;

            if (launchExtended) {
                launchServo.setPosition(LAUNCH_RETRACTED);
            } else {
                launchServo.setPosition(LAUNCH_EXTENDED);
            }
        }

        previousB = gamepad2.b;

        // =========================================
        // FLYWHEEL - GAMEPAD 2
        // =========================================

        // If someone revs the flywheel, we want to open the launch servo.
        // When they let go of the launch servo trigger, we want to automatically
        // close the launch servo.
        if (Math.abs(gamepad2.left_trigger) > 0.1) {
            launchServo.setPosition(LAUNCH_RETRACTED);
        } else {
            launchServo.setPosition(LAUNCH_EXTENDED
            );
        }

        // Maintain flywheel control
        launcher.setMotorRPM(
                gamepad2.left_trigger,
                gamepad2.right_trigger,
                gamepad2.x,
                0
        );

        // Increase target RPM once per D-pad press
        if (gamepad2.dpad_up && !previousDpadUp) {
            launcher.lowVelocity += RPM_INCREMENT;
        }

        // Decrease target RPM once per D-pad press
        if (gamepad2.dpad_down && !previousDpadDown) {
            launcher.lowVelocity -= RPM_INCREMENT;
        }

        previousDpadUp = gamepad2.dpad_up;
        previousDpadDown = gamepad2.dpad_down;

        // =========================================
        // INTAKES - GAMEPAD 2
        // =========================================

        if (gamepad2.left_bumper
                && !gamepad2.right_bumper) {

            // Intake forward
            intakeLeft.setPower(1.0);
            intakeRight.setPower(0.95);

        } else if (gamepad2.right_bumper
                && !gamepad2.left_bumper) {

            // Intake reverse
            intakeLeft.setPower(-1.0);
            intakeRight.setPower(-1.0);

        } else {

            // Stop intakes
            intakeLeft.setPower(0);
            intakeRight.setPower(0);
        }

        // =========================================
        // TELEMETRY
        // =========================================

        telemetry.addData("Flower Position", flowerPosition);

        telemetry.addData(
                "Flower Servo",
                flowerPosition == 0 ? "Retracted" :
                        flowerPosition == 1 ? "Half Extended" :
                                "Fully Extended"
        );

        telemetry.addData(
                "Flywheel RPM",
                "%.0f",
                launcher.getRPM()
        );

        telemetry.addData(
                "Flywheel Target RPM",
                "%.0f",
                launcher.lowVelocity
        );

        telemetry.addData(
                "Intake",
                gamepad2.left_bumper
                        && !gamepad2.right_bumper
                        ? "Forward"
                        : gamepad2.right_bumper
                        && !gamepad2.left_bumper
                        ? "Reverse"
                        : "Stopped"
        );

        telemetry.addData(
                "Launch Servo",
                launchExtended ? "Extended" : "Retracted"
        );

        telemetry.addLine("v.3");
        telemetry.update();
    }

    @Override
    public void stop() {

        // Stop intakes when TeleOp ends
        if (intakeLeft != null) {
            intakeLeft.setPower(0);
        }

        if (intakeRight != null) {
            intakeRight.setPower(0);
        }

        // Stop flywheel when TeleOp ends
        if (launcher != null) {
            launcher.setMotorPower(0);
        }

        // Stop drivetrain
        if (drive != null) {
            drive.stop();
        }
    }
}
