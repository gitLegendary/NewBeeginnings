
package org.firstinspires.ftc.teamcode.init;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.teamcode.action.mecanumdrive;
import org.firstinspires.ftc.teamcode.action.flywheelpid;

@TeleOp(name = "Teleop", group = "TeleOp")
public class Teleop extends OpMode {

    // Drivetrain
    private mecanumdrive drive = new mecanumdrive();

    // Flywheel
    private flywheelpid launcher = new flywheelpid();

    // Intake motor
    private DcMotor intake;

    // Flower servo
    private Servo flowerServo;

    // Flower state tracking
    private boolean flowerExtended = false;
    private boolean previousA = false;

    // Flower servo positions
    // First press moves DOWN; second press moves UP.
    private static final double FLOWER_EXTENDED = 0.0;
    private static final double FLOWER_RETRACTED = 0.40;

    // Turret servos
    private CRServo turretServo1;
    private CRServo turretServo2;

    private static final double TURRET_POWER = 0.5;
    private static final double TURRET_DEADZONE = 0.05;

    // Launch servo (currently disabled)
    // private Servo launchServo;
    // private static final double LAUNCH_EXTENDED = 0.25;
    // private static final double LAUNCH_RETRACTED = 0.0;
    // private boolean launchExtended = false;
    // private boolean previousB = false;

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

        // Initialize intake
        intake = hardwareMap.get(
                DcMotor.class, "Intake");

        // Initialize flower servo
        flowerServo = hardwareMap.get(
                Servo.class, "Flower Servo");

        flowerServo.setDirection(Servo.Direction.FORWARD);

        // Enable the goBILDA full 300-degree PWM range
        ((ServoImplEx) flowerServo).setPwmRange(
                new PwmControl.PwmRange(500, 2500));

        // Initialize fully UP
        flowerExtended = false;
        flowerServo.setPosition(0.0);

        // Initialize turret servos
        turretServo1 = hardwareMap.get(
                CRServo.class, "Turret Servo 1");

        turretServo2 = hardwareMap.get(
                CRServo.class, "Turret Servo 2");

        // Set second turret servo direction
        turretServo2.setDirection(
                DcMotorSimple.Direction.FORWARD);

        // Initialize intake motor
        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("TeleOp Initialized");
        telemetry.addLine("Gamepad 2 A: Toggle Flower Servo");
        telemetry.addLine("Gamepad 2 Right Stick X: Turret");
        telemetry.addLine("Gamepad 2 Bumpers: Control Intake");
        telemetry.update();
    }

    // Move flower servo
    private void setFlowerServo(boolean extended) {

        flowerServo.setPosition(
                extended ? FLOWER_EXTENDED : FLOWER_RETRACTED);
    }

    // Spin both turret servos together
    private void setTurretPower(double power) {

        turretServo1.setPower(power);
        turretServo2.setPower(power);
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

            flowerExtended = !flowerExtended;

            setFlowerServo(flowerExtended);
        }

        previousA = gamepad2.a;

        // =========================================
        // TURRET - GAMEPAD 2 RIGHT STICK
        // =========================================

        double turretInput = gamepad2.right_stick_x;

        if (Math.abs(turretInput) < TURRET_DEADZONE) {
            turretInput = 0;
        }

        setTurretPower(turretInput * TURRET_POWER);

        // =========================================
        // FLYWHEEL - GAMEPAD 2
        // =========================================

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
        // INTAKE - GAMEPAD 2
        // =========================================

        if (gamepad2.left_bumper && !gamepad2.right_bumper) {

            intake.setPower(1.0);

        } else if (gamepad2.right_bumper && !gamepad2.left_bumper) {

            intake.setPower(-1.0);

        } else {

            intake.setPower(0);
        }

        // =========================================
        // TELEMETRY
        // =========================================

        telemetry.addData(
                "Flower Servo",
                flowerExtended ? "Down / Extended" : "Up / Retracted"
        );

        telemetry.addData(
                "Turret Input",
                "%.2f",
                turretInput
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
                gamepad2.left_bumper && !gamepad2.right_bumper
                        ? "Forward"
                        : gamepad2.right_bumper && !gamepad2.left_bumper
                        ? "Reverse"
                        : "Stopped"
        );

        // Robot heading, drivetrain powers, and encoder positions
        drive.telemetryOutput();

        telemetry.addLine("v.8");
        telemetry.update();
    }

    @Override
    public void stop() {

        // Stop intake
        if (intake != null) {
            intake.setPower(0);
        }

        // Stop turret
        if (turretServo1 != null) {
            turretServo1.setPower(0);
        }

        if (turretServo2 != null) {
            turretServo2.setPower(0);
        }

        // Stop flywheel
        if (launcher != null) {
            launcher.setMotorPower(0);
        }

        // Stop drivetrain
        if (drive != null) {
            drive.stop();
        }
    }
}
