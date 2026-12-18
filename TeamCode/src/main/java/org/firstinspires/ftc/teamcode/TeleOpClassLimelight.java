package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.mechanism.AprilTagLimelight;
import org.firstinspires.ftc.teamcode.mechanism.Drive;
import org.firstinspires.ftc.teamcode.mechanism.TurretMechanism;
import org.firstinspires.ftc.teamcode.mechanism.PoseStorage;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Disabled
@TeleOp(name = "TeleOp Class")
public class TeleOpClassLimelight extends OpMode {

    // =========================================================
    // HARDWARE
    // =========================================================

    private Drive drive = new Drive();

    private org.firstinspires.ftc.teamcode.mechanism.DcMotor intake1 =
            new org.firstinspires.ftc.teamcode.mechanism.DcMotor();

    private org.firstinspires.ftc.teamcode.mechanism.DcMotor intake2 =
            new org.firstinspires.ftc.teamcode.mechanism.DcMotor();

    private DcMotorEx shooter;
    private GoBildaPinpointDriver pinpoint;
    private TurretMechanism turret;

    // COMPRESSION SERVOS
    private Servo compressionLeft;
    private Servo compressionRight;
    private Servo flowerServo;

    // =========================================================
// COMPRESSION SERVO CONFIGURATION
// =========================================================

    private static final Servo.Direction COMPRESSION_LEFT_DIRECTION =
            Servo.Direction.FORWARD;

    private static final Servo.Direction COMPRESSION_RIGHT_DIRECTION =
            Servo.Direction.REVERSE;
    private static final Servo.Direction FLOWER_DIRECTION = Servo.Direction.FORWARD;

    private static final double COMPRESSION_LEFT_POLLEN_POSITION = 1.0;
    private static final double COMPRESSION_RIGHT_POLLEN_POSITION = 1.0;
    private static final double COMPRESSION_LEFT_NECTAR_POSITION = 0.8;
    private static final double COMPRESSION_RIGHT_NECTAR_POSITION = 0.8;
    private static final double FLOWER_UP_POS = 1.0;
    private static final double FLOWER_DOWN_POS = 0.4;
    double lastCanSee;


    // =========================================================
    // FIELD CONFIGURATION
    // =========================================================

    private static final double TARGET_Y = 86.0;

    private static final double TARGET_X_1 = 61.0;
    private static final double TARGET_X_2 = 83.0;

    private double targetX = TARGET_X_1;


    // =========================================================
    // SHOOTER CONFIGURATION
    // =========================================================

    static final double SHOOTING_ANGLE_DEG = 65.8;
    static final double SHOOTING_ANGLE_RAD =
            Math.toRadians(SHOOTING_ANGLE_DEG);

    static final double HIVE_HEIGHT = 55.0;
    static final double SHOOTER_HEIGHT = 12.0;

    static final double WHEEL_RADIUS_METERS = 0.036;
    static final double TICKS_PER_REV = 28.0;

    static final double FLYWHEEL_P = 8.0;
    static final double FLYWHEEL_I = 0.0;
    static final double FLYWHEEL_D = 0.5;
    static final double FLYWHEEL_F = 13.0;



    // =========================================================
    // STATES
    // =========================================================

    private boolean shooterActive = false;
    private ElapsedTime OpModeTimer;

    private boolean lastTState = false;
    private boolean lastYState = false;
    private boolean lastXState = false;
    private boolean lastBState = false;
    private boolean pollen = true;
    private boolean up = true;

    private double calculatedRPM = 0.0;
    private double actualRPM = 0.0;


    // =========================================================
    // ROBOT POSITION
    // =========================================================

    private Pose2D currentPose;


    // =========================================================
    // TURRET TARGETING
    // =========================================================

    private double targetFieldAngle = 0.0;
    private double desiredTurretAngle = 0.0;
    private double distance;
    private double desiredTurret = 0;

    private final AprilTagLimelight limelight =
            new AprilTagLimelight();

    private double visionTargetTurret = 0;
    private double headingAtVision = 0;
    private double lastVisionTimestamp = -1;
    private double lastSeenTime = -999;
    private double lastTx = 0;
    private boolean visionFresh = false;

    private static final double VISION_HOLD_SEC = 1.0;
    private static final double TX_DEADBAND_DEG = 0.5;

    // =========================================================
    // INITIALIZATION
    // =========================================================

    @Override
    public void init() {

        // DRIVE
        drive.init(hardwareMap);


        // INTAKE
        intake1.init(hardwareMap, "intake1");
        intake2.init(hardwareMap, "intake2");

        // =====================================================
// COMPRESSION SERVOS
// =====================================================

        compressionLeft = hardwareMap.get(
                Servo.class,
                "left_compression"
        );

        compressionRight = hardwareMap.get(
                Servo.class,
                "right_compression"
        );

        flowerServo = hardwareMap.get(Servo.class,
                "flower_puller");

        // Set servo directions
        compressionLeft.setDirection(COMPRESSION_LEFT_DIRECTION);
        compressionRight.setDirection(COMPRESSION_RIGHT_DIRECTION);
        flowerServo.setDirection(FLOWER_DIRECTION);

        // Set normal pollen compression positions
        compressionLeft.setPosition(COMPRESSION_LEFT_POLLEN_POSITION);
        compressionRight.setPosition(COMPRESSION_RIGHT_POLLEN_POSITION);
        flowerServo.setPosition(FLOWER_UP_POS);


        // SHOOTER
        shooter = hardwareMap.get(
                DcMotorEx.class,
                "shooter"
        );

        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        PIDFCoefficients flywheelPIDF =
                new PIDFCoefficients(
                        FLYWHEEL_P,
                        FLYWHEEL_I,
                        FLYWHEEL_D,
                        FLYWHEEL_F
                );

        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                flywheelPIDF
        );

        limelight.init(hardwareMap, 0);


        // TURRET
        turret = new TurretMechanism();
        turret.init(hardwareMap);


        // PINPOINT
        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        pinpoint.setOffsets(
                6.75,
                8,
                DistanceUnit.INCH
        );

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        // Reset the Pinpoint's position and IMU.
        // The actual starting field position is assigned in start().
        pinpoint.resetPosAndIMU();


        telemetry.addLine("SHOOTING AUTO TURRET INITIALIZED");
        telemetry.addLine("Drive: Ready");
        telemetry.addLine("Intake: Ready");
        telemetry.addLine("Shooter: Ready");
        telemetry.addLine("Turret: Ready");
        telemetry.addLine("Pinpoint: Ready");

        telemetry.update();
    }


    // =========================================================
    // START
    // =========================================================

    @Override
    public void start() {
        limelight.start();
        if (PoseStorage.hasPose) {
            pinpoint.setPosition(
                    new Pose2D(
                            DistanceUnit.INCH,
                            PoseStorage.x,
                            PoseStorage.y,
                            AngleUnit.RADIANS,
                            Math.toRadians(PoseStorage.headingDeg)
                    )
            );
            turret.setCurrentAngleDegrees(PoseStorage.turretDeg);
        } else {
            pinpoint.setPosition(
                    new Pose2D(
                            DistanceUnit.INCH,
                            104,
                            130,
                            AngleUnit.RADIANS,
                            Math.toRadians(180)
                    )
            );
        }

        pinpoint.update();

        currentPose = pinpoint.getPosition();

        OpModeTimer = new ElapsedTime();
    }


    // =========================================================
    // MAIN LOOP
    // =========================================================

    @Override
    public void loop() {

        // UPDATE PINPOINT
        pinpoint.update();
        limelight.update();

        currentPose = pinpoint.getPosition();

        double robotX = currentPose.getX(DistanceUnit.INCH);
        double robotY = currentPose.getY(DistanceUnit.INCH);

        double robotHeading =
                currentPose.getHeading(AngleUnit.DEGREES);


        // =====================================================
        // TARGET POSITION TOGGLE (GAMEPAD X)
        // =====================================================

        if (gamepad1.y && !lastYState) {

            if (targetX == TARGET_X_1) {
                targetX = TARGET_X_2;
            } else {
                targetX = TARGET_X_1;
            }
        }

        lastYState = gamepad1.y;

        // Compression
        if (gamepad1.x && !lastXState) {
            if (pollen) {
                pollen = false;
                compressionLeft.setPosition(COMPRESSION_LEFT_NECTAR_POSITION);
                compressionRight.setPosition(COMPRESSION_RIGHT_NECTAR_POSITION);
            } else {
                pollen = true;
                compressionLeft.setPosition(COMPRESSION_LEFT_POLLEN_POSITION);
                compressionRight.setPosition(COMPRESSION_RIGHT_POLLEN_POSITION);
            }
        }

        lastXState = gamepad1.x;

        // flower intake
        if (gamepad1.b && !lastBState) {
            if (up) {
                up = false;
                flowerServo.setPosition(FLOWER_DOWN_POS);
            } else {
                up = true;
                flowerServo.setPosition(FLOWER_UP_POS);
            }
        }

        lastBState = gamepad1.b;

        if (gamepad1.a) {
            shooter.setPower(-0.2);
        }


        // =====================================================
        // AUTOMATIC TURRET ALIGNMENT
        // =====================================================

        double headingDeg = currentPose.getHeading(AngleUnit.DEGREES);
        int tagId = (targetX == TARGET_X_1) ? 43 : 39;

        // --- take a vision measurement only on a NEW frame ---
        LLResult llr = limelight.getResult();
        if (llr != null && llr.isValid() && llr.getTimestamp() != lastVisionTimestamp) {
            for (LLResultTypes.FiducialResult tag : llr.getFiducialResults()) {
                if (tag.getFiducialId() == tagId) {
                    lastVisionTimestamp = llr.getTimestamp();
                    lastSeenTime = OpModeTimer.seconds();   // only updated when the tag is actually seen
                    lastTx = tag.getTargetXDegrees();
                    double base = turret.getTurretPositionDegrees();

                    boolean firstSighting = !visionFresh;   // vision had gone stale before this frame
                    if (firstSighting || Math.abs(lastTx) > TX_DEADBAND_DEG) {
                        visionTargetTurret = base - lastTx;
                    }
                    headingAtVision = headingDeg;
                    break;
                }
            }
        }

        visionFresh = (OpModeTimer.seconds() - lastSeenTime) < VISION_HOLD_SEC;

        if (visionFresh) {
            // hold the vision setpoint, compensating for robot rotation since that frame
            double dHeading = headingDeg - headingAtVision;
            dHeading = Math.toDegrees(Math.atan2(
                    Math.sin(Math.toRadians(dHeading)),
                    Math.cos(Math.toRadians(dHeading))));
            desiredTurret = visionTargetTurret - dHeading;
        } else {
            // odometry fallback
            double dx = targetX - (robotX + Math.cos(Math.toRadians(robotHeading)) * 5);
            double dy = TARGET_Y - (robotY + Math.sin(Math.toRadians(robotHeading)) * 5);
            desiredTurret = Math.toDegrees(Math.atan2(dy, dx)) - headingDeg;
        }

// normalize to -180..180
        desiredTurret = Math.toDegrees(Math.atan2(
                Math.sin(Math.toRadians(desiredTurret)),
                Math.cos(Math.toRadians(desiredTurret))));

        // Turret travel limit (degrees from center, left/right)
        final double TURRET_LIMIT_DEG = 90.0;

        double commandedTurret;
        if (Math.abs(desiredTurret) <= TURRET_LIMIT_DEG) {
            // Target is reachable, track it
            commandedTurret = desiredTurret;
        } else {
            // Target is out of range: hold at the nearest limit and wait
            commandedTurret = Math.copySign(TURRET_LIMIT_DEG, desiredTurret);
        }

        turret.update(commandedTurret);
        double turretErrorDeg = desiredTurret - turret.getTurretPositionDegrees();


        // =====================================================
        // DRIVE
        // =====================================================

        double axial = -gamepad1.left_stick_y;
        double lateral = gamepad1.left_stick_x;
        double yaw = gamepad1.right_stick_x;
        drive.setPower(
                axial,
                lateral,
                yaw,
                1.0
        );


        // =====================================================
        // INTAKE
        // =====================================================

        if (gamepad1.right_bumper) {

            intake1.setMotorSpeed(1.0);
            intake2.setMotorSpeed(1.0);

        } else if (gamepad1.right_trigger_pressed) {

            intake1.setMotorSpeed(-1.0);
            intake2.setMotorSpeed(-1.0);

        } else {

            intake1.setMotorSpeed(0.0);
            intake2.setMotorSpeed(0.0);
        }


        // =====================================================
        // SHOOTER TOGGLE (GAMEPAD A)
        // =====================================================

        if (gamepad1.left_trigger_pressed && !lastTState) {
            shooterActive = !shooterActive;
        }

        lastTState = gamepad1.left_trigger_pressed;


        // =====================================================
        // DYNAMIC SHOOTER RPM
        // =====================================================

        if (shooterActive) {

            calculatedRPM = calculateShot(
                    robotX,
                    robotY, robotHeading
            );

            double targetTicksPerSec =
                    (calculatedRPM / 60.0) * TICKS_PER_REV;

            shooter.setVelocity(targetTicksPerSec);

        } else {

            calculatedRPM = 0.0;

            shooter.setVelocity(0.0);
        }


        actualRPM =
                (shooter.getVelocity() / TICKS_PER_REV) * 60.0;


        // =====================================================
        // TELEMETRY
        // =====================================================

        telemetry.addLine("===== DRIVE =====");

        telemetry.addData("Axial", axial);
        telemetry.addData("Lateral", lateral);
        telemetry.addData("Yaw", yaw);

        telemetry.addLine("===== POSITION =====");

        telemetry.addData("Robot X", "%.2f", robotX);
        telemetry.addData("Robot Y", "%.2f", robotY);
        telemetry.addData("Robot Heading", "%.2f", robotHeading);

        telemetry.addData(
                "Pinpoint Status",
                pinpoint.getDeviceStatus()
        );

        telemetry.addLine("===== TURRET =====");

        telemetry.addData(
                "Target Field Angle",
                "%.2f deg",
                targetFieldAngle
        );

        telemetry.addData(
                "Desired Turret Angle",
                "%.2f deg",
                desiredTurretAngle
        );

        telemetry.addData(
                "Actual Turret Angle",
                "%.2f deg",
                turret.getTurretPositionDegrees()
        );

        telemetry.addData(
                "Turret Error",
                "%.2f deg",
                turretErrorDeg
        );

        telemetry.addData("Turret kP", turret.getKP());
        telemetry.addData("Turret kD", turret.getKD());
        telemetry.addData("Vision fresh", visionFresh);
        telemetry.addData("tx", "%.2f", lastTx);
        telemetry.addData("Vision target", "%.2f", visionTargetTurret);
        telemetry.addData("Desired turret", "%.2f", desiredTurret);

        telemetry.addLine("===== SHOOTER =====");

        telemetry.addData(
                "Shooter State",
                shooterActive ? "ACTIVE" : "OFF"
        );

        telemetry.addData(
                "Target RPM",
                "%.2f",
                calculatedRPM
        );

        telemetry.addData(
                "Actual RPM",
                "%.2f",
                actualRPM
        );
        telemetry.addData("distance", distance);

        telemetry.addLine("===== TARGET =====");

        telemetry.addData("Target X", targetX);
        telemetry.addData("Target Y", TARGET_Y);

        telemetry.addData(
                "Target Position",
                targetX == TARGET_X_1 ? "CLOSE" : "FAR"
        );

        telemetry.addData(
                "Shooting Angle",
                SHOOTING_ANGLE_DEG
        );

        telemetry.addData("Hive Height", HIVE_HEIGHT);

        telemetry.addLine("------------------------");

        telemetry.addData("Loop Runtime", "%.4f s", getRuntime());
        telemetry.addData(
                "Turret Power",
                "%.3f",
                turret.getPower()
        );

        telemetry.update();
    }


    // =========================================================
    // PROJECTILE MOTION CALCULATION
    // =========================================================

    private double calculateShot(
            double robotX,
            double robotY,
            double robotHeading
    ) {

        double dx = targetX - (robotX + (Math.cos(Math.toRadians(robotHeading)) * 5));
        double dy = TARGET_Y - (robotY + (Math.sin(Math.toRadians(robotHeading)) * 5));

        double shootX =
                0.0254 * Math.hypot(dx, dy);

        distance = Math.hypot(dx, dy);

        double deltaY =
                (HIVE_HEIGHT - SHOOTER_HEIGHT) * 0.0254;

        double cosTheta =
                Math.cos(SHOOTING_ANGLE_RAD);

        double tanTheta =
                Math.tan(SHOOTING_ANGLE_RAD);

        double denominator =
                2 * cosTheta * cosTheta *
                        (shootX * tanTheta - deltaY);

        if (denominator <= 0 || shootX <= 0) {
            return 0.0;
        }

        double velocity = Math.sqrt(
                (9.81 * shootX * shootX) / denominator
        );

        double targetRPM =
                (velocity / WHEEL_RADIUS_METERS) *
                        (60.0 / (2.0 * Math.PI));

        if (pollen) {
            return targetRPM * 2.25;
        } else {
            return targetRPM * 2.37;
        }
    }


    // =========================================================
    // STOP
    // =========================================================

    @Override
    public void stop() {

        drive.setPower(0, 0, 0, 0);

        intake1.setMotorSpeed(0);
        intake2.setMotorSpeed(0);

        shooter.setPower(0);

        turret.stop();

        PoseStorage.hasPose = false;
    }
}