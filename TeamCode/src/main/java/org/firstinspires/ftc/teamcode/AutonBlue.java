package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.mechanism.AprilTagLimelight;
import org.firstinspires.ftc.teamcode.mechanism.DcMotor;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.mechanism.TurretMechanism;
import org.firstinspires.ftc.teamcode.mechanism.PoseStorage;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous
public class AutonBlue extends OpMode {

    // =========================================================
    // HARDWARE
    // =========================================================

    private Follower follower;

    private DcMotor intake1 = new DcMotor();
    private DcMotor intake2 = new DcMotor();
    private DcMotorEx shooter;

    private final AprilTagLimelight atlimelight =
            new AprilTagLimelight();

    private ElapsedTime shootTimer;
    private ElapsedTime tagCheckTimer;
    private ElapsedTime intakeTimer;
    private ElapsedTime opModeTimer;
    private ElapsedTime pathTimer;

    private Pose currentPose;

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
    private static final double FLOWER_UP_POS = 1.0;
    private static final double FLOWER_DOWN_POS = 0.4;

    private static final double COMPRESSION_LEFT_POLLEN_POSITION = 1.0;
    private static final double COMPRESSION_RIGHT_POLLEN_POSITION = 1.0;

    private boolean feedingStarted = false;
    private boolean shootingInitialization = false;

    // Telemetry
    private String shotMessage = "";
    private String postShotMessage = "";
    private String routeMessage = "";
    private TurretMechanism turret;
    private double turretErrorDeg = 0.0;


    // =========================================================
    // TAG CHECK RESULTS
    // =========================================================

    private boolean sawTagAfterFirstShot = false;
    private boolean sawTagAfterSecondShot = false;


    // =========================================================
    // FIELD CONSTANTS
    // =========================================================
    // These are the current working route coordinates.
    // They must be verified against your actual field setup.
    //
    // PedroPathing convention for your setup:
    // X = vertical
    // Y = horizontal
    // =========================================================

    static final double Y = 86;

    static final double FIELD_SIZE_IN = 144.0;

    static final double SHOOT_X = 8.0;

    static final double DIFF_SHOT_X =
            FIELD_SIZE_IN - 15.0;


    // =========================================================
    // SHOOTER CONSTANTS
    // =========================================================

    // Current working target coordinates.
    // Verify these against the actual center of the Hive opening.
    static final double TARGET_X_CLOSE = 61.0;
    static final double TARGET_X_FAR = 83.0;
    private double targetX = TARGET_X_CLOSE;
    static final double TARGET_Y = Y;

    // Current assumed launch angle.
    static final double SHOOTING_ANGLE_DEG = 65.8;

    static final double SHOOTING_ANGLE_RAD =
            Math.toRadians(SHOOTING_ANGLE_DEG);

    // Approximate opening center:
    // (53.5 + 65.6) / 2 = 59.55 inches
    static final double HIVE_HEIGHT = 55.0;

    // assumed shooter exit height
    static final double SHOOTER_HEIGHT = 12.0;

    // Current wheel assumptions
    static final double WHEEL_RADIUS_METERS = 0.036;

    static final double TICKS_PER_REV = 28.0;

    // Shooter PIDF
    static final double FLYWHEEL_P = 8.0;
    static final double FLYWHEEL_I = 0.0;
    static final double FLYWHEEL_D = 0.5;
    static final double FLYWHEEL_F = 12.9;

    // Shooting timings
    static final double SHOOTER_SPINUP_SECONDS = 3.0;
    static final double FEED_SECONDS = 3.0;

    // Motor powers
    static final double INTAKE_POWER = -1.0;

    static final double FLOWER_DOWN = 0.4;

    private boolean fourthShot;

    VoltageSensor battery;


    // =========================================================
    // AUTONOMOUS STATES
    // =========================================================

    public enum PathState {

        DRIVE,

        SHOOT_FIRST,

        BACK,

        CHECK_TAG_AFTER_FIRST,

        TURNONE,

        DRIVETOGARDEN,

        CHECK_TAG,
        DRIVEBACK,
        FLOWER_BACK,
        SHOOT_SECOND,
        RECHECK_TAG,
        DRIVE_TO_FLOWER,
        INTAKE_FLOWER,
        WAIT_INTAKE,
        BACK_TO_SHOOT,
        OTHER_SIDE,
        DIFF_SHOT,
        DIFF_DOWN,
        SHOOT_THIRD,
        DRIVE_TO_PARK,
        PARK,

        DONE
    }

    private PathState pathState;

    private boolean stateInitialized = false;


    // =========================================================
    // POSES
    // =========================================================

    private final Pose startPose =
            new Pose(3, 104, Math.toRadians(0));

    private final Pose shootPose =
            new Pose(SHOOT_X, 104, Math.toRadians(0));

    private final Pose startOnePose =
            new Pose(3, 104, Math.toRadians(0));

    private final Pose startTwoPose =
            new Pose(3, 104, Math.toRadians(90));

    private final Pose gardenPose =
            new Pose(5, 130, Math.toRadians(90));

    private final Pose diffCornerPose =
            new Pose(
                    DIFF_SHOT_X,
                    105,
                    Math.toRadians(0)
            );

    private final Pose diffShotPose =
            new Pose(
                    DIFF_SHOT_X,
                    Y + 10,
                    Math.toRadians(180)
            );

    private final Pose parkPose =
            new Pose(
                    104,
                    130,
                    Math.toRadians(180)
            );

    private final Pose flowerBackPose =
            new Pose (
                    48,
                    110,
                    Math.toRadians(90)
            );

    private final Pose flowerPose =
            new Pose (
                    48,
                    124,
                    Math.toRadians(90)
            );


    // =========================================================
    // PATHS
    // =========================================================

    private PathChain drivePath;
    private PathChain backPath;
    private PathChain gardenPath;
    private PathChain gardenBackPath;
    private PathChain gardenToDiffPath;
    private PathChain diffDownPath;
    private PathChain toFlower;
    private PathChain intakeFlower;
    private PathChain flowerBack;
    private PathChain backToShoot;
    private PathChain farShot;

    private PathChain toPark;


    // =========================================================
    // BUILD PATHS
    // =========================================================

    public void buildPaths() {

        // Start -> first shooting position
        drivePath = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPose))
                .setLinearHeadingInterpolation(
                        startPose.getHeading(),
                        shootPose.getHeading()
                )
                .build();


        // First shooting position -> starting position
        backPath = follower.pathBuilder()
                .addPath(new BezierLine(shootPose, startOnePose))
                .setLinearHeadingInterpolation(
                        shootPose.getHeading(),
                        startOnePose.getHeading()
                )
                .build();


        // Starting position -> garden
        gardenPath = follower.pathBuilder()
                .addPath(new BezierLine(startTwoPose, gardenPose))
                .setLinearHeadingInterpolation(
                        startTwoPose.getHeading(),
                        gardenPose.getHeading()
                )
                .build();

        gardenBackPath = follower.pathBuilder()
                .addPath(new BezierLine(gardenPose, startOnePose))
                .setLinearHeadingInterpolation(
                        gardenPose.getHeading(),
                        startOnePose.getHeading()
                )
                .build();

        // Garden -> far side
        // Used when tag #1 is not visible.
        gardenToDiffPath = follower.pathBuilder()
                .addPath(new BezierLine(gardenPose, diffCornerPose))
                .setLinearHeadingInterpolation(
                        Math.toRadians(90),
                        Math.toRadians(180)
                )
                .build();

        // Far-side corner -> far-side shooting position
        diffDownPath = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                diffCornerPose,
                                diffShotPose
                        )
                )
                .setConstantHeadingInterpolation(
                        Math.toRadians(180)
                )
                .build();

        toFlower = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                startOnePose,
                                flowerBackPose
                        )
                )
                .setLinearHeadingInterpolation(startOnePose.getHeading(), flowerBackPose.getHeading())
                .build();

        intakeFlower = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                flowerBackPose,
                                flowerPose
                        )
                )
                .setConstantHeadingInterpolation(flowerPose.getHeading())
                .build();

        flowerBack = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                flowerPose,
                                flowerBackPose
                        )
                )
                .setConstantHeadingInterpolation(flowerPose.getHeading())
                .build();

        backToShoot = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                flowerBackPose,
                                startOnePose
                        )
                )
                .setLinearHeadingInterpolation(flowerBackPose.getHeading(), startOnePose.getHeading())
                .build();

        farShot = follower.pathBuilder()
                .addPath(
                        new BezierLine(
                                flowerBackPose,
                                diffCornerPose
                        )
                )
                .setLinearHeadingInterpolation(flowerBackPose.getHeading(), diffCornerPose.getHeading())
                .build();
    }


    // =========================================================
    // INIT
    // =========================================================

    @Override
    public void init() {
        PoseStorage.hasPose = false;

        // Initialize intake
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

        // Initialize Limelight
        atlimelight.init(hardwareMap, 0);

        battery = hardwareMap.get(VoltageSensor.class, "Control Hub");

        // Initialize PedroPathing
        follower = Constants.createFollower(hardwareMap);

        buildPaths();

        follower.setPose(startPose);

        shootTimer = new ElapsedTime();
        tagCheckTimer = new ElapsedTime();
        intakeTimer = new ElapsedTime();
        pathTimer = new ElapsedTime();

        turret = new TurretMechanism();
        turret.init(hardwareMap);

        // Initialize shooter
        shooter = hardwareMap.get(
                DcMotorEx.class,
                "shooter"
        );

        shooter.setMode(
                com.qualcomm.robotcore.hardware.DcMotor.RunMode
                        .STOP_AND_RESET_ENCODER
        );

        shooter.setMode(
                com.qualcomm.robotcore.hardware.DcMotor.RunMode
                        .RUN_USING_ENCODER
        );
        shooter.setZeroPowerBehavior(com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE);

        PIDFCoefficients flywheelPIDF =
                new PIDFCoefficients(
                        FLYWHEEL_P,
                        FLYWHEEL_I,
                        FLYWHEEL_D,
                        FLYWHEEL_F
                );

        shooter.setPIDFCoefficients(
                com.qualcomm.robotcore.hardware.DcMotor.RunMode
                        .RUN_USING_ENCODER,
                flywheelPIDF
        );

        shooter.setVelocity(0);

        intake1.setMotorSpeed(0);
        intake2.setMotorSpeed(0);

        setPathState(PathState.DRIVE);

        follower.followPath(drivePath, true);
    }


    @Override
    public void start() {
        opModeTimer = new ElapsedTime();
        atlimelight.start();
    }


    // =========================================================
    // STATE MANAGEMENT
    // =========================================================

    private void setPathState(PathState newState) {

        pathState = newState;

        stateInitialized = false;
    }


    // =========================================================
    // TAG HELPERS
    // =========================================================

    private boolean canSeeShootTagClose() {

        // Blue far-side CELL tags.
        // This tracks the initially upward-facing CELL only.
        return (atlimelight.hasTag(42)
                || atlimelight.hasTag(43)
                || atlimelight.hasTag(44)
                || atlimelight.hasTag(45));
    }

    private boolean canSeeShootTagFar() {

        // Blue far-side CELL tags.
        // This tracks the initially upward-facing CELL only.
        return (atlimelight.hasTag(38)
                || atlimelight.hasTag(39)
                || atlimelight.hasTag(40)
                || atlimelight.hasTag(41));
    }


    // =========================================================
    // TURN HELPERS
    // =========================================================


    private double headingError(double targetRad) {

        return Math.atan2(
                Math.sin(targetRad - currentPose.getHeading()),
                Math.cos(targetRad - currentPose.getHeading())
        );
    }


    // =========================================================
    // SHOOTING HELPER
    // =========================================================

    private void runShootingSequence(
            int shotNumber,
            PathState nextState, Pose pose
    ) {

        // PHASE 1: Start the shooter
        if (!shootingInitialization) {

            double targetRPM = calculateShot(
                    pose.getX(),
                    pose.getY(),
                    pose.getHeading()
            );

            // Convert RPM to encoder ticks per second
            double targetTicksPerSecond =
                    (targetRPM / 60.0) * TICKS_PER_REV;

            double voltage = battery.getVoltage();

            double compensation = 1.0 + 0.04 *
                    (13.5 - voltage) / (13.5 - 12.27);

            compensation = Math.max(1.0, compensation);

            shooter.setVelocity(targetTicksPerSecond * compensation);

            shooter.setVelocity(targetTicksPerSecond);

            intake1.setMotorSpeed(0);
            intake2.setMotorSpeed(0);

            feedingStarted = false;

            shootTimer.reset();

            shootingInitialization = true;

            shotMessage = "SHOOTING #" + shotNumber
                    + " - SPINNING UP";
        }


        // PHASE 2: Wait for shooter to spin up
        if (!feedingStarted) {

            telemetry.addData(
                    "Shooter Spinup",
                    "%.2f / %.2f seconds",
                    shootTimer.seconds(),
                    SHOOTER_SPINUP_SECONDS
            );

            if (shootTimer.seconds() >= SHOOTER_SPINUP_SECONDS) {

                // Start feeding balls
                intake1.setMotorSpeed(INTAKE_POWER);
                intake2.setMotorSpeed(INTAKE_POWER);

                feedingStarted = true;

                shootTimer.reset();

                shotMessage = "SHOOTING #" + shotNumber
                        + " - FEEDING";
            }
        }


        // PHASE 3: Feed balls for 5 seconds
        else {

            telemetry.addData(
                    "Feeding",
                    "%.2f / %.2f seconds",
                    shootTimer.seconds(),
                    FEED_SECONDS
            );

            if (shootTimer.seconds() >= FEED_SECONDS) {

                // Stop both motors
                intake1.setMotorSpeed(0);
                intake2.setMotorSpeed(0);

                shooter.setVelocity(0);

                feedingStarted = false;
                shootingInitialization = false;

                shotMessage = "SHOT #" + shotNumber + " COMPLETE";

                setPathState(nextState);
            }
        }
    }


    // =========================================================
    // LOOP
    // =========================================================

    @Override
    public void loop() {

        follower.update();

        atlimelight.update();

        currentPose = follower.getPose();

        PoseStorage.x = currentPose.getX();
        PoseStorage.y = currentPose.getY();
        PoseStorage.headingDeg = Math.toDegrees(currentPose.getHeading());
        PoseStorage.turretDeg = turret.getTurretPositionDegrees();
        PoseStorage.hasPose = true;

        double dx = targetX - currentPose.getX();
        double dy = TARGET_Y - currentPose.getY();

        double fieldAngle = Math.toDegrees(Math.atan2(dy, dx));
        double desiredTurret = fieldAngle - Math.toDegrees(currentPose.getHeading());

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
        turretErrorDeg = desiredTurret - turret.getTurretPositionDegrees();

        telemetry.addData("Turret Error", "%.2f deg", turretErrorDeg);


        // =====================================================
        // GENERAL TELEMETRY
        // =====================================================

        telemetry.addData("State", pathState);

        telemetry.addData(
                "Heading",
                "%.2f°",
                Math.toDegrees(currentPose.getHeading())
        );

        telemetry.addData(
                "Follower Busy",
                follower.isBusy()
        );

        telemetry.addData(
                "Sees Blue Far-Side Tag NOW",
                canSeeShootTagClose() ? "YES" : "NO"
        );

        telemetry.addData(
                "Tag After Shot #1",
                sawTagAfterFirstShot
        );

        telemetry.addData(
                "Tag After Shot #2",
                sawTagAfterSecondShot
        );

        telemetry.addData(
                "Shooter Velocity",
                "%.1f ticks/sec",
                shooter.getVelocity()
        );

        if (!shotMessage.isEmpty()) {
            telemetry.addData("Shot", shotMessage);
        }

        if (!postShotMessage.isEmpty()) {
            telemetry.addData("After Shot", postShotMessage);
        }

        if (!routeMessage.isEmpty()) {
            telemetry.addData("Route", routeMessage);
        }


        // =====================================================
        // STATE MACHINE
        // =====================================================

        switch (pathState) {


            // =================================================
            // DRIVE TO FIRST SHOOTING POSITION
            // =================================================

            case DRIVE:
                runShootingSequence(
                        1,
                        PathState.BACK,
                        shootPose
                );

                if (!follower.isBusy()) {

                    setPathState(PathState.SHOOT_FIRST);
                }

                break;


            // =================================================
            // SHOOT #1
            // =================================================

            case SHOOT_FIRST:
                runShootingSequence(
                        1,
                        PathState.BACK,
                        shootPose
                );

                if (pathState == PathState.BACK) {

                    follower.followPath(backPath, true);
                    pathTimer.reset();
                    shooter.setPower(0.0);
                }

                break;


            // =================================================
            // BACK UP
            // =================================================

            case BACK:

                if (!follower.isBusy() || (pathTimer.seconds() > 3.0)) {
                    shooter.setPower(0.0);

                    tagCheckTimer.reset();

                    setPathState(
                            PathState.CHECK_TAG_AFTER_FIRST
                    );
                }

                break;


            // =================================================
            // TAG CHECK #1
            // =================================================

            case CHECK_TAG_AFTER_FIRST:

                if (tagCheckTimer.seconds() >= 2.0) {
                    sawTagAfterFirstShot = canSeeShootTagClose();

                    if (sawTagAfterFirstShot) {

                        postShotMessage =
                                "Tag visible after shot #1";

                        routeMessage =
                                "Continue to shot #2";

                    } else {

                        postShotMessage =
                                "No tag after shot #1";

                        routeMessage =
                                "Skip shot #2 and flower";
                    }

                    setPathState(PathState.TURNONE);
                }

                break;


            // =================================================
            // TURN TOWARD GARDEN
            // =================================================

            case TURNONE:
                shooter.setPower(-0.2);

                if (!stateInitialized) {
                    pathTimer.reset();

                    follower.turnTo(Math.toRadians(90));

                    stateInitialized = true;
                }

                double turnOneTarget = Math.toRadians(90);

                double turnOneError = headingError(turnOneTarget);

                telemetry.addData(
                        "TURNONE Error",
                        "%.2f°",
                        Math.toDegrees(turnOneError)
                );

                if (!follower.isBusy()
                        || (Math.abs(turnOneError)
                        < Math.toRadians(3)) || (pathTimer.seconds() > 3.0)) {

                    intake1.setMotorSpeed(INTAKE_POWER);
                    intake2.setMotorSpeed(INTAKE_POWER);

                    setPathState(PathState.DRIVETOGARDEN);
                    pathTimer.reset();

                    follower.followPath(gardenPath, true);
                }

                break;


            // =================================================
            // DRIVE TO GARDEN
            // =================================================

            case DRIVETOGARDEN:
                shooter.setPower(-0.2);
                if (!follower.isBusy() || (pathTimer.seconds() > 4.0)) {
                    intakeTimer.reset();

                    setPathState(PathState.CHECK_TAG);
                }

                break;


            // =================================================
            // DECIDE WHETHER TO SHOOT #2
            // Use the SAVED result from tag check #1.
            // =================================================

            case CHECK_TAG:
                if (intakeTimer.seconds() >= 1.0) {
                    intake1.setMotorSpeed(0);
                    intake2.setMotorSpeed(0);
                    if (sawTagAfterFirstShot) {

                        shotMessage =
                                "Tag #1 visible - shooting #2";

                        routeMessage =
                                "Shot #2 -> Check tag #2 -> Flower";
                        follower.followPath(
                                gardenBackPath,
                                true
                        );
                        setPathState(PathState.DRIVEBACK);
                    }

                    else {

                        shotMessage =
                                "Tag #1 missing - skipping shot #2";

                        routeMessage =
                                "Garden -> Far side -> Shot #3";

                        setPathState(PathState.DIFF_SHOT);

                        follower.followPath(
                                gardenToDiffPath,
                                true
                        );

                        pathTimer.reset();
                    }
                }
                shooter.setPower(-0.2);

                break;


            case DRIVEBACK:
                runShootingSequence(
                        2,
                        PathState.RECHECK_TAG,
                        startOnePose
                );

                if (!follower.isBusy() || (pathTimer.seconds() > 3.0)) {
                    setPathState(PathState.SHOOT_SECOND);
                }
                break;

            case SHOOT_SECOND:

                runShootingSequence(
                        2,
                        PathState.RECHECK_TAG,
                        startOnePose
                );

                tagCheckTimer.reset();

                break;


            // =================================================
            // TAG CHECK #2
            // =================================================

            case RECHECK_TAG:
                if (tagCheckTimer.seconds() >= 3.0) {

                    sawTagAfterSecondShot = canSeeShootTagClose();

                    if (sawTagAfterSecondShot) {

                        postShotMessage =
                                "Tag STILL visible after shot #2";

                        routeMessage =
                                "to flower";

                    } else {

                        postShotMessage =
                                "Tag no longer visible after shot #2";

                        routeMessage =
                                "to flower";
                    }
                    if (fourthShot) {
                        setPathState(PathState.DRIVE_TO_PARK);
                    } else {
                        setPathState(PathState.DRIVE_TO_FLOWER);
                        pathTimer.reset();
                        follower.followPath(toFlower);
                    }
                }

                break;

            case DRIVE_TO_FLOWER:
                if (!follower.isBusy() || (pathTimer.seconds() > 5)) {
                    flowerServo.setPosition(FLOWER_DOWN);
                    intake1.setMotorSpeed(INTAKE_POWER);
                    intake2.setMotorSpeed(INTAKE_POWER);
                    follower.followPath(intakeFlower);
                    pathTimer.reset();
                    setPathState(PathState.INTAKE_FLOWER);
                }
                break;

            case INTAKE_FLOWER:
                if (!follower.isBusy() || (pathTimer.seconds() > 3.0)) {
                    intakeTimer.reset();
                    setPathState(PathState.WAIT_INTAKE);
                }

                break;

            case WAIT_INTAKE:
                if (intakeTimer.seconds() > 3.0) {
                    follower.followPath(flowerBack);
                    pathTimer.reset();
                    setPathState(PathState.FLOWER_BACK);
                    intake1.setMotorSpeed(0);
                    intake2.setMotorSpeed(0);
                }
                break;

            case FLOWER_BACK:
                if (!follower.isBusy() || (pathTimer.seconds() > 2.0)) {
                    flowerServo.setPosition(FLOWER_UP_POS);
                    if (sawTagAfterSecondShot) {
                        follower.followPath(backToShoot);
                        pathTimer.reset();
                        setPathState(PathState.BACK_TO_SHOOT);
                    } else {
                        follower.followPath(farShot);
                        setPathState(PathState.OTHER_SIDE);
                    }
                    pathTimer.reset();
                }
                break;

            case BACK_TO_SHOOT:
                runShootingSequence(4, PathState.RECHECK_TAG, startOnePose);
                if (!follower.isBusy() || (pathTimer.seconds() > 4.0)) {
                    setPathState(PathState.SHOOT_SECOND);
                    fourthShot = true;
                }

                break;

            case OTHER_SIDE:
                if (!follower.isBusy() || (pathTimer.seconds() > 4.0)) {
                    setPathState(PathState.DIFF_DOWN);
                    fourthShot = true;
                }

                break;

            // =================================================
            // DRIVE ACROSS FIELD
            // =================================================

            case DIFF_SHOT:
                shooter.setPower(-0.2);
                if (!follower.isBusy() || (pathTimer.seconds() > 6.0)) {

                    setPathState(PathState.DIFF_DOWN);

                    follower.followPath(
                            diffDownPath,
                            true
                    );

                    pathTimer.reset();
                }

                break;


            // =================================================
            // DRIVE TO FAR-SIDE SHOOTING POSITION
            // =================================================

            case DIFF_DOWN:
                targetX = TARGET_X_FAR;

                runShootingSequence(
                        3,
                        PathState.DONE,
                        diffShotPose
                );

                if (!follower.isBusy() || (pathTimer.seconds() > 5.0)) {
                    setPathState(PathState.SHOOT_THIRD);
                }
                break;

            // =================================================
            // SHOOT #3
            // =================================================

            case SHOOT_THIRD:

                runShootingSequence(
                        3,
                        PathState.DRIVE_TO_PARK,
                        diffShotPose
                );

                break;

            case DRIVE_TO_PARK:
                toPark = follower.pathBuilder()
                        .addPath(new BezierLine(currentPose, parkPose))
                        .setLinearHeadingInterpolation(
                                currentPose.getHeading(),
                                parkPose.getHeading()
                        )
                        .build();
                pathTimer.reset();
                follower.followPath(toPark, true);
                setPathState(PathState.PARK);
                break;

            case PARK:
                if (!follower.isBusy()) {
                    setPathState(PathState.DONE);
                }

                break;

            // =================================================
            // DONE
            // =================================================

            case DONE:

                intake1.setMotorSpeed(0);
                intake2.setMotorSpeed(0);

                shooter.setVelocity(0);

                break;

        }

        if (opModeTimer.seconds() >= 25.0 && (pathState != PathState.PARK) && (pathState != PathState.DONE)) {
            setPathState(PathState.DRIVE_TO_PARK);
        }

        telemetry.addData("x", currentPose.getX());
        telemetry.addData("y", currentPose.getY());

        telemetry.update();
    }


    // =========================================================
    // SHOOTING CALCULATION
    // =========================================================

    private double calculateShot(
            double robotX,
            double robotY,
            double robotHeading
    ) {

        double dx = targetX - (robotX + (Math.cos(robotHeading) * 5));

        double dy = TARGET_Y - (robotY + (Math.sin(robotHeading) * 5));

        double shootX =
                0.0254 * Math.hypot(dx, dy);

        double deltaY =
                (HIVE_HEIGHT - SHOOTER_HEIGHT) * 0.0254;

        double cosTheta =
                Math.cos(SHOOTING_ANGLE_RAD);

        double tanTheta =
                Math.tan(SHOOTING_ANGLE_RAD);

        double denominator =
                2 * cosTheta * cosTheta
                        * (shootX * tanTheta - deltaY);

        if (denominator <= 0) {

            return 0.0;
        }

        double velocity =
                Math.sqrt(
                        (9.81 * shootX * shootX)
                                / denominator
                );

        double targetRPM =
                (velocity / WHEEL_RADIUS_METERS)
                        * (60.0 / (2.0 * Math.PI));

        return targetRPM * 2.36;
    }


    // =========================================================
    // STOP
    // =========================================================

    @Override
    public void stop() {

        intake1.setMotorSpeed(0);
        intake2.setMotorSpeed(0);

        if (shooter != null) {
            shooter.setVelocity(0);
        }

        if (turret != null) {
            turret.stop();
        }
    }
}