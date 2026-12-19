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
public class AutonPark extends OpMode {

    // =========================================================
    // HARDWARE
    // =========================================================

    private Follower follower;

    private Pose currentPose;
    private TurretMechanism turret;
    private double turretErrorDeg = 0.0;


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
            FIELD_SIZE_IN - 10.0;


    // =========================================================
    // SHOOTER CONSTANTS
    // =========================================================

    // Current working target coordinates.
    // Verify these against the actual center of the Hive opening.
    static final double TARGET_X_CLOSE = 61.0;
    static final double TARGET_X_FAR = 83.0;
    private double targetX = TARGET_X_CLOSE;
    static final double TARGET_Y = Y;


    // =========================================================
    // AUTONOMOUS STATES
    // =========================================================

    public enum PathState {

        DRIVE,
        DONE
    }

    private PathState pathState;

    private boolean stateInitialized = false;


    // =========================================================
    // POSES
    // =========================================================

    private final Pose startPose =
            new Pose(129, 134.5, Math.toRadians(0));

    private final Pose parkPose =
            new Pose(
                    104,
                    130,
                    Math.toRadians(180)
            );


    // =========================================================
    // PATHS
    // =========================================================

    private PathChain drivePath;


    // =========================================================
    // BUILD PATHS
    // =========================================================

    public void buildPaths() {

        // Start -> first shooting position
        drivePath = follower.pathBuilder()
                .addPath(new BezierLine(startPose, parkPose))
                .setLinearHeadingInterpolation(
                        startPose.getHeading(),
                        parkPose.getHeading()
                )
                .build();
    }


    // =========================================================
    // INIT
    // =========================================================

    @Override
    public void init() {
        // Initialize PedroPathing
        follower = Constants.createFollower(hardwareMap);

        buildPaths();

        follower.setPose(startPose);

        turret = new TurretMechanism();
        turret.init(hardwareMap);

        setPathState(PathState.DRIVE);
    }


    // =========================================================
    // STATE MANAGEMENT
    // =========================================================

    private void setPathState(PathState newState) {

        pathState = newState;

        stateInitialized = false;
    }

    // =========================================================
    // LOOP
    // =========================================================

    @Override
    public void loop() {

        follower.update();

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

        // =====================================================
        // STATE MACHINE
        // =====================================================

        switch (pathState) {


            // =================================================
            // DRIVE TO FIRST SHOOTING POSITION
            // =================================================

            case DRIVE:
                if (!stateInitialized) {
                    follower.followPath(drivePath, true);  // hold end pose
                    stateInitialized = true;
                }
                if (!follower.isBusy()) {
                    setPathState(PathState.DONE);
                }
                break;

            case DONE:
                break;

        }

        telemetry.addData("x", currentPose.getX());
        telemetry.addData("y", currentPose.getY());

        telemetry.update();
    }

    // =========================================================
    // STOP
    // =========================================================

    @Override
    public void stop() {

        if (turret != null) {
            turret.stop();
        }
    }
}