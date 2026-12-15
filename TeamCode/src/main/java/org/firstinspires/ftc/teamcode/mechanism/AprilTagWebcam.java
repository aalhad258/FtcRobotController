package org.firstinspires.ftc.teamcode.mechanism;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import java.util.List;

public class AprilTagWebcam {

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    // Initialize webcam and AprilTag detection
    public void init(HardwareMap hardwareMap) {

        // Create AprilTag processor
        aprilTag = new AprilTagProcessor.Builder()
                .build();

        // Create VisionPortal
        visionPortal = new VisionPortal.Builder()
                .setCamera(
                        hardwareMap.get(
                                WebcamName.class,
                                "Webcam 1"
                        )
                )
                .addProcessor(aprilTag)
                .build();
    }

    // Get current detections
    public List<AprilTagDetection> getDetections() {

        return aprilTag.getDetections();
    }

    // Check whether a particular AprilTag is visible
    public boolean hasTag(int id) {

        for (AprilTagDetection detection : getDetections()) {

            if (detection instanceof AprilTagSingleDetection) {

                AprilTagSingleDetection single =
                        (AprilTagSingleDetection) detection;

                if (single.id == id) {
                    return true;
                }
            }
        }

        return false;
    }

    public boolean hasCluster(String clusterName) {

        for (AprilTagDetection detection : getDetections()) {

            if (detection instanceof AprilTagClusterDetection) {

                AprilTagClusterDetection cluster =
                        (AprilTagClusterDetection) detection;

                if (cluster.metadata.name.equals(clusterName)) {
                    return true;
                }
            }
        }

        return false;
    }

    // Close camera when finished
    public void close() {

        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    // Get camera state for debugging
    public VisionPortal.CameraState getCameraState() {

        return visionPortal.getCameraState();
    }
}