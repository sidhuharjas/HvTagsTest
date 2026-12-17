package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

public class TeamWebcam {
    private Position cameraPose = new Position(WebcamConstants.DISTANCE_UNIT, WebcamConstants.X, WebcamConstants.Y, WebcamConstants.Z, WebcamConstants.ACQUISITION_TIME);
    private YawPitchRollAngles cameraAngles = new YawPitchRollAngles(WebcamConstants.ANGLE_UNIT, WebcamConstants.YAW, WebcamConstants.PITCH, WebcamConstants.ROLL, WebcamConstants.ACQUISITION_TIME);
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private Telemetry telemetry;
    private List<AprilTagDetection> detectedTags = new ArrayList<>();


    /**
     * Method to instantiate Webcam - please use in init() of teleop and auto
     * @param hwMap - HardwareMap only accessabile in Teleop pass in to get Webcam configured in code
     */
    public void init(HardwareMap hwMap, Telemetry telemetry) {
        if (visionPortal != null)
            return;

        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setCameraPose(cameraPose, cameraAngles)
                // Comment this out if you want to see all april tags
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setDrawCubeProjection(true)
                // Change this as needed
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();

        builder.setCamera(hwMap.get(WebcamName.class, WebcamConstants.CAMERA_NAME));
        builder.setCameraResolution(WebcamConstants.CAMERA_RESOLUTION);
        builder.setStreamFormat(WebcamConstants.STREAM_FORMAT);
        builder.addProcessor(aprilTagProcessor);

        visionPortal = builder.build();
    }

    public void update() {
        if (aprilTagProcessor != null) {
            List<AprilTagDetection> fresh = aprilTagProcessor.getDetections();
            this.detectedTags = fresh == null ? new ArrayList<>() : new ArrayList<>(fresh);
        }
    }

    public boolean canSeeTag() {
        if (aprilTagProcessor == null) {
            return false;
        }
        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        return detections != null && !detections.isEmpty();
    }

    private Pose2D getRelocalizationPosition() {
        if (detectedTags == null || detectedTags.isEmpty()) {
            return null;
        }
        for (AprilTagDetection detection : detectedTags) {
            if (detection == null || detection.robotPose == null) {
                continue;
            }
            Position pos = detection.robotPose.getPosition();
            YawPitchRollAngles orientation = detection.robotPose.getOrientation();
            if (pos == null || orientation == null) {
                continue;
            }
            return new Pose2D(
                    DistanceUnit.INCH,
                    pos.x,
                    pos.y,
                    AngleUnit.DEGREES,
                    orientation.getYaw(AngleUnit.DEGREES)
            );
        }
        return null;
    }

    public void debug(AprilTagDetection detection) {
        if (detection == null)
            return;
        if (detection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection det = (AprilTagSingleDetection) detection;
            if (det.ftcPose != null) {
                telemetry.addData(
                        "", String.format("\n==== (ID %d) %s", det.id, det.metadata != null ? det.metadata.name : "Tag")
                );
                telemetry.addData(
                        "", String.format("XYZ %6.1f %6.1f %6.1f  (inch)", det.ftcPose.x, det.ftcPose.y, det.ftcPose.z)
                );
                telemetry.addData(
                        "",
                        String.format("PRY %6.1f %6.1f %6.1f  (deg)", det.ftcPose.pitch, det.ftcPose.roll, det.ftcPose.yaw)
                );
                telemetry.addData(
                        "",
                        String.format(
                                "RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", det.ftcPose.range, det.ftcPose.bearing,
                                det.ftcPose.elevation
                        )
                );
            } else {
                telemetry.addData("", String.format("\n==== (ID %d) Unknown", det.id));
                telemetry.addData("", String.format("Center %6.0f %6.0f   (pixels)", det.center.x, det.center.y));
            }
        }
    }

    /**
     * Run this method in the stop of the OpMode
     */
    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
    }
}