package org.firstinspires.ftc.teamcode;

import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.horizon36596.simloop.fakehardware.FakeHardwareMap;
import org.horizon36596.simloop.fakehardware.FakeImu;
import org.horizon36596.simloop.fakehardware.FakeLimelight3A;
import org.horizon36596.simloop.opmode.OpModeRunner;
import org.horizon36596.simloop.vision.AprilTagLayout;
import org.horizon36596.simloop.vision.CameraMount;
import org.junit.jupiter.api.Test;
import org.opencv.core.Mat;
import org.opencv.core.Point;

import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

/**
 * Runs the real OpMode in front of a hive, once per camera, and reads the field pose it puts on
 * the Driver Station. Catches a flipped axis or a wrong clock anywhere between the camera and the
 * relocalizer.
 */
class OpModeRelocalizerTest {

    private static final double FORWARD = 6;
    private static final double LEFT = 3;
    private static final double UP = 10;
    private static final double PITCH = 30;

    private double x = 58;
    private double y = -20;
    private double heading = Math.toRadians(170);

    /** Red audience cell up, blue audience cell down, as the field is set up. */
    private static boolean isUp(int id) {
        return HiveField.isRed(id) == HiveField.isAudienceSide(id);
    }

    private static AprilTagConfig config(String mode) {
        AprilTagConfig c = new AprilTagConfig();
        c.cameraMode = mode;
        c.setMount(FORWARD, LEFT, UP, 0, PITCH);
        return c;
    }

    @Test
    void theLimelightPutsTheRobotOnTheField() {
        AprilTagLayout.Builder layout = AprilTagLayout.builder();
        for (int id = HiveField.FIRST_ID; id <= HiveField.LAST_ID; id++) {
            double[] tag = HiveField.tag(id, isUp(id));
            double facing = HiveField.facing(id, isUp(id))[0] > 0 ? 0 : Math.PI;
            layout.addTiltedTag(id, tag[0], tag[1], tag[2], facing, Math.toRadians(-60), 3.25);
        }
        // SimLoop counts pitch as positive looking down, hence the minus.
        FakeLimelight3A limelight = FakeLimelight3A.builder(layout.build(),
                new CameraMount(FORWARD, LEFT, UP, 0, Math.toRadians(-PITCH)), 54.5, 42)
                .maxIncidenceDegrees(75).rangeInches(5, 120).build();
        FakeHardwareMap map = new FakeHardwareMap();
        map.register("limelight", limelight);
        drive(new SimOpMode(config(AprilTagConfig.MODE_LIMELIGHT), new HiveCamera()), map,
                limelight);
    }

    @Test
    void theWebcamPutsTheRobotOnTheField() {
        drive(new SimOpMode(config(AprilTagConfig.MODE_WEBCAM), new HiveCamera()),
                new FakeHardwareMap(), null);
    }

    private void drive(SimOpMode opMode, FakeHardwareMap map, FakeLimelight3A limelight) {
        FakeImu imu = new FakeImu();
        map.register("imu", imu);
        List<double[]> shown = new ArrayList<>();
        int[] tick = {0};
        List<List<String>> sent = new OpModeRunner(opMode, map)
                .initLoopTicks(2)
                .activeTicks(150)
                .eachTick(dt -> {
                    // Sit still, slide 12 in along the hive while turning, sit still again.
                    if (tick[0] > 50 && tick[0] <= 110) {
                        y += 0.2;
                        heading += Math.toRadians(0.2);
                    }
                    tick[0]++;
                    imu.setChassisHeading(heading + 2.2);   // the gyro has its own idea of zero
                    if (limelight != null) {
                        limelight.setRobotPose(x, y, heading);
                    }
                    try {
                        Thread.sleep(12);   // the OpMode runs on the real clock
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                    }
                })
                .run().telemetry().transmissions();

        Pattern pose = Pattern.compile("x (-?[\\d.]+) +y (-?[\\d.]+) +heading (-?[\\d.]+)");
        String last = null;
        for (List<String> lines : sent) {
            for (String line : lines) {
                Matcher m = pose.matcher(line);
                if (m.find()) {
                    shown.add(new double[] {Double.parseDouble(m.group(1)),
                            Double.parseDouble(m.group(2)), Double.parseDouble(m.group(3))});
                }
            }
            last = lines.toString();
        }
        assertNotNull(last);
        double[] end = shown.isEmpty() ? null : shown.get(shown.size() - 1);
        assertNotNull(end, "never found itself: " + last);
        assertEquals(x, end[0], 1.5, last);
        assertEquals(y, end[1], 1.5, last);
        assertEquals(Math.toDegrees(heading), end[2] < 0 ? end[2] + 360 : end[2], 3, last);
    }

    private static final class SimOpMode extends AprilTagDashboardOpMode {
        private final AprilTagConfig start;
        private final AprilTagProcessor camera;

        SimOpMode(AprilTagConfig start, AprilTagProcessor camera) {
            this.start = start;
            this.camera = camera;
        }

        @Override
        protected AprilTagConfig createConfig() {
            return start;
        }

        @Override
        protected AprilTagProcessor createProcessor() {
            return camera;
        }

        @Override
        protected void rebuildPortal() {
            // No camera stack on a plain JVM.
        }
    }

    /** Sees the hive the way the SDK reports it: x right, y forward, z up, bearing left. */
    private final class HiveCamera extends AprilTagProcessor {

        @Override
        public ArrayList<AprilTagDetection> getDetections() {
            ArrayList<AprilTagDetection> out = new ArrayList<>();
            long now = System.nanoTime();
            double pitch = Math.toRadians(PITCH);
            double c = Math.cos(heading);
            double s = Math.sin(heading);
            Point[] corners = {new Point(300, 200), new Point(340, 200), new Point(340, 240),
                    new Point(300, 240)};
            for (int id = HiveField.FIRST_ID; id <= HiveField.LAST_ID; id++) {
                double[] tag = HiveField.tag(id, isUp(id));
                double[] n = HiveField.facing(id, isUp(id));
                double dx = tag[0] - (x + FORWARD * c - LEFT * s);
                double dy = tag[1] - (y + FORWARD * s + LEFT * c);
                double dz = tag[2] - UP;
                double ahead = dx * c + dy * s;
                double left = -dx * s + dy * c;
                double forward = ahead * Math.cos(pitch) + dz * Math.sin(pitch);
                double up = -ahead * Math.sin(pitch) + dz * Math.cos(pitch);
                double range = Math.sqrt(dx * dx + dy * dy + dz * dz);
                if (forward < 5 || -(dx * n[0] + dz * n[2]) / range < 0.3
                        || Math.abs(left / forward) > 0.6 || Math.abs(up / forward) > 0.45) {
                    continue;
                }
                AprilTagPoseFtc p = new AprilTagPoseFtc(-left, forward, up, 0, 0, 0, range,
                        Math.toDegrees(Math.atan2(left, forward)),
                        Math.toDegrees(Math.atan2(up, forward)));
                out.add(new AprilTagSingleDetection(id, 0, 95f, new Point(320, 220), corners,
                        new AprilTagMetadata(id, "HIVE " + id, 3.25, DistanceUnit.INCH),
                        p, null, null, now, DistanceUnit.INCH));
            }
            return out;
        }

        @Override
        public ArrayList<AprilTagDetection> getFreshDetections() {
            return getDetections();
        }

        @Override
        public void init(int width, int height, CameraCalibration calibration) {
        }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            return null;
        }

        @Override
        public void onDrawFrame(Canvas canvas, int w, int h, float s1, float s2, Object ctx) {
        }

        @Override
        public void setDecimation(float decimation) {
        }

        @Override
        public void setPoseSolver(PoseSolver poseSolver) {
        }

        @Override
        public int getPerTagAvgPoseSolveTime() {
            return 0;
        }
    }
}
