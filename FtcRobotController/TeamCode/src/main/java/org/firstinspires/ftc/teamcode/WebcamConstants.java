package org.firstinspires.ftc.teamcode;

import android.util.Size;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;

public class WebcamConstants {

    // The method of finding the camera position ON THE ROBOT
    public static final DistanceUnit DISTANCE_UNIT = DistanceUnit.CM;
    public static final AngleUnit ANGLE_UNIT = AngleUnit.DEGREES;

    // Positions relative to the robot center
    public static final double X = 0.0;
    public static final double Y = 0.0;
    public static final double Z = 0.0;

    // Keep this at 0 if this is constant
    public static final long ACQUISITION_TIME = 0;

    public static final double YAW = 0.0;
    public static final double PITCH = 0.0;
    public static final double ROLL = 0.0;

    public static final String CAMERA_NAME = "Webcam 1";

    public static final int RES_X = 640;
    public static final int RES_Y = 480;
    public static final Size CAMERA_RESOLUTION = new Size(640, 480);

    // KEEP THIS AS MJPEG unless there are errors (MJPEG has better resolutions)
    public static final VisionPortal.StreamFormat STREAM_FORMAT = VisionPortal.StreamFormat.MJPEG;

}