# Setup

## Requirements

- FTC SDK 12.0 or newer. The bundled `FtcRobotController/` project is already on SDK 12.
- Android Studio.
- A Limelight 3A, a USB webcam, or both.
- A laptop on the robot's network, or connected to the Control Hub over USB with `adb`.

## Install

**Use this repository.** Clone it, open the `FtcRobotController/` folder in Android Studio, let Gradle sync, then build and deploy to the Robot Controller as usual.

```
git clone https://github.com/hivevisionftc/Hive-Tags.git
```

**Add it to an existing robot project.** Copy these 14 files from `FtcRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` into your own `TeamCode` package. They depend only on the FTC SDK, and they must all stay in the same package as each other.

| File | Purpose |
|---|---|
| `AprilTagDashboardOpMode.java` | Runs detection and the dashboard |
| `AprilTagTelemetryOpMode.java` | Webcam check that prints detections to telemetry |
| `AprilTagDashboardServer.java` | The dashboard's HTTP server and embedded page |
| `AprilTagConfig.java` | Settings the dashboard can change at runtime |
| `AprilTagTargeting.java` | Alliance, roll and cluster rules |
| `LimelightBridge.java` | Limelight results to SDK detections, and the tag size patcher |
| `MjpegFrameGrabber.java` | Encodes webcam frames for the live view |
| `UpsideDownFlipProcessor.java` | Rotates frames 180 degrees for an upside-down camera |
| `TeamWebcam.java` | Reads detections from the webcam processor |
| `WebcamConstants.java` | Where the webcam sits on your robot |
| `LimelightConstants.java` | Where the Limelight sits on your robot |
| `HiveField.java` | Where the 16 hive tags are on the field |
| `HiveRelocalizer.java` | Works out the robot's field position from the tags |
| `HiveSightings.java` | Hands webcam and Limelight detections to the relocalizer |

The repository also contains `BallBlobPipeline.java`, `BallBlob.java` and `BallColor.java`, a colour-blob ball detector written as a `VisionProcessor`. The dashboard does not use it.

## Limelight 3A

A Limelight runs one pipeline at a time. If yours is running the [Hive Vision](https://github.com/hivevisionftc/Hive-Vision) neural network, leave it on that and use the USB webcam below for Hive Tags.

1. Name the Limelight `limelight` in the Driver Station configuration, or type its real name on the dashboard.
2. Run the **AprilTag Dashboard** OpMode.
3. On the dashboard, set **source** to `LIMELIGHT`.
4. Make sure the camera is on a pipeline that detects AprilTags (`pipe_fiducial`). The dashboard shows the pipeline it is running.

If the Limelight is not at `limelight.local`, type its hostname or IP in the **host** box. The page, the REST calls and the video all follow it.

The live view shows the Limelight's own video. The OpMode relays the camera's MJPEG feed (port 5802) through `/stream.mjpg`, so it works over wifi or `adb reverse`. The feed has no pipeline overlay. The camera's own page on port 5801 is linked from the dashboard for exposure, LED and the overlay.

**Tag size.** Hive tags are 3.25 in, which is the default. If you use other tags, set **tag size** to their real size. Then press **push tag size to Limelight**. The dashboard shows the active pipeline and the camera's answer, for example `pipeline 0: tagSize 82.55 mm - uploaded`. If the pipeline file has no size key the camera understands, nothing is written and the message says what was found.

## USB webcam

1. Plug the webcam into the Control Hub and name it `Webcam 1` in the Driver Station configuration.
2. Run the **AprilTag Dashboard** OpMode with **source** set to `WEBCAM`.

Stream format defaults to `AUTO`: MJPEG is tried first, then YUY2, then other resolutions, because no single combination works on every webcam - Arducam global-shutter cameras (OV9281) have no 640x480 YUY2 stream at all, which used to be a silent black screen. If a portal never streams, the OpMode rebuilds it with the next combination and says so on the error card; the `res` chip at the top shows the resolution/format that actually worked. Autofocus defaults to continuous; fixed-focus lenses report "not supported" in the camera-controls status line and must be focused with the lens ring.

If the camera has a different name, type it in the **camera name** box and the stream rebuilds. If the name matches no webcam in the RC config but exactly one webcam is configured, that webcam is opened anyway and the dashboard's **device** chip shows which one it was — fix the name so the chip and the box agree. Each detected tag is boxed and labelled with its id and range on the live view.

If the camera is mounted upside down, turn on **flip upside down** on the dashboard. Frames are rotated 180 degrees before detection, so tags read upright, roll is near zero, and the live view is the right way up. The same toggle corrects Limelight readings.

To check a webcam before using the dashboard, run **AprilTag Telemetry (Webcam)**. It prints detections to the Driver Station and nothing else.

## Camera mount

The dashboard can show where the robot is on the field, but only if it knows where the camera is. Skip this if you only need detections.

1. Mount the Control Hub flat with the logo up, and keep its gyro named `imu` in the Driver Station configuration.
2. Measure from the center of the robot to the lens: forward, left, and height above the tiles. Note how far the camera is tilted up.
3. Type the numbers into **camera mount** on the dashboard and check the [field map](https://hivevision.dev/hivetags/dashboard/#field-map).
4. Save them in `WebcamConstants.java` or `LimelightConstants.java`. The dashboard uses inches and these files use centimeters, so multiply by 2.54. `X` is to the right, so a camera left of center has a negative `X`.

## Open the dashboard

The OpMode prints its address in the Driver Station telemetry when it starts. It asks for port 8080 and moves to the next free port (8082 and up) if that one is taken. On a Control Hub it always is, because the Robot Controller app serves OnBot Java on 8080.

| Connection | URL |
|---|---|
| Laptop on the robot's network | The `Dashboard:` line from telemetry, for example `http://192.168.43.1:8082` |
| Control Hub over USB | Run `adb reverse tcp:8082 tcp:8082` (use the port from that line), then open `http://localhost:8082` |

Next: [Dashboard reference](https://hivevision.dev/hivetags/dashboard/).
