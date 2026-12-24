# Use it in your code

The [dashboard](https://hivevision.dev/hivetags/dashboard/) works out which cluster is scorable, which one to target and whether a cell has tipped. Your OpMode can ask for the same answers: take the detections from the camera, then call the helpers in `AprilTagTargeting`. To correct your odometry from the tags, see [relocalize while driving](#relocalize-while-driving).

```java
AprilTagConfig config = new AprilTagConfig();
List<AprilTagDetection> detections = aprilTag.getDetections(); // webcam
// Limelight: LimelightBridge.toDetections(limelight.getLatestResult(), config);

AprilTagDetection target = AprilTagTargeting.bestTarget(detections, config);
if (target == null) {
    telemetry.addLine(AprilTagTargeting.noTargetReason(detections, config));
} else {
    telemetry.addData("range in", target.ftcPose.range);
}
```

Each is a static method on `AprilTagTargeting` and takes the detections plus your `config`:

| Method | Returns |
| --- | --- |
| `isScorable` | `true` when that detection passes the [targeting rules](https://hivevision.dev/hivetags/dashboard/#targeting-rules) |
| `bestTarget` | The closest scorable detection, or `null` |
| `noTargetReason` | One line saying why nothing is scorable |

## Relocalize while driving

`HiveRelocalizer` corrects your odometry from the hive tags while the robot moves. Odometry can start at any pose.

```java
// Inches from the robot center to the lens (forward, left, up), then degrees turned left and tilted up.
HiveRelocalizer reloc = new HiveRelocalizer(
        new HiveRelocalizer.Mount(6, 0, 10, 0, 30), HiveRelocalizer.Odometry.FULL);

// Every loop. x and y in inches, heading in radians.
reloc.odometry(System.nanoTime(), x, y, heading);

// Webcam
List<AprilTagDetection> seen = aprilTag.getDetections();
reloc.see(HiveSightings.captureNanos(seen), HiveSightings.fromWebcam(seen));

// or Limelight
LLResult result = limelight.getLatestResult();
if (result != null && result.isValid()) {
    reloc.see(HiveSightings.captureNanos(result),
            HiveSightings.fromLimelight(LimelightBridge.toDetections(result, config)));
}

double[] fix = reloc.takeFix(1.0); // null while odometry is within an inch
if (fix != null) {
    // set your odometry to x = fix[0], y = fix[1], heading = fix[2]
}
```

Things to know:

- **Set your odometry whenever `takeFix` returns a pose.** It assumes you did. To only read the position, use `pose()`.
- **Webcam:** build the processor with `.setTagLibrary(AprilTagDashboardOpMode.perTagLibrary())`. The stock library merges each cell into one detection and there are no single tags left to use.
- **Limelight:** set the tag size of the pipeline to 3.25 in (82.55 mm).
- It needs two or more tags of a cell to find the robot the first time. After that one tag is enough.
- A hive in the middle of tipping is ignored.
- No odometry? Use `Odometry.HEADING_ONLY` with a gyro and pass 0 for x and y.

Poses use the center of the field as (0, 0), with X toward the audience and Y toward the blue alliance. If your follower uses a 0 to 144 field with the corner at the audience end of the red side, X to blue and Y away from the audience, convert both ways:

```java
// field to follower
double fx = 72 + pose[1], fy = 72 - pose[0], fh = pose[2] - Math.PI / 2;
// follower to field
double x = 72 - fy, y = fx - 72, heading = fh + Math.PI / 2;
```

## Tip check in code

The [tip check](https://hivevision.dev/hivetags/dashboard/#hive-cell-tip-check) reads the nearest cell's pitch — the same call the dashboard makes:

```java
AprilTagDetection nearest = null;
for (AprilTagDetection d : detections) {
    if (d.ftcPose != null && (nearest == null || d.ftcPose.range < nearest.ftcPose.range)) {
        nearest = d;
    }
}
boolean tipped = nearest != null && AprilTagConfig.isTipped(
        nearest.ftcPose.pitch,
        config.hiveBaselinePitchDeg,
        config.hiveTippedThresholdDeg);
```

`isTipped` is `Math.abs(pitch - baseline) > threshold`, and returns `false` when there is no pose. `hiveBaselinePitchDeg` and `hiveTippedThresholdDeg` are plain fields on `AprilTagConfig`, so your code and the dashboard read and write the same values. Every detection carries `ftcPose.range`, `ftcPose.pitch` and `ftcPose.roll` — the numbers the rules run on.
