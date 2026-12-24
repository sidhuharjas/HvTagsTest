# Development

## Layout

| Path | Contents |
|---|---|
| `FtcRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` | The detection code and dashboard |
| `FtcRobotController/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/` | Unit tests |
| `FtcRobotController/simloop-starter/` | Test harness, see below |
| `desktop-sim/` | Runs the dashboard on a laptop, see below |
| `docs/` | These pages and their images |

## Tests

From the `FtcRobotController/` folder:

```
.\gradlew.bat :TeamCode:testDebugUnitTest      # Windows
./gradlew :TeamCode:testDebugUnitTest          # macOS and Linux
```

The tests run on a plain JVM with no robot, using [SimLoop](https://github.com/Horizon-36596/simloop) for fake hardware. They cover config clamping and the JSON round trip, the dashboard's HTTP server and live view stream, both camera sources run through the OpMode, the tag library that keeps every tag of a hive cell separate, the tag size patcher against realistic pipeline files, and the relocalizer on simulated drives with bad odometry, late frames and tipping hives.

The tests start the dashboard server, so stop any running OpMode, the desktop simulator, or other program that holds ports 8080 to 8089 first. If port 8080 is busy, the 22 tests that need it are skipped, not failed.

## Desktop simulator

Shows the dashboard and the relocalizer without a robot:

```
powershell -File desktop-sim/run-sim.ps1            # a pretend robot drives around the hive
powershell -File desktop-sim/run-sim.ps1 -Webcam    # uses your laptop webcam
```

Then open `http://localhost:8080`.

**Without a webcam** the robot drives laps with odometry that starts at the wrong pose, drifts and gets bumped. The relocalizer card shows how far off the estimate really is. Drag the robot on the map to throw its odometry off. These keys work after you click the console:

| Key | Does |
|---|---|
| W A S D | Bump the odometry 8 in |
| Q E | Twist it 5 degrees |
| P | Stop or start the random bumps |
| R | Start over |
| C | Measure the sticker height again (webcam) |

Press Enter after the key if nothing happens.

**With a webcam** hold up a printed hive sticker, keep the camera level and move it around. It needs Python with `opencv-python` and `numpy`. The simulator uses the webcam for as long as `webcam_tags.py` is running, so close that to get the driving robot back.

The simulator compiles only the TeamCode files that do not need the FTC SDK. If you add one, list it in both `desktop-sim/run-sim.ps1` and `desktop-sim/build.gradle.kts`, then reload the project in your editor.
