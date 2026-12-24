<div align="center">

**[Read the docs](https://hivevision.dev/hivetags/setup/)** · **[Join the Discord](https://discord.gg/jfj54TUmPT)**

[![Docs](https://img.shields.io/badge/DOCS-setup%20guide-F2F2F2?style=for-the-badge&labelColor=222222)](https://hivevision.dev/hivetags/setup/)
[![Join the Discord](https://img.shields.io/badge/DISCORD-join%20the%20server-F2F2F2?style=for-the-badge&labelColor=222222&logo=discord&logoColor=white)](https://discord.gg/jfj54TUmPT)
[![License: MIT](https://img.shields.io/badge/LICENSE-MIT-F2F2F2?style=for-the-badge&labelColor=222222)](LICENSE)

</div>

---

## What is Hive Tags?

AprilTag detection for FTC that works with the camera you already have. Every tag in view is reported on its own, with range, bearing, elevation and roll, and the best scorable hive cell is picked using the [FTC AprilTag Clusters tech tip](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html) rules. A live dashboard lets you tune it without redeploying.

| Camera | How it works | Pick it if | Setup |
| --- | --- | --- | --- |
| **Limelight 3A** | The camera detects tags on its own processor | You already run a Limelight | [Guide](https://hivevision.dev/hivetags/setup/#limelight-3a) |
| **USB webcam** | Detection runs on the Control Hub through the FTC SDK | You want to start today | [Guide](https://hivevision.dev/hivetags/setup/#usb-webcam) |

> Running the [Hive Vision](https://github.com/hivevisionftc/Hive-Vision) neural network on your Limelight? A Limelight runs one pipeline at a time, so keep the Limelight on the neural network and use a USB webcam for Hive Tags.

## See it work

<table>
  <tr>
    <td align="center" valign="top"><img src="docs/media/limelight-demo.gif" width="400" alt="Limelight 3A dashboard tracking tag 39 as it moves away from the camera"></td>
    <td align="center" valign="top"><img src="docs/images/webcam-dashboard.png" width="400" alt="USB webcam dashboard with four hive cell tags boxed and labelled with id and range"></td>
  </tr>
  <tr>
    <td align="center" valign="top"><b>Limelight 3A</b><br>Live range on tag 39 as it moves away<br>By Vatsal Parwani (27883, Wilsobotics)</td>
    <td align="center" valign="top"><b>USB webcam</b><br>Every tag boxed with its id and range<br>By Luis Felipe (26456)</td>
  </tr>
</table>

[Full quality Limelight clip](docs/media/limelight-demo.mp4) · [More Limelight footage](https://drive.google.com/drive/folders/1GBGqtDjbzch_hZ7jRYGwzSHIXw4X-YXG)

## Get started

Everything lives in the [docs](https://hivevision.dev/hivetags/setup/).

- **New here?** Clone the repo, open `FtcRobotController/` in Android Studio and run the **AprilTag Dashboard** OpMode. Setup covers [Limelight](https://hivevision.dev/hivetags/setup/#limelight-3a) and [webcam](https://hivevision.dev/hivetags/setup/#usb-webcam).
- **Example OpModes:** [Dashboard](FtcRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/AprilTagDashboardOpMode.java) · [Telemetry only](FtcRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/AprilTagTelemetryOpMode.java)
- **Relocalize:** correct your odometry from the hive tags [while driving](https://hivevision.dev/hivetags/use-in-code/#relocalize-while-driving).
- **No robot?** Run the [desktop simulator](desktop-sim/run-sim.ps1) from your laptop.
- **Stuck?** See [troubleshooting](https://hivevision.dev/hivetags/troubleshooting/).

---

## The rules

A hive cell is scorable when its name starts with your alliance letter (`R` or `B`, or `ANY`) and its roll is within the roll limit, 90 degrees by default, which keeps upside-down cells out. Cluster percentage and decision margin filters are off until you turn them on. A tip check flags a cell whose pitch has moved more than 25 degrees from the upright baseline you calibrate.

Every setting is on the [dashboard](https://hivevision.dev/hivetags/dashboard/), including [targeting](https://hivevision.dev/hivetags/dashboard/#targeting-rules) and the [tip check](https://hivevision.dev/hivetags/dashboard/#hive-cell-tip-check). The [code calls](https://hivevision.dev/hivetags/use-in-code/) behind them have their own page.

## Team

Hive Tags was led and built by **[Harjas Sidhu](https://github.com/sidhuharjas)**, the founder and lead developer of Hive Vision. **[Vatsal Parwani](https://github.com/Vatsal-parwani)** (27883, Wilsobotics) refined the Limelight support. **[Luis Felipe](https://github.com/lipecm)** (26456) refined the webcam support and tested it.

Thanks to the people who tested it: Luis Felipe (26456), Vatsal Parwani (27883) and Davi Helano, who also helped shape the first design. Thanks to Suchit for the initial planning and ideas. The OpMode tests run on [SimLoop](https://github.com/Horizon-36596/simloop) by Horizon 36596.

## Community

Join the [Discord](https://discord.gg/jfj54TUmPT) to share robot tests and setup questions. Bugs and suggestions can go in a [GitHub issue](https://github.com/hivevisionftc/Hive-Tags/issues). Hive Tags is part of [Hive Vision](https://github.com/hivevisionftc/Hive-Vision), where the community and the neural network detector live. For code, see [development](docs/development.md).

## License

The AprilTag code is MIT, see [LICENSE](LICENSE). The bundled `FtcRobotController/` is the FIRST Tech Challenge SDK under its own BSD 3-Clause license, see `FtcRobotController/LICENSE`.

<br>

<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/hivevisionftc/Hive-Vision/main/assets/logo-white-transparent.png">
  <img src="https://raw.githubusercontent.com/hivevisionftc/Hive-Vision/main/logo.png" alt="Hive Vision logo" width="140">
</picture>

</div>
