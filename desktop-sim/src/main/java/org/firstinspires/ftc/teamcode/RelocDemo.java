package org.firstinspires.ftc.teamcode;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Shows the relocalizer working without a robot.
 *
 * <p>With no webcam it drives a pretend robot around the hive. Its odometry starts out clueless,
 * drifts, and gets bumped now and then. The robot looks away and back again, and every look at the
 * tags puts it right.
 *
 * <p>With a webcam the camera is real: hold up a printed hive sticker and move the camera around
 * it. There is no odometry then, so the position is all vision.
 *
 * <p>Keys, after clicking the Run console: W/A/S/D bump the odometry, Q/E twist it, R start over,
 * P stop and start the random bumps, C measure the height of the sticker again.
 */
public final class RelocDemo {

    private static final double FPS = 30;
    private static final double LATENCY = 0.05;
    private static final double CAM_FORWARD = 6;
    private static final double CAM_UP = 10;
    private static final double CAM_PITCH_DEG = 32;
    private static final double BUMP_IN = 8;

    private final Random rng = new Random();
    private HiveRelocalizer reloc;
    private boolean webcam;
    private boolean bumps = true;

    // The pretend robot, and what its odometry believes.
    private double time;
    private double x;
    private double y;
    private double heading;
    private double odoX;
    private double odoY;
    private double odoHeading;
    private double nextBump;
    private long lastTick;
    private final List<long[]> pendingAt = new ArrayList<>();
    private final List<List<HiveRelocalizer.Sighting>> pending = new ArrayList<>();
    private JSONArray inView = new JSONArray();

    private boolean measured;
    private String lastPrinted = "";

    public RelocDemo() {
        restart(false);
    }

    /** Advance the pretend robot. Returns the tags its camera sees, for the detections table. */
    public synchronized JSONArray drive() {
        if (webcam) {
            restart(false);
        }
        long now = System.nanoTime();
        double dt = lastTick == 0 ? 1 / FPS : Math.min(0.1, (now - lastTick) / 1e9);
        lastTick = now;
        time += dt;

        double oldX = x;
        double oldY = y;
        double oldHeading = heading;
        place();
        double turn = odoHeading - oldHeading;
        double dx = 1.04 * (x - oldX);      // pods that read 4% long
        double dy = 1.04 * (y - oldY);
        odoX += dx * Math.cos(turn) - dy * Math.sin(turn);
        odoY += dx * Math.sin(turn) + dy * Math.cos(turn);
        odoHeading += heading - oldHeading;
        if (bumps && time > nextBump) {
            nextBump = time + 11;
            double way = rng.nextDouble() * 2 * Math.PI;
            bump(BUMP_IN * Math.cos(way), BUMP_IN * Math.sin(way), 0);
        }

        reloc.odometry(now, odoX, odoY, odoHeading);
        pendingAt.add(new long[] {now});
        pending.add(photo());
        while (!pendingAt.isEmpty() && now - pendingAt.get(0)[0] > LATENCY * 1e9) {
            reloc.see(pendingAt.remove(0)[0], pending.remove(0));
        }
        report();
        return inView;
    }

    /** Use what a real webcam saw. The stamp has to change only when there is a new frame. */
    public synchronized void webcam(JSONArray detections, long frameMs) {
        if (!webcam) {
            restart(true);
        }
        List<HiveRelocalizer.Sighting> seen = new ArrayList<>();
        for (int i = 0; detections != null && i < detections.length(); i++) {
            JSONObject d = detections.optJSONObject(i);
            if (d == null || !HiveField.isHiveTag(d.optInt("id", -1))) {
                continue;
            }
            // webcam_tags.py axes: x right, y up, z forward.
            seen.add(new HiveRelocalizer.Sighting(d.optInt("id"), d.optDouble("z"),
                    -d.optDouble("x"), d.optDouble("y")));
        }
        if (!measured && seen.size() >= 2) {
            // On a desk the sticker is not at hive height, so pretend the camera is as far below
            // it as it would be on the field.
            double up = 0;
            for (HiveRelocalizer.Sighting s : seen) {
                up += s.up / seen.size();
            }
            reloc = new HiveRelocalizer(new HiveRelocalizer.Mount(0, 0,
                    HiveField.tag(seen.get(0).id, true)[2] - up, 0, 0),
                    HiveRelocalizer.Odometry.NONE);
            measured = true;
        }
        long nanos = frameMs * 1_000_000L;
        reloc.odometry(nanos, 0, 0, 0);
        reloc.see(nanos, seen);
        report();
    }

    public synchronized void key(char raw) {
        switch (Character.toLowerCase(raw)) {
            case 'w': bump(-BUMP_IN, 0, 0); break;
            case 's': bump(BUMP_IN, 0, 0); break;
            case 'a': bump(0, -BUMP_IN, 0); break;
            case 'd': bump(0, BUMP_IN, 0); break;
            case 'q': bump(0, 0, Math.toRadians(5)); break;
            case 'e': bump(0, 0, Math.toRadians(-5)); break;
            case 'c': measured = false; break;
            case 'r': restart(webcam); break;
            case 'p':
                bumps = !bumps;
                System.out.println("[reloc] random bumps " + (bumps ? "on" : "off"));
                break;
            default: break;
        }
    }

    /** Dragging the robot on the map moves where it thinks it is, not where it really is. */
    public synchronized void dragTo(double toX, double toY) {
        double[] p = reloc.pose();
        if (p != null && !webcam && Double.isFinite(toX) && Double.isFinite(toY)) {
            bump(toX - p[0], toY - p[1], 0);
        }
    }

    public synchronized String stateJson() {
        double[] p = reloc.pose();
        double[] seen = reloc.lastVision();
        JSONArray tags = new JSONArray();
        for (double[] t : reloc.tagsInUse()) {
            tags.put(new JSONObject().put("id", (int) t[0]).put("x", t[1]).put("y", t[2])
                    .put("z", t[3]));
        }
        String msg = reloc.status();
        if (p != null && !webcam) {
            msg += String.format(Locale.US, " - really off by %.1f in",
                    Math.hypot(p[0] - x, p[1] - y));
        }
        return new JSONObject()
                .put("located", p != null)
                .put("draggable", !webcam)
                .put("x", p == null ? 0 : p[0])
                .put("y", p == null ? 0 : p[1])
                .put("heading", p == null ? 0 : Math.toDegrees(p[2]))
                .put("fixes", reloc.corrections())
                .put("lastErr", reloc.lastCorrection())
                .put("msg", msg)
                .put("origin", new JSONObject().put("x", 0).put("y", 0))
                .put("vision", new JSONObject().put("has", seen != null)
                        .put("x", seen == null ? 0 : seen[0]).put("y", seen == null ? 0 : seen[1]))
                .put("tags", tags)
                .toString();
    }

    private void restart(boolean useWebcam) {
        webcam = useWebcam;
        measured = false;
        pending.clear();
        pendingAt.clear();
        inView = new JSONArray();
        lastTick = 0;
        nextBump = time + 11;
        place();
        odoX = 0;
        odoY = 0;
        odoHeading = 0;
        reloc = new HiveRelocalizer(
                new HiveRelocalizer.Mount(CAM_FORWARD, 0, CAM_UP, 0, CAM_PITCH_DEG),
                useWebcam ? HiveRelocalizer.Odometry.NONE : HiveRelocalizer.Odometry.FULL);
    }

    /** A lap around the hive every 16 s, glancing away from it and back. */
    private void place() {
        double a = 2 * Math.PI * time / 16;
        x = 55 * Math.cos(a);
        y = 50 * Math.sin(a);
        heading = a + Math.PI + 1.1 * Math.max(0, Math.sin(2 * Math.PI * time / 6));
    }

    private void bump(double fieldX, double fieldY, double twist) {
        double turn = odoHeading - heading;
        odoX += fieldX * Math.cos(turn) - fieldY * Math.sin(turn);
        odoY += fieldX * Math.sin(turn) + fieldY * Math.cos(turn);
        odoHeading += twist;
    }

    private List<HiveRelocalizer.Sighting> photo() {
        List<HiveRelocalizer.Sighting> out = new ArrayList<>();
        inView = new JSONArray();
        boolean redUp = (long) (time / 9) % 2 == 0;
        double pitch = Math.toRadians(CAM_PITCH_DEG);
        for (int id = HiveField.FIRST_ID; id <= HiveField.LAST_ID; id++) {
            boolean up = (HiveField.isRed(id) == redUp) == HiveField.isAudienceSide(id);
            double[] tag = HiveField.tag(id, up);
            double[] n = HiveField.facing(id, up);
            double dx = tag[0] - x - CAM_FORWARD * Math.cos(heading);
            double dy = tag[1] - y - CAM_FORWARD * Math.sin(heading);
            double dz = tag[2] - CAM_UP;
            double ahead = dx * Math.cos(heading) + dy * Math.sin(heading);
            double left = -dx * Math.sin(heading) + dy * Math.cos(heading);
            double forward = ahead * Math.cos(pitch) + dz * Math.sin(pitch);
            double rise = -ahead * Math.sin(pitch) + dz * Math.cos(pitch);
            double range = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double facing = -(dx * n[0] + dy * n[1] + dz * n[2]) / range;
            if (forward <= 0 || facing < 0.3 || Math.abs(left / forward) > 0.64
                    || Math.abs(rise / forward) > 0.42) {
                continue;
            }
            double scale = 1 + 0.01 * rng.nextGaussian();
            HiveRelocalizer.Sighting s = new HiveRelocalizer.Sighting(id, forward * scale,
                    left * scale + 0.1 * rng.nextGaussian(),
                    rise * scale + 0.1 * rng.nextGaussian());
            out.add(s);
            // A tag whose top edge points away from the camera shows up the wrong way round.
            boolean flipped = (HiveField.isAudienceSide(id) ? 1 : -1) * dx > 0;
            inView.put(row(s, up, flipped ? 180 : 0));
        }
        return out;
    }

    private static JSONObject row(HiveRelocalizer.Sighting s, boolean cellUp, double roll) {
        String name = (HiveField.isRed(s.id) ? "RED " : "BLUE ")
                + (HiveField.isAudienceSide(s.id) ? "AUDIENCE " : "SCORING ")
                + ((s.id - HiveField.FIRST_ID) % 4 + 1);
        double bearing = Math.toDegrees(Math.atan2(s.left, s.forward));
        double elevation = Math.toDegrees(Math.atan2(s.up, s.forward));
        return new JSONObject().put("kind", "single").put("name", name).put("id", s.id)
                .put("ids", new JSONArray().put(s.id)).put("meta", true).put("percent", 100)
                .put("margin", 80).put("hamming", 0)
                .put("range", tenth(s.range())).put("bearing", tenth(bearing))
                .put("elevation", tenth(elevation)).put("x", tenth(-s.left))
                .put("y", tenth(s.forward)).put("z", tenth(s.up))
                .put("pitch", cellUp ? 0 : 60).put("roll", roll).put("yaw", tenth(bearing));
    }

    private static double tenth(double v) {
        return Math.round(v * 10) / 10.0;
    }

    private void report() {
        String status = reloc.status();
        if (!status.equals(lastPrinted) && !status.startsWith("tags say")) {
            lastPrinted = status;
            System.out.println("[reloc] " + status);
        }
    }
}
