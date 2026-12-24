package org.firstinspires.ftc.teamcode;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Drives a pretend robot around the hive with bad odometry and a realistic camera, and checks
 * that the relocalizer knows where the robot really is.
 */
class HiveRelocalizerTest {

    private static final HiveRelocalizer.Mount MOUNT = new HiveRelocalizer.Mount(6, 2, 10, 0, 30);
    private static final double LATENCY = 0.06;

    /** The robot, its lying odometry, and a camera that is a little off in every way. */
    private static final class World {
        final Random rng;
        final HiveRelocalizer reloc;
        boolean redUp = true;       // audience side cell of each hive
        boolean blueUp = false;
        double t, x, y, h;          // truth
        double ox, oy, oh;          // odometry
        double odoScale = 1.03;
        double noise = 1;
        boolean cameraOn = true;
        /** Limits what the camera reports, so one tag can be tested alone. */
        int onlyId = -1;
        private double nextFrame;
        private final List<double[]> waiting = new ArrayList<>();
        private final List<List<HiveRelocalizer.Sighting>> frames = new ArrayList<>();

        World(long seed, HiveRelocalizer.Odometry source, double x, double y, double hDeg) {
            rng = new Random(seed);
            reloc = new HiveRelocalizer(MOUNT, source);
            this.x = x;
            this.y = y;
            this.h = Math.toRadians(hDeg);
            // Odometry woke up with no idea where it is.
            ox = 40;
            oy = -7;
            oh = 1.1;
        }

        long nanos(double seconds) {
            return 5_000_000_000L + (long) (seconds * 1e9);
        }

        /** Drive for a while: field velocity in in/s, turn rate in rad/s. */
        void drive(double seconds, double vx, double vy, double w) {
            double dt = 0.01;
            for (int i = 0; i < Math.round(seconds / dt); i++) {
                t += dt;
                double turn = oh - h;
                double dx = vx * dt;
                double dy = vy * dt;
                x += dx;
                y += dy;
                h += w * dt;
                ox += odoScale * (dx * Math.cos(turn) - dy * Math.sin(turn));
                oy += odoScale * (dx * Math.sin(turn) + dy * Math.cos(turn));
                oh += w * dt * 1.002;
                boolean full = reloc != null && sourceIsFull;
                reloc.odometry(nanos(t), full ? ox : 0, full ? oy : 0, oh);
                if (cameraOn && t >= nextFrame) {
                    nextFrame = t + 1 / 30.0;
                    waiting.add(new double[] {t});
                    frames.add(photo());
                }
                while (!waiting.isEmpty() && waiting.get(0)[0] + LATENCY <= t) {
                    reloc.see(nanos(waiting.remove(0)[0]), frames.remove(0));
                }
            }
        }

        boolean sourceIsFull = true;

        List<HiveRelocalizer.Sighting> photo() {
            List<HiveRelocalizer.Sighting> out = new ArrayList<>();
            double pitch = Math.toRadians(30 + 0.5 * noise);
            for (int id = HiveField.FIRST_ID; id <= HiveField.LAST_ID; id++) {
                if (onlyId >= 0 && id != onlyId) {
                    continue;
                }
                boolean up = (HiveField.isRed(id) ? redUp : blueUp) == HiveField.isAudienceSide(id);
                double[] tag = HiveField.tag(id, up);
                double[] n = HiveField.facing(id, up);
                double cx = x + 6 * Math.cos(h) - 2 * Math.sin(h);
                double cy = y + 6 * Math.sin(h) + 2 * Math.cos(h);
                double dx = tag[0] - cx;
                double dy = tag[1] - cy;
                double dz = tag[2] - 10;
                double range = Math.sqrt(dx * dx + dy * dy + dz * dz);
                double ahead = dx * Math.cos(h) + dy * Math.sin(h);
                double left = -dx * Math.sin(h) + dy * Math.cos(h);
                double f = ahead * Math.cos(pitch) + dz * Math.sin(pitch);
                double u = -ahead * Math.sin(pitch) + dz * Math.cos(pitch);
                double facing = -(dx * n[0] + dy * n[1] + dz * n[2]) / range;
                if (f <= 0 || facing < 0.3 || range > 110
                        || Math.abs(left / f) > Math.tan(Math.toRadians(32))
                        || Math.abs(u / f) > Math.tan(Math.toRadians(20))) {
                    continue;
                }
                double pixel = Math.toRadians(0.1) * noise;
                double b = left / f + pixel * rng.nextGaussian();
                double e = u / f + pixel * rng.nextGaussian();
                double r = range * (1 + 0.015 * noise + 0.008 * noise * rng.nextGaussian());
                double fwd = r / Math.sqrt(1 + b * b + e * e);
                out.add(new HiveRelocalizer.Sighting(id, fwd, fwd * b, fwd * e));
            }
            return out;
        }

        double error() {
            double[] p = reloc.pose();
            assertNotNull(p, "not located: " + reloc.status());
            return Math.hypot(p[0] - x, p[1] - y);
        }

        double headingError() {
            double d = reloc.pose()[2] - h;
            return Math.abs(Math.toDegrees(Math.atan2(Math.sin(d), Math.cos(d))));
        }
    }

    private static World world(long seed, double x, double y, double hDeg) {
        return new World(seed, HiveRelocalizer.Odometry.FULL, x, y, hDeg);
    }

    @Test
    void theMapMatchesTheHiveItWasMeasuredFrom() {
        // Both resting spots swing about the pivot the manual puts 43.95 in above the tiles.
        for (int id = HiveField.FIRST_ID; id <= HiveField.LAST_ID; id++) {
            double[] up = HiveField.tag(id, true);
            double[] down = HiveField.tag(id, false);
            assertEquals(Math.hypot(up[0], up[2] - 43.95),
                    Math.hypot(down[0], down[2] - 43.95), 0.05);
            assertEquals(up[1], down[1], 1e-9, "tipping does not move a tag sideways");
        }
        // Figure 9-17, left to right as the audience sees it.
        int[][] rows = {{33, 32, 31, 30, 45, 44, 43, 42}, {34, 35, 36, 37, 38, 39, 40, 41}};
        for (int[] row : rows) {
            for (int i = 1; i < row.length; i++) {
                assertTrue(HiveField.tag(row[i - 1], true)[1] < HiveField.tag(row[i], true)[1]);
            }
        }
        assertTrue(HiveField.tag(34, true)[0] > 0, "34-41 are on the audience side");
        assertTrue(HiveField.tag(30, true)[0] < 0);
    }

    @Test
    void findsTheRobotFromNothingAnywhereAroundTheHive() {
        int placed = 0;
        for (int deg = 0; deg < 360; deg += 15) {
            for (int r = 40; r <= 70; r += 10) {
                double a = Math.toRadians(deg);
                World w = world(deg * 100 + r, r * Math.cos(a), r * Math.sin(a), deg + 180);
                w.drive(1.0, 0, 0, 0);
                if (w.reloc.pose() == null) {
                    continue;   // side on to the hive, no tags to see
                }
                placed++;
                assertTrue(w.error() < 4, "at " + deg + " deg, " + r + " in: off by " + w.error());
                assertTrue(w.headingError() < 5, "at " + deg + " deg, " + r + " in: heading off by "
                        + w.headingError());
            }
        }
        assertTrue(placed > 30, "only placed from " + placed + " spots");
    }

    @Test
    void staysOnWhileDrivingFast() {
        World w = world(1, 60, -40, 160);
        w.drive(0.5, 0, 0, 0);
        double worst = 0;
        for (int lap = 0; lap < 4; lap++) {
            for (int dir = 1; dir >= -1; dir -= 2) {
                for (int i = 0; i < 16; i++) {
                    w.drive(0.1, 0, 50 * dir, 0.3 * dir);
                    worst = Math.max(worst, w.error());
                }
            }
        }
        assertTrue(worst < 3.5, "worst error at 50 in/s was " + worst);
    }

    @Test
    void lookingAtTheTagsUndoesDrift() {
        World w = world(2, 55, -13, 180);
        w.drive(1, 0, 0, 0);
        w.cameraOn = false;
        w.odoScale = 1.10;
        w.drive(1, 0, -50, 0);
        w.drive(1, 0, 50, 0);
        w.drive(2, 0, 40, 0.43);     // ends up beside the hive, turned to look back at it
        double drifted = w.error();
        assertTrue(drifted > 5, "the test needs real drift, got " + drifted);
        w.odoScale = 1.0;
        w.cameraOn = true;
        w.drive(1, 0, -10, 0);
        assertTrue(w.error() < 3, "still off by " + w.error());
        assertTrue(w.reloc.corrections() >= 1);
        assertTrue(w.reloc.lastCorrection() > 4);
    }

    @Test
    void recoversFromBeingShoved() {
        World w = world(3, 55, -13, 180);
        w.drive(1, 0, 0, 0);
        w.x += 14;      // a hit the wheels never felt
        w.y += 10;
        w.drive(1, 0, 0, 0);
        assertTrue(w.error() < 3, "still off by " + w.error());
    }

    @Test
    void oneTagIsEnoughOnceItKnowsWhereItIs() {
        World w = world(4, 55, -13, 180);
        w.drive(1, 0, 0, 0);
        w.onlyId = 36;
        w.ox += 5;      // a small slip
        w.drive(2, 0, 10, 0);
        assertTrue(w.error() < 3, "off by " + w.error());

        World fresh = world(4, 55, -13, 180);
        fresh.onlyId = 36;
        fresh.drive(1, 0, 0, 0);
        assertNull(fresh.reloc.pose(), "one tag cannot tell heading, so it must not guess");
    }

    @Test
    void aTippingHiveDoesNotMoveTheRobot() {
        World w = world(5, 55, -5, 180);
        w.drive(1, 0, 0, 0);
        double worst = 0;
        for (int i = 0; i < 6; i++) {
            w.redUp = !w.redUp;
            w.blueUp = !w.blueUp;
            for (int j = 0; j < 10; j++) {
                w.drive(0.1, 0, 0, 0);
                worst = Math.max(worst, w.error());
            }
        }
        assertTrue(worst < 3, "a tip moved the pose by " + worst);
    }

    @Test
    void takeFixHandsTheFollowerATruePose() {
        World w = world(6, 58, 10, 185);
        w.drive(1, 0, 0, 0);
        double[] fix = w.reloc.takeFix(1.0);
        assertNotNull(fix, "the first fix is always worth taking");
        w.ox = fix[0];      // follower.setPose(fix)
        w.oy = fix[1];
        w.oh = fix[2];
        assertNull(w.reloc.takeFix(1.0), "nothing left to fix straight afterwards");
        double worst = 0;
        for (int i = 0; i < 30; i++) {
            w.drive(0.1, 0, i < 15 ? -30 : 30, 0);
            worst = Math.max(worst, w.error());
            double[] again = w.reloc.takeFix(1.0);
            if (again != null) {
                w.ox = again[0];
                w.oy = again[1];
                w.oh = again[2];
            }
            assertTrue(Math.hypot(w.ox - w.x, w.oy - w.y) < 3.5, "the follower itself is off");
        }
        assertTrue(worst < 3, "off by " + worst);
    }

    @Test
    void worksWithOnlyAGyro() {
        World w = new World(7, HiveRelocalizer.Odometry.HEADING_ONLY, 60, -30, 165);
        w.sourceIsFull = false;
        w.drive(1, 0, 0, 0);
        double worst = 0;
        for (int i = 0; i < 20; i++) {
            w.drive(0.1, 0, 30, 0.2);
            worst = Math.max(worst, w.error());
        }
        assertTrue(worst < 7, "off by " + worst + " while moving");
        w.drive(0.5, 0, 0, 0);
        assertTrue(w.error() < 4, "off by " + w.error() + " once stopped");
    }

    @Test
    void aBadMountIsExplainedInsteadOfTrusted() {
        World w = world(8, 55, -13, 180);
        HiveRelocalizer zeros = new HiveRelocalizer(new HiveRelocalizer.Mount(0, 0, 10, 0, 0),
                HiveRelocalizer.Odometry.FULL);
        zeros.odometry(1, 0, 0, 0);
        assertFalse(zeros.see(1, w.photo()));
        assertNull(zeros.pose());
        assertTrue(zeros.status().contains("camera mount"), zeros.status());
        assertTrue(zeros.status().matches(".*or (29|3[0-2]) would fit.*"), zeros.status());
    }

    @Test
    void junkIsIgnored() {
        HiveRelocalizer r = new HiveRelocalizer(MOUNT, HiveRelocalizer.Odometry.FULL);
        assertFalse(r.see(1, new ArrayList<>()), "no odometry yet");
        r.odometry(1, 0, 0, 0);
        List<HiveRelocalizer.Sighting> junk = new ArrayList<>();
        junk.add(new HiveRelocalizer.Sighting(34, Double.NaN, 0, 0));
        junk.add(new HiveRelocalizer.Sighting(35, 0, 0, 0));
        junk.add(new HiveRelocalizer.Sighting(4, 40, 0, 0));
        junk.add(new HiveRelocalizer.Sighting(36, -40, 0, 0));
        assertFalse(r.see(2, junk));
        assertNull(r.pose());
        assertNull(r.takeFix(1));
    }

    @Test
    void holdsUpOverManyRandomDrives() {
        List<Double> errors = new ArrayList<>();
        List<Double> headings = new ArrayList<>();
        for (int seed = 0; seed < 60; seed++) {
            Random r = new Random(seed);
            double side = r.nextBoolean() ? 1 : -1;
            World w = world(seed, side * (45 + 20 * r.nextDouble()), 40 * r.nextDouble() - 20,
                    side > 0 ? 180 : 0);
            w.redUp = r.nextBoolean();
            w.blueUp = !w.redUp;
            w.drive(1, 0, 0, 0);
            if (w.reloc.pose() == null) {
                continue;
            }
            for (int i = 0; i < 40; i++) {
                double vy = 40 * Math.sin(i * 0.4 + seed);
                w.drive(0.1, 10 * Math.cos(i * 0.5), vy, 0.3 * Math.cos(i * 0.3));
                errors.add(w.error());
                headings.add(w.headingError());
            }
        }
        Collections.sort(errors);
        Collections.sort(headings);
        double p50 = errors.get(errors.size() / 2);
        double p95 = errors.get(errors.size() * 95 / 100);
        double h95 = headings.get(headings.size() * 95 / 100);
        System.out.printf("random drives: %d samples, median %.2f in, 95%% %.2f in, worst %.2f in, "
                        + "heading 95%% %.2f deg%n", errors.size(), p50, p95,
                errors.get(errors.size() - 1), h95);
        assertTrue(errors.size() > 1500, "too few drives saw the hive: " + errors.size());
        assertTrue(p50 < 1.8, "median error " + p50);
        assertTrue(p95 < 3.5, "95% error " + p95);
        assertTrue(h95 < 3, "95% heading error " + h95);
    }
}
