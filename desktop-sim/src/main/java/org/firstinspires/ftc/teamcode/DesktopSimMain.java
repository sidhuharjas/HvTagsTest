package org.firstinspires.ftc.teamcode;

import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpHandler;
import com.sun.net.httpserver.HttpServer;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

/**
 * Runs the dashboard on a laptop, no robot needed. The page is the same one the robot serves.
 *
 * <p>With webcam_tags.py running it uses your webcam. Otherwise {@link RelocDemo} drives a pretend
 * robot around the hive.
 *
 * <p>Start it from Android Studio, or with {@code powershell -File desktop-sim/run-sim.ps1}.
 */
public class DesktopSimMain {

    public static final int DASHBOARD_PORT = AprilTagDashboardServer.PORT;
    public static final int INGEST_PORT = 8081;

    private static final AprilTagConfig config = new AprilTagConfig();
    private static final RelocDemo reloc = new RelocDemo();
    private static volatile String ingestPayload;
    private static volatile long ingestAtMs;
    private static volatile String latestState = "{}";
    private static String lastMode = "synthetic";

    public static void main(String[] args) throws Exception {
        startIngestServer();
        startRelocKeys();
        AprilTagDashboardServer server = new AprilTagDashboardServer(new AprilTagDashboardServer.Backend() {
            @Override
            public String snapshotJson() {
                return latestState;
            }

            @Override
            public void applyConfig(String jsonBody) {
                if (jsonBody != null && jsonBody.contains("relocDrag")) {
                    try {
                        JSONObject o = new JSONObject(jsonBody);
                        if (o.has("relocDrag")) {
                            JSONArray p = o.getJSONArray("relocDrag");
                            reloc.dragTo(p.getDouble(0), p.getDouble(1));
                        }
                    } catch (Exception ignored) {
                        // a half sent drag, the next one is on its way
                    }
                    return;
                }
                config.applyJson(jsonBody);
            }
        });

        System.out.println("AprilTag desktop simulator");
        System.out.println("  dashboard:  http://localhost:" + server.port());
        System.out.println("  ingest:     http://localhost:" + INGEST_PORT + "/sim/detections");
        System.out.println("  webcam:     python desktop-sim/webcam_tags.py   (laptop camera = robot camera)");
        System.out.println("  reloc:      w a s d bump, q e twist, r restart, p random bumps, c re-measure height");
        System.out.println("  stopping:   Ctrl+C");

        long last = System.nanoTime();
        while (true) {
            long nowNanos = System.nanoTime();
            double loopMs = (nowNanos - last) / 1_000_000.0;
            last = nowNanos;
            latestState = buildState(loopMs);
            long sleep = 33 - (System.nanoTime() - nowNanos) / 1_000_000;
            if (sleep > 0) {
                Thread.sleep(sleep);
            }
        }
    }

    /* ---------------- relocalizer keys ---------------- */

    /** Keys from the Run console. Android Studio only sends them after you click the console. */
    private static void startRelocKeys() {
        Thread keys = new Thread(() -> {
            try {
                java.io.InputStream in = System.in;
                int c;
                while ((c = in.read()) != -1) {
                    reloc.key((char) c);
                }
            } catch (IOException ignored) {
                // no console, no keys
            }
        }, "reloc-keys");
        keys.setDaemon(true);
        keys.start();
    }

    /* ---------------- webcam ingest (:8081) ---------------- */

    private static void startIngestServer() throws IOException {
        HttpServer ingest = HttpServer.create(new InetSocketAddress(INGEST_PORT), 0);
        ingest.createContext("/sim/detections", new HttpHandler() {
            @Override
            public void handle(HttpExchange exchange) throws IOException {
                try {
                    if ("POST".equals(exchange.getRequestMethod())) {
                        ingestPayload = readBody(exchange.getRequestBody());
                        ingestAtMs = System.currentTimeMillis();
                        respond(exchange, 200, "{\"ok\":true}");
                    } else {
                        respond(exchange, 200, "{\"ok\":true,\"hint\":\"POST detections here\"}");
                    }
                } catch (Exception e) {
                    respond(exchange, 500, "{\"ok\":false}");
                } finally {
                    exchange.close();
                }
            }
        });
        // webcam_tags.py reads this so the sliders reach the real camera.
        ingest.createContext("/sim/config", new HttpHandler() {
            @Override
            public void handle(HttpExchange exchange) throws IOException {
                try {
                    respond(exchange, 200, config.toJson());
                } finally {
                    exchange.close();
                }
            }
        });
        ingest.setExecutor(java.util.concurrent.Executors.newSingleThreadExecutor());
        ingest.start();
    }

    /* ---------------- state JSON ---------------- */

    private static String buildState(double loopMs) {
        boolean webcamLive = ingestPayload != null && System.currentTimeMillis() - ingestAtMs < 750;
        if (webcamLive) {
            lastMode = "webcam";
        } else if (!"synthetic".equals(lastMode)) {
            lastMode = "synthetic"; // webcam went quiet - fall back so the page is never empty
        }

        StringBuilder sb = new StringBuilder(4096);
        sb.append('{');
        AprilTagConfig.field(sb, "camState", webcamLive ? "STREAMING (webcam)" : "STREAMING (synthetic)").append(',');
        AprilTagConfig.field(sb, "fps", 30.0, 1).append(',');
        AprilTagConfig.field(sb, "loopMs", loopMs, 1).append(',');
        AprilTagConfig.field(sb, "ip", "localhost").append(',');
        // webcam_tags.py has its own video server.
        AprilTagConfig.field(sb, "streamUrl", "http://localhost:8090/stream.mjpg").append(',');
        AprilTagConfig.field(sb, "expMinUs", 5000.0).append(',');
        AprilTagConfig.field(sb, "expMaxUs", 1000000.0).append(',');
        AprilTagConfig.field(sb, "gainMin", 0.0).append(',');
        AprilTagConfig.field(sb, "gainMax", 255.0).append(',');
        sb.append("\"config\":").append(config.toJson()).append(',');
        JSONArray dets = webcamLive ? parseIngest() : reloc.drive();
        if (webcamLive) {
            reloc.webcam(dets, ingestAtMs);
        }
        sb.append("\"reloc\":").append(reloc.stateJson()).append(',');
        JSONArray shown = new JSONArray();
        JSONObject target = null;
        JSONObject nearest = null;
        double nearestRange = Double.MAX_VALUE;
        double bestRange = Double.MAX_VALUE;

        for (int i = 0; i < dets.length(); i++) {
            JSONObject d = dets.getJSONObject(i);
            boolean scorable = isScorable(d);
            d.put("scorable", scorable);

            // The nearest cell counts even if it is not scorable, since a tipped one never is.
            double rangeNow = d.optDouble("range", Double.MAX_VALUE);
            if (rangeNow < nearestRange) {
                nearestRange = rangeNow;
                nearest = d;
            }

            shown.put(d);
            if (scorable && rangeNow < bestRange) {
                bestRange = rangeNow;
                target = d;
            }
        }

        sb.append("\"target\":").append(target == null ? "null" : target.toString()).append(',');
        AprilTagConfig.field(sb, "targetWhy",
                target == null ? noTargetWhy(dets, nearest) : "").append(',');
        double hivePitch = Double.NaN;
        boolean isTipped = false;
        if (nearest != null) {
            hivePitch = nearest.optDouble("pitch", Double.NaN);
            isTipped = AprilTagConfig.isTipped(hivePitch, config.hiveBaselinePitchDeg,
                    config.hiveTippedThresholdDeg);
        }
        sb.append("\"hive\":{");
        AprilTagConfig.field(sb, "isTipped", isTipped).append(',');
        AprilTagConfig.field(sb, "pitch", hivePitch, 1).append(',');
        AprilTagConfig.field(sb, "baselinePitchDeg", config.hiveBaselinePitchDeg, 1).append(',');
        AprilTagConfig.field(sb, "thresholdDeg", config.hiveTippedThresholdDeg, 1).append(',');
        AprilTagConfig.field(sb, "visible", nearest != null);
        sb.append("},");

        sb.append("\"detections\":").append(shown.toString());
        sb.append('}');
        return sb.toString();
    }

    /** Same wording as AprilTagTargeting. */
    private static String noTargetWhy(JSONArray dets, JSONObject nearest) {
        if (dets == null || dets.length() == 0 || nearest == null) {
            return "no tags in view";
        }
        String name = nearest.optString("name", "");
        if (name.isEmpty() || "null".equals(name)) {
            name = "tag " + nearest.optInt("id", -1);
        }
        double roll = nearest.optDouble("roll", 0);
        if (Math.abs(roll) > config.maxRollDeg) {
            return String.format(Locale.US, "%s: roll %.0f deg is past the %.0f deg limit - "
                    + "the cell looks upside down", name, roll, config.maxRollDeg);
        }
        if ("cluster".equals(nearest.optString("kind", "single"))) {
            int percent = nearest.optInt("percent", 100);
            if (percent < config.minClusterPercent) {
                return String.format(Locale.US, "%s: %d%% of the cluster visible, min is %d%%",
                        name, percent, config.minClusterPercent);
            }
            if (!allianceOk(name)) {
                return name + ": " + allianceMismatch(name);
            }
        } else {
            double margin = nearest.optDouble("margin", 100);
            if (margin < config.minDecisionMargin) {
                return String.format(Locale.US, "%s: decision margin %.0f, min is %.0f",
                        name, margin, config.minDecisionMargin);
            }
            if (!allianceOk(name)) {
                return name + ": " + allianceMismatch(name);
            }
        }
        return name + ": nothing scorable, and no rule explains it - report this";
    }

    private static String allianceMismatch(String name) {
        char hint = Character.toUpperCase(name.charAt(0));
        return config.alliance.toLowerCase(Locale.US) + " alliance filter, this one is "
                + (hint == 'R' ? "red" : "blue");
    }

    /** Same rules as AprilTagTargeting. */
    private static boolean isScorable(JSONObject d) {
        double roll = d.optDouble("roll", 0);
        if (Math.abs(roll) > config.maxRollDeg) {
            return false;
        }
        String kind = d.optString("kind", "single");
        String name = d.optString("name", "");
        int percent = d.optInt("percent", 100);
        double margin = d.optDouble("margin", 100);
        if ("cluster".equals(kind)) {
            if (percent < config.minClusterPercent) {
                return false;
            }
            return allianceOk(name);
        }
        return margin >= config.minDecisionMargin && allianceOk(name);
    }

    private static boolean allianceOk(String name) {
        if ("ANY".equals(config.alliance) || name == null || name.isEmpty()) {
            return true;
        }
        char hint = Character.toUpperCase(name.charAt(0));
        if (hint != 'R' && hint != 'B') {
            return true;
        }
        return hint == config.alliance.charAt(0);
    }

    private static JSONArray parseIngest() {
        try {
            JSONObject wrapper = new JSONObject(ingestPayload);
            return wrapper.optJSONArray("detections");
        } catch (Exception e) {
            return new JSONArray();
        }
    }

    private static String readBody(InputStream in) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream(2048);
        byte[] buf = new byte[1024];
        int n;
        while ((n = in.read(buf)) > 0) {
            out.write(buf, 0, n);
        }
        return new String(out.toByteArray(), StandardCharsets.UTF_8);
    }

    private static void respond(HttpExchange exchange, int code, String body) throws IOException {
        byte[] bytes = body.getBytes(StandardCharsets.UTF_8);
        exchange.getResponseHeaders().set("Content-Type", "application/json; charset=utf-8");
        exchange.sendResponseHeaders(code, bytes.length);
        OutputStream os = exchange.getResponseBody();
        os.write(bytes);
        os.flush();
    }
}
