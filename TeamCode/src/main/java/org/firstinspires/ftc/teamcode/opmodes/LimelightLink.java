// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/LimelightLink.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.lang.reflect.Field;
import java.net.ConnectException;
import java.net.HttpURLConnection;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.net.SocketTimeoutException;
import java.net.URL;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * The connection to the Limelight, shared by every turret program (OB TeleOp Consolidated, the Limelight
 * test TeleOps, Limelight Doctor and the autos through TagLockAndAutoRpm). This is not an OpMode.
 *
 * WHAT THE FTC SDK (10.2) REALLY DOES (read from its compiled code, not guessed):
 *   - Limelight3A polls http://ADDRESS:5807/results on its own thread. ADDRESS comes from the saved
 *     Robot Configuration (the address found when the Limelight was scanned). It is never looked up
 *     again: if the Limelight's address changed since the scan, the SDK polls an empty address forever,
 *     the robot stays connected, and getLatestResult() never has data. Every failed poll is ignored.
 *   - Each poll gives up after 100 ms (connect) + 100 ms (read). A busy Limelight that answers slower
 *     than that also gives no data.
 *   - getLatestResult() is null until the first good poll, then keeps the LAST result forever, even
 *     when the Limelight is unplugged. getStaleness() is the age of that result (Control Hub clock).
 *   - setPollRateHz() is ignored while polling. stop() shuts the polling thread down; start() makes a
 *     new one. pipelineSwitch() can wait 15 s for an answer, so it must never run on the loop thread.
 *
 * WHAT THIS CLASS DOES ABOUT IT (the program's loop never waits for the Limelight):
 *   - Finds the Limelight even if it isn't named "limelight" (any Limelight3A in the configuration).
 *   - Counts a result as data only if it is new (a new poll) and less than 250 ms old.
 *   - A background watchdog: restarts the SDK's polling if it stopped or gets no answers (backing off
 *     2, 4, 8, 15 s); after 4 s with no answer it looks for the Limelight at the configured address,
 *     at the address next to the Control Hub's own USB network address, and at 172.29.0-3.1, with
 *     longer time limits. If one answers, it reads the Limelight there itself ("direct" mode).
 *   - Asks for the AprilTag pipeline (in the background, at most every 5 s, 3 times in a row) when the
 *     data comes from another pipeline.
 *   - Says on the Driver Hub which of these it is: not in the configuration / not answering / answers
 *     but no results / wrong pipeline / data but no tags / tags in view.
 *   - Threads stop with stop(), when a new link is made, or 10 s after the program stops calling read().
 *
 * Use:
 *   LimelightLink link = LimelightLink.create(hardwareMap, "limelight", 0);   // INIT
 *   LLResult result = link.read();   // every loop, INIT included: null while there is no fresh data
 *   telemetry.addData("Limelight", link.statusText());
 *   link.stop();                     // at the end
 */
public class LimelightLink {

    // How often the SDK asks the Limelight for a new result (the SDK's default is 100)
    public static final int POLL_HZ = 50;

    // A result older than this means the Limelight has stopped sending data
    public static final long MAX_RESULT_AGE_MS = 250;

    // No data for this long counts as "the Limelight isn't connected" (isLost()): the shooting programs
    // then forget the last distance and go back to the default RPM, and the turret searches anyway.
    public static final double LOST_SEC = 2.0;

    // The address search and "direct" reading (see the class comment). They only start after 4 s with no
    // answer at all to the SDK's own polling, so they never touch a Limelight that works. false: only the
    // SDK's polling (still restarted when it stops answering) and the pipeline fix.
    public static final boolean SEARCH_OTHER_ADDRESSES = true;

    /** What the Limelight is doing, for status lines. */
    public enum State { NOT_CONFIGURED, NO_ANSWER, ANSWERS_NO_RESULTS, WRONG_PIPELINE, NO_TAGS, TAGS }

    // ---- watchdog settings ----
    private static final long WATCHDOG_PERIOD_MS = 200;
    private static final long NO_ANSWER_RESTART_MS = 2000;           // restart the SDK polling after this
    private static final long[] RESTART_BACKOFF_MS = { 2000, 4000, 8000, 15000 };
    private static final long PROBE_AFTER_MS = 4000;                 // then look for it at other addresses
    private static final long PROBE_EVERY_MS = 10000;
    private static final int PROBE_TIMEOUT_MS = 300;
    private static final int MAX_PROBE_ADDRESSES = 8;
    private static final int DIRECT_TIMEOUT_MS = 300;                // the SDK uses 100
    private static final long DIRECT_GIVE_UP_MS = 3000;              // direct mode with no answer: back to the SDK
    private static final long ORPHAN_MS = 10000;                     // no read() this long: threads stop
    private static final long PIPELINE_RETRY_MS = 5000;
    private static final int MAX_PIPELINE_TRIES = 3;
    private static final int REST_PORT = 5807;
    private static final int MAX_ANSWER_BYTES = 512 * 1024;           // a Limelight result is a few KB
    private static final String[] USUAL_ADDRESSES = { "172.29.0.1", "172.29.1.1", "172.29.2.1", "172.29.3.1" };

    private static LimelightLink newest;   // an older link's threads stop when a new link is made

    private final Limelight3A limelight;   // null if there is no Limelight in the Robot Configuration
    private final int pipelineIndex;
    private final String foundAs;          // how it was found, for the Driver Hub
    private final String configuredAddress;

    private final ElapsedTime clock = new ElapsedTime();   // seconds since INIT (main thread only)

    // ---- main thread state ----
    private volatile boolean hasData = false;
    private boolean everHadData = false;
    private double lastDataSec = 0.0;
    private int dropouts = 0;
    private double longestDropoutSec = 0.0;
    private LLResult lastRef = null;           // the last result object seen (a new poll = a new object)
    private long lastRefChangeNs = 0;
    private LLResult lastFresh = null;         // the last fresh result
    private State state = State.NO_ANSWER;

    // ---- shared with the background threads ----
    private volatile boolean stopped = false;
    private volatile long lastReadNs = System.nanoTime();
    private volatile boolean onWrongPipeline = false;
    private volatile int lastPipelineSeen = -1;
    private volatile int pipelineRequests = 0;
    private volatile int pipelineTriesInARow = 0;
    private volatile int sdkRestarts = 0;
    private volatile int probes = 0;
    private volatile String probeReport = "";
    private volatile String watchdogError = "";
    private volatile boolean restartRequested = false;
    private volatile boolean probeRequested = false;
    private volatile boolean pipelineSwitchRequested = false;
    private volatile String directAddress = null;     // non-null: reading the Limelight directly here
    private volatile LLResult directResult = null;
    private volatile long directLastOkNs = 0;
    private volatile String directError = "";
    private final AtomicBoolean watchdogRunning = new AtomicBoolean(false);
    private final AtomicBoolean switchInFlight = new AtomicBoolean(false);
    private final AtomicInteger directGeneration = new AtomicInteger();   // a direct poller runs while it matches

    // ---- watchdog thread only ----
    private long lastRestartNs = System.nanoTime();
    private int backoffStep = 0;
    private long lastProbeNs = 0;
    private long lastPipelineRequestNs = 0;
    private long directStartNs = 0;

    /**
     * Finds the Limelight: by name, or else the first Limelight3A in the Robot Configuration (null-safe:
     * with no Limelight at all the program still runs, with no data). Starts reading it without waiting.
     */
    public static LimelightLink create(HardwareMap hardwareMap, String name, int pipelineIndex) {
        Limelight3A device = null;
        String foundAs = "\"" + name + "\"";
        try {
            device = hardwareMap.tryGet(Limelight3A.class, name);
        } catch (Throwable ignored) {
            // a device with that name that isn't a Limelight: look for one below
        }
        if (device == null) {
            try {
                List<Limelight3A> all = hardwareMap.getAll(Limelight3A.class);
                if (!all.isEmpty()) {
                    device = all.get(0);
                    Set<String> names = hardwareMap.getNamesOf(device);
                    foundAs = (names.isEmpty() ? "(no name)" : "\"" + names.iterator().next() + "\"")
                            + " (not named \"" + name + "\")";
                }
            } catch (Throwable ignored) {
                // no Limelight
            }
        }
        return new LimelightLink(device, pipelineIndex, foundAs);
    }

    /**
     * Starts reading the Limelight right away. It doesn't wait for the Limelight. Pass null (what
     * hardwareMap.tryGet returns) if "limelight" isn't in the Robot Configuration. Prefer create().
     */
    public LimelightLink(Limelight3A limelight, int pipelineIndex) {
        this(limelight, pipelineIndex, "\"limelight\"");
    }

    private LimelightLink(Limelight3A limelight, int pipelineIndex, String foundAs) {
        this.limelight = limelight;
        this.pipelineIndex = pipelineIndex;
        this.foundAs = foundAs;
        this.configuredAddress = addressOf(limelight);

        synchronized (LimelightLink.class) {
            if (newest != null) newest.stopThreads();
            newest = this;
        }
        if (limelight != null) {
            try {
                // stop() first: setPollRateHz is ignored while polling, and stop() + start() gives a fresh
                // polling thread. None of these wait for the Limelight.
                limelight.stop();
                limelight.setPollRateHz(POLL_HZ);
                limelight.start();
            } catch (Throwable ignored) {
                // the watchdog tries again
            }
        }
        clock.reset();
        ensureWatchdog();
    }

    /**
     * Call on every loop, INIT included. Returns the newest result while the Limelight is sending data
     * (from any pipeline), or null if it isn't. Never waits.
     */
    public LLResult read() {
        lastReadNs = System.nanoTime();
        ensureWatchdog();
        if (limelight == null) {
            hasData = false;
            state = State.NOT_CONFIGURED;
            return null;
        }
        LLResult result = (directAddress != null) ? directResult : safeLatest();
        long nowNs = System.nanoTime();
        if (result != lastRef) {
            lastRef = result;
            lastRefChangeNs = nowNs;
        }
        boolean fresh = result != null
                && result.getStaleness() <= MAX_RESULT_AGE_MS
                && nowNs - lastRefChangeNs <= MAX_RESULT_AGE_MS * 1_000_000L;
        double now = clock.seconds();

        if (fresh) {
            if (!hasData && everHadData) longestDropoutSec = Math.max(longestDropoutSec, now - lastDataSec);
            everHadData = true;
            lastDataSec = now;
            lastFresh = result;
            lastPipelineSeen = result.getPipelineIndex();
            onWrongPipeline = lastPipelineSeen != pipelineIndex;
            if (!onWrongPipeline) pipelineTriesInARow = 0;
        } else if (hasData) {
            dropouts++;   // the data just stopped
        }
        hasData = fresh;

        if (fresh) {
            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            state = onWrongPipeline ? State.WRONG_PIPELINE
                    : (tags == null || tags.isEmpty()) ? State.NO_TAGS : State.TAGS;
        } else {
            state = msSinceAnswer() <= 500 ? State.ANSWERS_NO_RESULTS : State.NO_ANSWER;
        }
        return fresh ? result : null;
    }

    /** True if the last read() had fresh data. */
    public boolean hasData() {
        return hasData;
    }

    /**
     * True once the Limelight has sent no data for LOST_SEC (2 s), or never has: it is unplugged, still
     * booting, or not in the Robot Configuration.
     */
    public boolean isLost() {
        if (hasData) return false;
        double since = everHadData ? lastDataSec : 0.0;
        return clock.seconds() - since > LOST_SEC;
    }

    /** What the Limelight is doing, as of the last read(). */
    public State state() {
        return state;
    }

    /** A short status for a one-line summary: "OK tags 31,32", "NO TAGS IN VIEW", "NOT ANSWERING"... */
    public String shortStatus() {
        switch (state) {
            case NOT_CONFIGURED:     return "NOT IN CONFIG";
            case TAGS:               return "OK, tags " + idsText(lastFresh);
            case NO_TAGS:            return "OK, no tags in view";
            case WRONG_PIPELINE:     return "WRONG PIPELINE " + lastPipelineSeen + " (fixing)";
            case ANSWERS_NO_RESULTS: return "ANSWERS, NO RESULTS";
            default:                 return everHadData ? "DATA STOPPED" : "NOT ANSWERING";
        }
    }

    /** The full story for the Driver Hub: what it is doing, why, and what to check. */
    public String statusText() {
        if (limelight == null) {
            return "NOT IN THE ROBOT CONFIGURATION: on the Driver Hub, Configure Robot > Edit > Scan, and"
                    + " name the Limelight \"limelight\". The turret searches and the motor uses the default RPM";
        }
        String text;
        switch (state) {
            case TAGS:
                text = "OK: AprilTag " + idsText(lastFresh) + " in view (pipeline " + lastPipelineSeen + ")";
                break;
            case NO_TAGS:
                text = "OK, sending data, but NO AprilTags in view (pipeline " + lastPipelineSeen
                        + pipelineTypeText(lastFresh) + ")";
                break;
            case WRONG_PIPELINE:
                text = String.format(Locale.US, "data from pipeline %d, NOT %d%s", lastPipelineSeen, pipelineIndex,
                        pipelineTriesInARow >= MAX_PIPELINE_TRIES
                                ? ": switching didn't work, set pipeline " + pipelineIndex + " on its web page (port 5801)"
                                : ": asking it to switch back");
                break;
            case ANSWERS_NO_RESULTS:
                text = "ANSWERS but sends no usable results (check its pipeline on its web page, port 5801)";
                break;
            default:
                text = String.format(Locale.US, everHadData ? "DATA STOPPED %.1f s ago" : "NO ANSWER yet (%.0f s)",
                        everHadData ? clock.seconds() - lastDataSec : clock.seconds())
                        + " from " + (configuredAddress == null ? "it" : configuredAddress)
                        + ": check its USB cable (Control Hub USB 3.0 port) and that its light is on";
                if (sdkRestarts > 0) text += String.format(Locale.US, ", restarted polling %dx", sdkRestarts);
                if (!probeReport.isEmpty()) text += ". Looked at: " + probeReport;
                break;
        }
        String direct = directAddress;
        if (direct != null) {
            text += direct.equals(configuredAddress)
                    ? " [read directly with longer time limits: it answers slower than the SDK waits]"
                    : " [found at " + direct + ", NOT at the configured " + configuredAddress
                    + ": rescan the Robot Configuration]";
        }
        if (dropouts > 0) {
            double longest = longestDropoutSec;
            if (!hasData && everHadData) longest = Math.max(longest, clock.seconds() - lastDataSec);
            text += String.format(Locale.US, ", %d dropout%s (longest %.1f s)", dropouts, dropouts == 1 ? "" : "s", longest);
        }
        if (pipelineRequests > 0) text += ", pipeline switch asked " + pipelineRequests + "x";
        return text;
    }

    /** At the end: stops reading the Limelight and the background threads. */
    public void stop() {
        stopThreads();
        if (limelight != null) {
            try {
                limelight.stop();
            } catch (Throwable ignored) {
                // nothing more to do
            }
        }
    }

    // =====================================================================================
    // For Limelight Doctor (all of these return at once)
    // =====================================================================================
    public boolean isConfigured()        { return limelight != null; }
    public String foundAs()              { return limelight == null ? "none" : foundAs; }
    public String configuredAddress()    { return configuredAddress == null ? "?" : configuredAddress; }
    public String directAddress()        { return directAddress; }
    public boolean sdkPolling()          { return limelight != null && safeIsRunning(); }
    public int sdkRestarts()             { return sdkRestarts; }
    public int probes()                  { return probes; }
    public String probeReport()          { return probeReport; }
    public String lastErrors()           { return (watchdogError + " " + directError).trim(); }
    public int pipelineRequests()        { return pipelineRequests; }
    public int lastPipelineSeen()        { return lastPipelineSeen; }
    public int wantedPipeline()          { return pipelineIndex; }

    /** The newest result even if it is stale (null before the first one). */
    public LLResult latestAny() {
        if (limelight == null) return null;
        return directAddress != null ? directResult : safeLatest();
    }

    /** Milliseconds since the Limelight last answered a poll (huge if never). */
    public long msSinceAnswer() {
        long best = Long.MAX_VALUE;
        if (directAddress != null && directLastOkNs != 0) best = (System.nanoTime() - directLastOkNs) / 1_000_000L;
        if (limelight != null) {
            try {
                best = Math.min(best, limelight.getTimeSinceLastUpdate());
            } catch (Throwable ignored) {
                // keep best
            }
        }
        return best;
    }

    /** Ask the watchdog to restart the polling now (returns at once). */
    public void restartPolling()        { restartRequested = true; }
    /** Ask the watchdog to look for the Limelight at every address now (returns at once). */
    public void probeNow()              { probeRequested = true; }
    /** Ask the Limelight to switch to the AprilTag pipeline, in the background (returns at once). */
    public void switchPipelineNow()     { pipelineSwitchRequested = true; }

    // =====================================================================================
    // Background watchdog
    // =====================================================================================
    private void ensureWatchdog() {
        if (stopped || limelight == null) return;
        if (!watchdogRunning.compareAndSet(false, true)) return;
        Thread thread = new Thread(this::watchdogLoop, "Limelight watchdog");
        thread.setDaemon(true);
        try {
            thread.start();
        } catch (Throwable e) {
            watchdogRunning.set(false);
        }
    }

    // Every background thread catches everything: on Android an exception that leaves ANY thread
    // closes the Robot Controller app, and the robot is dead for the rest of the match.
    private void watchdogLoop() {
        try {
            while (!stopped && !Thread.currentThread().isInterrupted()
                    && System.nanoTime() - lastReadNs < ORPHAN_MS * 1_000_000L) {
                try {
                    watchdogStep();
                } catch (Throwable e) {
                    watchdogError = shortError(e);
                }
                sleepQuietly(WATCHDOG_PERIOD_MS);
            }
        } catch (Throwable ignored) {
            // never let it out of the thread
        } finally {
            endDirect();   // a direct poller stops with the watchdog
            watchdogRunning.set(false);
        }
    }

    private void watchdogStep() {
        long nowNs = System.nanoTime();
        String direct = directAddress;

        if (direct != null) {
            // Direct mode with no answers for a while: go back to the SDK's polling
            long lastOk = Math.max(directLastOkNs, directStartNs);
            if (restartRequested || nowNs - lastOk > DIRECT_GIVE_UP_MS * 1_000_000L) {
                endDirect();
                restartSdk();
            }
        } else {
            long sinceAnswer = sdkMsSinceAnswer();
            long backoff = RESTART_BACKOFF_MS[Math.min(backoffStep, RESTART_BACKOFF_MS.length - 1)];
            if (sinceAnswer <= 500) {
                backoffStep = 0;
            } else if (restartRequested || ((!safeIsRunning() || sinceAnswer > NO_ANSWER_RESTART_MS)
                    && nowNs - lastRestartNs > backoff * 1_000_000L)) {
                restartSdk();
                backoffStep++;
            }
            if (probeRequested || (SEARCH_OTHER_ADDRESSES && sinceAnswer > PROBE_AFTER_MS
                    && nowNs - lastRestartNs > 1_000_000_000L
                    && (lastProbeNs == 0 || nowNs - lastProbeNs > PROBE_EVERY_MS * 1_000_000L))) {
                probeRequested = false;
                lastProbeNs = nowNs;
                String found = probe();
                if (SEARCH_OTHER_ADDRESSES && found != null && !stopped && sdkMsSinceAnswer() > PROBE_AFTER_MS) {
                    startDirect(found);
                }
            }
        }
        restartRequested = false;

        // Data from another pipeline: ask for ours, in the background, a few times
        boolean wantSwitch = pipelineSwitchRequested
                || (hasData && onWrongPipeline && pipelineTriesInARow < MAX_PIPELINE_TRIES
                && nowNs - lastPipelineRequestNs > PIPELINE_RETRY_MS * 1_000_000L);
        if (wantSwitch && switchInFlight.compareAndSet(false, true)) {
            pipelineSwitchRequested = false;
            lastPipelineRequestNs = nowNs;
            pipelineRequests++;
            pipelineTriesInARow++;
            final String address = directAddress;
            Thread request = new Thread(() -> {
                try {
                    if (address == null) {
                        limelight.pipelineSwitch(pipelineIndex);
                    } else {
                        httpPost("http://" + address + ":" + REST_PORT + "/pipeline-switch?index=" + pipelineIndex, 3000);
                    }
                } catch (Throwable ignored) {
                    // tried again later
                } finally {
                    switchInFlight.set(false);
                }
            }, "Limelight pipeline switch");
            request.setDaemon(true);
            try {
                request.start();
            } catch (Throwable e) {
                switchInFlight.set(false);   // no thread: try again later
                watchdogError = "switch: " + shortError(e);
            }
        }
    }

    private void restartSdk() {
        lastRestartNs = System.nanoTime();
        sdkRestarts++;
        try {
            limelight.stop();
            limelight.setPollRateHz(POLL_HZ);
            limelight.start();
        } catch (Throwable e) {
            watchdogError = "restart: " + shortError(e);
        }
    }

    /** Looks for the Limelight at every likely address. Returns the first that answers, or null. */
    private String probe() {
        probes++;
        StringBuilder report = new StringBuilder();
        String found = null;
        for (String address : candidateAddresses()) {
            if (stopped) return null;
            long t0 = System.nanoTime();
            String outcome;
            try {
                JSONObject json = httpGetJson("http://" + address + ":" + REST_PORT + "/results", PROBE_TIMEOUT_MS);
                outcome = String.format(Locale.US, "ANSWERS in %d ms (pipeline %d)",
                        (System.nanoTime() - t0) / 1_000_000L, json.optInt("pID", -1));
                if (found == null) found = address;
            } catch (SocketTimeoutException e) {
                outcome = "no answer in " + PROBE_TIMEOUT_MS + " ms";
            } catch (ConnectException e) {
                outcome = "unreachable";
            } catch (Throwable e) {
                outcome = shortError(e);
            }
            if (report.length() > 0) report.append("; ");
            report.append(address).append(address.equals(configuredAddress) ? " (config)" : "").append(" ").append(outcome);
        }
        probeReport = report.toString();
        return found;
    }

    private List<String> candidateAddresses() {
        Set<String> set = new LinkedHashSet<>();
        if (configuredAddress != null) set.add(configuredAddress);
        try {
            for (NetworkInterface ni : Collections.list(NetworkInterface.getNetworkInterfaces())) {
                if (!ni.isUp() || ni.isLoopback()) continue;
                for (InetAddress ia : Collections.list(ni.getInetAddresses())) {
                    if (!(ia instanceof Inet4Address)) continue;
                    byte[] b = ia.getAddress();
                    int b0 = b[0] & 0xff, b1 = b[1] & 0xff, b2 = b[2] & 0xff, b3 = b[3] & 0xff;
                    if (b0 == 192 && b1 == 168) continue;   // the Wi-Fi to the Driver Hub
                    if (b3 == 1) continue;                  // that's the Control Hub itself
                    // The SDK does the same: the Limelight is .1 on the Control Hub's USB network
                    set.add(b0 + "." + b1 + "." + b2 + ".1");
                }
            }
        } catch (Throwable ignored) {
            // just the usual addresses
        }
        Collections.addAll(set, USUAL_ADDRESSES);
        List<String> list = new ArrayList<>(set);
        return list.size() > MAX_PROBE_ADDRESSES ? list.subList(0, MAX_PROBE_ADDRESSES) : list;
    }

    private void startDirect(final String address) {
        try {
            limelight.stop();   // one poller at a time on the USB link
        } catch (Throwable ignored) {
            // keep going
        }
        directStartNs = System.nanoTime();
        directLastOkNs = 0;
        final int generation = directGeneration.incrementAndGet();   // any older poller stops
        directAddress = address;
        Thread poller = new Thread(() -> directLoop(address, generation), "Limelight direct");
        poller.setDaemon(true);
        try {
            poller.start();
        } catch (Throwable e) {
            endDirect();     // no thread: back to the SDK's polling
            restartSdk();
        }
    }

    private void directLoop(String address, int generation) {
        try {
            String url = "http://" + address + ":" + REST_PORT + "/results";
            while (!stopped && generation == directGeneration.get() && !Thread.currentThread().isInterrupted()
                    && System.nanoTime() - lastReadNs < ORPHAN_MS * 1_000_000L) {
                long t0 = System.nanoTime();
                boolean ok = false;
                try {
                    LLResult result = new DirectResult(httpGetJson(url, DIRECT_TIMEOUT_MS));
                    if (generation != directGeneration.get()) break;   // stopped while waiting
                    directResult = result;
                    directLastOkNs = System.nanoTime();
                    ok = true;
                } catch (Throwable e) {
                    directError = "direct: " + shortError(e);
                }
                long waitMs = (ok ? 1000 / POLL_HZ : 100) - (System.nanoTime() - t0) / 1_000_000L;
                if (waitMs > 0) sleepQuietly(waitMs);
            }
        } catch (Throwable ignored) {
            // never let it out of the thread (the watchdog goes back to the SDK after DIRECT_GIVE_UP_MS)
        }
    }

    /** Stops direct reading (the poller thread ends after its current request). */
    private void endDirect() {
        directGeneration.incrementAndGet();
        directAddress = null;
    }

    private void stopThreads() {
        stopped = true;
        endDirect();
    }

    // =====================================================================================
    // Helpers
    // =====================================================================================

    /** An LLResult made from JSON this class read itself (LLResult's constructor is protected). */
    private static final class DirectResult extends LLResult {
        DirectResult(JSONObject json) throws JSONException {
            super(json);
        }
    }

    private long sdkMsSinceAnswer() {
        try {
            return limelight.getTimeSinceLastUpdate();
        } catch (Throwable e) {
            return Long.MAX_VALUE;
        }
    }

    private LLResult safeLatest() {
        try {
            return limelight.getLatestResult();
        } catch (Throwable e) {
            return null;
        }
    }

    private boolean safeIsRunning() {
        try {
            return limelight.isRunning();
        } catch (Throwable e) {
            return false;
        }
    }

    /** The address the SDK polls (from the Robot Configuration), or null. */
    private static String addressOf(Limelight3A limelight) {
        if (limelight == null) return null;
        try {
            Field field = Limelight3A.class.getDeclaredField("inetAddress");
            field.setAccessible(true);
            Object address = field.get(limelight);
            if (address instanceof InetAddress) return ((InetAddress) address).getHostAddress();
        } catch (Throwable ignored) {
            // unknown
        }
        return null;
    }

    private static JSONObject httpGetJson(String url, int timeoutMs) throws IOException, JSONException {
        HttpURLConnection connection = (HttpURLConnection) new URL(url).openConnection();
        try {
            connection.setConnectTimeout(timeoutMs);
            connection.setReadTimeout(timeoutMs);
            connection.setUseCaches(false);
            int code = connection.getResponseCode();
            if (code != 200) throw new IOException("HTTP " + code);
            InputStream in = connection.getInputStream();
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            try {
                byte[] buffer = new byte[8192];
                int n;
                while ((n = in.read(buffer)) > 0) {
                    out.write(buffer, 0, n);
                    if (out.size() > MAX_ANSWER_BYTES) throw new IOException("answer too long");
                }
            } finally {
                in.close();
            }
            return new JSONObject(out.toString("UTF-8"));
        } finally {
            connection.disconnect();
        }
    }

    private static void httpPost(String url, int timeoutMs) throws IOException {
        HttpURLConnection connection = (HttpURLConnection) new URL(url).openConnection();
        try {
            connection.setRequestMethod("POST");
            connection.setConnectTimeout(timeoutMs);
            connection.setReadTimeout(timeoutMs);
            connection.setDoOutput(true);
            connection.setRequestProperty("Content-Type", "application/json");
            connection.getOutputStream().close();
            connection.getResponseCode();
        } finally {
            connection.disconnect();
        }
    }

    private static String idsText(LLResult result) {
        if (result == null || result.getFiducialResults() == null) return "";
        StringBuilder text = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (text.length() > 0) text.append(",");
            text.append(tag.getFiducialId());
        }
        return text.toString();
    }

    private static String pipelineTypeText(LLResult result) {
        if (result == null) return "";
        String type = result.getPipelineType();
        if (type == null || type.isEmpty()) return "";
        String lower = type.toLowerCase(Locale.US);
        boolean looksLikeTags = lower.contains("fiducial") || lower.contains("april");
        return ", type " + type + (looksLikeTags ? "" : ": IS IT AN APRILTAG PIPELINE?");
    }

    private static String shortError(Throwable e) {
        String message = e.getMessage();
        return e.getClass().getSimpleName() + (message == null ? "" : ": " + message);
    }

    private static void sleepQuietly(long ms) {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}
