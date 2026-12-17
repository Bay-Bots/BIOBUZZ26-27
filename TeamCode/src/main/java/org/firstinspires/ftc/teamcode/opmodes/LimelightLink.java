// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/LimelightLink.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * The connection to the Limelight, shared by every turret program: OB TeleOp Consolidated, the two
 * Limelight test TeleOps, and the autos (through TagLockAndAutoRpm). This is not an OpMode.
 *
 * It never makes a program wait for the Limelight:
 *   - It starts reading the Limelight as soon as it is made (at INIT). If the Limelight is still
 *     booting, its data simply starts when it is ready. PLAY works either way.
 *   - It asks the Limelight to switch to the AprilTag pipeline only while the Limelight is sending data
 *     and reports another pipeline (after it reboots, for example), at most every PIPELINE_RETRY_SEC
 *     and MAX_PIPELINE_TRIES times in a row.
 *     The request goes out on its own short-lived background thread, because the SDK lets it take up to
 *     15 seconds: the program's loop (driving, the turret, Road Runner) never waits for it.
 *   - It counts dropouts (times the data stopped coming) and shows them on the Driver Hub.
 *   - If "limelight" is missing from the Robot Configuration (pass null), the program still runs: it
 *     simply never has Limelight data, and the motor spins at the default 3700 RPM.
 *
 * Before this, every turret program asked the Limelight to switch pipelines over and over at INIT and
 * waited there until it answered. A request to a Limelight that is still waking up can take up to
 * 15 seconds to give up, and the program can't stop while it waits.
 *
 * Use:
 *   LimelightLink link = new LimelightLink(hardwareMap.tryGet(Limelight3A.class, "limelight"), 0);  // INIT
 *   LLResult result = link.read();   // every loop, INIT included: null while there is no fresh data
 *   telemetry.addData("Limelight", link.statusText());
 *   link.stop();                     // at the end
 */
public class LimelightLink {

    // How often the SDK asks the Limelight for a new result. The SDK's default is 100 times a second,
    // each one a new connection over the Limelight's USB cable. 50 is lighter on the Control Hub, and
    // the turret still gets a new result every 20 ms.
    public static final int POLL_HZ = 50;

    // A result older than this means the Limelight has stopped sending data
    public static final long MAX_RESULT_AGE_MS = 250;

    // The shortest time between two requests to switch pipelines (a switch restarts the camera, which
    // takes a few seconds), and how many requests in a row it makes before giving up until the Limelight
    // reports the right pipeline again
    private static final double PIPELINE_RETRY_SEC = 5.0;
    private static final int MAX_PIPELINE_TRIES = 3;

    // No data for this long counts as "the Limelight isn't connected" (isLost()): the shooting programs
    // then forget the last distance and go back to the default 3700 RPM. Shorter dropouts don't change
    // the motor speed.
    public static final double LOST_SEC = 2.0;

    private final Limelight3A limelight;              // null if it isn't in the Robot Configuration
    private final int pipelineIndex;

    private final ElapsedTime clock = new ElapsedTime();   // seconds since INIT
    private boolean hasData = false;          // the last read() had fresh data
    private boolean everHadData = false;
    private double lastDataSec = 0.0;         // clock time of the last fresh data
    private int dropouts = 0;                 // how many times the data stopped coming
    private double longestDropoutSec = 0.0;
    private int pipelineRequests = 0;         // how many times it asked to switch back to pipelineIndex
    private double lastPipelineRequestSec = Double.NEGATIVE_INFINITY;
    private final AtomicBoolean switchInFlight = new AtomicBoolean(false);   // a request is still waiting
    private int pipelineTriesInARow = 0;      // requests since the Limelight last reported pipelineIndex
    private boolean onWrongPipeline = false;  // the last fresh result came from another pipeline

    /**
     * Starts reading the Limelight right away. It doesn't wait for the Limelight. Pass null (what
     * hardwareMap.tryGet returns) if "limelight" isn't in the Robot Configuration.
     */
    public LimelightLink(Limelight3A limelight, int pipelineIndex) {
        this.limelight = limelight;
        this.pipelineIndex = pipelineIndex;
        if (limelight != null) {
            // stop() first: if an earlier program ended without stopping it, the SDK keeps reading the
            // Limelight and ignores setPollRateHz. Stopping and starting again always works.
            limelight.stop();
            limelight.setPollRateHz(POLL_HZ);
            // Without start(), getLatestResult() never has any data
            limelight.start();
        }
        clock.reset();
    }

    /**
     * Call on every loop, INIT included. Returns the newest result while the Limelight is sending data,
     * or null if it isn't.
     */
    public LLResult read() {
        if (limelight == null) {
            hasData = false;
            return null;
        }
        LLResult result = limelight.getLatestResult();
        long staleness = result == null ? -1 : result.getStaleness();
        boolean fresh = result != null && staleness >= 0 && staleness <= MAX_RESULT_AGE_MS;
        double now = clock.seconds();

        if (fresh) {
            if (!hasData && everHadData) {
                longestDropoutSec = Math.max(longestDropoutSec, now - lastDataSec);
            }
            everHadData = true;
            lastDataSec = now;
        } else if (hasData) {
            dropouts++;   // the data just stopped
        }
        hasData = fresh;

        // On another pipeline (the Limelight rebooted, or someone changed it on its web page): ask it to
        // switch back, on a background thread so this loop never waits for the answer.
        if (fresh) {
            onWrongPipeline = result.getPipelineIndex() != pipelineIndex;
            if (!onWrongPipeline) pipelineTriesInARow = 0;
        }
        if (fresh && onWrongPipeline && pipelineTriesInARow < MAX_PIPELINE_TRIES
                && now - lastPipelineRequestSec >= PIPELINE_RETRY_SEC
                && switchInFlight.compareAndSet(false, true)) {
            lastPipelineRequestSec = now;
            pipelineRequests++;
            pipelineTriesInARow++;
            Thread request = new Thread(() -> {
                try {
                    limelight.pipelineSwitch(pipelineIndex);
                } catch (Throwable e) {
                    // Never let this thread crash the app: the request is tried again later
                } finally {
                    switchInFlight.set(false);
                }
            }, "Limelight pipeline switch");
            request.setDaemon(true);
            request.start();
        }

        return fresh ? result : null;
    }

    /** True if the last read() had fresh data. */
    public boolean hasData() {
        return hasData;
    }

    /**
     * True once the Limelight has sent no data for LOST_SEC (2 s), or never has: it is unplugged, still
     * booting, or not in the Robot Configuration. The shooting programs then use the default 3700 RPM.
     */
    public boolean isLost() {
        if (hasData) return false;
        double since = everHadData ? lastDataSec : 0.0;
        return clock.seconds() - since > LOST_SEC;
    }

    /** Is the Limelight sending data, and how many dropouts so far, for the Driver Hub. */
    public String statusText() {
        if (limelight == null) {
            return "NOT IN THE ROBOT CONFIGURATION (no \"limelight\"): the turret holds still and the"
                    + " motor spins at the default RPM";
        }
        String text;
        if (hasData) {
            text = "sending data";
        } else if (!everHadData) {
            text = String.format(Locale.US, "NO DATA YET (%.0f s): still booting? Check its USB cable",
                    clock.seconds());
        } else {
            text = String.format(Locale.US, "NOT SENDING DATA for %.1f s (the turret holds still)",
                    clock.seconds() - lastDataSec);
        }
        if (dropouts > 0) {
            double longest = longestDropoutSec;
            if (!hasData && everHadData) longest = Math.max(longest, clock.seconds() - lastDataSec);
            text += String.format(Locale.US, ", %d dropout%s so far (longest %.1f s)",
                    dropouts, dropouts == 1 ? "" : "s", longest);
        }
        if (hasData && onWrongPipeline) {
            text += String.format(Locale.US, ", ON THE WRONG PIPELINE (not %d)%s", pipelineIndex,
                    pipelineTriesInARow >= MAX_PIPELINE_TRIES
                            ? ": switching didn't work, set it on the Limelight's web page" : ": switching back");
        }
        if (pipelineRequests > 0) {
            text += String.format(Locale.US, ", asked it %d time%s to go back to pipeline %d",
                    pipelineRequests, pipelineRequests == 1 ? "" : "s", pipelineIndex);
        }
        return text;
    }

    /** At the end: stops reading the Limelight. */
    public void stop() {
        if (limelight != null) limelight.stop();
    }
}
