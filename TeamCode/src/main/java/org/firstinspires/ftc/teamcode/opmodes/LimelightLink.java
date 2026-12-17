// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/LimelightLink.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/**
 * The connection to the Limelight, shared by every turret program: OB TeleOp Consolidated, the two
 * Limelight test TeleOps, and the autos (through TagLockAndAutoRpm). This is not an OpMode.
 *
 * It never makes a program wait for the Limelight:
 *   - It starts reading the Limelight as soon as it is made (at INIT). If the Limelight is still
 *     booting, its data simply starts when it is ready. PLAY works either way.
 *   - It asks the Limelight to switch to the AprilTag pipeline only while the Limelight is sending data
 *     and reports another pipeline (after it reboots, for example), and at most every
 *     PIPELINE_RETRY_SEC. While the Limelight is answering, that request comes back right away.
 *   - It counts dropouts (times the data stopped coming) and shows them on the Driver Hub.
 *
 * Before this, every turret program asked the Limelight to switch pipelines over and over at INIT and
 * waited there until it answered. A request to a Limelight that is still waking up can take up to
 * 15 seconds to give up, and the program can't stop while it waits.
 *
 * Use:
 *   LimelightLink link = new LimelightLink(hardwareMap.get(Limelight3A.class, "limelight"), 0);  // INIT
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

    // The shortest time between two requests to switch pipelines
    private static final double PIPELINE_RETRY_SEC = 2.0;

    private final Limelight3A limelight;
    private final int pipelineIndex;

    private final ElapsedTime clock = new ElapsedTime();   // seconds since INIT
    private boolean hasData = false;          // the last read() had fresh data
    private boolean everHadData = false;
    private double lastDataSec = 0.0;         // clock time of the last fresh data
    private int dropouts = 0;                 // how many times the data stopped coming
    private double longestDropoutSec = 0.0;
    private int pipelineRequests = 0;         // how many times it asked to switch back to pipelineIndex
    private double lastPipelineRequestSec = Double.NEGATIVE_INFINITY;

    /** Starts reading the Limelight right away. It doesn't wait for the Limelight. */
    public LimelightLink(Limelight3A limelight, int pipelineIndex) {
        this.limelight = limelight;
        this.pipelineIndex = pipelineIndex;
        limelight.setPollRateHz(POLL_HZ);
        // Without start(), getLatestResult() never has any data
        limelight.start();
        clock.reset();
    }

    /**
     * Call on every loop, INIT included. Returns the newest result while the Limelight is sending data,
     * or null if it isn't.
     */
    public LLResult read() {
        LLResult result = limelight.getLatestResult();
        boolean fresh = result != null && result.getStaleness() <= MAX_RESULT_AGE_MS;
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
        // switch back. Only while it is sending data, so the request comes back right away.
        if (fresh && result.getPipelineIndex() != pipelineIndex
                && now - lastPipelineRequestSec >= PIPELINE_RETRY_SEC) {
            lastPipelineRequestSec = now;
            pipelineRequests++;
            try {
                limelight.pipelineSwitch(pipelineIndex);
            } catch (RuntimeException e) {
                // tried again after PIPELINE_RETRY_SEC
            }
        }

        return fresh ? result : null;
    }

    /** True if the last read() had fresh data. */
    public boolean hasData() {
        return hasData;
    }

    /** Is the Limelight sending data, and how many dropouts so far, for the Driver Hub. */
    public String statusText() {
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
            text += String.format(Locale.US, ", %d dropout%s so far (longest %.1f s)",
                    dropouts, dropouts == 1 ? "" : "s", longestDropoutSec);
        }
        if (pipelineRequests > 0) {
            text += String.format(Locale.US, ", asked it %d time%s to go back to pipeline %d",
                    pipelineRequests, pipelineRequests == 1 ? "" : "s", pipelineIndex);
        }
        return text;
    }

    /** At the end: stops reading the Limelight. */
    public void stop() {
        limelight.stop();
    }
}
