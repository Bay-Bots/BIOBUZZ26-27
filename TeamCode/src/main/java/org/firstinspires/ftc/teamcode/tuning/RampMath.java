package org.firstinspires.ftc.teamcode.tuning;

import java.util.List;

/**
 * The math behind tuning steps 4-6 (Forward, Lateral and Angular Ramp).
 *
 * The robot does these fits itself so the Driver Hub can show the answers: no laptop or web page
 * needed. They are the same fits Road Runner's tuning web pages do, with two differences, noted
 * where they happen: stray samples are left out automatically, and the pod positions and track
 * width come out in the form our Pinpoint and drive code use.
 *
 * Plain Java with no robot code, so it can be checked on a computer.
 */
public final class RampMath {
    private RampMath() {}

    // ---------------------------------------------------------------------------------------------
    // Line fits
    // ---------------------------------------------------------------------------------------------

    /** A straight-line fit: y = slope * x + intercept. */
    public static final class Fit {
        public final double slope;
        public final double intercept;
        /** How well the line matches the samples, up to 1.0 (perfect). Below about 0.9 = a noisy run. */
        public final double rSquared;
        public final int samplesUsed;

        Fit(double slope, double intercept, double rSquared, int samplesUsed) {
            this.slope = slope;
            this.intercept = intercept;
            this.rSquared = rSquared;
            this.samplesUsed = samplesUsed;
        }
    }

    /** Least-squares line y = slope * x + intercept, using only the samples where use[i] is true. */
    public static Fit fitLine(double[] x, double[] y, boolean[] use) {
        int n = 0;
        double sumX = 0, sumY = 0;
        for (int i = 0; i < x.length; i++) {
            if (use[i]) {
                n++;
                sumX += x[i];
                sumY += y[i];
            }
        }
        if (n < 2) return new Fit(Double.NaN, Double.NaN, Double.NaN, n);

        double meanX = sumX / n, meanY = sumY / n;
        double sxx = 0, sxy = 0;
        for (int i = 0; i < x.length; i++) {
            if (use[i]) {
                double dx = x[i] - meanX;
                sxx += dx * dx;
                sxy += dx * (y[i] - meanY);
            }
        }
        if (sxx == 0) return new Fit(Double.NaN, Double.NaN, Double.NaN, n);

        double slope = sxy / sxx;
        double intercept = meanY - slope * meanX;
        return new Fit(slope, intercept, rSquared(x, y, use, slope, intercept, meanY), n);
    }

    /** Least-squares line through zero, y = slope * x, using only the samples where use[i] is true. */
    public static Fit fitThroughOrigin(double[] x, double[] y, boolean[] use) {
        int n = 0;
        double sxx = 0, sxy = 0, sumY = 0;
        for (int i = 0; i < x.length; i++) {
            if (use[i]) {
                n++;
                sxx += x[i] * x[i];
                sxy += x[i] * y[i];
                sumY += y[i];
            }
        }
        if (n < 2 || sxx == 0) return new Fit(Double.NaN, 0, Double.NaN, n);

        double slope = sxy / sxx;
        return new Fit(slope, 0, rSquared(x, y, use, slope, 0, sumY / n), n);
    }

    private static double rSquared(double[] x, double[] y, boolean[] use,
                                   double slope, double intercept, double meanY) {
        double ssResidual = 0, ssTotal = 0;
        for (int i = 0; i < x.length; i++) {
            if (use[i]) {
                double r = y[i] - (slope * x[i] + intercept);
                double d = y[i] - meanY;
                ssResidual += r * r;
                ssTotal += d * d;
            }
        }
        return ssTotal == 0 ? Double.NaN : 1 - ssResidual / ssTotal;
    }

    /**
     * Speed at each sample, from the samples on either side of it (the web pages do the same).
     * The first and last entries are NaN.
     */
    public static double[] velocities(double[] times, double[] positions) {
        int n = positions.length;
        double[] v = new double[n];
        for (int i = 0; i < n; i++) {
            v[i] = Double.NaN;
        }
        for (int i = 1; i < n - 1; i++) {
            double dt = times[i + 1] - times[i - 1];
            if (dt > 0) {
                v[i] = (positions[i + 1] - positions[i - 1]) / dt;
            }
        }
        return v;
    }

    public static double[] toArray(List<Double> values) {
        double[] a = new double[values.size()];
        for (int i = 0; i < a.length; i++) {
            a[i] = values.get(i);
        }
        return a;
    }

    // The last sample of a run can be bad, so every analysis leaves it out (the web pages do too).
    private static double[] withoutLast(double[] a) {
        double[] b = new double[Math.max(0, a.length - 1)];
        System.arraycopy(a, 0, b, 0, b.length);
        return b;
    }

    private static final int MIN_SAMPLES = 20;

    // ---------------------------------------------------------------------------------------------
    // Step 4: Forward Ramp -> kS, kV
    // ---------------------------------------------------------------------------------------------

    public static final class ForwardResult {
        public final double kS, kV;
        /** Fastest speed the robot reached, in/s. */
        public final double topSpeed;
        public final Fit fit;
        /** What went wrong, or null if the numbers are good to use. */
        public final String problem;

        ForwardResult(double kS, double kV, double topSpeed, Fit fit, String problem) {
            this.kS = kS;
            this.kV = kV;
            this.topSpeed = topSpeed;
            this.fit = fit;
            this.problem = problem;
        }

        static ForwardResult problem(String problem) {
            return new ForwardResult(Double.NaN, Double.NaN, Double.NaN, null, problem);
        }
    }

    /**
     * Fits "voltage sent to the motors = kS + kV * speed" (speed in pod ticks/s), like the
     * forward-ramp web page. Samples where the robot hasn't really started moving are left out.
     *
     * @param times    seconds
     * @param powers   motor power sent, 0 to 1
     * @param voltages battery voltage
     * @param parTicks forward pod count, already flipped so that forward counts up
     */
    public static ForwardResult forwardRamp(double[] times, double[] powers, double[] voltages,
                                            double[] parTicks, double inPerTick, double minSpeedInPerSec) {
        double[] t = withoutLast(times);
        int n = t.length;
        if (n < MIN_SAMPLES) return ForwardResult.problem("Not enough data. Let the robot drive longer.");

        double[] speed = velocities(t, withoutLast(parTicks)); // ticks/s
        double[] applied = new double[n];                      // volts actually sent to the motors
        boolean[] use = new boolean[n];
        double minSpeed = minSpeedInPerSec / inPerTick;
        double fastest = 0, mostBackward = 0;
        for (int i = 0; i < n; i++) {
            applied[i] = powers[i] * voltages[i];
            if (!Double.isNaN(speed[i])) {
                fastest = Math.max(fastest, speed[i]);
                mostBackward = Math.min(mostBackward, speed[i]);
            }
            use[i] = !Double.isNaN(speed[i]) && speed[i] > minSpeed;
        }

        if (-mostBackward > minSpeed && -mostBackward > fastest) {
            return ForwardResult.problem("The forward pod counted backward. Redo step 2.");
        }
        Fit fit = fitLine(speed, applied, use);
        if (fit.samplesUsed < MIN_SAMPLES) {
            return ForwardResult.problem("The robot barely moved. Check steps 1-3, then run this again.");
        }
        if (!(fit.slope > 0)) {
            return ForwardResult.problem("The numbers came out wrong (kV not positive). Run this again.");
        }
        if (fit.intercept < 0) {
            return ForwardResult.problem("kS came out below zero, which can't be right. Run this again on a flat floor.");
        }
        return new ForwardResult(fit.intercept, fit.slope, fastest * inPerTick, fit, null);
    }

    // ---------------------------------------------------------------------------------------------
    // Step 5: Lateral Ramp -> lateralInPerTick
    // ---------------------------------------------------------------------------------------------

    public static final class LateralResult {
        public final double lateralInPerTick;
        /** Strafing speed as a percent of what the same power gives driving forward. */
        public final double percentOfForward;
        public final Fit fit;
        public final String problem;

        LateralResult(double lateralInPerTick, double percentOfForward, Fit fit, String problem) {
            this.lateralInPerTick = lateralInPerTick;
            this.percentOfForward = percentOfForward;
            this.fit = fit;
            this.problem = problem;
        }

        static LateralResult problem(String problem) {
            return new LateralResult(Double.NaN, Double.NaN, null, problem);
        }
    }

    /**
     * Fits "real sideways speed (in/s) = lateralInPerTick * wheel speed the feedforward predicts
     * (ticks/s)", like the lateral-ramp web page. Needs kS and kV from step 4.
     *
     * @param perpTicks sideways pod count, already flipped so that moving left counts up
     */
    public static LateralResult lateralRamp(double[] times, double[] powers, double[] voltages,
                                            double[] perpTicks, double inPerTick, double kS, double kV,
                                            double minSpeedInPerSec) {
        double[] t = withoutLast(times);
        int n = t.length;
        if (n < MIN_SAMPLES) return LateralResult.problem("Not enough data. Let the robot drive longer.");

        double[] speed = velocities(t, withoutLast(perpTicks)); // ticks/s
        double[] expected = new double[n];                      // ticks/s the motors "should" give
        double[] actual = new double[n];                        // in/s
        boolean[] use = new boolean[n];
        double fastest = 0, mostBackward = 0;
        for (int i = 0; i < n; i++) {
            expected[i] = (powers[i] * voltages[i] - kS) / kV;
            actual[i] = speed[i] * inPerTick;
            if (!Double.isNaN(actual[i])) {
                fastest = Math.max(fastest, actual[i]);
                mostBackward = Math.min(mostBackward, actual[i]);
            }
            use[i] = !Double.isNaN(actual[i]) && expected[i] > 0 && actual[i] > minSpeedInPerSec;
        }

        if (-mostBackward > minSpeedInPerSec && -mostBackward > fastest) {
            return LateralResult.problem("The sideways pod counted the wrong way (or the robot went right). "
                    + "Redo steps 1 and 2.");
        }
        Fit fit = fitThroughOrigin(expected, actual, use);
        if (fit.samplesUsed < MIN_SAMPLES) {
            return LateralResult.problem("The robot barely moved sideways. Check steps 1-2, then run this again.");
        }
        if (!(fit.slope > 0)) {
            return LateralResult.problem("The numbers came out wrong. Run this again.");
        }
        return new LateralResult(fit.slope, 100 * fit.slope / inPerTick, fit, null);
    }

    // ---------------------------------------------------------------------------------------------
    // Step 6: Angular Ramp -> trackWidthTicks and pod positions
    // ---------------------------------------------------------------------------------------------

    public static final class AngularResult {
        public final double trackWidthTicks;
        /** Forward pod position for PinpointLocalizer: + = LEFT of center (the Pinpoint's convention). */
        public final double parYTicks;
        /** Sideways pod position for PinpointLocalizer: + = in FRONT of center. */
        public final double perpXTicks;
        public final Fit trackWidthFit, parFit, perpFit;
        public final String problem;

        AngularResult(double trackWidthTicks, double parYTicks, double perpXTicks,
                      Fit trackWidthFit, Fit parFit, Fit perpFit, String problem) {
            this.trackWidthTicks = trackWidthTicks;
            this.parYTicks = parYTicks;
            this.perpXTicks = perpXTicks;
            this.trackWidthFit = trackWidthFit;
            this.parFit = parFit;
            this.perpFit = perpFit;
            this.problem = problem;
        }

        static AngularResult problem(String problem) {
            return new AngularResult(Double.NaN, Double.NaN, Double.NaN, null, null, null, problem);
        }
    }

    /**
     * While the robot spins left in place: fits the wheel speed and each pod's speed against the
     * turn rate. Needs kS and kV from step 4.
     *
     * Two differences from Road Runner's dead-wheel-angular-ramp web page:
     *  - Track width: the web page doubles the wheel speed for mecanum robots with odometry pods.
     *    Road Runner's mecanum math (MecanumKinematics) turns with wheel speed = turn rate * track
     *    width, and the drive-encoder version of the page doesn't double, so we don't either.
     *  - Forward pod: a pod LEFT of center rolls backward when the robot turns left, so the web
     *    page's number is negative for it. The Pinpoint wants left = positive, so we flip it.
     *
     * @param turnRates rad/s from the Pinpoint, + = turning left (counter-clockwise)
     */
    public static AngularResult angularRamp(double[] times, double[] powers, double[] voltages,
                                            double[] parTicks, double[] perpTicks, double[] turnRates,
                                            double kS, double kV, double minTurnRate) {
        double[] t = withoutLast(times);
        double[] turnRate = withoutLast(turnRates);
        int n = t.length;
        if (n < MIN_SAMPLES) return AngularResult.problem("Not enough data. Let the robot spin longer.");

        double[] parSpeed = velocities(t, withoutLast(parTicks));   // ticks/s
        double[] perpSpeed = velocities(t, withoutLast(perpTicks)); // ticks/s
        double[] wheelSpeed = new double[n];                        // ticks/s the motors "should" give
        boolean[] usePods = new boolean[n];
        boolean[] useTrackWidth = new boolean[n];
        double fastestLeft = 0, fastestRight = 0;
        for (int i = 0; i < n; i++) {
            fastestLeft = Math.max(fastestLeft, turnRate[i]);
            fastestRight = Math.max(fastestRight, -turnRate[i]);
            wheelSpeed[i] = (powers[i] * voltages[i] - kS) / kV;
            usePods[i] = !Double.isNaN(parSpeed[i]) && !Double.isNaN(perpSpeed[i]) && turnRate[i] > minTurnRate;
            useTrackWidth[i] = usePods[i] && wheelSpeed[i] > 0;
        }

        if (fastestRight > minTurnRate && fastestRight > fastestLeft) {
            return AngularResult.problem("The Pinpoint says the robot turned RIGHT. Check that the Pinpoint is "
                    + "label-up (step 2b heading check) and the motor directions (step 1).");
        }
        Fit trackWidth = fitThroughOrigin(turnRate, wheelSpeed, useTrackWidth);
        Fit par = fitThroughOrigin(turnRate, parSpeed, usePods);
        Fit perp = fitThroughOrigin(turnRate, perpSpeed, usePods);
        if (trackWidth.samplesUsed < MIN_SAMPLES) {
            return AngularResult.problem("The robot barely turned. Check step 1, then run this again.");
        }
        if (!(trackWidth.slope > 0)) {
            return AngularResult.problem("The numbers came out wrong (track width not positive). Run this again.");
        }
        return new AngularResult(trackWidth.slope, -par.slope, perp.slope, trackWidth, par, perp, null);
    }
}
