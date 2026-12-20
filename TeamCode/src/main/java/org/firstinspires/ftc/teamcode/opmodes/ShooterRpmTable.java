// File: TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/ShooterRpmTable.java
package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/*
 * The spin speeds all the shooting programs share (DEFAULT_RPM and the auto RPM rule), how distance to
 * the AprilTag is measured, and the old DISTANCE -> RPM table (no longer used by any program).
 * This is not an OpMode. It is shared by the OpModes that measure distance, so they always agree:
 *
 *   - LimelightTagLockRpmStepUp shows the distance while you step the RPM by hand, to find the
 *     right RPM for each distance.
 *   - LimelightTagLockAutoRpm, OBTeleOp_Consolidated and the autos (TagLockAndAutoRpm) set the motor
 *     speed with autoRpmForFloorDistance() below (3100 RPM at 130 cm, +-6 RPM per cm) for the
 *     distance they measure (OBTeleOp_Consolidated and the autos measure to the middle of the row
 *     of tags), and spin at DEFAULT_RPM below until they have a distance.
 *   The DISTANCE -> RPM table part of this class (and the saved file) is no longer used by them.
 *
 * DISTANCE = the distance along the floor from the spot directly under the center of the
 * AprilTag to the spot directly under the Limelight's lens, in inches. The tag must be mounted
 * upright (on a wall), like the field tags. DISTANCE_METHOD below picks how it is measured:
 *
 *   1. From the Limelight's 3D AprilTag data ("camera pose in target space"). This is the
 *      default (TAG_3D_ONLY), and it has been checked against a tape measure on the robot.
 *      It needs no settings here, but the tag size in the Limelight's AprilTag pipeline must
 *      match the printed tags.
 *   2. Estimated from ty (the tag's angle above the center of the camera's view) and the
 *      camera geometry below: CAMERA_LENS_HEIGHT_IN, TAG_CENTER_HEIGHT_IN and CAMERA_TILT_DEG.
 *      Only used with DISTANCE_METHOD AUTO or TY_ONLY, and only correct once those three
 *      numbers are measured on the robot.
 *
 * Turning the camera servo left and right does not change either measurement.
 *
 * The saved file is /sdcard/FIRST/settings/shooter_rpm_table.csv on the Robot Controller.
 * It is plain text, one point per line: distance in inches, then RPM (for example "48.0,3100").
 * Nothing reads this file any more: the auto RPM programs use autoRpmForFloorDistance() instead.
 */
public final class ShooterRpmTable {

    public static final String FILE_NAME = "shooter_rpm_table.csv";

    // =====================================================================================
    // SPIN MOTOR SPEEDS SHARED BY THE SHOOTING PROGRAMS
    // =====================================================================================
    /**
     * The spin motor's speed when there is no distance from the Limelight (it isn't connected, or it
     * hasn't seen a tag yet). Every shooting program starts from this one number.
     */
    public static final double DEFAULT_RPM = 3100.0;

    /**
     * AUTO RPM: the speed for a floor distance. AUTO_RPM_AT_REFERENCE (3100) at AUTO_RPM_REFERENCE_CM (130 cm),
     * AUTO_RPM_PER_CM (6) more for every whole centimeter farther, and 6 less for every whole centimeter
     * closer. The distance is rounded to the nearest cm, so the speed steps by exactly 6 RPM per cm:
     *   120 cm -> 3040 RPM,  129 cm -> 3094,  130 cm -> 3100,  131 cm -> 3106,  150 cm -> 3220,  200 cm -> 3520
     * Used by OB TeleOp Consolidated, Limelight Tag Lock + Auto RPM and the autos (TagLockAndAutoRpm),
     * in place of the DISTANCE -> RPM table. Change it here and all of them change.
     */
    public static final double AUTO_RPM_AT_REFERENCE = 3100.0;
    public static final double AUTO_RPM_REFERENCE_CM = 130.0;
    public static final double AUTO_RPM_PER_CM = 6.0;

    public static final double CM_PER_INCH = 2.54;

    /** The auto RPM for a floor distance in inches (the programs measure in inches). Not clipped. */
    public static double autoRpmForFloorDistance(double floorInches) {
        double cm = Math.round(floorInches * CM_PER_INCH);   // whole cm: the speed steps 6 RPM per cm
        return AUTO_RPM_AT_REFERENCE + AUTO_RPM_PER_CM * (cm - AUTO_RPM_REFERENCE_CM);
    }

    /** The auto RPM rule, for the Driver Hub. */
    public static String autoRpmRuleText() {
        return String.format(Locale.US, "%.0f RPM at %.0f cm floor distance, %+.0f RPM per cm farther",
                AUTO_RPM_AT_REFERENCE, AUTO_RPM_REFERENCE_CM, AUTO_RPM_PER_CM);
    }

    // =====================================================================================
    // SPIN MOTOR SPEED CONTROL, shared by the shooting programs
    // =====================================================================================
    /**
     * true: every shooting program sets the spin motor's speed control (its PIDF numbers) to SPIN_PIDF,
     * so the speed no longer depends on the motor type picked for "spinMotor" in the Robot Configuration.
     * false: the hub's defaults for that motor type, as before Dec 18. Set it to false if the speed gets worse.
     */
    public static final boolean USE_SPIN_PIDF = true;

    /**
     * For the goBILDA 6000 RPM motor (28 ticks per turn, full speed about 2800 ticks/s), with the usual
     * starting point for the REV hub's speed control: F = 32767 / 2800 = 11.7 gives about the right power
     * for any speed by itself, P = F / 10 and I = P / 10 fix what is left without a big overshoot.
     * Tuning, from the Driver Hub's Target / Actual RPM: still above the target once settled -> lower F a
     * little (11.0); still below it -> raise F (12.5); swinging above and below -> lower P.
     */
    public static final PIDFCoefficients SPIN_PIDF = new PIDFCoefficients(1.17, 0.117, 0.0, 11.7);

    /**
     * Spin-up ramp: the speed SENT to the spin motor rises at most this fast (RPM per second), starting
     * from the flywheel's actual speed, instead of jumping straight to the target. Sent all at once, the
     * hub's speed control sees a big gap for over a second, its I term builds up the whole time, and the
     * flywheel shot past the target (4200 RPM for a 3800 target) and took a while to come back down.
     * Ramped, the gap stays small, so it settles on the target. 3500 reaches 3100 RPM in about 0.9 s.
     * Still overshooting: lower it (3000). Spin-up feels slow and doesn't overshoot: raise it (4500).
     * Going down (a lower target) is sent at once.
     */
    public static final double SPIN_RAMP_RPM_PER_SEC = 3500.0;

    /** One per spin motor: the speed to send this loop (see SPIN_RAMP_RPM_PER_SEC). */
    public static final class SpinRamp {
        private double sentRpm = Double.NaN;   // NaN: the motor is off (coasting)
        private long lastNs = 0;

        /** The speed to send now for this target, given the flywheel's actual speed. */
        public double next(double targetRpm, double actualRpm) {
            long now = System.nanoTime();
            if (Double.isNaN(sentRpm)) {
                sentRpm = Math.max(0.0, actualRpm);   // start from where the flywheel is (it may still be coasting)
            } else {
                double dt = Math.min((now - lastNs) / 1e9, 0.1);   // a long loop doesn't jump ahead
                sentRpm += SPIN_RAMP_RPM_PER_SEC * dt;
            }
            lastNs = now;
            sentRpm = Math.min(sentRpm, targetRpm);
            return sentRpm;
        }

        /** Call when the motor is turned off, so the next start ramps from the actual speed. */
        public void stop() {
            sentRpm = Double.NaN;
        }
    }

    /** Sets SPIN_PIDF on a spin motor (call after setMode(RUN_USING_ENCODER)), if USE_SPIN_PIDF. */
    public static void applySpinPidf(DcMotorEx motor) {
        if (!USE_SPIN_PIDF || motor == null) return;
        try {
            motor.setVelocityPIDFCoefficients(SPIN_PIDF.p, SPIN_PIDF.i, SPIN_PIDF.d, SPIN_PIDF.f);
        } catch (Throwable ignored) {
            // a motor controller that can't take PIDF numbers keeps its defaults
        }
    }

    /** The spin motor's speed-control numbers, for the Driver Hub (reads the hub: call it once at INIT). */
    public static String spinPidfText(DcMotorEx motor) {
        try {
            PIDFCoefficients c = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            return String.format(Locale.US, "P %.2f  I %.3f  D %.2f  F %.2f (%s)", c.p, c.i, c.d, c.f,
                    USE_SPIN_PIDF ? "SPIN_PIDF in ShooterRpmTable" : "hub defaults: USE_SPIN_PIDF is false");
        } catch (Throwable e) {
            return "can't read them";
        }
    }

    // =====================================================================================
    // Camera geometry for measuring distance WITHOUT the Limelight's 3D data (method 2 above).
    // THESE ARE PLACEHOLDERS: MEASURE THEM ON YOUR ROBOT.
    // =====================================================================================
    /** Height of the center of the Limelight's lens above the floor, in inches */
    public static final double CAMERA_LENS_HEIGHT_IN = 10.0;

    /** Height of the center of the AprilTag above the floor, in inches */
    public static final double TAG_CENTER_HEIGHT_IN = 30.0;

    /**
     * How far the Limelight is tilted UP from level, in degrees (negative if tilted down).
     * Hard to measure by hand: tiltForKnownDistanceDeg() below works it out from a distance you
     * measured with a tape measure.
     */
    public static final double CAMERA_TILT_DEG = 15.0;

    /**
     * TAG_3D_ONLY (default): only the Limelight's 3D data. A frame without it gives no distance,
     *             so the motor just holds its speed for that frame.
     * AUTO:       3D data when the Limelight sends it, otherwise the ty estimate. Only use this
     *             after measuring the camera geometry above, or a frame without 3D data gives a
     *             wrong distance and the motor speed jumps.
     * TY_ONLY:    always the ty estimate (for a Limelight setup that never sends 3D data).
     */
    public enum DistanceMethod { AUTO, TAG_3D_ONLY, TY_ONLY }

    public static final DistanceMethod DISTANCE_METHOD = DistanceMethod.TAG_3D_ONLY;

    /** What to tell the driver when a tag is in view but gives no distance. */
    public static String noDistanceHelp() {
        if (DISTANCE_METHOD == DistanceMethod.TAG_3D_ONLY) {
            return "no 3D data from the Limelight for this tag (check the AprilTag pipeline's 3D settings)";
        }
        return "no 3D data from the Limelight, and the ty estimate is off"
                + " (check CAMERA_LENS_HEIGHT_IN / TAG_CENTER_HEIGHT_IN / CAMERA_TILT_DEG in ShooterRpmTable)";
    }

    // Distances (inches) and the RPM for each, sorted from closest to farthest
    private final double[] distanceIn;
    private final double[] rpm;

    /** Makes a table from matching lists of distances and RPMs. They are sorted by distance. */
    public ShooterRpmTable(double[] distances, double[] rpms) {
        if (distances.length != rpms.length || distances.length == 0) {
            throw new IllegalArgumentException("Distance and RPM lists must be the same length and not empty");
        }
        Integer[] order = new Integer[distances.length];
        for (int i = 0; i < order.length; i++) order[i] = i;
        Arrays.sort(order, (a, b) -> Double.compare(distances[a], distances[b]));

        distanceIn = new double[distances.length];
        rpm = new double[rpms.length];
        for (int i = 0; i < order.length; i++) {
            distanceIn[i] = distances[order[i]];
            rpm[i] = rpms[order[i]];
        }
    }

    public int size() {
        return distanceIn.length;
    }

    public double distanceAt(int i) {
        return distanceIn[i];
    }

    public double rpmAt(int i) {
        return rpm[i];
    }

    /**
     * RPM for a distance, blending between the two nearest points. Closer than the first point
     * uses the first RPM; farther than the last point uses the last RPM.
     */
    public double rpmFor(double distance) {
        int last = distanceIn.length - 1;
        if (distance <= distanceIn[0]) return rpm[0];
        if (distance >= distanceIn[last]) return rpm[last];

        for (int i = 1; i <= last; i++) {
            if (distance <= distanceIn[i]) {
                double d0 = distanceIn[i - 1];
                double d1 = distanceIn[i];
                if (d1 <= d0) return rpm[i];   // two points at the same distance
                double fraction = (distance - d0) / (d1 - d0);
                return rpm[i - 1] + fraction * (rpm[i] - rpm[i - 1]);
            }
        }
        return rpm[last];
    }

    // =====================================================================================
    // Saving and loading
    // =====================================================================================

    /** The file on the Robot Controller: /sdcard/FIRST/settings/shooter_rpm_table.csv */
    public static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    /** Writes the table to the file, replacing what was there. */
    public void save() throws IOException {
        StringBuilder text = new StringBuilder();
        text.append("# Shooter DISTANCE -> RPM table (no longer used by the shooting programs)\n");
        text.append("# distance_in,rpm\n");
        for (int i = 0; i < distanceIn.length; i++) {
            text.append(String.format(Locale.US, "%.1f,%.0f%n", distanceIn[i], rpm[i]));
        }
        ReadWriteFile.writeFileOrThrow(file(), text.toString());
    }

    /** The saved table, or null if there is no file or it has no usable points. */
    public static ShooterRpmTable loadOrNull() {
        File f = file();
        if (!f.exists()) return null;

        List<double[]> points = new ArrayList<>();
        for (String line : ReadWriteFile.readFile(f).split("\\r?\\n")) {
            line = line.trim();
            if (line.isEmpty() || line.startsWith("#")) continue;

            String[] parts = line.split(",");
            if (parts.length < 2) continue;
            try {
                double d = Double.parseDouble(parts[0].trim());
                double r = Double.parseDouble(parts[1].trim());
                if (d > 0 && r > 0) points.add(new double[] { d, r });
            } catch (NumberFormatException ignored) {
                // skip lines that are not two numbers
            }
        }
        if (points.isEmpty()) return null;

        double[] d = new double[points.size()];
        double[] r = new double[points.size()];
        for (int i = 0; i < points.size(); i++) {
            d[i] = points.get(i)[0];
            r[i] = points.get(i)[1];
        }
        return new ShooterRpmTable(d, r);
    }

    /** The table as Java code. (No program uses a table any more: see autoRpmForFloorDistance.) */
    public String toJavaArrays() {
        StringBuilder d = new StringBuilder("TABLE_DISTANCE_IN = { ");
        StringBuilder r = new StringBuilder("TABLE_RPM         = { ");
        for (int i = 0; i < distanceIn.length; i++) {
            if (i > 0) { d.append(", "); r.append(", "); }
            d.append(String.format(Locale.US, "%.1f", distanceIn[i]));
            r.append(String.format(Locale.US, "%.0f", rpm[i]));
        }
        return d.append(" };\n").append(r).append(" };").toString();
    }

    // =====================================================================================
    // Distance to the tag
    // =====================================================================================

    /** Where a distance reading came from */
    public enum DistanceSource { TAG_3D, TY_ESTIMATE, NONE }

    /** A floor distance in inches and where it came from. inches is 0 when source is NONE. */
    public static final class DistanceReading {
        public final double inches;
        public final DistanceSource source;

        DistanceReading(double inches, DistanceSource source) {
            this.inches = inches;
            this.source = source;
        }
    }

    private static final DistanceReading NO_READING = new DistanceReading(0.0, DistanceSource.NONE);

    /**
     * Floor distance from the spot under the tag's center to the spot under the Limelight lens,
     * in inches, using DISTANCE_METHOD: the Limelight's 3D data when it sends it, otherwise an
     * estimate from ty and the camera geometry above.
     */
    public static DistanceReading measureFloorDistance(LLResultTypes.FiducialResult tag) {
        if (tag == null) return NO_READING;

        if (DISTANCE_METHOD != DistanceMethod.TY_ONLY) {
            double from3d = floorDistanceFrom3dInches(tag);
            if (from3d > 0.0) return new DistanceReading(from3d, DistanceSource.TAG_3D);
            if (DISTANCE_METHOD == DistanceMethod.TAG_3D_ONLY) return NO_READING;
        }

        double fromTy = floorDistanceFromTyInches(tag.getTargetYDegrees());
        return fromTy > 0.0 ? new DistanceReading(fromTy, DistanceSource.TY_ESTIMATE) : NO_READING;
    }

    /** Just the inches from measureFloorDistance (0 if it cannot be measured). */
    public static double floorDistanceInches(LLResultTypes.FiducialResult tag) {
        return measureFloorDistance(tag).inches;
    }

    /**
     * Floor distance from the Limelight's 3D data, in inches. Returns 0 if the Limelight sent no
     * 3D data for this tag (the SDK then reports all zeros).
     *
     * In the tag's own coordinates (Limelight "target space"), X points sideways along the tag,
     * Y points down, and Z points straight out of the tag. For an upright tag, X and Z are both
     * level with the floor, so the floor distance is the length of (X, Z) and Y is the height.
     */
    public static double floorDistanceFrom3dInches(LLResultTypes.FiducialResult tag) {
        Position p = cameraPositionInTagSpaceInches(tag);
        if (p == null) return 0.0;
        return Math.hypot(p.x, p.z);
    }

    /**
     * Floor distance estimated from ty (how far above the center of the camera's view the tag
     * is, in degrees) and the camera geometry above. This is the Limelight's standard
     * "estimating distance" method and needs no 3D data:
     *
     *     distance = (TAG_CENTER_HEIGHT_IN - CAMERA_LENS_HEIGHT_IN) / tan(CAMERA_TILT_DEG + ty)
     *
     * Returns 0 if the geometry does not give a sensible answer (for example the tag and the
     * camera are at the same height, or the angles say the tag is behind the camera).
     */
    public static double floorDistanceFromTyInches(double tyDegrees) {
        double heightDiff = TAG_CENTER_HEIGHT_IN - CAMERA_LENS_HEIGHT_IN;
        double tan = Math.tan(Math.toRadians(CAMERA_TILT_DEG + tyDegrees));
        if (Math.abs(tan) < 1e-3) return 0.0;

        double distance = heightDiff / tan;
        return distance > 0.0 ? distance : 0.0;
    }

    /**
     * Calibration helper: the CAMERA_TILT_DEG that would make the ty estimate read exactly
     * knownFloorIn. Put the robot at a measured distance and compare this to CAMERA_TILT_DEG.
     */
    public static double tiltForKnownDistanceDeg(double tyDegrees, double knownFloorIn) {
        double heightDiff = TAG_CENTER_HEIGHT_IN - CAMERA_LENS_HEIGHT_IN;
        return Math.toDegrees(Math.atan2(heightDiff, knownFloorIn)) - tyDegrees;
    }

    /**
     * How far the Limelight lens is BELOW the tag's center, in inches (negative if above).
     * Shown on the Driver Station as a sanity check: it should match the real height difference.
     * If it looks like a distance instead, the 3D data is not coming through the way this code expects.
     */
    public static double cameraBelowTagInches(LLResultTypes.FiducialResult tag) {
        Position p = cameraPositionInTagSpaceInches(tag);
        return p == null ? 0.0 : p.y;
    }

    private static Position cameraPositionInTagSpaceInches(LLResultTypes.FiducialResult tag) {
        if (tag == null) return null;
        Pose3D pose = tag.getCameraPoseTargetSpace();
        if (pose == null || pose.getPosition() == null) return null;

        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        // All zeros means the Limelight did not send 3D data for this tag
        if (p.x == 0.0 && p.y == 0.0 && p.z == 0.0) return null;
        return p;
    }
}
