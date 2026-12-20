package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

/**
 * The field map and path picking for redAlliancePenaltyFarm and blueAlliancePenaltyFarm (PenaltyFarmAuto).
 * Plain Java with no robot parts, so it can be tested on a laptop.
 *
 * FIELD COORDINATES: inches from the field center, as in MeepMeep: +x right, +y up, heading 0 faces +x,
 * counter-clockwise is positive. Headings are in radians, like Road Runner.
 *
 * HOW IT AVOIDS THE STRUCTURES: every move is a straight line (Road Runner strafeToLinearHeading: the
 * robot turns steadily from its start heading to its end heading on the way). Before a move is used, the
 * robot's 18" square is checked every half inch along it, at the heading it will have there, against the
 * walls and every structure below. A move is only used if the robot stays at least WALL_CLEARANCE_IN from
 * the walls and STRUCTURE_CLEARANCE_IN from every structure the whole way.
 * If the robot was pushed closer than that, the next move must back it away: no turning, at most
 * RESCUE_MAX_IN long, never closer than it already is, and ending clear.
 *
 * THE MAP (red numbers; blue is the same turned 180 degrees around the field center, see rect()):
 *   HIVE (center structure): frame x -20..20, y -25..25, and the CELLS stick out past its ends, so
 *     x -26..26, y -26..26.
 *   FLOWERS: one on each wall, about 8" wide and 6" deep, at (-72, -24), (24, -72), (72, 24), (-24, 72).
 *   The two racks along the walls: x 68..72, y -72..-48 and x -72..-68, y 48..72.
 *   The OTHER alliance's LOADING ZONE (x 24..48, y 61..72 for red), so we don't draw penalties there.
 */
public final class PenaltyFarmPlanner {

    // ---------------------------------------------------------------------------------------------
    // Settings
    // ---------------------------------------------------------------------------------------------
    public static final double FIELD_HALF_IN = 72.0;
    public static final double ROBOT_HALF_IN = 9.0;              // an 18" x 18" robot
    public static final double STRUCTURE_CLEARANCE_IN = 3.0;     // room kept to every structure
    public static final double WALL_CLEARANCE_IN = 2.0;          // room kept to the walls
    // Each random move: this long, turning up to MAX_TURN_DEG either way, at a random top speed.
    public static final double MIN_MOVE_IN = 12.0, MAX_MOVE_IN = 48.0;
    public static final double MAX_TURN_DEG = 90.0;
    public static final double MIN_SPEED_IN_PER_SEC = 25.0, MAX_SPEED_IN_PER_SEC = 50.0;
    // A move that backs the robot away after it was pushed too close to something
    public static final double RESCUE_MAX_IN = 12.0;
    // Random moves tried before giving up for this loop
    private static final int TRIES = 300;
    // How far apart the checks along a move are: no point of the robot moves more than this between two
    private static final double CHECK_STEP_IN = 0.5;
    // Parked when this close to the PARK spot
    public static final double PARK_TOLERANCE_IN = 2.0;
    public static final double PARK_TOLERANCE_DEG = 5.0;

    // Time estimates for a move (a little slower than Road Runner's limits in MecanumDrive.PARAMS:
    // strafing tops out at about 37 in/s there)
    private static final double EST_MAX_SPEED = 37.0, EST_ACCEL = 50.0, EST_DECEL = 30.0;
    private static final double EST_TURN_RATE = Math.PI * 0.8;   // rad/s
    private static final double EST_OVERHEAD_SEC = 0.3, EST_SAFETY = 1.25;

    /** A robot pose: x, y in inches, h (heading) in radians. */
    public static final class Pose {
        public final double x, y, h;
        public Pose(double x, double y, double h) { this.x = x; this.y = y; this.h = h; }
    }

    /** A random move: where it ends, its top speed, and estimates of how long it and the park after it take. */
    public static final class Move {
        public final Pose end;
        public final double speed, seconds, parkSeconds, direction;
        Move(Pose end, double speed, double seconds, double parkSeconds, double direction) {
            this.end = end; this.speed = speed; this.seconds = seconds;
            this.parkSeconds = parkSeconds; this.direction = direction;
        }
    }

    private final double sign;                       // +1 red, -1 blue (turned 180 degrees)
    private final List<double[]> structures = new ArrayList<>();   // {x1, x2, y1, y2}
    private final Pose park;
    private final List<Pose> waypoints = new ArrayList<>();         // around the HIVE, for parking
    private final boolean[][] waypointLinks;                         // waypoint i -> j is clear

    public PenaltyFarmPlanner(boolean red, Pose park) {
        sign = red ? 1.0 : -1.0;
        this.park = park;
        structures.add(rect(-26, 26, -26, 26));      // HIVE
        structures.add(rect(-72, -66, -28, -20));    // FLOWERS
        structures.add(rect(20, 28, -72, -66));
        structures.add(rect(66, 72, 20, 28));
        structures.add(rect(-28, -20, 66, 72));
        structures.add(rect(68, 72, -72, -48));      // racks
        structures.add(rect(-72, -68, 48, 72));
        structures.add(rect(24, 48, 61, 72));        // the other alliance's LOADING ZONE

        // Parking goes from waypoint to waypoint around the HIVE, at the park heading, so the robot never
        // turns while it passes close to things.
        double[][] ring = {{48, 48}, {48, 0}, {48, -48}, {0, -48}, {-48, -48}, {-48, 0}, {-48, 48}, {0, 48}};
        for (double[] p : ring) waypoints.add(new Pose(sign * p[0], sign * p[1], park.h));
        waypoints.add(park);
        int n = waypoints.size();
        waypointLinks = new boolean[n][n];
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++) {
                waypointLinks[i][j] = i != j && moveIsClear(waypoints.get(i), waypoints.get(j));
            }
        }
    }

    /** A red rectangle, turned 180 degrees for blue. Returns {x1, x2, y1, y2} with x1 < x2, y1 < y2. */
    private double[] rect(double x1, double x2, double y1, double y2) {
        return new double[]{Math.min(sign * x1, sign * x2), Math.max(sign * x1, sign * x2),
                Math.min(sign * y1, sign * y2), Math.max(sign * y1, sign * y2)};
    }

    public Pose park() { return park; }

    public boolean atPark(Pose p) {
        return Math.hypot(p.x - park.x, p.y - park.y) <= PARK_TOLERANCE_IN
                && Math.abs(wrap(p.h - park.h)) <= Math.toRadians(PARK_TOLERANCE_DEG);
    }

    // ---------------------------------------------------------------------------------------------
    // Random moves
    // ---------------------------------------------------------------------------------------------

    /**
     * A random straight move from `from` that stays clear of the walls and structures, and from whose end
     * the robot can still drive to PARK. lastDirection (radians, or NaN) is the last move's direction: for
     * the first half of the tries, moves that turn back by more than 135 degrees are skipped, so the robot
     * wanders the field instead of going back and forth. Returns null if nothing was found.
     */
    public Move randomMove(Pose from, Random rng, double lastDirection) {
        boolean rescue = margin(from.x, from.y, from.h) < 0;
        for (int i = 0; i < TRIES; i++) {
            double dir = rng.nextDouble() * 2 * Math.PI;
            if (!rescue && !Double.isNaN(lastDirection) && i < TRIES / 2
                    && Math.abs(wrap(dir - lastDirection)) > Math.toRadians(135)) continue;
            double len = rescue ? RESCUE_MAX_IN * (0.5 + 0.5 * rng.nextDouble())
                    : MIN_MOVE_IN + (MAX_MOVE_IN - MIN_MOVE_IN) * rng.nextDouble();
            if (i > TRIES * 3 / 4) len *= 0.5;   // tight spot: try shorter moves too
            double turn = rescue ? 0.0 : (2 * rng.nextDouble() - 1) * Math.toRadians(MAX_TURN_DEG);
            Pose end = new Pose(from.x + len * Math.cos(dir), from.y + len * Math.sin(dir), wrap(from.h + turn));
            if (!moveIsClear(from, end)) continue;
            double parkSec = parkSeconds(end);
            if (Double.isInfinite(parkSec)) continue;
            double speed = MIN_SPEED_IN_PER_SEC + (MAX_SPEED_IN_PER_SEC - MIN_SPEED_IN_PER_SEC) * rng.nextDouble();
            return new Move(end, speed, moveSeconds(len, turn, speed), parkSec, dir);
        }
        return null;
    }

    // ---------------------------------------------------------------------------------------------
    // Parking
    // ---------------------------------------------------------------------------------------------

    /**
     * The shortest way from `from` to PARK through the waypoints around the HIVE (the first leg also turns
     * to the park heading), as the poses to drive to in order, ending with PARK. null if there is no clear way.
     */
    public List<Pose> parkRoute(Pose from) {
        int n = waypoints.size();          // nodes 0..n-1 = waypoints (n-1 = PARK), node n = from
        double[] cost = new double[n + 1];
        int[] prev = new int[n + 1];
        boolean[] done = new boolean[n + 1];
        java.util.Arrays.fill(cost, Double.POSITIVE_INFINITY);
        java.util.Arrays.fill(prev, -1);
        cost[n] = 0;
        while (true) {
            int u = -1;
            for (int i = 0; i <= n; i++) if (!done[i] && (u < 0 || cost[i] < cost[u])) u = i;
            if (u < 0 || Double.isInfinite(cost[u])) return null;
            if (u == n - 1) break;         // reached PARK
            done[u] = true;
            Pose pu = u == n ? from : waypoints.get(u);
            for (int v = 0; v < n; v++) {
                if (done[v]) continue;
                boolean clear = u == n ? moveIsClear(from, waypoints.get(v)) : waypointLinks[u][v];
                if (!clear) continue;
                Pose pv = waypoints.get(v);
                // Each leg stops at its end, so a leg costs a little extra: fewer, longer legs win
                double c = cost[u] + Math.hypot(pv.x - pu.x, pv.y - pu.y) + 12.0;
                if (c < cost[v]) { cost[v] = c; prev[v] = u; }
            }
        }
        List<Pose> route = new ArrayList<>();
        for (int v = n - 1; v != n; v = prev[v]) route.add(waypoints.get(v));
        Collections.reverse(route);
        return route;
    }

    /** Estimated seconds to drive from `from` to PARK, or infinity if there is no clear way. */
    public double parkSeconds(Pose from) {
        List<Pose> route = parkRoute(from);
        if (route == null) return Double.POSITIVE_INFINITY;
        double total = 0;
        Pose a = from;
        for (Pose b : route) {
            total += moveSeconds(Math.hypot(b.x - a.x, b.y - a.y), wrap(b.h - a.h), MAX_SPEED_IN_PER_SEC);
            a = b;
        }
        return total;
    }

    /** Rough time for one straight move (it starts and ends stopped), with some extra for safety. */
    public static double moveSeconds(double dist, double turn, double speed) {
        double v = Math.min(speed, EST_MAX_SPEED);
        double rampDist = v * v / (2 * EST_ACCEL) + v * v / (2 * EST_DECEL);
        double t;
        if (dist >= rampDist) {
            t = v / EST_ACCEL + v / EST_DECEL + (dist - rampDist) / v;
        } else {
            double peak = Math.sqrt(dist / (1 / (2 * EST_ACCEL) + 1 / (2 * EST_DECEL)));
            t = peak / EST_ACCEL + peak / EST_DECEL;
        }
        t = Math.max(t, Math.abs(turn) / EST_TURN_RATE);
        return (t + EST_OVERHEAD_SEC) * EST_SAFETY;
    }

    // ---------------------------------------------------------------------------------------------
    // Collision checks
    // ---------------------------------------------------------------------------------------------

    /**
     * True if the straight move from a to b (turning steadily from a.h to b.h the short way) is clear.
     * If the robot already starts too close to something (it was pushed), the move must back it away: no
     * turn, at most RESCUE_MAX_IN, never closer than it starts, and ending clear.
     */
    public boolean moveIsClear(Pose a, Pose b) {
        double dist = Math.hypot(b.x - a.x, b.y - a.y);
        double turn = wrap(b.h - a.h);
        double startMargin = margin(a.x, a.y, a.h);
        boolean rescue = startMargin < 0;
        if (rescue && (dist > RESCUE_MAX_IN + 1e-9 || Math.abs(turn) > 1e-6)) return false;
        double floor = rescue ? startMargin - 0.05 : 0.0;
        double cornerRadius = ROBOT_HALF_IN * Math.sqrt(2);
        int steps = Math.max(1, (int) Math.ceil(Math.max(dist, Math.abs(turn) * cornerRadius) / CHECK_STEP_IN));
        for (int i = 1; i <= steps; i++) {
            double t = (double) i / steps;
            if (margin(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.h + t * turn) < floor) return false;
        }
        return margin(b.x, b.y, b.h) >= 0;
    }

    /**
     * How much room the robot has at this pose beyond the clearances: the smallest of (gap to a wall -
     * WALL_CLEARANCE_IN) and (gap to a structure - STRUCTURE_CLEARANCE_IN). Negative = too close.
     */
    public double margin(double x, double y, double h) {
        double c = Math.cos(h), s = Math.sin(h);
        double[] cx = new double[4], cy = new double[4];
        int k = 0;
        for (int dx = -1; dx <= 1; dx += 2) {
            for (int dy = -1; dy <= 1; dy += 2) {
                double lx = dx * ROBOT_HALF_IN, ly = dy * ROBOT_HALF_IN;
                cx[k] = x + c * lx - s * ly;
                cy[k] = y + s * lx + c * ly;
                k++;
            }
        }
        double m = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 4; i++) {
            m = Math.min(m, FIELD_HALF_IN - Math.abs(cx[i]) - WALL_CLEARANCE_IN);
            m = Math.min(m, FIELD_HALF_IN - Math.abs(cy[i]) - WALL_CLEARANCE_IN);
        }
        for (double[] r : structures) {
            m = Math.min(m, gap(x, y, c, s, cx, cy, r) - STRUCTURE_CLEARANCE_IN);
        }
        return m;
    }

    /** The gap between the robot (center x, y, heading cos c / sin s, corners cx, cy) and rectangle r; 0 if they overlap. */
    private static double gap(double x, double y, double c, double s, double[] cx, double[] cy, double[] r) {
        double[] rx = {r[0], r[1], r[1], r[0]}, ry = {r[2], r[2], r[3], r[3]};
        // Overlap test (separating axes: the field's x and y, and the robot's two sides)
        double[][] axes = {{1, 0}, {0, 1}, {c, s}, {-s, c}};
        boolean separated = false;
        for (double[] ax : axes) {
            double aMin = Double.POSITIVE_INFINITY, aMax = Double.NEGATIVE_INFINITY;
            double bMin = Double.POSITIVE_INFINITY, bMax = Double.NEGATIVE_INFINITY;
            for (int i = 0; i < 4; i++) {
                double pa = cx[i] * ax[0] + cy[i] * ax[1];
                double pb = rx[i] * ax[0] + ry[i] * ax[1];
                aMin = Math.min(aMin, pa); aMax = Math.max(aMax, pa);
                bMin = Math.min(bMin, pb); bMax = Math.max(bMax, pb);
            }
            if (aMax < bMin || bMax < aMin) { separated = true; break; }
        }
        if (!separated) return 0.0;
        // Apart: the gap between two convex shapes is from a corner of one to the other shape
        double g = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 4; i++) {
            double dx = Math.max(Math.max(r[0] - cx[i], 0), cx[i] - r[1]);
            double dy = Math.max(Math.max(r[2] - cy[i], 0), cy[i] - r[3]);
            g = Math.min(g, Math.hypot(dx, dy));
            double lx = c * (rx[i] - x) + s * (ry[i] - y);
            double ly = -s * (rx[i] - x) + c * (ry[i] - y);
            g = Math.min(g, Math.hypot(Math.max(Math.abs(lx) - ROBOT_HALF_IN, 0), Math.max(Math.abs(ly) - ROBOT_HALF_IN, 0)));
        }
        return g;
    }

    /** An angle wrapped to -pi..pi. */
    public static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
