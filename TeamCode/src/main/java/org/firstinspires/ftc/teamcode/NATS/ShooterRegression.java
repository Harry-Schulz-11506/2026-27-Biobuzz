package org.firstinspires.ftc.teamcode.NATS;

import com.acmerobotics.dashboard.config.Config;

import java.util.ArrayList;
import java.util.List;

/**
 * Field position -> flywheel RPM, built to be tuned live in FTC Dashboard (open "ShooterRegression").
 *
 * Every shot is one row of FOUR numbers: X, Y, R (the RPM that scored) and V (battery volts, 0 = not recorded).
 */
@Config
public class ShooterRegression {

    public static final double[] DEFAULT_X = {};
    public static final double[] DEFAULT_Y = {};
    public static final double[] DEFAULT_RPM = {};
    public static final double[] DEFAULT_VOLT = {};

    // ---- Voltage ----
    public static double VOLT_RPM_PER_VOLT = 0;  // 0 = off
    public static double VOLT_REF = 12.5;        // battery voltage the table is assumed to be for

    // ---- Reference goal: the goal the table is tuned at. All 4 goals are converted into its frame. ----
    public static double REF_GOAL_X = 56.0;      // RED CELL 2 (default)
    public static double REF_GOAL_Y = 52.0;
    public static boolean MIRROR_FOR_BLUE = true; // BLUE goals: flip X

    // ---- Live-tunable options ----
    public static int FIT_TYPE = 1;              // 1 = IDW, 0 = polynomial fit
    public static double IDW_POWER = 2.0;        // FIT_TYPE 1: higher = nearest row dominates more
    public static double SHOT_OFFSET_RPM = 0;    // added to every prediction

    // ---- Live-tunable shot table (5 input points) ----
    public static double X1 = 29,   Y1 = 6,  R1 = 3061, V1 = 12.58;
    public static double X2 = 10,   Y2 = 10, R2 = 3368, V2 = 11.81;
    public static double X3 = 18.5, Y3 = 8,  R3 = 3315, V3 = 12.17;
    public static double X4 = 24,   Y4 = 11, R4 = 3210, V4 = 12.06;
    public static double X5 = 54,   Y5 = 6,  R5 = 3255, V5 = 11.87;

    private static final int SLOTS = 5;
    private static final double MID = 72.0; // field centre

    private int requestedDegree;
    private int degreeUsed = 0;
    private double rSquared = 1.0;
    private double[] coeffs = new double[6];
    private List<double[]> pts = new ArrayList<>();

    public ShooterRegression(int degree) {
        refit(degree);
    }

    // ---------- table access ----------

    private static double[] slot(int i) {
        switch (i) {
            case 0: return new double[]{X1, Y1, R1, V1};
            case 1: return new double[]{X2, Y2, R2, V2};
            case 2: return new double[]{X3, Y3, R3, V3};
            case 3: return new double[]{X4, Y4, R4, V4};
            case 4: return new double[]{X5, Y5, R5, V5};
            default: return new double[]{0, 0, 0, 0};
        }
    }

    private static void setSlot(int i, double x, double y, double r, double v) {
        switch (i) {
            case 0: X1 = x; Y1 = y; R1 = r; V1 = v; break;
            case 1: X2 = x; Y2 = y; R2 = r; V2 = v; break;
            case 2: X3 = x; Y3 = y; R3 = r; V3 = v; break;
            case 3: X4 = x; Y4 = y; R4 = r; V4 = v; break;
            case 4: X5 = x; Y5 = y; R5 = r; V5 = v; break;
            default: break;
        }
    }

    /** Rows currently in the table (empty rows skipped), each {x, y, rpm, volts}. */
    private static List<double[]> readTable() {
        List<double[]> list = new ArrayList<>();
        for (int i = 0; i < SLOTS; i++) {
            double[] s = slot(i);
            if (s[2] > 0) list.add(s);
        }
        return list;
    }

    // ---------- API used by MainTeleOp / AutoActions ----------

    public boolean usingRecorded() { return recordedCount() > 0; }
    public int recordedCount() { return Math.max(0, readTable().size() - DEFAULT_RPM.length); }
    public int getRequestedDegree() { return requestedDegree; }
    public int getDegreeUsed() { return degreeUsed; }
    public double getRSquared() { return rSquared; }
    public double[] getCoefficients() { return coeffs.clone(); }

    /** Robot X moved into the reference goal's frame. */
    public static double referenceX(double x, double goalX, boolean blue) {
        double dx = x - goalX;
        return REF_GOAL_X + ((blue && MIRROR_FOR_BLUE) ? -dx : dx);
    }

    /** Robot Y moved into the reference goal's frame. */
    public static double referenceY(double y, double goalY) {
        return REF_GOAL_Y + (y - goalY);
    }

    /** Adds a shot taken at the selected goal. */
    public void addSample(double x, double y, double goalX, double goalY, boolean blue, double rpm, double volts) {
        addReferenceSample(referenceX(x, goalX, blue), referenceY(y, goalY), rpm, volts);
    }

    /** Adds a row that is already in the reference frame. */
    public void addReferenceSample(double x, double y, double rpm, double volts) {
        for (int i = 0; i < SLOTS; i++) {
            if (slot(i)[2] <= 0) { setSlot(i, x, y, rpm, volts); refit(requestedDegree); return; }
        }
        int nearest = 0;
        double best = Double.MAX_VALUE;
        for (int i = 0; i < SLOTS; i++) {
            double[] s = slot(i);
            double d = Math.hypot(s[0] - x, s[1] - y);
            if (d < best) { best = d; nearest = i; }
        }
        setSlot(nearest, x, y, rpm, volts);
        refit(requestedDegree);
    }

    /** Puts the table back to the built-in measured shots and clears the offset. */
    public void clearRecorded() {
        for (int i = 0; i < SLOTS; i++) {
            if (i < DEFAULT_RPM.length) setSlot(i, DEFAULT_X[i], DEFAULT_Y[i], DEFAULT_RPM[i], DEFAULT_VOLT[i]);
            else setSlot(i, 0, 0, 0, 0);
        }
        SHOT_OFFSET_RPM = 0;
        refit(requestedDegree);
    }

    /** The table as "(x,y):rpm" entries, for copying into the defaults. */
    public String describeSamples() {
        StringBuilder sb = new StringBuilder();
        for (double[] s : readTable()) {
            if (sb.length() > 0) sb.append(", ");
            sb.append(String.format("(%.1f,%.1f):%.0f", s[0], s[1], s[2]));
            if (s[3] > 0) sb.append(String.format("@%.1fV", s[3]));
        }
        return sb.toString();
    }

    public double getVoltageEffectRpmPerVolt() {
        List<double[]> v = new ArrayList<>();
        for (double[] s : pts) if (s[3] > 0) v.add(s);
        if (v.size() < 5) return Double.NaN;
        double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
        for (double[] s : v) { lo = Math.min(lo, s[3]); hi = Math.max(hi, s[3]); }
        if (hi - lo < 0.3) return Double.NaN;
        int m = 4;
        double[][] a = new double[m][m + 1];
        for (double[] s : v) {
            double[] b = {1, (s[0] - MID) / MID, (s[1] - MID) / MID, s[3] - VOLT_REF};
            for (int i = 0; i < m; i++) {
                for (int j = 0; j < m; j++) a[i][j] += b[i] * b[j];
                a[i][m] += b[i] * s[2];
            }
        }
        double[] sol = solve(a, m, 1e-9);
        return sol == null ? Double.NaN : sol[3];
    }

    public String describeVoltageEffect() {
        int n = 0;
        double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
        for (double[] s : pts) if (s[3] > 0) { n++; lo = Math.min(lo, s[3]); hi = Math.max(hi, s[3]); }
        double e = getVoltageEffectRpmPerVolt();
        if (Double.isNaN(e)) return String.format("not enough voltage data yet (%d rows with volts, need 5+ over 0.3 V+)", n);
        String trust = (n < 10 || hi - lo < 1.0) ? "weak: too few rows or too narrow a voltage range" : "ok";
        return String.format("%+.0f RPM/V from %d rows (%.1f-%.1f V), %s", e, n, lo, hi, trust);
    }

    public String describeErrors() {
        StringBuilder sb = new StringBuilder();
        for (double[] s : pts) {
            if (sb.length() > 0) sb.append(", ");
            sb.append(String.format("(%.1f,%.1f):%+.0f", s[0], s[1], evaluate(s[0], s[1]) - s[2]));
        }
        return sb.toString();
    }

    public double predict(double x, double y, double goalX, double goalY, boolean blue,
                          double volts, double minRpm, double maxRpm) {
        refit(requestedDegree);
        double r = evaluate(referenceX(x, goalX, blue), referenceY(y, goalY)) + SHOT_OFFSET_RPM;
        if (volts > 0) r += VOLT_RPM_PER_VOLT * (volts - VOLT_REF);
        return Math.max(minRpm, Math.min(maxRpm, r));
    }

    public void refit(int degree) {
        requestedDegree = Math.max(0, Math.min(2, degree));
        pts = readTable();
        coeffs = new double[6];
        degreeUsed = 0;
        rSquared = 1.0;
        if (pts.isEmpty()) return;

        if (FIT_TYPE == 1) {
            degreeUsed = 1;
            return;
        }
        fitPoly(requestedDegree);
        rSquared = computeR2();
    }

    private double evaluate(double x, double y) {
        if (pts.isEmpty()) return 0;
        if (pts.size() == 1) return pts.get(0)[2];
        if (FIT_TYPE == 1) return idw(x, y);
        double u = (x - MID) / MID, v = (y - MID) / MID;
        return coeffs[0] + coeffs[1] * u + coeffs[2] * v + coeffs[3] * u * u + coeffs[4] * u * v + coeffs[5] * v * v;
    }

    private double idw(double x, double y) {
        double num = 0, den = 0;
        for (double[] p : pts) {
            double d = Math.hypot(x - p[0], y - p[1]);
            if (d < 1e-6) return p[2];
            double w = 1.0 / Math.pow(d, Math.max(0.1, IDW_POWER));
            num += w * p[2];
            den += w;
        }
        return num / den;
    }

    private static double[] basis(int terms, double u, double v) {
        double[] all = {1, u, v, u * u, u * v, v * v};
        double[] b = new double[terms];
        System.arraycopy(all, 0, b, 0, terms);
        return b;
    }

    private void fitPoly(int degree) {
        int terms = degree == 0 ? 1 : (degree == 1 ? 3 : 6);
        while (terms > 1 && pts.size() < terms) { degree--; terms = degree == 0 ? 1 : (degree == 1 ? 3 : 6); }
        double[][] a = new double[terms][terms + 1];
        for (double[] p : pts) {
            double[] b = basis(terms, (p[0] - MID) / MID, (p[1] - MID) / MID);
            for (int i = 0; i < terms; i++) {
                for (int j = 0; j < terms; j++) a[i][j] += b[i] * b[j];
                a[i][terms] += b[i] * p[2];
            }
        }
        double[] sol = solve(a, terms, 1e-6);
        coeffs = new double[6];
        if (sol == null) {
            double mean = 0;
            for (double[] p : pts) mean += p[2];
            coeffs[0] = mean / pts.size();
            degreeUsed = 0;
            return;
        }
        System.arraycopy(sol, 0, coeffs, 0, terms);
        degreeUsed = degree;
    }

    private static double[] solve(double[][] a, int m, double ridge) {
        for (int i = 0; i < m; i++) a[i][i] += ridge;
        for (int col = 0; col < m; col++) {
            int pivot = col;
            for (int r = col + 1; r < m; r++) if (Math.abs(a[r][col]) > Math.abs(a[pivot][col])) pivot = r;
            double[] tmp = a[col]; a[col] = a[pivot]; a[pivot] = tmp;
            if (Math.abs(a[col][col]) < 1e-12) return null;
            for (int r = col + 1; r < m; r++) {
                double f = a[r][col] / a[col][col];
                for (int c = col; c <= m; c++) a[r][c] -= f * a[col][c];
            }
        }
        double[] x = new double[m];
        for (int i = m - 1; i >= 0; i--) {
            double sum = a[i][m];
            for (int j = i + 1; j < m; j++) sum -= a[i][j] * x[j];
            x[i] = sum / a[i][i];
        }
        return x;
    }

    private double computeR2() {
        double mean = 0;
        for (double[] p : pts) mean += p[2];
        mean /= pts.size();
        double tot = 0, res = 0;
        for (double[] p : pts) {
            double e = p[2] - evaluate(p[0], p[1]);
            res += e * e;
            tot += (p[2] - mean) * (p[2] - mean);
        }
        return tot < 1e-9 ? 1.0 : 1.0 - res / tot;
    }
}
