package org.firstinspires.ftc.teamcode.Helper;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Collects numbers and averages them, but throws out the ones that "jump".
 *
 * How it decides what a jump is (median + MAD, a sturdier version of mean + standard deviation):
 *   1. median = the middle value
 *   2. MAD    = the middle of how far each value is from the median (typical spread)
 *   3. a value is an outlier if it's more than 3 x spread away from the median
 * Standard deviation gets dragged around by the very outliers we're trying to remove; the median doesn't.
 *
 * Outliers get removed every time the list fills up, then it keeps collecting, so isReady() only
 * turns true once there are `size` CLEAN values.
 */
public class RobustAverager {
    public static double OUTLIER_SCALE = 3.0;

    private final int size;
    private final double minSpread; // never call anything within this of the median an outlier
    private final List<Double> values = new ArrayList<>();

    /**
     * @param size      how many clean values to collect
     * @param minSpread smallest allowed outlier window. Stops it from rejecting everything when the
     *                  values are almost identical (MAD near 0).
     */
    public RobustAverager(int size, double minSpread) {
        this.size = size;
        this.minSpread = minSpread;
    }

    public void add(double value) {
        values.add(value);
        if (values.size() >= size) removeOutliers();
    }

    /** True once `size` values that survived the outlier check have been collected. */
    public boolean isReady() {
        return values.size() >= size;
    }

    public int count() {
        return values.size();
    }

    public double average() {
        double sum = 0;
        for (double v : values) sum += v;
        return values.isEmpty() ? 0 : sum / values.size();
    }

    /** Middle of the values collected so far. Safe to read before isReady(): one bad frame can't drag it. */
    public double median() {
        return median(values);
    }

    /** Standard deviation of the values kept (how much they still disagree after outliers are removed). */
    public double spread() {
        int n = values.size();
        if (n < 2) return 0;
        double mean = average(), sumSq = 0;
        for (double v : values) sumSq += (v - mean) * (v - mean);
        return Math.sqrt(sumSq / (n - 1));
    }

    public void clear() {
        values.clear();
    }

    private void removeOutliers() {
        double median = median(values);

        List<Double> distances = new ArrayList<>();
        for (double v : values) distances.add(Math.abs(v - median));
        double spread = 1.4826 * median(distances); // 1.4826 turns MAD into "standard deviation" units

        double limit = Math.max(minSpread, OUTLIER_SCALE * spread);
        values.removeIf(v -> Math.abs(v - median) > limit);
    }

    /** Middle value of a list (average of the two middle ones if the count is even). */
    public static double median(List<Double> list) {
        List<Double> sorted = new ArrayList<>(list);
        Collections.sort(sorted);
        int n = sorted.size();
        if (n == 0) return 0;
        return (n % 2 == 1) ? sorted.get(n / 2) : (sorted.get(n / 2 - 1) + sorted.get(n / 2)) / 2;
    }
}
