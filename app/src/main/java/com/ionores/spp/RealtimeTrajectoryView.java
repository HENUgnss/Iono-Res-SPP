package com.ionores.spp;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.util.AttributeSet;
import android.view.View;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Horizontal local N/E scatter and trajectory plot for realtime SPP. */
public final class RealtimeTrajectoryView extends View {
    private static final int MAX_FORWARD_POINTS = 20_000;
    private static final int MAX_MARKERS_PER_SERIES = 1_500;

    private int colorSpp;
    private int colorGrid;
    private int colorAxis;
    private int colorText;
    private int colorTextSecondary;

    private static final double WGS84_A = 6_378_137.0;
    private static final double WGS84_E2 = 6.6943799901413165e-3;

    private final List<Point> spp = new ArrayList<>();
    private final Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Path path = new Path();
    private final RectF plotRect = new RectF();
    private final double[] localBuffer = new double[2];

    @Nullable private Reference reference;
    private final float density;
    private final float scaledDensity;

    public RealtimeTrajectoryView(Context context) {
        super(context);
        density = getResources().getDisplayMetrics().density;
        scaledDensity = getResources().getDisplayMetrics().scaledDensity;
        init();
    }

    public RealtimeTrajectoryView(Context context, @Nullable AttributeSet attrs) {
        super(context, attrs);
        density = getResources().getDisplayMetrics().density;
        scaledDensity = getResources().getDisplayMetrics().scaledDensity;
        init();
    }

    private void init() {
        paint.setStrokeCap(Paint.Cap.ROUND);
        paint.setStrokeJoin(Paint.Join.ROUND);
        colorSpp = getContext().getColor(R.color.ionospp_primary);
        colorGrid = getContext().getColor(R.color.ionospp_plot_grid);
        colorAxis = getContext().getColor(R.color.ionospp_plot_axis);
        colorText = getContext().getColor(R.color.ionospp_text_primary);
        colorTextSecondary = getContext().getColor(R.color.ionospp_text_secondary);
        setBackgroundResource(R.drawable.bg_surface);
        setClipToOutline(true);
        setContentDescription("Horizontal position plot: East versus North in metres");
    }

    public void clearTracks() {
        spp.clear();
        reference = null;
        invalidate();
    }

    public void addSpp(@Nullable SppResult result) {
        if (result == null || !finiteLlh(result.lat, result.lon)) return;
        Point point = new Point(result.lat, result.lon, finiteHeight(result.height), 0);
        ensureReference(point);
        if (BuildConfig.CPP_CORE) {
            IonoSppNative.realtimeLocalEn(point.lat, point.lon, point.height,
                    reference.lat, reference.lon, reference.height, localBuffer);
            point.east = localBuffer[0];
            point.north = localBuffer[1];
        }
        appendBounded(spp, point);
        invalidate();
    }

    @Override
    protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        int width = getWidth();
        int height = getHeight();
        if (width <= 0 || height <= 0) return;

        drawHeader(canvas, width);
        float left = dp(48.0f);
        float right = width - dp(12.0f);
        float top = dp(64.0f);
        float bottom = height - dp(32.0f);
        if (right <= left || bottom <= top) return;
        plotRect.set(left, top, right, bottom);

        Reference ref = reference;
        if (ref == null) {
            paint.setStyle(Paint.Style.FILL);
            paint.setColor(colorTextSecondary);
            paint.setTextSize(sp(12.0f));
            paint.setTextAlign(Paint.Align.CENTER);
            canvas.drawText("Waiting for a valid position...", plotRect.centerX(),
                    plotRect.centerY(), paint);
            paint.setTextAlign(Paint.Align.LEFT);
            drawPlotFrame(canvas);
            return;
        }

        Bounds bounds = new Bounds();
        bounds.include(0.0, 0.0);
        include(bounds, spp, ref);
        bounds.expandMinimum(2.0);
        bounds.pad(0.08);
        Viewport viewport = Viewport.equalScale(bounds, plotRect);

        drawGridAndAxes(canvas, viewport);
        int save = canvas.save();
        canvas.clipRect(plotRect);
        // Like androidGnss PlotPvt: show every fix as a marker and time order as a thin line.
        drawSeries(canvas, spp, ref, viewport, colorSpp, true, false);
        canvas.restoreToCount(save);
        drawPlotFrame(canvas);
    }

    private void drawHeader(Canvas canvas, int width) {
        paint.setStyle(Paint.Style.FILL);
        paint.setTextAlign(Paint.Align.LEFT);
        paint.setColor(colorText);
        paint.setTextSize(sp(13.0f));
        paint.setFakeBoldText(true);
        canvas.drawText("Horizontal position (local N/E)", dp(10.0f), dp(17.0f), paint);
        paint.setFakeBoldText(false);

        float legendY = dp(36.0f);
        float x = dp(10.0f);
        x = drawLegendItem(canvas, x, legendY, colorSpp, "SPP " + spp.size(), true);

        Reference ref = reference;
        if (ref != null) {
            paint.setTextSize(sp(9.0f));
            paint.setColor(colorTextSecondary);
            String label = String.format(Locale.US, "Ref %.6f deg, %.6f deg", ref.lat, ref.lon);
            paint.setTextAlign(Paint.Align.RIGHT);
            canvas.drawText(label, width - dp(10.0f), dp(54.0f), paint);
            paint.setTextAlign(Paint.Align.LEFT);
        }
    }

    private float drawLegendItem(Canvas canvas, float x, float y, int color,
                                 String label, boolean crossMarker) {
        float symbolStart = x;
        float symbolEnd = x + dp(13.0f);
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(crossMarker ? dp(0.7f) : dp(1.5f));
        paint.setColor(color);
        canvas.drawLine(symbolStart, y - dp(2.0f), symbolEnd, y - dp(2.0f), paint);
        if (crossMarker) {
            drawCross(canvas, 0.5f * (symbolStart + symbolEnd), y - dp(2.0f), dp(1.8f));
        } else {
            paint.setStyle(Paint.Style.FILL);
            canvas.drawCircle(0.5f * (symbolStart + symbolEnd), y - dp(2.0f), dp(1.6f), paint);
        }
        paint.setStyle(Paint.Style.FILL);
        paint.setTextSize(sp(10.0f));
        paint.setColor(color);
        canvas.drawText(label, symbolEnd + dp(3.0f), y, paint);
        return symbolEnd + dp(3.0f) + paint.measureText(label);
    }

    private void drawGridAndAxes(Canvas canvas, Viewport viewport) {
        double step = niceStep(dp(52.0f) / viewport.pixelsPerMetre);
        paint.setTextSize(sp(8.5f));
        paint.setFakeBoldText(false);

        double firstE = Math.ceil(viewport.minE / step) * step;
        for (double east = firstE; east <= viewport.maxE + step * 1.0e-9; east += step) {
            float x = viewport.x(east);
            boolean zero = Math.abs(east) < step * 1.0e-8;
            paint.setStyle(Paint.Style.STROKE);
            paint.setStrokeWidth(zero ? dp(1.0f) : dp(0.55f));
            paint.setColor(zero ? colorAxis : colorGrid);
            canvas.drawLine(x, plotRect.top, x, plotRect.bottom, paint);
            paint.setStyle(Paint.Style.FILL);
            paint.setColor(colorText);
            paint.setTextAlign(Paint.Align.CENTER);
            canvas.drawText(formatTick(east, step), x, plotRect.bottom + dp(12.0f), paint);
        }

        double firstN = Math.ceil(viewport.minN / step) * step;
        for (double north = firstN; north <= viewport.maxN + step * 1.0e-9; north += step) {
            float y = viewport.y(north);
            boolean zero = Math.abs(north) < step * 1.0e-8;
            paint.setStyle(Paint.Style.STROKE);
            paint.setStrokeWidth(zero ? dp(1.0f) : dp(0.55f));
            paint.setColor(zero ? colorAxis : colorGrid);
            canvas.drawLine(plotRect.left, y, plotRect.right, y, paint);
            paint.setStyle(Paint.Style.FILL);
            paint.setColor(colorText);
            paint.setTextAlign(Paint.Align.RIGHT);
            canvas.drawText(formatTick(north, step), plotRect.left - dp(4.0f),
                    y + dp(3.0f), paint);
        }

        paint.setTextSize(sp(10.0f));
        paint.setColor(colorText);
        paint.setTextAlign(Paint.Align.RIGHT);
        canvas.drawText("E (m)", plotRect.right, getHeight() - dp(5.0f), paint);
        paint.setTextAlign(Paint.Align.LEFT);
        canvas.drawText("N (m)", dp(5.0f), plotRect.top - dp(4.0f), paint);
    }

    private void drawPlotFrame(Canvas canvas) {
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(dp(0.8f));
        paint.setColor(colorAxis);
        canvas.drawRect(plotRect, paint);
    }

    private void drawSeries(Canvas canvas, List<Point> points, Reference ref,
                            Viewport viewport, int color, boolean faintTrack,
                            boolean breakAtSegments) {
        if (points.isEmpty()) return;
        path.reset();
        boolean first = true;
        int previousSegment = Integer.MIN_VALUE;
        for (Point point : points) {
            toLocal(point, ref, localBuffer);
            float x = viewport.x(localBuffer[0]);
            float y = viewport.y(localBuffer[1]);
            if (first || (breakAtSegments && point.segmentId != previousSegment)) {
                path.moveTo(x, y);
                first = false;
            } else {
                path.lineTo(x, y);
            }
            previousSegment = point.segmentId;
        }
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(faintTrack ? dp(0.65f) : dp(1.45f));
        paint.setColor(withAlpha(color, faintTrack ? 55 : 205));
        canvas.drawPath(path, paint);

        int stride = Math.max(1, (points.size() + MAX_MARKERS_PER_SERIES - 1)
                / MAX_MARKERS_PER_SERIES);
        paint.setColor(withAlpha(color, faintTrack ? 165 : 225));
        for (int i = 0; i < points.size(); i += stride) {
            Point point = points.get(i);
            toLocal(point, ref, localBuffer);
            float x = viewport.x(localBuffer[0]);
            float y = viewport.y(localBuffer[1]);
            if (faintTrack) {
                paint.setStyle(Paint.Style.STROKE);
                paint.setStrokeWidth(dp(0.75f));
                drawCross(canvas, x, y, dp(1.6f));
            } else {
                paint.setStyle(Paint.Style.FILL);
                canvas.drawCircle(x, y, dp(1.45f), paint);
            }
        }

        Point latest = points.get(points.size() - 1);
        toLocal(latest, ref, localBuffer);
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(dp(1.25f));
        paint.setColor(color);
        canvas.drawCircle(viewport.x(localBuffer[0]), viewport.y(localBuffer[1]),
                dp(3.2f), paint);
    }

    private void drawCross(Canvas canvas, float x, float y, float radius) {
        canvas.drawLine(x - radius, y - radius, x + radius, y + radius, paint);
        canvas.drawLine(x - radius, y + radius, x + radius, y - radius, paint);
    }

    private void ensureReference(Point point) {
        if (reference == null) reference = new Reference(point);
    }

    private static void appendBounded(List<Point> points, Point point) {
        if (points.size() >= MAX_FORWARD_POINTS) points.remove(0);
        points.add(point);
    }

    private static boolean finiteLlh(double lat, double lon) {
        return Double.isFinite(lat) && Double.isFinite(lon)
                && Math.abs(lat) <= 90.0 && Math.abs(lon) <= 180.0;
    }

    private static double finiteHeight(double height) {
        return Double.isFinite(height) ? height : 0.0;
    }

    /** Convert WGS-84 geodetic coordinates to local EN using an ECEF-to-NED rotation. */
    private static void toLocal(Point point, Reference ref, double[] outEastNorth) {
        if (BuildConfig.CPP_CORE) {
            outEastNorth[0] = point.east;
            outEastNorth[1] = point.north;
            return;
        }
        double lat = Math.toRadians(point.lat);
        double lon = Math.toRadians(point.lon);
        double sinLat = Math.sin(lat);
        double cosLat = Math.cos(lat);
        double sinLon = Math.sin(lon);
        double cosLon = Math.cos(lon);
        double n = WGS84_A / Math.sqrt(1.0 - WGS84_E2 * sinLat * sinLat);
        double x = (n + point.height) * cosLat * cosLon;
        double y = (n + point.height) * cosLat * sinLon;
        double z = (n * (1.0 - WGS84_E2) + point.height) * sinLat;
        double dx = x - ref.x;
        double dy = y - ref.y;
        double dz = z - ref.z;
        outEastNorth[0] = -ref.sinLon * dx + ref.cosLon * dy;
        outEastNorth[1] = -ref.sinLat * ref.cosLon * dx
                - ref.sinLat * ref.sinLon * dy + ref.cosLat * dz;
    }

    private static void include(Bounds bounds, List<Point> points, Reference ref) {
        double[] en = new double[2];
        for (Point point : points) {
            toLocal(point, ref, en);
            if (Double.isFinite(en[0]) && Double.isFinite(en[1])) {
                bounds.include(en[0], en[1]);
            }
        }
    }

    private float dp(float value) {
        return value * density;
    }

    private float sp(float value) {
        return value * scaledDensity;
    }

    private static int withAlpha(int color, int alpha) {
        return Color.argb(alpha, Color.red(color), Color.green(color), Color.blue(color));
    }

    private static double niceStep(double rawStep) {
        if (!Double.isFinite(rawStep) || rawStep <= 0.0) return 1.0;
        double exponent = Math.floor(Math.log10(rawStep));
        double magnitude = Math.pow(10.0, exponent);
        double fraction = rawStep / magnitude;
        double niceFraction;
        if (fraction <= 1.0) niceFraction = 1.0;
        else if (fraction <= 2.0) niceFraction = 2.0;
        else if (fraction <= 5.0) niceFraction = 5.0;
        else niceFraction = 10.0;
        return niceFraction * magnitude;
    }

    private static String formatTick(double value, double step) {
        if (Math.abs(value) < step * 1.0e-8) value = 0.0;
        int decimals = step >= 1.0 ? 0 : Math.min(3,
                Math.max(1, (int) Math.ceil(-Math.log10(step))));
        return String.format(Locale.US, "% ." + decimals + "f", value).trim();
    }

    private static final class Point {
        final double lat;
        final double lon;
        final double height;
        final int segmentId;
        double east;
        double north;

        Point(double lat, double lon, double height, int segmentId) {
            this.lat = lat;
            this.lon = lon;
            this.height = height;
            this.segmentId = segmentId;
        }
    }

    private static final class Reference {
        final double lat;
        final double lon;
        final double height;
        final double x;
        final double y;
        final double z;
        final double sinLat;
        final double cosLat;
        final double sinLon;
        final double cosLon;

        Reference(Point point) {
            lat = point.lat;
            lon = point.lon;
            height = point.height;
            double latRad = Math.toRadians(point.lat);
            double lonRad = Math.toRadians(point.lon);
            sinLat = Math.sin(latRad);
            cosLat = Math.cos(latRad);
            sinLon = Math.sin(lonRad);
            cosLon = Math.cos(lonRad);
            double n = WGS84_A / Math.sqrt(1.0 - WGS84_E2 * sinLat * sinLat);
            x = (n + point.height) * cosLat * cosLon;
            y = (n + point.height) * cosLat * sinLon;
            z = (n * (1.0 - WGS84_E2) + point.height) * sinLat;
        }
    }

    private static final class Bounds {
        double minE = Double.POSITIVE_INFINITY;
        double maxE = Double.NEGATIVE_INFINITY;
        double minN = Double.POSITIVE_INFINITY;
        double maxN = Double.NEGATIVE_INFINITY;

        void include(double east, double north) {
            minE = Math.min(minE, east);
            maxE = Math.max(maxE, east);
            minN = Math.min(minN, north);
            maxN = Math.max(maxN, north);
        }

        void expandMinimum(double minimumSpan) {
            if (maxE - minE < minimumSpan) {
                double center = 0.5 * (maxE + minE);
                minE = center - minimumSpan / 2.0;
                maxE = center + minimumSpan / 2.0;
            }
            if (maxN - minN < minimumSpan) {
                double center = 0.5 * (maxN + minN);
                minN = center - minimumSpan / 2.0;
                maxN = center + minimumSpan / 2.0;
            }
        }

        void pad(double fraction) {
            double padE = (maxE - minE) * fraction;
            double padN = (maxN - minN) * fraction;
            minE -= padE;
            maxE += padE;
            minN -= padN;
            maxN += padN;
        }
    }

    private static final class Viewport {
        final RectF rect;
        final double minE;
        final double maxE;
        final double minN;
        final double maxN;
        final double pixelsPerMetre;

        private Viewport(RectF rect, double minE, double maxE, double minN, double maxN,
                         double pixelsPerMetre) {
            this.rect = rect;
            this.minE = minE;
            this.maxE = maxE;
            this.minN = minN;
            this.maxN = maxN;
            this.pixelsPerMetre = pixelsPerMetre;
        }

        static Viewport equalScale(Bounds bounds, RectF rect) {
            double spanE = bounds.maxE - bounds.minE;
            double spanN = bounds.maxN - bounds.minN;
            double pixelsPerMetre = Math.min(rect.width() / spanE, rect.height() / spanN);
            double visibleE = rect.width() / pixelsPerMetre;
            double visibleN = rect.height() / pixelsPerMetre;
            double centerE = 0.5 * (bounds.minE + bounds.maxE);
            double centerN = 0.5 * (bounds.minN + bounds.maxN);
            return new Viewport(rect,
                    centerE - visibleE / 2.0, centerE + visibleE / 2.0,
                    centerN - visibleN / 2.0, centerN + visibleN / 2.0,
                    pixelsPerMetre);
        }

        float x(double east) {
            return (float) (rect.left + (east - minE) * pixelsPerMetre);
        }

        float y(double north) {
            return (float) (rect.bottom - (north - minN) * pixelsPerMetre);
        }
    }
}
