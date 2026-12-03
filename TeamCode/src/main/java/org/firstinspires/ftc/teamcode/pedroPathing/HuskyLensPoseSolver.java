package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.teamcode.HuskyLensTagMath;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** Fits tag centers on the field to rays from the calibrated HuskyLens. */
final class HuskyLensPoseSolver {
    private static final double MIN_BASELINE_INCHES = 3;
    private static final double MAX_RANGE_INCHES = 120;
    private static final double MAX_POSITION_CORRECTION = 18;
    private static final double MAX_HEADING_CORRECTION = Math.toRadians(40);
    private static final double MAX_SINGLE_TAG_CORRECTION = 10;
    private static final double MIN_BEARING_DETERMINANT = Math.sin(Math.toRadians(6));
    private static final double BEARING_ERROR_RADIANS = Math.toRadians(2);

    static final class Tag {
        final double x, y, height;

        Tag(double x, double y, double height) {
            this.x = x;
            this.y = y;
            this.height = height;
        }
    }

    static final class Observation {
        final Tag tag;
        final double forward, left, tolerance, weight;
        final boolean widthBased;

        Observation(Tag tag, double forward, double left, boolean widthBased) {
            this.tag = tag;
            this.forward = forward;
            this.left = left;
            this.widthBased = widthBased;
            double range = Math.hypot(forward, left);
            // Apparent width varies with the tag's angle, so give it less weight.
            tolerance = widthBased ? Math.max(2.5, 0.10 * range) : Math.max(1.75, 0.04 * range);
            weight = 1 / (tolerance * tolerance);
        }

        double residual(Pose camera) {
            double cos = Math.cos(camera.getHeading());
            double sin = Math.sin(camera.getHeading());
            return Math.hypot(camera.getX() + forward * cos - left * sin - tag.x,
                    camera.getY() + forward * sin + left * cos - tag.y) / tolerance;
        }
    }

    static final class Fix {
        final Pose pose;
        final int tagCount, widthBasedCount;
        final boolean hasHeading;
        final boolean bearingsOnly;
        final double error;

        Fix(Pose pose, int tagCount, int widthBasedCount, boolean hasHeading, boolean bearingsOnly, double error) {
            this.pose = pose;
            this.tagCount = tagCount;
            this.widthBasedCount = widthBasedCount;
            this.hasHeading = hasHeading;
            this.bearingsOnly = bearingsOnly;
            this.error = error;
        }
    }

    private static final class Bearing {
        final Tag tag;
        final double nx, ny, lineOffset;

        Bearing(Observation observation, double cameraHeading) {
            tag = observation.tag;
            double angle = cameraHeading + Math.atan2(observation.left, observation.forward);
            nx = -Math.sin(angle);
            ny = Math.cos(angle);
            lineOffset = nx * tag.x + ny * tag.y;
        }

        double residual(Pose camera) {
            double dx = tag.x - camera.getX(), dy = tag.y - camera.getY();
            double ahead = ny * dx - nx * dy;
            if (!(ahead > 0 && Math.hypot(dx, dy) <= MAX_RANGE_INCHES)) {
                return Double.POSITIVE_INFINITY;
            }
            return Math.abs(Math.atan2(nx * dx + ny * dy, ahead)) / BEARING_ERROR_RADIANS;
        }
    }

    private final double lensHeight, cameraForward, cameraLeft, cameraYaw;
    private final double sinPitch, cosPitch, fx, fy, cx, cy, tagWidthInches;

    HuskyLensPoseSolver(double height, double forward, double left, double yaw, double pitch,
                       double fx, double fy, double cx, double cy, double tagWidthInches) {
        lensHeight = height;
        cameraForward = forward;
        cameraLeft = left;
        cameraYaw = yaw;
        sinPitch = Math.sin(pitch);
        cosPitch = Math.cos(pitch);
        this.fx = fx;
        this.fy = fy;
        this.cx = cx;
        this.cy = cy;
        this.tagWidthInches = tagWidthInches;
    }

    double bearing(double pixelX, double pixelY) {
        double up = (cy - pixelY) / fy;
        return Math.atan2(-HuskyLensTagMath.horizontalSlope(pixelX, cx, fx), cosPitch - up * sinPitch);
    }

    double headingToTag(Pose robot, Tag tag) {
        double h = robot.getHeading();
        double cameraX = robot.getX() + cameraForward * Math.cos(h) - cameraLeft * Math.sin(h);
        double cameraY = robot.getY() + cameraForward * Math.sin(h) + cameraLeft * Math.cos(h);
        return Math.atan2(tag.y - cameraY, tag.x - cameraX) - cameraYaw;
    }

    Observation observe(Tag tag, double pixelX, double pixelY, double widthPixels) {
        double up = (cy - pixelY) / fy;
        double forwardSlope = cosPitch - up * sinPitch;
        double leftSlope = -HuskyLensTagMath.horizontalSlope(pixelX, cx, fx);
        double verticalSlope = sinPitch + up * cosPitch;
        double heightDifference = tag.height - lensHeight;
        if (lensHeight > 0 && tag.height > 0 && Math.abs(heightDifference) >= 1
                && Math.abs(verticalSlope) >= 0.035) {
            // Measured heights let us intersect the ray with the tag's horizontal plane.
            Observation heightFix = observation(tag, heightDifference / verticalSlope,
                    forwardSlope, leftSlope, false);
            if (heightFix != null) {
                return heightFix;
            }
        }
        // Width gives an approximate depth even when the tag is level with the lens.
        double depth = HuskyLensTagMath.depthFromWidth(tagWidthInches, fx, widthPixels);
        return observation(tag, depth, forwardSlope, leftSlope, true);
    }

    private static Observation observation(Tag tag, double depth, double forwardSlope,
                                           double leftSlope, boolean widthBased) {
        double forward = depth * forwardSlope;
        double left = depth * leftSlope;
        if (!(depth > 0 && forward > 0 && Math.hypot(forward, left) <= MAX_RANGE_INCHES)) {
            return null;
        }
        return new Observation(tag, forward, left, widthBased);
    }

    Fix estimate(List<Observation> observations, Pose predicted, double headingBeforeFirstFix) {
        return estimate(observations, predicted, headingBeforeFirstFix, 1);
    }

    Fix estimate(List<Observation> observations, Pose predicted, double headingBeforeFirstFix, int minimumTags) {
        double fieldHeading = predicted == null ? headingBeforeFirstFix : predicted.getHeading();
        Fix best = null;
        // Each separated pair proposes a pose. Refit using all observations that agree.
        for (int i = 0; i < observations.size(); i++) {
            Observation a = observations.get(i);
            for (int j = i + 1; j < observations.size(); j++) {
                Observation b = observations.get(j);
                double fieldBaseline = Math.hypot(b.tag.x - a.tag.x, b.tag.y - a.tag.y);
                double seenBaseline = Math.hypot(b.forward - a.forward, b.left - a.left);
                if (fieldBaseline < MIN_BASELINE_INCHES || seenBaseline < 2
                        || Math.abs(fieldBaseline - seenBaseline) > 0.6 + 0.35 * fieldBaseline) {
                    continue;
                }
                Pose seed = fitCamera(Arrays.asList(a, b), 0, true);
                Fix candidate = evaluate(observations, seed, predicted, fieldHeading, true, minimumTags);
                best = better(best, candidate);
            }
        }
        if (!Double.isFinite(fieldHeading)
                || (best != null && best.tagCount > observations.size() / 2)) {
            return best;
        }

        // Independent tag bearings can still agree when apparent widths or Hive heights differ.
        Fix angleFix = estimateFromBearings(observations, predicted, fieldHeading, minimumTags);
        if (angleFix != null) {
            return angleFix;
        }
        if (best != null) {
            return best;
        }

        // Field heading lets a single tag anchor x and y, including the first fix.
        double cameraHeading = fieldHeading + cameraYaw;
        for (Observation observation : observations) {
            Pose seed = cameraFromPoint(observation.forward, observation.left,
                    observation.tag.x, observation.tag.y, cameraHeading);
            best = better(best, evaluate(observations, seed, predicted, fieldHeading, false, minimumTags));
        }
        return best;
    }

    private Fix estimateFromBearings(List<Observation> observations, Pose predicted,
                                     double fieldHeading, int minimumTags) {
        int minimum = Math.max(minimumTags, Math.max(2, observations.size() / 2 + 1));
        if (observations.size() < minimum) {
            return null;
        }
        double cameraHeading = fieldHeading + cameraYaw;
        List<Bearing> bearings = new ArrayList<>(observations.size());
        for (Observation observation : observations) {
            bearings.add(new Bearing(observation, cameraHeading));
        }

        Fix best = null;
        for (int i = 0; i < bearings.size(); i++) {
            Bearing a = bearings.get(i);
            for (int j = i + 1; j < bearings.size(); j++) {
                Bearing b = bearings.get(j);
                double determinant = a.nx * b.ny - a.ny * b.nx;
                if (Math.abs(determinant) < MIN_BEARING_DETERMINANT
                        || Math.hypot(a.tag.x - b.tag.x, a.tag.y - b.tag.y) < MIN_BASELINE_INCHES) {
                    continue;
                }
                // Intersect the two lines through the mapped tags in the observed directions.
                Pose seed = new Pose((a.lineOffset * b.ny - a.ny * b.lineOffset) / determinant,
                        (a.nx * b.lineOffset - a.lineOffset * b.nx) / determinant, cameraHeading);
                best = better(best, evaluateBearings(bearings, seed, predicted, minimum));
            }
        }
        return best;
    }

    private Fix evaluateBearings(List<Bearing> bearings, Pose seed, Pose predicted, int minimum) {
        List<Bearing> agreeing = new ArrayList<>();
        double xx = 0, xy = 0, yy = 0, xOffset = 0, yOffset = 0;
        for (Bearing bearing : bearings) {
            if (bearing.residual(seed) > 1) {
                continue;
            }
            agreeing.add(bearing);
            xx += bearing.nx * bearing.nx;
            xy += bearing.nx * bearing.ny;
            yy += bearing.ny * bearing.ny;
            xOffset += bearing.nx * bearing.lineOffset;
            yOffset += bearing.ny * bearing.lineOffset;
        }
        double determinant = xx * yy - xy * xy;
        if (agreeing.size() < minimum || determinant < MIN_BEARING_DETERMINANT * MIN_BEARING_DETERMINANT) {
            return null;
        }

        Pose camera = new Pose((yy * xOffset - xy * yOffset) / determinant,
                (xx * yOffset - xy * xOffset) / determinant, seed.getHeading());
        Pose robot = robotFromCamera(camera);
        if (!onField(robot.getX(), robot.getY())) {
            return null;
        }
        double error = 0;
        int inliers = 0;
        for (Bearing bearing : agreeing) {
            double residual = bearing.residual(camera);
            if (residual <= 1) {
                error += residual * residual;
                inliers++;
            }
        }
        if (inliers < minimum) {
            return null;
        }
        error /= inliers;
        if (predicted != null) {
            double distance = Math.hypot(robot.getX() - predicted.getX(), robot.getY() - predicted.getY());
            if (distance > MAX_POSITION_CORRECTION) {
                return null;
            }
            error += 0.025 * distance;
        }
        return new Fix(robot, inliers, 0, false, true, error);
    }

    private Fix evaluate(List<Observation> observations, Pose seed, Pose predicted,
                         double fieldHeading, boolean fitHeading, int minimumTags) {
        List<Observation> agreeing = new ArrayList<>();
        for (Observation observation : observations) {
            if (observation.residual(seed) <= 1) {
                agreeing.add(observation);
            }
        }
        int minimum = fitHeading ? Math.max(2, (observations.size() + 1) / 2) : 1;
        if (!fitHeading && predicted == null) {
            minimum = observations.size() / 2 + 1;
        }
        minimum = Math.max(minimum, minimumTags);
        if (agreeing.size() < minimum) {
            return null;
        }

        Pose camera = fitCamera(agreeing, seed.getHeading(), fitHeading);
        Pose robot = robotFromCamera(camera);
        double heading = robot.getHeading();
        if (!onField(robot.getX(), robot.getY())) {
            return null;
        }
        double error = 0;
        int inliers = 0, widthBasedCount = 0;
        for (Observation observation : agreeing) {
            double residual = observation.residual(camera);
            if (residual <= 1) {
                error += residual * residual;
                inliers++;
                if (observation.widthBased) {
                    widthBasedCount++;
                }
            }
        }
        if (inliers < minimum) {
            return null;
        }
        error /= inliers;
        if (Double.isFinite(fieldHeading)) {
            double turn = Math.abs(angleDifference(heading, fieldHeading));
            if (turn > MAX_HEADING_CORRECTION) {
                return null;
            }
            error += 0.3 * turn;
        }
        if (predicted != null) {
            double distance = Math.hypot(robot.getX() - predicted.getX(), robot.getY() - predicted.getY());
            if (distance > (fitHeading ? MAX_POSITION_CORRECTION : MAX_SINGLE_TAG_CORRECTION)) {
                return null;
            }
            error += 0.025 * distance;
        }
        return new Fix(robot, inliers, widthBasedCount, fitHeading, false, error);
    }

    private Pose robotFromCamera(Pose camera) {
        double heading = camera.getHeading() - cameraYaw;
        return new Pose(camera.getX() - cameraForward * Math.cos(heading) + cameraLeft * Math.sin(heading),
                camera.getY() - cameraForward * Math.sin(heading) - cameraLeft * Math.cos(heading),
                heading);
    }

    private static Pose fitCamera(List<Observation> observations, double heading, boolean fitHeading) {
        double sum = 0, forward = 0, left = 0, x = 0, y = 0;
        for (Observation observation : observations) {
            double weight = observation.weight;
            sum += weight;
            forward += weight * observation.forward;
            left += weight * observation.left;
            x += weight * observation.tag.x;
            y += weight * observation.tag.y;
        }
        forward /= sum;
        left /= sum;
        x /= sum;
        y /= sum;
        if (fitHeading) {
            double dot = 0, cross = 0;
            for (Observation observation : observations) {
                double df = observation.forward - forward, dl = observation.left - left;
                double dx = observation.tag.x - x, dy = observation.tag.y - y;
                dot += observation.weight * (df * dx + dl * dy);
                cross += observation.weight * (df * dy - dl * dx);
            }
            heading = Math.atan2(cross, dot);
        }
        return cameraFromPoint(forward, left, x, y, heading);
    }

    private static Pose cameraFromPoint(double forward, double left, double x, double y, double heading) {
        return new Pose(x - forward * Math.cos(heading) + left * Math.sin(heading),
                y - forward * Math.sin(heading) - left * Math.cos(heading), heading);
    }

    private static Fix better(Fix best, Fix candidate) {
        if (candidate != null && (best == null || candidate.tagCount > best.tagCount
                || (candidate.tagCount == best.tagCount && candidate.error < best.error))) {
            return candidate;
        }
        return best;
    }

    static double angleDifference(double to, double from) {
        double difference = to - from;
        return Math.atan2(Math.sin(difference), Math.cos(difference));
    }

    static boolean onField(double x, double y) {
        return x >= 0 && x <= 144 && y >= 0 && y <= 144;
    }
}
