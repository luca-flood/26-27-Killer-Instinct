package org.firstinspires.ftc.teamcode.Mechanism;

import java.util.Locale;

/** Converts a MegaTag1 pose from one flat HIVE reference map into the field frame. */
final class HiveHingeSolver {
    // Geometry and acceptance limits from BluePower's derivation:
    // https://github.com/BluePowerRobotics/Team19725_BIOBUZZ/blob/6b788b4ba7fff43350b1a4c0c4ee96eb09ea0fdd/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Processors/VisionLocalizer/OneMap_MT1Localizer.md
    private static final double HINGE_HEIGHT_IN = 43.95;
    private static final double MAX_TILT_RAD = Math.toRadians(35.0);
    private static final double MAX_PITCH_ERROR_RAD = Math.toRadians(10.0);
    private static final double EPSILON = 1e-12;

    enum Status {
        SOLVED,
        NON_FINITE_POSE,
        NO_FLOOR_INTERSECTION,
        TILT_OUT_OF_RANGE,
        PITCH_MISMATCH,
        UNDEFINED_HEADING
    }

    static final class Result {
        final Status status;
        final String rejectionReason;
        final double hiveAngleRad;
        final double correctedXIn;
        final double correctedYIn;
        final double correctedYawRad;
        final double orientationXIn;

        private Result(Status status, String rejectionReason, double hiveAngleRad, double correctedXIn,
                       double correctedYIn, double correctedYawRad, double orientationXIn) {
            this.status = status;
            this.rejectionReason = rejectionReason;
            this.hiveAngleRad = hiveAngleRad;
            this.correctedXIn = correctedXIn;
            this.correctedYIn = correctedYIn;
            this.correctedYawRad = correctedYawRad;
            this.orientationXIn = orientationXIn;
        }

        boolean isValid() {
            return status == Status.SOLVED;
        }
    }

    private HiveHingeSolver() {}

    /** Raw positions are inches from field center, with tile height at Z=0. Angles are radians. */
    static Result solve(double rawXIn, double rawYIn, double rawZIn,
                        double rawYawRad, double rawPitchRad, double rawRollRad) {
        if (!Double.isFinite(rawXIn) || !Double.isFinite(rawYIn) || !Double.isFinite(rawZIn)
                || !Double.isFinite(rawYawRad) || !Double.isFinite(rawPitchRad)
                || !Double.isFinite(rawRollRad)) {
            return rejected(Status.NON_FINITE_POSE, "Invalid MT1 position or orientation");
        }

        // Solve x' sin(phi) + (z' - h) cos(phi) = -h using phase and radius.
        double hingeRelativeZ = rawZIn - HINGE_HEIGHT_IN;
        double radius = Math.hypot(rawXIn, hingeRelativeZ);
        if (!Double.isFinite(radius)) {
            return rejected(Status.NON_FINITE_POSE, "Invalid hinge distance");
        }
        // The measured up vector gives a tilt estimate independent of the floor constraint.
        double cosRawYaw = Math.cos(rawYawRad);
        double cosRawPitch = Math.cos(rawPitchRad);
        double upX = cosRawYaw * Math.sin(rawPitchRad) * Math.cos(rawRollRad)
                + Math.sin(rawYawRad) * Math.sin(rawRollRad);
        double upZ = cosRawPitch * Math.cos(rawRollRad);
        double observedTilt = Math.atan2(upX, upZ);
        double orientationX = Math.cos(observedTilt) * rawXIn - Math.sin(observedTilt) * hingeRelativeZ;
        if (radius + EPSILON < HINGE_HEIGHT_IN) {
            String reason = String.format(Locale.US, "Floor gap %.2f in, using orientation", HINGE_HEIGHT_IN - radius);
            return new Result(Status.NO_FLOOR_INTERSECTION, reason, Double.NaN,
                    orientationX, rawYIn, Double.NaN, orientationX);
        }

        double phase = Math.atan2(hingeRelativeZ, rawXIn);
        double principal = Math.asin(Math.max(-1.0, -HINGE_HEIGHT_IN / radius));
        double root = wrap(principal - phase);
        double otherRoot = wrap(Math.PI - principal - phase);
        boolean rootFits = Math.abs(root) <= MAX_TILT_RAD + EPSILON;
        boolean otherFits = Math.abs(otherRoot) <= MAX_TILT_RAD + EPSILON;
        if (!rootFits && !otherFits) {
            double minTilt = Math.min(Math.abs(root), Math.abs(otherRoot));
            return rejected(Status.TILT_OUT_OF_RANGE, String.format(Locale.US,
                    "HIVE tilt %.1f° exceeds %.0f°", Math.toDegrees(minTilt), Math.toDegrees(MAX_TILT_RAD)));
        }

        double phi = rootFits ? root : otherRoot;
        if (rootFits && otherFits && Math.abs(wrap(otherRoot - observedTilt)) < Math.abs(wrap(root - observedTilt))) {
            phi = otherRoot;
        }

        double cosPhi = Math.cos(phi);
        double sinPhi = Math.sin(phi);
        double correctedX = cosPhi * rawXIn - sinPhi * hingeRelativeZ;
        if (!Double.isFinite(correctedX)) {
            return rejected(Status.NON_FINITE_POSE, "Invalid corrected X");
        }
        double expectedPitch = Math.atan2(sinPhi * cosRawYaw, cosPhi);
        double pitchError = Math.abs(wrap(rawPitchRad - expectedPitch));
        if (pitchError > MAX_PITCH_ERROR_RAD) {
            String reason = String.format(Locale.US, "Pitch %.1f°, expected %.1f° (±%.0f°)",
                    Math.toDegrees(rawPitchRad), Math.toDegrees(expectedPitch), Math.toDegrees(MAX_PITCH_ERROR_RAD));
            return new Result(Status.PITCH_MISMATCH, reason, Double.NaN, correctedX, rawYIn,
                    Double.NaN, orientationX);
        }
        // Rotate the robot's forward vector by -phi before extracting its planar heading.
        double forwardX = cosPhi * cosRawYaw * cosRawPitch + sinPhi * Math.sin(rawPitchRad);
        double forwardY = Math.sin(rawYawRad) * cosRawPitch;
        if (Math.hypot(forwardX, forwardY) < EPSILON) {
            return rejected(Status.UNDEFINED_HEADING, "Unable to determine heading");
        }

        return new Result(Status.SOLVED, null, -phi, correctedX, rawYIn,
                Math.atan2(forwardY, forwardX), orientationX);
    }

    private static Result rejected(Status status, String reason) {
        return new Result(status, reason, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
    }

    private static double wrap(double angle) {
        double wrapped = angle % (2.0 * Math.PI);
        if (wrapped >= Math.PI) {
            return wrapped - 2.0 * Math.PI;
        }
        return wrapped < -Math.PI ? wrapped + 2.0 * Math.PI : wrapped;
    }
}
