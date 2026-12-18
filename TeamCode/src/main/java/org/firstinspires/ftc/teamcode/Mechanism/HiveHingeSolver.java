package org.firstinspires.ftc.teamcode.Mechanism;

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
        final double hiveAngleRad;
        final double correctedXIn;
        final double correctedYIn;
        final double correctedYawRad;

        private Result(Status status, double hiveAngleRad, double correctedXIn,
                       double correctedYIn, double correctedYawRad) {
            this.status = status;
            this.hiveAngleRad = hiveAngleRad;
            this.correctedXIn = correctedXIn;
            this.correctedYIn = correctedYIn;
            this.correctedYawRad = correctedYawRad;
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
            return rejected(Status.NON_FINITE_POSE);
        }

        // Solve x' sin(phi) + (z' - h) cos(phi) = -h using phase and radius.
        double hingeRelativeZ = rawZIn - HINGE_HEIGHT_IN;
        double radius = Math.hypot(rawXIn, hingeRelativeZ);
        if (!Double.isFinite(radius)) {
            return rejected(Status.NON_FINITE_POSE);
        }
        if (radius + EPSILON < HINGE_HEIGHT_IN) {
            return rejected(Status.NO_FLOOR_INTERSECTION);
        }

        double phase = Math.atan2(hingeRelativeZ, rawXIn);
        double principal = Math.asin(Math.max(-1.0, -HINGE_HEIGHT_IN / radius));
        double root = wrap(principal - phase);
        double otherRoot = wrap(Math.PI - principal - phase);
        boolean rootFits = Math.abs(root) <= MAX_TILT_RAD + EPSILON;
        boolean otherFits = Math.abs(otherRoot) <= MAX_TILT_RAD + EPSILON;
        if (!rootFits && !otherFits) {
            return rejected(Status.TILT_OUT_OF_RANGE);
        }

        double cosRawYaw = Math.cos(rawYawRad);
        double cosRawPitch = Math.cos(rawPitchRad);
        double phi = rootFits ? root : otherRoot;
        if (rootFits && otherFits) {
            // Both roots put the robot on the floor. Its measured up vector should
            // point along (sin(phi), 0, cos(phi)), even when facing along the hinge.
            double upX = cosRawYaw * Math.sin(rawPitchRad) * Math.cos(rawRollRad)
                    + Math.sin(rawYawRad) * Math.sin(rawRollRad);
            double upZ = cosRawPitch * Math.cos(rawRollRad);
            double observedTilt = Math.atan2(upX, upZ);
            if (Math.abs(wrap(otherRoot - observedTilt)) < Math.abs(wrap(root - observedTilt))) {
                phi = otherRoot;
            }
        }

        double cosPhi = Math.cos(phi);
        double sinPhi = Math.sin(phi);
        double expectedPitch = Math.atan2(sinPhi * cosRawYaw, cosPhi);
        if (Math.abs(wrap(rawPitchRad - expectedPitch)) > MAX_PITCH_ERROR_RAD) {
            return rejected(Status.PITCH_MISMATCH);
        }

        double correctedX = cosPhi * rawXIn - sinPhi * hingeRelativeZ;
        if (!Double.isFinite(correctedX)) {
            return rejected(Status.NON_FINITE_POSE);
        }
        // Rotate the robot's forward vector by -phi before extracting its planar heading.
        double forwardX = cosPhi * cosRawYaw * cosRawPitch + sinPhi * Math.sin(rawPitchRad);
        double forwardY = Math.sin(rawYawRad) * cosRawPitch;
        if (Math.hypot(forwardX, forwardY) < EPSILON) {
            return rejected(Status.UNDEFINED_HEADING);
        }

        return new Result(Status.SOLVED, -phi, correctedX, rawYIn,
                Math.atan2(forwardY, forwardX));
    }

    private static Result rejected(Status status) {
        return new Result(status, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
    }

    private static double wrap(double angle) {
        double wrapped = angle % (2.0 * Math.PI);
        if (wrapped >= Math.PI) {
            return wrapped - 2.0 * Math.PI;
        }
        return wrapped < -Math.PI ? wrapped + 2.0 * Math.PI : wrapped;
    }
}
