package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

/** Tuned and hardware-specific constants, grouped by subsystem. */
public final class RobotConstants {
    private RobotConstants() {}

    /** Driver-controlled (gamepad) numbers used by the main teleop. */
    public static final class TeleOpConstants {
        private TeleOpConstants() {}

        /** How far a trigger must be pulled to count as pressed. */
        public static final double TRIGGER_THRESHOLD = 0.5;
        public static final double SHOOT_TICKS_PER_SEC = 1360;
        public static final double REVERSE_TICKS_PER_SEC = -1620;
        /** Blocker opens to feed once the flywheel is at or above this speed. */
        public static final double BLOCKER_OPEN_TICKS_PER_SEC = 1280;
        public static final double INTAKE_POWER = 0.95;
        public static final double AUTOSHOOT_TICKS_PER_SEC = 1380;
        public static final long AUTOSHOOT_SPIN_UP_MS = 0;
        public static final long AUTOSHOOT_FEED_MS = 2500;
    }

    @Configurable
    public static final class TurretConstants {
        private TurretConstants() {}

        // Same 144-inch coordinate convention as the existing Limelight conversion.
        public static final double FIELD_SPAN_IN = 144.0;
        public static final double START_X_IN = 144- 142;
        public static final double START_Y_IN = 144 - 45;
        public static final double BLUE_START_X_IN = 142;
        public static final double BLUE_START_Y_IN = 45;
        public static final double START_HEADING_DEG = 0;
        public static final double BLUE_START_HEADING_DEG = 180;

        // Independent HIVE targets in Pedro field inches. Tune each side in Panels.
        public static volatile double RED_AUDIENCE_X_IN = 68.00;
        public static volatile double RED_AUDIENCE_Y_IN = 64.52;
        public static volatile double RED_SCORING_X_IN = 64.50;
        public static volatile double RED_SCORING_Y_IN = 79.48;

        public static volatile double BLUE_AUDIENCE_X_IN = 88;
        public static volatile double BLUE_AUDIENCE_Y_IN = 68.52;
        public static volatile double BLUE_SCORING_X_IN = 78;
        public static volatile double BLUE_SCORING_Y_IN = 75.48;

        // TODO: Measure pivot relative to the localization origin: forward / left.
        public static final double PIVOT_FORWARD_IN = 0.0;
        public static final double PIVOT_LEFT_IN = 0.0;
        // Verify positive encoder travel corresponds to a physical CCW turret turn.
        public static final double ENCODER_TICKS_PER_CCW_TICK = 1.0;
        public static final double TICKS_PER_REV =
                (1.0 + 46.0 / 17.0) * (1.0 + 46.0 / 11.0) * 28.0 * 2.75;
        public static final int MIN_PHYSICAL_TICKS = -378;
        public static final int MAX_PHYSICAL_TICKS = 280;
        public static final int SOFT_MARGIN_TICKS = 25;
        public static final int MIN_TARGET_TICKS = MIN_PHYSICAL_TICKS + SOFT_MARGIN_TICKS;
        public static final int MAX_TARGET_TICKS = MAX_PHYSICAL_TICKS - SOFT_MARGIN_TICKS;
        public static final double CENTER_Y_HOLD_HALF_WIDTH_IN = 20.0;
        public static final double KP = 0.014;
        public static final double KI = 0.0;
        public static final double KD = 0.0;
        public static final double KF = 0.065;
    }

    public static final class ShooterConstants {
        private ShooterConstants() {}

        // TODO: set to your motor's encoder counts per output revolution
        public static final double TICKS_PER_REV = 28.0;
        // TODO: how close (in RPM) counts as "at speed"
        public static final double RPM_TOLERANCE = 50.0;

        // Tuned velocity gains; copy results from Shooter Subsystem Test
        public static final double KP = 0.001;
        public static final double KI = 0.0;
        public static final double KD = 0.000;
        public static final double KS = 0.05;
        public static final double KV = 0.000142;
        public static final double KA = 0.0;
    }

    /** A field position written in the blue-side frame: inches, heading in degrees. */
    public static final class Waypoint {
        public final double x;
        public final double y;
        public final double headingDeg;

        public Waypoint(double x, double y, double headingDeg) {
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
        }

        /** Builds the pose; a mirrored factory turns the blue-side point into the red-side one. */
        public Pose in(PoseFactory factory) {
            return factory.of(x, y, headingDeg);
        }
    }

    /**
     * AllianceAuto route, written for the blue side. Red is the same route mirrored
     * around the field center when the poses are built (see Waypoint.in).
     *
     * Route: shoot, intake pass out and back, watch for scoring tags, then either
     * park, or go to the second scoring spot, shoot again and park.
     */
    public static final class AutoConstants {
        private AutoConstants() {}

        // Shot timing and speed.
        public static final double SHOOT_TICKS_PER_SEC = 1380;
        public static final long SHOOT_SPIN_UP_MS = 1500;
        public static final long SHOOT_FEED_MS = 2500;
        public static final long POST_SHOT_DETECTION_DELAY_MS = 750;
        public static final long SCORING_OBSERVATION_WINDOW_MS = 750;

        // Where the robot starts and takes the first shot.
        public static final Waypoint START = new Waypoint(82.5, 136, 0);

        // Intake pass: drive out along the wall while intaking, then come back.
        public static final Waypoint INTAKE_PASS_END = new Waypoint(133, 136, 0);
        public static final Waypoint INTAKE_PASS_RETURN = new Waypoint(82.5, 136, 0);

        // Second scoring spot (curve), used when no scoring tag was seen.
        public static final Waypoint SECOND_SCORING_START = new Waypoint(82.5, 136, 0);
        public static final Waypoint SECOND_SCORING_CONTROL_1 = new Waypoint(141.5, 121.3866, 0);
        public static final Waypoint SECOND_SCORING_CONTROL_2 = new Waypoint(122.02, 13.91, 0);
        public static final Waypoint SECOND_SCORING_CONTROL_3 = new Waypoint(108.7882, 32.9285, 0);
        public static final Waypoint SECOND_SCORING = new Waypoint(81, 4, 90);

        // Park 1: used when a scoring tag was seen, or the camera had no data.
        // The curve starts at SECOND_SCORING_START but the heading blend starts
        // at PARK_1_START; both are kept as they were in the original path.
        public static final Waypoint PARK_1_START = new Waypoint(83.4527, 131.9009, 0);
        public static final Waypoint PARK_1_CONTROL_1 = new Waypoint(139.75, 80.6019, 0);
        public static final Waypoint PARK_1_CONTROL_2 = new Waypoint(109.5623, 42.3533, 0);
        public static final Waypoint PARK_1 = new Waypoint(142, 45, 180);

        // Park-only auto: start in the blue-side corner, then drive straight to PARK_1.
        // The red version is the same point turned half a turn around the field center.
        public static final Waypoint PARK_AUTO_START = new Waypoint(134, 8.5, 180);
        public static final Waypoint PARK_2_Left = new Waypoint(132, 18.5, 180);

        // Park 2: from the second scoring spot.
        public static final Waypoint PARK_2_START = new Waypoint(81, 9, 90);
        public static final Waypoint PARK_2_CONTROL_1 = new Waypoint(107.8914, 44.184, 0);
        public static final Waypoint PARK_2 = new Waypoint(142, 45, 180);
    }
}
