package org.firstinspires.ftc.teamcode;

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

    public static final class TurretConstants {
        private TurretConstants() {}

        // Same 144-inch coordinate convention as the existing Limelight conversion.
        public static final double FIELD_SPAN_IN = 144.0;
        public static final double START_X_IN = 144- 139;
        public static final double START_Y_IN = 144 - 32;
        public static final double BLUE_START_X_IN = 139;
        public static final double BLUE_START_Y_IN = 32;
        public static final double START_HEADING_DEG = 0;
        public static final double BLUE_START_HEADING_DEG = 180;
        public static final double RED_X_IN = 55.47;
        public static final double RED_AUDIENCE_Y_IN = 60.4;
        public static final double BLUE_X_IN = 82.18;
        public static final double BLUE_AWAY_Y_IN = 75.48;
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
}
