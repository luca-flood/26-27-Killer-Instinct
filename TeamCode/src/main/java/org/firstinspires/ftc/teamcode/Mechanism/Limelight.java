package org.firstinspires.ftc.teamcode.Mechanism;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.TimeUnit;
import java.util.function.Consumer;

import dev.nextftc.robot.Mechanism;

/** Reads the pose and HIVE state from the active BluePower flat map. */
public final class Limelight implements Mechanism, AutoCloseable {
    private static final double HALF_FIELD_IN = 72.0;
    private static final long MAX_FRAME_AGE_MS = 250;
    private static final long MAX_FRAME_AGE_NS = TimeUnit.MILLISECONDS.toNanos(MAX_FRAME_AGE_MS);
    private static final double MIN_SETTLED_ANGLE_RAD = Math.toRadians(23);
    private static final int HIVE_CONFIRM_FRAMES = 3;
    private static final int RED_TAGS = 1;
    private static final int BLUE_TAGS = 2;
    private static final int OTHER_TAGS = 4;
    private static final long PIPELINE_RETRY_MS = 500;
    private static final long NOT_TIPPED_HOLD_NS = TimeUnit.SECONDS.toNanos(10);

    public enum TipStatus {
        UNKNOWN("Unknown"), MOVING("Moving / between states"),
        NOT_TIPPED("Not tipped"), TIPPED("Tipped");

        private final String label;

        TipStatus(String label) {
            this.label = label;
        }

        @Override
        public String toString() {
            return label;
        }
    }

    public static final class PoseReading {
        /** Raw MegaTag1 X/Y in inches from field center, or null when unavailable. */
        public final Vector2D rawXYIn;
        /** Corrected Pedro pose in inches and radians, or null when unavailable. */
        public final Pose pose;
        /** Display-only Pedro X/Y when a pitch or floor check failed. */
        public final Vector2D estimatedPedroXYIn;
        /** Independent comparison for pitch mismatches, using the measured up vector. */
        public final Vector2D orientationPedroXYIn;
        public final List<Integer> tagIds;
        public final String status;
        /** Driver Station explanation, including the failed measurement when available. */
        public final String statusMessage;

        private PoseReading(Vector2D rawXYIn, Pose pose, List<Integer> tagIds, String status) {
            this(rawXYIn, pose, tagIds, status, status, null, null);
        }

        private PoseReading(Vector2D rawXYIn, Pose pose, List<Integer> tagIds, String status,
                            String statusMessage, Vector2D estimatedPedroXYIn, Vector2D orientationPedroXYIn) {
            this.rawXYIn = rawXYIn;
            this.pose = pose;
            this.estimatedPedroXYIn = estimatedPedroXYIn;
            this.orientationPedroXYIn = orientationPedroXYIn;
            this.tagIds = Collections.unmodifiableList(tagIds);
            this.status = status;
            this.statusMessage = statusMessage;
        }

        /** Uncorrected MegaTag1 X/Y in Pedro field coordinates, or null when unavailable. */
        public Vector2D rawPedroXYIn() {
            return rawXYIn == null ? null : toPedroXY(rawXYIn.x(), rawXYIn.y());
        }
    }

    private Limelight3A camera;
    private int pipelineIndex;
    private Thread pipelineSwitchThread;
    private double cameraTimestamp = Double.NaN;
    private long frameSeenAt;
    private PoseReading reading = new PoseReading(null, null, Collections.emptyList(), "Limelight unavailable");
    private TipStatus tipCandidate = TipStatus.UNKNOWN;
    private int agreeingFrames;
    private boolean validTagFrame;
    private int receivedPipeline = -1;
    private long receivedAgeMs;
    private boolean freshDetectionFrame;
    private double redTagRangeIn = Double.NaN;
    private long notTippedHoldUntil;

    /** Looks up the camera and requests its pipeline during INIT. */
    public void configure(HardwareMap hardwareMap, int pipelineIndex) {
        close();
        this.pipelineIndex = pipelineIndex;
        Limelight3A device = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (device == null) {
            return;
        }
        camera = device;

        // A pipeline switch waits for an HTTP response. Keep it off the OpMode thread.
        pipelineSwitchThread = new Thread(() -> {
            try {
                while (!Thread.currentThread().isInterrupted() && !device.pipelineSwitch(pipelineIndex)) {
                    Thread.sleep(PIPELINE_RETRY_MS);
                }
            } catch (InterruptedException exception) {
                Thread.currentThread().interrupt();
            } catch (RuntimeException exception) {
                RobotLog.ee("Limelight", exception, "Could not select pipeline %d", pipelineIndex);
            }
        }, "LimelightPipeline");
        pipelineSwitchThread.setDaemon(true);
        pipelineSwitchThread.start();
        rejectPose(Collections.emptyList(), "Waiting for pipeline " + pipelineIndex);
    }

    /** Starts polling on PLAY. */
    public void start() {
        if (camera != null) {
            camera.setPollRateHz(50);
            camera.start();
        }
    }

    /** Reports whether the observed HIVE is opposite its official reset position. */
    public Command checkTip(Consumer<TipStatus> onResult) {
        return Commands.instant(() -> onResult.accept(tipStatus()));
    }

    /** Any positive AprilTag ID in a fresh frame means the HIVE has not tipped. */
    public boolean CheckTipBlueScoring() {
        return hasBlueScoringObservation()
                && reading.tagIds.stream().anyMatch(id -> id > 0);
    }

    public boolean hasBlueScoringObservation() {
        // A fresh empty frame is a valid "not detected" result, unlike a missing camera.
        return camera != null && camera.isRunning() && freshDetectionFrame && frameSeenAt != 0
                && System.nanoTime() - frameSeenAt <= MAX_FRAME_AGE_NS;
    }

    /** Current fresh detections only; callers may separately retain IDs for display. */
    public List<Integer> detectedTagIds() {
        return hasBlueScoringObservation() ? reading.tagIds : Collections.emptyList();
    }

    /** Red scoring ignores blue-HIVE IDs 38-46; raw telemetry can still display them. */
    public List<Integer> scoringTagIds(boolean blueAlliance) {
        List<Integer> ids = new ArrayList<>();
        for (int id : detectedTagIds()) {
            if (id > 0 && (blueAlliance || id < 38 || id > 46)) ids.add(id);
        }
        return Collections.unmodifiableList(ids);
    }

    /** Camera-to-tag straight-line range for the nearest visible red HIVE tag. */
    public double redTagRangeIn() {
        return hasBlueScoringObservation() ? redTagRangeIn : Double.NaN;
    }

    public long detectionFrameSeenAtNanos() {
        return hasBlueScoringObservation() ? frameSeenAt : 0;
    }

    /** Requires fresh tags 38-45 before testing for absence of tags 42-45. */
    public boolean CheckTipRedAudiance() {
        return hasFreshHiveTags(BLUE_TAGS)
                && reading.tagIds.stream().noneMatch(id -> id >= 42 && id <= 45);
    }

    private boolean hasFreshHiveTags(int expectedGroup) {
        if (camera == null || !camera.isRunning() || !validTagFrame || frameSeenAt == 0
                || System.nanoTime() - frameSeenAt > MAX_FRAME_AGE_NS || reading.tagIds.isEmpty()) {
            return false;
        }
        return reading.tagIds.stream().allMatch(id -> tagGroup(id) == expectedGroup);
    }

    /** Returns the latest raw MegaTag1 X/Y, corrected pose when available, and visible tag IDs. */
    public Command readPose(Consumer<PoseReading> onResult) {
        return Commands.instant(() -> onResult.accept(reading));
    }

    /** Reports the latest poll without making another camera request. */
    public String frameStatus() {
        String requested = "Requested " + pipelineIndex;
        if (camera == null) return requested + " | Hardware device 'limelight' missing";
        if (!camera.isRunning()) return requested + " | Polling stopped";
        String connection = camera.isConnected() ? "Connected" : "No recent camera response";
        if (receivedPipeline < 0) return connection + " | " + requested + " | No frame received";
        return connection + " | " + requested + ", got " + receivedPipeline
                + " | " + receivedAgeMs + " ms | " + reading.status;
    }

    @Override
    public void periodic() {
        if (camera == null || !camera.isRunning()) {
            rejectPose(Collections.emptyList(), "Limelight not running");
            return;
        }
        LLResult frame = camera.getLatestResult();
        if (frame == null) {
            rejectPose(Collections.emptyList(), "No Limelight frame");
            return;
        }
        double timestamp = frame.getTimestamp();
        long now = System.nanoTime();
        long receiveAge = frame.getStaleness();
        receivedPipeline = Double.isFinite(timestamp) && timestamp > 0 ? frame.getPipelineIndex() : -1;
        receivedAgeMs = receiveAge;
        if (!Double.isFinite(timestamp) || timestamp <= 0 || receiveAge < 0 || receiveAge > MAX_FRAME_AGE_MS) {
            rejectPose(Collections.emptyList(), "Waiting for a fresh frame");
            return;
        }
        if (frame.getPipelineIndex() != pipelineIndex) {
            rejectPose(Collections.emptyList(), "Waiting for pipeline " + pipelineIndex);
            return;
        }

        boolean frameGap = now - frameSeenAt > MAX_FRAME_AGE_NS;
        if (timestamp == cameraTimestamp) {
            if (frameGap) {
                rejectPose(Collections.emptyList(), "Waiting for a fresh frame");
            }
            return;
        }
        if (timestamp < cameraTimestamp || frameGap) {
            updateTip(TipStatus.UNKNOWN);
        }
        cameraTimestamp = timestamp;
        frameSeenAt = now;
        readFrame(frame);
    }

    private void readFrame(LLResult frame) {
        freshDetectionFrame = true;
        validTagFrame = frame.isValid();
        List<Integer> tagIds = new ArrayList<>();
        int tagGroups = 0;
        redTagRangeIn = Double.NaN;
        for (FiducialResult tag : frame.getFiducialResults()) {
            int id = tag.getFiducialId();
            tagIds.add(id);
            int group = tagGroup(id);
            tagGroups |= group;
            if (validTagFrame && group == RED_TAGS) {
                Pose3D tagPose = tag.getTargetPoseCameraSpace();
                if (tagPose == null) continue;
                Position offset = tagPose.getPosition().toUnit(DistanceUnit.INCH);
                double range = Math.hypot(Math.hypot(offset.x, offset.y), offset.z);
                if (Double.isFinite(range) && range > 0
                        && (!Double.isFinite(redTagRangeIn) || range < redTagRangeIn)) {
                    redTagRangeIn = range;
                }
            }
        }
        long now = System.nanoTime();
        // Recheck only after the current window expires, rather than extending it every frame.
        if (!tagIds.isEmpty() && (notTippedHoldUntil == 0 || now >= notTippedHoldUntil)) {
            notTippedHoldUntil = now + NOT_TIPPED_HOLD_NS;
        }
        if (!frame.isValid() || frame.getBotposeTagCount() <= 0) {
            validTagFrame = false;
            rejectCorrection(null, tagIds, "No mapped tags");
            return;
        }
        Pose3D raw = frame.getBotpose();
        Position inches = raw.getPosition().toUnit(DistanceUnit.INCH);
        double yaw = raw.getOrientation().getYaw(AngleUnit.RADIANS);
        double pitch = raw.getOrientation().getPitch(AngleUnit.RADIANS);
        double roll = raw.getOrientation().getRoll(AngleUnit.RADIANS);
        if (inches.x == 0 && inches.y == 0 && inches.z == 0 && yaw == 0 && pitch == 0 && roll == 0) {
            validTagFrame = false;
            rejectCorrection(null, tagIds, "No MT1 estimate");
            return;
        }
        if (!Double.isFinite(inches.x) || !Double.isFinite(inches.y)) {
            validTagFrame = false;
            rejectCorrection(null, tagIds, "Invalid MT1 X/Y");
            return;
        }

        Vector2D rawXYIn = Vector2D.cartesian(inches.x, inches.y);
        if (tagGroups != RED_TAGS && tagGroups != BLUE_TAGS) {
            rejectCorrection(rawXYIn, tagIds, "Need tags from one HIVE");
            return;
        }

        HiveHingeSolver.Result result = HiveHingeSolver.solve(inches.x, inches.y, inches.z, yaw, pitch, roll);
        if (!result.isValid()) {
            Vector2D estimate = Double.isFinite(result.correctedXIn) && Double.isFinite(result.correctedYIn)
                    ? toPedroXY(result.correctedXIn, result.correctedYIn) : null;
            Vector2D orientation = result.status == HiveHingeSolver.Status.PITCH_MISMATCH
                    && Double.isFinite(result.orientationXIn) ? toPedroXY(result.orientationXIn, inches.y) : null;
            reading = new PoseReading(rawXYIn, null, tagIds, result.status.name(),
                    result.rejectionReason, estimate, orientation);
            updateTip(TipStatus.UNKNOWN);
            return;
        }
        Vector2D correctedXYIn = toPedroXY(result.correctedXIn, result.correctedYIn);
        Pose pose = new Pose(correctedXYIn.x(), correctedXYIn.y(), result.correctedYawRad - Math.PI / 2.0);
        reading = new PoseReading(rawXYIn, pose, tagIds, "OK");

        // Positive angle lowers the audience cell. At reset that cell is up only on red.
        if (Math.abs(result.hiveAngleRad) <= MIN_SETTLED_ANGLE_RAD) {
            updateTip(TipStatus.MOVING);
        } else {
            boolean audienceUp = result.hiveAngleRad < 0;
            boolean startsAudienceUp = tagGroups == RED_TAGS;
            updateTip(audienceUp == startsAudienceUp ? TipStatus.NOT_TIPPED : TipStatus.TIPPED);
        }
    }

    private static Vector2D toPedroXY(double ftcXIn, double ftcYIn) {
        return Vector2D.cartesian(ftcYIn + HALF_FIELD_IN, HALF_FIELD_IN - ftcXIn);
    }

    private void rejectPose(List<Integer> tagIds, String status) {
        freshDetectionFrame = false;
        validTagFrame = false;
        rejectCorrection(null, tagIds, status);
    }

    private void rejectCorrection(Vector2D rawXYIn, List<Integer> tagIds, String status) {
        reading = new PoseReading(rawXYIn, null, tagIds, status);
        updateTip(TipStatus.UNKNOWN);
    }

    private void updateTip(TipStatus candidate) {
        if (candidate == TipStatus.UNKNOWN || candidate == TipStatus.MOVING) {
            agreeingFrames = 0;
        } else if (candidate == tipCandidate) {
            agreeingFrames = Math.min(agreeingFrames + 1, HIVE_CONFIRM_FRAMES);
        } else {
            agreeingFrames = 1;
        }
        tipCandidate = candidate;
    }

    private TipStatus tipStatus() {
        if (notTippedHoldUntil != 0 && System.nanoTime() < notTippedHoldUntil) {
            return TipStatus.NOT_TIPPED;
        }
        return tipCandidate == TipStatus.MOVING || agreeingFrames >= HIVE_CONFIRM_FRAMES
                ? tipCandidate : TipStatus.UNKNOWN;
    }

    private static int tagGroup(int id) {
        if (id >= 30 && id <= 37) return RED_TAGS;
        if (id >= 38 && id <= 46) return BLUE_TAGS;
        return OTHER_TAGS;
    }

    @Override
    public void close() {
        if (pipelineSwitchThread != null) {
            pipelineSwitchThread.interrupt();
            pipelineSwitchThread = null;
        }
        if (camera != null) {
            camera.stop();
            camera = null;
        }
        cameraTimestamp = Double.NaN;
        receivedPipeline = -1;
        frameSeenAt = 0;
        notTippedHoldUntil = 0;
        rejectPose(Collections.emptyList(), "Limelight unavailable");
    }
}
