package raidzero.lib;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import raidzero.robot.subsystems.drive.TunerConstants;

public class LimelightState {
    public enum PIPELINE {
        TAG,
        OBJECT,
    }

    public enum IMU_MODE {
        EXTERNAL_ONLY,
        EXTERNAL_SEED,
        INTERNAL_ONLY,
        INTERNAL_MT1_ASSIST,
        INTERNAL_EXTERNAL_ASSIST,
    }

    private String limelightName;
    private LimelightHelpers.IMUData imuData;
    private LimelightHelpers.PoseEstimate currEstimate;
    private LimelightHelpers.PoseEstimate prevEstimate;
    private StructPublisher<Pose2d> ntPublisher;
    private boolean ignore;
    private PIPELINE pipeline = PIPELINE.TAG;
    private IMU_MODE imuMode = IMU_MODE.EXTERNAL_ONLY;

    private final Supplier<Double> robotYawSupplier;
    private final Supplier<Double> robotYawRateSupplier;
    private final VisionMeasurementConsumer addVisionMeasurementConsumer;
    private Supplier<Double> hoodAngleSupplier;

    private double lastValidPose = 0.0;
    private double lastProcessedTimestamp = Double.NEGATIVE_INFINITY;
    private boolean reacquiringTags = false;
    private String lastIgnoreReason = "accepted";

    private static final double RECOVERY_FACTOR = 1.25;

    private boolean seededRobot = false;

    /**
     * Constructs a LimelightState instance
     *
     * @param limelightName The name of the Limelight
     * @param pipeline The initial pipeline to set for the Limelight
     * @param robotYawSupplier A {@link Supplier} that provides the robot's yaw
     * @param robotYawRateSupplier A {@link Supplier} that provides the robot's yaw rate
     * @param addVisionMeasurementConsumer A {@link VisionMeasurementConsumer} callback that adds
     *     vision measurements into the swerve pose estimator
     */
    public LimelightState(
            String limelightName,
            PIPELINE pipeline,
            Supplier<Double> robotYawSupplier,
            Supplier<Double> robotYawRateSupplier,
            VisionMeasurementConsumer addVisionMeasurementConsumer) {
        this.limelightName = limelightName;
        setPipeline(pipeline);
        this.ntPublisher = NetworkTableInstance.getDefault()
                .getStructTopic(limelightName.split("-")[1] + "NT", Pose2d.struct)
                .publish();

        this.ignore = false;
        this.robotYawSupplier = robotYawSupplier;
        this.robotYawRateSupplier = robotYawRateSupplier;
        this.addVisionMeasurementConsumer = addVisionMeasurementConsumer;
        this.imuMode = IMU_MODE.EXTERNAL_SEED;
        this.setIMUMode(imuMode);
    }

    /**
     * Sets the hood angle supplier for adjusting the vision measurement standard deviations
     *
     * @param hoodAngleSupplier A {@link Supplier} that provides the current hood angle in degrees as
     *     a double
     */
    public void setHoodSupplier(Supplier<Double> hoodAngleSupplier) {
        this.hoodAngleSupplier = hoodAngleSupplier;
    }

    /**
     * Sets whether the robot is seeded
     *
     * @param seeded Whether the robot is seeded
     */
    public void setSeededPose(boolean seeded) {
        this.seededRobot = seeded;
    }

    /**
     * Sets the IMU mode for the Limelight
     *
     * @implNote This is only supported for Limelight 4
     * @param imuMode The {@link IMU_MODE} to set
     */
    public void setIMUMode(IMU_MODE imuMode) {
        this.imuMode = imuMode;
        LimelightHelpers.SetIMUMode(limelightName, this.imuMode.ordinal());
    }

    /**
     * Gets the current pose estimate
     *
     * @return The current {@link LimelightHelpers.PoseEstimate}
     */
    public LimelightHelpers.PoseEstimate getEstimate() {
        return currEstimate;
    }

    /**
     * Gets the name of the limelight
     *
     * @return The name of the limelight
     */
    public String getName() {
        return limelightName;
    }

    /**
     * Gets the current pipeline
     *
     * @return The current {@link PIPELINE}
     */
    public PIPELINE getPipeline() {
        return pipeline;
    }

    /**
     * Sets the current pipeline
     *
     * @param pipeline The {@link PIPELINE} to set
     */
    public void setPipeline(PIPELINE pipeline) {
        this.pipeline = pipeline;
        LimelightHelpers.setPipelineIndex(limelightName, pipeline.ordinal());
    }

    /**
     * Updates the limelight state
     *
     * @param ignoreAll Whether to ignore all measurements
     * @param useMt2 Whether to use the MetaTag2 pose estimation method
     */
    public void update(boolean ignoreAll, boolean useMt2, Pose2d robotPose) {
        update(ignoreAll, 0.5, 0.5, Units.degreesToRadians(10), useMt2, robotPose);
    }

    /**
     * Updates the limelight state
     *
     * @param ignoreAll Whether to ignore all measurements
     * @param stdevX The standard deviation in the X direction in meters
     * @param stdevY The standard deviation in the Y direction in meters
     * @param useMt2 Whether to use the MetaTag2 pose estimation method
     */
    public void update(boolean ignoreAll, double stdevX, double stdevY, boolean useMt2, Pose2d robotPose) {
        update(ignoreAll, stdevX, stdevY, Units.degreesToRadians(10), useMt2, robotPose);
    }

    /**
     * Updates the limelight state
     *
     * @param ignoreAll Whether to ignore all measurements
     * @param stdevRot The standard deviation for rotations in radians
     * @param useMt2 Whether to use the MetaTag2 pose estimation method
     */
    public void update(boolean ignoreAll, double stdevRot, boolean useMt2, Pose2d robotPose) {
        update(ignoreAll, 0.5, 0.5, stdevRot, useMt2, robotPose);
    }

    /**
     * Updates the limelight state
     *
     * @param ignoreAll Whether to ignore all measurements
     * @param stdevX The standard deviation in the X direction in meters
     * @param stdevY The standard deviation in the Y direction in meters
     * @param stdevRot The standard deviation for rotations in radians
     * @param useMt2 Whether to use the MetaTag2 pose estimation method
     */
    public void update(
            boolean ignoreAll, double stdevX, double stdevY, double stdevRot, boolean useMt2, Pose2d robotPose) {
        if (pipeline != PIPELINE.TAG) {
            return;
        }

        LimelightHelpers.SetRobotOrientation(
                limelightName, robotYawSupplier.get(), robotYawRateSupplier.get(), 0, 0, 0, 0);

        currEstimate = useMt2
                ? LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(limelightName)
                : LimelightHelpers.getBotPoseEstimate_wpiBlue(limelightName);

        imuData = LimelightHelpers.getIMUData(limelightName);

        if (currEstimate != null && currEstimate.pose != null) {
            int tagCount = currEstimate.tagCount;
            if (tagCount <= 0) {
                reacquiringTags = prevEstimate != null;
                prevEstimate = null;
                ignore = true;
                lastIgnoreReason = "ignoreAll";
            } else if (isDuplicateTimestamp(currEstimate.timestampSeconds, lastProcessedTimestamp)) {
                ignore = true;
                lastIgnoreReason = "duplicate";
            } else {
                ignore = checkIgnore(robotPose);
                lastIgnoreReason = ignore ? getIgnoreReason(robotPose) : "accepted";
            }

            if (!ignore && !ignoreAll) {
                lastValidPose = Timer.getTimestamp();
                lastProcessedTimestamp = currEstimate.timestampSeconds;
                reacquiringTags = false;

                ntPublisher.set(currEstimate.pose);

                addVisionMeasurementConsumer.add(
                        currEstimate.pose,
                        currEstimate.timestampSeconds,
                        VecBuilder.fill(stdevX, stdevY, stdevRot)
                                .div(Math.max(LimelightHelpers.getTA(limelightName), 0.05))
                                .times(hoodAngleSupplier != null && hoodAngleSupplier.get() > 20 ? 1.0 : 1.75));
            }

            prevEstimate = currEstimate;
        } else {
            ignore = false;
            lastIgnoreReason = "ignoreAll";
            prevEstimate = null;
            reacquiringTags = true;
        }

        String camera = limelightName.replace("limelight-", "");
        Logger.recordOutput(
                "Limelight/" + camera + "/NT/botpose_wpiblue",
                LimelightHelpers.getBotPose_wpiBlue(limelightName));
        Logger.recordOutput(
                "Limelight/" + camera + "/NT/botpose_orb_wpiblue",
                LimelightHelpers.getLimelightNTDoubleArray(limelightName, "botpose_orb_wpiblue"));
        Logger.recordOutput("Vision/" + camera + "/Timestamp",
                currEstimate == null ? Double.NaN : currEstimate.timestampSeconds);
        Logger.recordOutput("Vision/" + camera + "/TagCount",
                currEstimate == null ? 0 : currEstimate.tagCount);
        Logger.recordOutput("Vision/" + camera + "/TA", LimelightHelpers.getTA(limelightName));
        Logger.recordOutput("Vision/" + camera + "/Pose",
                currEstimate == null ? new Pose2d() : currEstimate.pose);
        Logger.recordOutput("Vision/" + camera + "/Result",
                ignoreAll ? "ignoreAll" : lastIgnoreReason);

        if (imuData != null) {
            SmartDashboard.putNumber(limelightName.split("-")[1] + "RYaw", imuData.robotYaw);
        }

        SmartDashboard.putBoolean(limelightName.split("-")[1] + "Pose", !ignore && !ignoreAll);
    }

    /**
     * Returns the yaw of the current pose estimate if not null
     *
     * @return A {@link Rotation2d} of the current pose estimate, or null if the estimate is null or
     *     being ignored
     */
    public Rotation2d getYaw() {
        return (ignore || currEstimate == null || currEstimate.pose == null)
                ? null
                : currEstimate.pose.getRotation();
    }

    /**
     * Gets the number of AprilTags in the latest estimate.
     */
    public int getTagCount() {
        return currEstimate == null ? 0 : currEstimate.tagCount;
    }

    /**
     * Returns true when an estimate timestamp has already been processed.
     */
    public static boolean isDuplicateTimestamp(double timestamp, double lastProcessedTimestamp) {
        return timestamp <= lastProcessedTimestamp;
    }

    /**
     * Returns the Z height of the current pose estimate if not null or not being ignored
     *
     * @return A {@link Double} of the Z height of the current pose estimate, or {@link Double#NaN} if
     *     the estimate is null or being ignored
     */
    public double getZ() {
        Pose3d pose = LimelightHelpers.getBotPose3d_wpiBlue(limelightName);

        return (ignore || pose == null || currEstimate == null || currEstimate.pose == null) ? Double.NaN : pose.getZ();
    }

    private boolean checkIgnore(Pose2d robotPose) {
        return !getIgnoreReason(robotPose).equals("accepted");
    }

    private String getIgnoreReason(Pose2d robotPose) {
        if (!poseInField(currEstimate.pose)) {
            return "field";
        }
        if (Math.abs(LimelightHelpers.getBotPose3d_wpiBlue(limelightName).getZ()) > 0.4) {
            return "z";
        }
        double minTa = SmartDashboard.getNumber("Vision/MinTA", 0.1);
        if (LimelightHelpers.getTA(limelightName) < minTa) {
            return "ta";
        }
        if (currEstimate.tagCount <= 0) {
            return "ignoreAll";
        }
        if (!reacquiringTags && prevEstimate != null
                && (currEstimate.pose.getTranslation().getDistance(prevEstimate.pose.getTranslation())
                                / Math.max(
                                        currEstimate.timestampSeconds - prevEstimate.timestampSeconds,
                                        1e-6))
                        > TunerConstants.kSpeedAt12Volts.baseUnitMagnitude()) {
            return "speed";
        }
        if (!reacquiringTags && prevEstimate != null
                && currEstimate.pose.getTranslation().getDistance(prevEstimate.pose.getTranslation())
                        > TunerConstants.kSpeedAt12Volts.baseUnitMagnitude() * 0.02) {
            return "step";
        }
        if (seededRobot
                && currEstimate.pose.getTranslation().getDistance(robotPose.getTranslation())
                        > TunerConstants.kSpeedAt12Volts.baseUnitMagnitude() * 0.2
                && (lastValidPose <= 0.0
                        || currEstimate.pose.getTranslation().getDistance(robotPose.getTranslation())
                                > TunerConstants.kSpeedAt12Volts.baseUnitMagnitude()
                                        * (Timer.getTimestamp() - lastValidPose)
                                        * RECOVERY_FACTOR)) {
            return "recovery";
        }
        if (currEstimate.rawFiducials.length > 0
                && currEstimate.rawFiducials[0].ambiguity > 0.5
                && currEstimate.rawFiducials[0].distToCamera > 5.5) {
            return "ambiguity";
        }
        if (currEstimate.pose.equals(new Pose2d(0, 0, Rotation2d.fromDegrees(0)))) {
            return "zero";
        }
        return "accepted";
    }

    /**
     * Checks if a pose is inside the field dimensions
     *
     * @param pose The {@link Pose2d} to check
     * @return True if the pose is inside the field dimensions, false otherwise
     */
    private boolean poseInField(Pose2d pose) {
        return pose.getTranslation().getX() > 0
                && pose.getTranslation().getX() < 16.54
                && pose.getTranslation().getY() > 0
                && pose.getTranslation().getY() < 8.07;
    }
}
