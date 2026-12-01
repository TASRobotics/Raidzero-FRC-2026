package raidzero.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.littletonrobotics.junction.Logger;
import java.util.ArrayList;
import java.util.Collection;
import java.util.Map;
import raidzero.lib.ElasticLib;
import raidzero.lib.ElasticLib.Notification;
import raidzero.lib.ElasticLib.NotificationLevel;
import raidzero.lib.LimelightState;
import raidzero.lib.Util;
import raidzero.robot.subsystems.turret.Hood;

public class Limelight {
    private boolean ignoreAllLimes = false;

    private LimelightState frontState;
    private LimelightState rightState;
    private LimelightState rearState;
    private LimelightState leftState;

    private Map<String, LimelightState> limelights;

    private Collection<LimelightState> limes;

    private ArrayList<Double> headingReadings;
    private boolean seededPigeon;
    private boolean manualSeed;

    private Timer seedInterval;
    private Timer seedTimer;

    private boolean useMt2 = true;

    private Swerve swerve = Swerve.system();
    private Hood hood = Hood.system();
    private static Limelight instance = null;

    /** Constructs a {@link Limelight} subsytem instance */
    private Limelight() {
        headingReadings = new ArrayList<Double>();
        seededPigeon = false;
        manualSeed = false;

        // Front-only pose for field-map / tape verification. Left/right/rear stay
        // constructed but on OBJECT so they never feed addVisionMeasurement.
        frontState = new LimelightState(
                "limelight-front",
                LimelightState.PIPELINE.TAG,
                () -> swerve.getState().Pose.getRotation().getDegrees(),
                () -> swerve.getPigeon2().getAngularVelocityZWorld().getValueAsDouble(),
                swerve::addVisionMeasurement);
        rightState = new LimelightState(
                "limelight-right",
                LimelightState.PIPELINE.OBJECT,
                () -> swerve.getState().Pose.getRotation().getDegrees(),
                () -> swerve.getPigeon2().getAngularVelocityZWorld().getValueAsDouble(),
                swerve::addVisionMeasurement);
        rearState = new LimelightState(
                "limelight-rear",
                LimelightState.PIPELINE.OBJECT,
                () -> swerve.getState().Pose.getRotation().getDegrees(),
                () -> swerve.getPigeon2().getAngularVelocityZWorld().getValueAsDouble(),
                swerve::addVisionMeasurement);
        leftState = new LimelightState(
                "limelight-left",
                LimelightState.PIPELINE.OBJECT,
                () -> swerve.getState().Pose.getRotation().getDegrees(),
                () -> swerve.getPigeon2().getAngularVelocityZWorld().getValueAsDouble(),
                swerve::addVisionMeasurement);

        frontState.setHoodSupplier(() -> hood.getAngle().in(Degrees));
        rightState.setHoodSupplier(() -> hood.getAngle().in(Degrees));
        rearState.setHoodSupplier(() -> hood.getAngle().in(Degrees));
        leftState.setHoodSupplier(() -> hood.getAngle().in(Degrees));

        limelights = Map.of(
                "limelight-front", frontState,
                "limelight-right", rightState,
                "limelight-rear", rearState,
                "limelight-left", leftState);

        limes = limelights.values();

        seedInterval = new Timer();
        seedInterval.start();
        seedTimer = new Timer();
        seedTimer.start();
    }

    /**
     * Sets the IMU mode for all limelights
     *
     * @implNote This is only supported for Limelight 4
     * @param imuMode The {@link LimelightState.IMU_MODE} to set for all limelights
     */
    public void setImuMode(LimelightState.IMU_MODE imuMode) {
        for (LimelightState state : limes) {
            state.setIMUMode(imuMode);
        }
    }

    /** Toggles whether to ignore all limelight pose estimates */
    public void toggleLimelights() {
        ignoreAllLimes = !ignoreAllLimes;
    }

    public void setUseMt2(boolean useMt2) {
        this.useMt2 = useMt2;
    }

    /**
     * Sets the pipeline of the limelight
     *
     * @param limelightName The name of the limelight
     * @param pipeline The Limelight {@link LimelightState.PIPELINE}
     */
    public void setPipeline(String limelightName, LimelightState.PIPELINE pipeline) {
        if (!limelights.containsKey(limelightName)) {
            return;
        }

        limelights.get(limelightName).setPipeline(pipeline);
    }

    public double getAverageHeading() {
        double sinSum = 0.0;
        double cosSum = 0.0;
        int count = 0;

        for (LimelightState state : limes) {
            Rotation2d yaw = state.getYaw();
            if (yaw != null && !Double.isNaN(yaw.getDegrees())) {
                double radians = yaw.getRadians();
                sinSum += Math.sin(radians);
                cosSum += Math.cos(radians);
                count++;
            }
        }

        if (count == 0) {
            return Double.NaN;
        }

        return Math.toDegrees(Math.atan2(sinSum, cosSum));
    }

    /**
     * Returns the circular average of a set of headings.
     *
     * @param headings Heading samples in degrees
     * @return Circular average in degrees, or NaN when no values are supplied
     */
    public static double averageHeadings(Collection<Double> headings) {
        double sinSum = 0.0;
        double cosSum = 0.0;
        int count = 0;

        for (Double heading : headings) {
            if (heading != null && !Double.isNaN(heading) && !Double.isInfinite(heading)) {
                double radians = Math.toRadians(heading);
                sinSum += Math.sin(radians);
                cosSum += Math.cos(radians);
                count++;
            }
        }

        return count == 0 ? Double.NaN : Math.toDegrees(Math.atan2(sinSum, cosSum));
    }

    /**
     * Seeds the drivetrain heading from valid Limelight estimates.
     *
     * @return True if the heading was seeded
     */
    public boolean seedFieldCentric() {
        double before = swerve.getState().Pose.getRotation().getDegrees();
        Logger.recordOutput("Vision/Seed/Before", before);
        java.util.ArrayList<Double> cameraYaws = new java.util.ArrayList<>();
        java.util.ArrayList<Integer> cameraTagCounts = new java.util.ArrayList<>();
        for (LimelightState state : limes) {
            Rotation2d yaw = state.getYaw();
            if (yaw != null) {
                cameraYaws.add(yaw.getDegrees());
            }
            cameraTagCounts.add(state.getTagCount());
        }
        Logger.recordOutput("Vision/Seed/CameraYaws", cameraYaws.stream().mapToDouble(Double::doubleValue).toArray());
        Logger.recordOutput("Vision/Seed/CameraTagCounts",
                cameraTagCounts.stream().mapToInt(Integer::intValue).toArray());

        double yawRate =
                swerve.getPigeon2().getAngularVelocityZWorld().getValueAsDouble();
        if (Math.abs(yawRate) > 45.0) {
            Logger.recordOutput("Vision/Seed/Value", Double.NaN);
            Logger.recordOutput("Vision/Seed/After", before);
            ElasticLib.sendNotification(
                    new Notification(NotificationLevel.WARNING, "LL", "Seed refused while robot is turning"));
            return false;
        }

        double heading = getAverageHeading();
        Logger.recordOutput("Vision/Seed/Value", heading);
        if (Double.isNaN(heading) || Double.isInfinite(heading)) {
            Logger.recordOutput("Vision/Seed/After", before);
            ElasticLib.sendNotification(
                    new Notification(NotificationLevel.WARNING, "LL", "Seed refused: no Limelight tags"));
            return false;
        }

        swerve.seedFieldCentric(
                Rotation2d.fromDegrees(heading)
                        .plus(Util.isBlueAlliance() ? Rotation2d.kZero : Rotation2d.k180deg));
        Logger.recordOutput(
                "Vision/Seed/After",
                swerve.getState().Pose.getRotation().getDegrees());
        return true;
    }

    /**
     * Gets the average Z height of all limelight pose estimates that are not null or being ignored
     *
     * @return The average Z height of all limelight pose estimates that are not null or being
     *     ignored, or {@link Double#NaN} if there are no valid estimates
     */
    public double getAverageZ() {
        return limes.stream()
                .map(LimelightState::getZ)
                .filter(z -> !Double.isNaN(z))
                .mapToDouble(Double::doubleValue)
                .average()
                .orElse(Double.NaN);
    }

    /** Manually resets the seeding process */
    public void resetSeed() {
        setUseMt2(false);
        setImuMode(LimelightState.IMU_MODE.EXTERNAL_SEED);
        boolean seeded = seedFieldCentric();
        setUseMt2(true);
        setImuMode(LimelightState.IMU_MODE.INTERNAL_EXTERNAL_ASSIST);
        ElasticLib.sendNotification(
                seeded
                        ? new Notification(NotificationLevel.INFO, "LL", "RESET/SEED completed")
                        : new Notification(NotificationLevel.WARNING, "LL", "RESET/SEED refused"));
    }

    /**
     * Sets whether to manually seed the pigeon
     *
     * @param manualSeed Whether to manually seed the pigeon
     */
    public void setManualSeed(boolean manualSeed) {
        this.manualSeed = manualSeed;
    }

    /** The main loop of the Limelight odometry thread */
    public void loop() {
        if (!SmartDashboard.containsKey("Vision/FuseMT2Heading")) {
            SmartDashboard.putBoolean("Vision/FuseMT2Heading", true);
        }
        if (!SmartDashboard.containsKey("Vision/StdBase")) {
            SmartDashboard.putNumber("Vision/StdBase", 0.5);
        }
        if (!SmartDashboard.containsKey("Vision/MinTA")) {
            SmartDashboard.putNumber("Vision/MinTA", 0.1);
        }
        if (!SmartDashboard.containsKey("Vision/HeadingResync")) {
            SmartDashboard.putBoolean("Vision/HeadingResync", false);
        }

        if (Math.abs(swerve.getPigeon2().getAngularVelocityZWorld().getValueAsDouble()) > 720) {
            ignoreAllLimes = true;
        } else {
            ignoreAllLimes = false;
        }

        double stdBase = SmartDashboard.getNumber("Vision/StdBase", 0.5);
        double headingStdRadians = SmartDashboard.getBoolean("Vision/FuseMT2Heading", true)
                ? edu.wpi.first.math.util.Units.degreesToRadians(10)
                : 9999999.0;

        for (LimelightState state : limes) {
            state.update(
                    ignoreAllLimes,
                    stdBase,
                    stdBase,
                    headingStdRadians,
                    !DriverStation.isDisabled() && useMt2,
                    swerve.getState().Pose);
        }

        Logger.recordOutput("Swerve/EstimatedPose", swerve.getState().Pose);
        Logger.recordOutput(
                "Swerve/RawHeading",
                swerve.getPigeon2().getYaw().getValueAsDouble());
        Logger.recordOutput("Vision/PoseHeading", swerve.getState().Pose.getRotation().getDegrees());
        Logger.recordOutput(
                "Vision/PigeonYaw",
                swerve.getPigeon2().getYaw().getValueAsDouble());

        // if (!seededPigeon && seedTimer.get() < 15 && seedInterval.hasElapsed(0.25)) {
        // Rotation2d rotation;

        // for (LimelightState state : limes) {
        // rotation = state.getYaw();

        // if (rotation != null) {
        // headingReadings.add(rotation.getDegrees());
        // }
        // }

        // seedInterval.restart();
        // }

        // if (!seededPigeon && (manualSeed || seedTimer.get() > 15)) {
        // swerve.getPigeon2().setYaw(headingReadings.stream().mapToDouble(Double::doubleValue).average().orElse(0.0));
        // seededPigeon = true;
        // manualSeed = false;
        // seedInterval.stop();
        // seedInterval.reset();
        // seedTimer.stop();
        // for (LimelightState state : limes) {
        // state.setSeededPose(true);
        // }
        // }

        // SmartDashboard.putBoolean("SeededRobot", seededPigeon);
        // SmartDashboard.putBoolean("ManualSeed", manualSeed);
        // SmartDashboard.putNumber("HeadingReadingsSize", headingReadings.size());
        // SmartDashboard.putNumber("seedinterval", seedInterval.get());
        // SmartDashboard.putNumber("seedtimer", seedTimer.get());
        SmartDashboard.putBoolean("Ignore Limes", ignoreAllLimes);
    }

    /**
     * Gets the {@link Limelight} subsystem instance
     *
     * @return The {@link Limelight} subsystem instance
     */
    public static Limelight system() {
        if (instance == null) {
            instance = new Limelight();
        }

        return instance;
    }
}
