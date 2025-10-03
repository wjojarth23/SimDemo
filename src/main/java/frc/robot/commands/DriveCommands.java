// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class DriveCommands {
    private static final double DEADBAND = 0.1;
    private static final double ANGLE_KP = 5.0;
    private static final double ANGLE_KD = 0.4;
    private static final double ANGLE_MAX_VELOCITY = 8.0;
    private static final double ANGLE_MAX_ACCELERATION = 20.0;
    // Auto-align translational controls
    private static final double AUTO_ALIGN_MAX_LIN_VEL = 2.0; // m/s
    private static final double AUTO_ALIGN_MAX_LIN_ACC = 3.0; // m/s^2
    // Reduce clearance by 8cm per request (was 0.10 m). This sets bumper-to-tag clearance to 0.02 m.
    private static final double AUTO_ALIGN_CLEARANCE = 0.02; // m bumper-to-tag clearance
    // Approximate center-to-front-bumper distance (adjust for your robot)
    private static final double ROBOT_CENTER_TO_FRONT = 0.40; // m
    private static final double FF_START_DELAY = 2.0; // Secs
    private static final double FF_RAMP_RATE = 0.1; // Volts/Sec
    private static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25; // Rad/Sec
    private static final double WHEEL_RADIUS_RAMP_RATE = 0.05; // Rad/Sec^2

    private DriveCommands() {}

    private static Translation2d getLinearVelocityFromJoysticks(double x, double y) {
        // Apply deadband
        double linearMagnitude = MathUtil.applyDeadband(Math.hypot(x, y), DEADBAND);
        Rotation2d linearDirection = new Rotation2d(Math.atan2(y, x));

        // Square magnitude for more precise control
        linearMagnitude = linearMagnitude * linearMagnitude;

        // Return new linear velocity
        return new Pose2d(new Translation2d(), linearDirection)
                .transformBy(new Transform2d(linearMagnitude, 0.0, new Rotation2d()))
                .getTranslation();
    }

    /** Field relative drive command using two joysticks (controlling linear and angular velocities). */
    public static Command joystickDrive(
            Drive drive, DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier omegaSupplier) {
        return Commands.run(
                () -> {
                    // Get linear velocity
                    Translation2d linearVelocity =
                            getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

                    // Apply rotation deadband and clamp tiny values to kill slow drift
                    double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);
                    if (Math.abs(omega) < 0.02) omega = 0.0;

                    // Square rotation value for more precise control
                    omega = Math.copySign(omega * omega, omega);

                    // Convert to field relative speeds & send command
                    ChassisSpeeds speeds = new ChassisSpeeds(
                            linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                            linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                            omega * drive.getMaxAngularSpeedRadPerSec());
                    boolean isFlipped = DriverStation.getAlliance().isPresent()
                            && DriverStation.getAlliance().get() == Alliance.Red;
                    drive.runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(
                            speeds,
                            isFlipped ? drive.getRotation().plus(new Rotation2d(Math.PI)) : drive.getRotation()));
                },
                drive);
    }

    /**
     * Field relative drive command using joystick for linear control and PID for angular control. Possible use cases
     * include snapping to an angle, aiming at a vision target, or controlling absolute rotation with a joystick.
     */
    public static Command joystickDriveAtAngle(
            Drive drive, DoubleSupplier xSupplier, DoubleSupplier ySupplier, Supplier<Rotation2d> rotationSupplier) {

        // Create PID controller
        ProfiledPIDController angleController = new ProfiledPIDController(
                ANGLE_KP, 0.0, ANGLE_KD, new TrapezoidProfile.Constraints(ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION));
        angleController.enableContinuousInput(-Math.PI, Math.PI);

        // Construct command
        return Commands.run(
                        () -> {
                            // Get linear velocity
                            Translation2d linearVelocity =
                                    getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

                            // Calculate angular speed
                            double omega = angleController.calculate(
                                    drive.getRotation().getRadians(),
                                    rotationSupplier.get().getRadians());

                            // Convert to field relative speeds & send command
                            ChassisSpeeds speeds = new ChassisSpeeds(
                                    linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                                    linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                                    omega);
                            boolean isFlipped = DriverStation.getAlliance().isPresent()
                                    && DriverStation.getAlliance().get() == Alliance.Red;
                            drive.runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(
                                    speeds,
                                    isFlipped
                                            ? drive.getRotation().plus(new Rotation2d(Math.PI))
                                            : drive.getRotation()));
                        },
                        drive)

                // Reset PID controller when command starts
                .beforeStarting(() -> angleController.reset(drive.getRotation().getRadians()));
    }

    /**
     * Measures the velocity feedforward constants for the drive motors.
     *
     * <p>This command should only be used in voltage control mode.
     */
    public static Command feedforwardCharacterization(Drive drive) {
        List<Double> velocitySamples = new LinkedList<>();
        List<Double> voltageSamples = new LinkedList<>();
        Timer timer = new Timer();

        return Commands.sequence(
                // Reset data
                Commands.runOnce(() -> {
                    velocitySamples.clear();
                    voltageSamples.clear();
                }),

                // Allow modules to orient
                Commands.run(
                                () -> {
                                    drive.runCharacterization(0.0);
                                },
                                drive)
                        .withTimeout(FF_START_DELAY),

                // Start timer
                Commands.runOnce(timer::restart),

                // Accelerate and gather data
                Commands.run(
                                () -> {
                                    double voltage = timer.get() * FF_RAMP_RATE;
                                    drive.runCharacterization(voltage);
                                    velocitySamples.add(drive.getFFCharacterizationVelocity());
                                    voltageSamples.add(voltage);
                                },
                                drive)

                        // When cancelled, calculate and print results
                        .finallyDo(() -> {
                            int n = velocitySamples.size();
                            double sumX = 0.0;
                            double sumY = 0.0;
                            double sumXY = 0.0;
                            double sumX2 = 0.0;
                            for (int i = 0; i < n; i++) {
                                sumX += velocitySamples.get(i);
                                sumY += voltageSamples.get(i);
                                sumXY += velocitySamples.get(i) * voltageSamples.get(i);
                                sumX2 += velocitySamples.get(i) * velocitySamples.get(i);
                            }
                            double kS = (sumY * sumX2 - sumX * sumXY) / (n * sumX2 - sumX * sumX);
                            double kV = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);

                            NumberFormat formatter = new DecimalFormat("#0.00000");
                            System.out.println("********** Drive FF Characterization Results **********");
                            System.out.println("\tkS: " + formatter.format(kS));
                            System.out.println("\tkV: " + formatter.format(kV));
                        }));
    }

    /** Measures the robot's wheel radius by spinning in a circle. */
    public static Command wheelRadiusCharacterization(Drive drive) {
        SlewRateLimiter limiter = new SlewRateLimiter(WHEEL_RADIUS_RAMP_RATE);
        WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

        return Commands.parallel(
                // Drive control sequence
                Commands.sequence(
                        // Reset acceleration limiter
                        Commands.runOnce(() -> {
                            limiter.reset(0.0);
                        }),

                        // Turn in place, accelerating up to full speed
                        Commands.run(
                                () -> {
                                    double speed = limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY);
                                    drive.runVelocity(new ChassisSpeeds(0.0, 0.0, speed));
                                },
                                drive)),

                // Measurement sequence
                Commands.sequence(
                        // Wait for modules to fully orient before starting measurement
                        Commands.waitSeconds(1.0),

                        // Record starting measurement
                        Commands.runOnce(() -> {
                            state.positions = drive.getWheelRadiusCharacterizationPositions();
                            state.lastAngle = drive.getRotation();
                            state.gyroDelta = 0.0;
                        }),

                        // Update gyro delta
                        Commands.run(() -> {
                                    var rotation = drive.getRotation();
                                    state.gyroDelta += Math.abs(
                                            rotation.minus(state.lastAngle).getRadians());
                                    state.lastAngle = rotation;
                                })

                                // When cancelled, calculate and print results
                                .finallyDo(() -> {
                                    double[] positions = drive.getWheelRadiusCharacterizationPositions();
                                    double wheelDelta = 0.0;
                                    for (int i = 0; i < 4; i++) {
                                        wheelDelta += Math.abs(positions[i] - state.positions[i]) / 4.0;
                                    }
                                    double wheelRadius = (state.gyroDelta * Drive.DRIVE_BASE_RADIUS) / wheelDelta;

                                    NumberFormat formatter = new DecimalFormat("#0.000");
                                    System.out.println("********** Wheel Radius Characterization Results **********");
                                    System.out.println("\tWheel Delta: " + formatter.format(wheelDelta) + " radians");
                                    System.out.println(
                                            "\tGyro Delta: " + formatter.format(state.gyroDelta) + " radians");
                                    System.out.println("\tWheel Radius: "
                                            + formatter.format(wheelRadius)
                                            + " meters, "
                                            + formatter.format(Units.metersToInches(wheelRadius))
                                            + " inches");
                                })));
    }

    private static class WheelRadiusCharacterizationState {
        double[] positions = new double[4];
        Rotation2d lastAngle = new Rotation2d();
        double gyroDelta = 0.0;
    }

    /**
     * Auto-align to the nearest AprilTag such that the robot's bumpers are parallel to the tag face and the robot ends
     * at a configurable lateral offset from the tag's centerline (positive = to the tag's +Y side, i.e., tag's right).
     * Uses profiled PIDs for translation and rotation. Works on both real and sim since tag layout is available in
     * both.
     *
     * @param drive The drive subsystem
     * @param vision The vision subsystem (for context; current implementation uses the field layout directly)
     * @param lateralOffsetMeters Lateral offset relative to the tag frame (+Y is tag's right, -Y is tag's left)
     */
    public static Command autoAlignToNearestTagWithLateralOffset(
            Drive drive, Vision vision, double lateralOffsetMeters) {
        // PID for heading control (use gentler gains than joystick snap)
        final double kP = 3.0;
        final double kD = 0.3;
        final double maxVel = 5.0; // rad/s
        final double maxAcc = 10.0; // rad/s^2
        final double stopErrorRad = Units.degreesToRadians(0.5);
        final double maxOmega = 3.0; // rad/s clamp

        ProfiledPIDController angleController =
                new ProfiledPIDController(kP, 0.0, kD, new TrapezoidProfile.Constraints(maxVel, maxAcc));
        angleController.enableContinuousInput(-Math.PI, Math.PI);
        angleController.setTolerance(Units.degreesToRadians(1.5)); // ~1.5 deg

        // Field-relative translational profiled PIDs and smoothing
        final double kPLin = 2.0;
        final double kDLin = 0.2;
        ProfiledPIDController xController = new ProfiledPIDController(
                kPLin, 0.0, kDLin, new TrapezoidProfile.Constraints(AUTO_ALIGN_MAX_LIN_VEL, AUTO_ALIGN_MAX_LIN_ACC));
        ProfiledPIDController yController = new ProfiledPIDController(
                kPLin, 0.0, kDLin, new TrapezoidProfile.Constraints(AUTO_ALIGN_MAX_LIN_VEL, AUTO_ALIGN_MAX_LIN_ACC));
        SlewRateLimiter vxLimiter = new SlewRateLimiter(AUTO_ALIGN_MAX_LIN_ACC);
        SlewRateLimiter vyLimiter = new SlewRateLimiter(AUTO_ALIGN_MAX_LIN_ACC);

        return Commands.run(
                        () -> {
                            // Current robot pose and heading
                            Pose2d pose = drive.getPose();

                            // Find nearest AprilTag on the field (filter to tags not more than 1m above robot)
                            var tags = VisionConstants.aprilTagLayout.getTags();
                            if (tags.isEmpty()) {
                                drive.stop();
                                return;
                            }

                            double minDist = Double.POSITIVE_INFINITY;
                            Pose2d nearestTagPose = null;
                            for (var tag : tags) {
                                if (tag.pose.getZ() > 1.0) continue; // height filter
                                var tagPose2d = tag.pose.toPose2d();
                                double dist = tagPose2d.getTranslation().getDistance(pose.getTranslation());
                                if (dist < minDist) {
                                    minDist = dist;
                                    nearestTagPose = tagPose2d;
                                }
                            }

                            if (nearestTagPose == null) {
                                drive.stop();
                                return;
                            }

                            // Desired heading: FACE the tag so the front bumper points toward the tag
                            // We compute our standoff along the tag's +X (normal) direction, so to face the tag
                            // our robot forward should point opposite that (+X), i.e. tagYaw + 180 degrees.
                            Rotation2d tagYaw = nearestTagPose.getRotation();
                            Rotation2d desiredHeading = tagYaw.plus(Rotation2d.fromDegrees(180));

                            // PID calculate angular velocity (rad/s)
                            double omega = angleController.calculate(
                                    pose.getRotation().getRadians(), desiredHeading.getRadians());

                            // Apply a small stop band and clamp to avoid aggressive oscillations
                            double errorRad =
                                    desiredHeading.minus(pose.getRotation()).getRadians();
                            if (Math.abs(errorRad) < stopErrorRad) {
                                omega = 0.0;
                            }
                            omega = MathUtil.clamp(omega, -maxOmega, maxOmega);

                            // Compute target point at a fixed standoff in front of the tag (along tag +X normal)
                            // and specified lateral offset along tag +Y (positive = right of tag, negative = left)
                            double approachDistance = ROBOT_CENTER_TO_FRONT + AUTO_ALIGN_CLEARANCE;
                            Translation2d tagTranslation = nearestTagPose.getTranslation();
                            Translation2d standoff = new Translation2d(approachDistance, 0.0).rotateBy(tagYaw);
                            Translation2d lateralOffset = new Translation2d(0.0, lateralOffsetMeters).rotateBy(tagYaw);
                            Translation2d targetPoint =
                                    tagTranslation.plus(standoff).plus(lateralOffset);

                            // Field-relative velocity commands from profiled PIDs
                            double vxCmd = xController.calculate(pose.getX(), targetPoint.getX());
                            double vyCmd = yController.calculate(pose.getY(), targetPoint.getY());

                            // Clamp overall linear speed to max
                            double linMag = Math.hypot(vxCmd, vyCmd);
                            if (linMag > AUTO_ALIGN_MAX_LIN_VEL && linMag > 1e-6) {
                                double scale = AUTO_ALIGN_MAX_LIN_VEL / linMag;
                                vxCmd *= scale;
                                vyCmd *= scale;
                            }

                            // Smooth acceleration/deceleration to the capped velocities
                            vxCmd = vxLimiter.calculate(vxCmd);
                            vyCmd = vyLimiter.calculate(vyCmd);

                            // Apply field-relative speeds (no alliance flip; tag positions are absolute)
                            ChassisSpeeds speeds = new ChassisSpeeds(vxCmd, vyCmd, omega);
                            drive.runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(speeds, drive.getRotation()));
                        },
                        drive)
                .beforeStarting(() -> {
                    // Reset controllers
                    angleController.reset(drive.getRotation().getRadians());
                    Pose2d p = drive.getPose();
                    xController.reset(p.getX());
                    yController.reset(p.getY());

                    // Initialize slew limiters to current field-relative linear velocity so
                    // auto-align will ramp from driver's velocity down to the AUTO_ALIGN_MAX_LIN_VEL
                    // and then to zero. We transform the measured chassis speeds (robot frame)
                    // to field-relative using the current robot rotation.
                    var measured = drive.getMeasuredChassisSpeeds(); // robot-frame speeds
                    // Convert to field-relative by rotating the velocity vector by robot heading
                    double cos = Math.cos(drive.getRotation().getRadians());
                    double sin = Math.sin(drive.getRotation().getRadians());
                    double vxField = measured.vxMetersPerSecond * cos - measured.vyMetersPerSecond * sin;
                    double vyField = measured.vxMetersPerSecond * sin + measured.vyMetersPerSecond * cos;

                    // Clamp initial velocities to AUTO_ALIGN_MAX_LIN_VEL so limiters start within bounds
                    double mag = Math.hypot(vxField, vyField);
                    if (mag > AUTO_ALIGN_MAX_LIN_VEL && mag > 1e-6) {
                        double scale = AUTO_ALIGN_MAX_LIN_VEL / mag;
                        vxField *= scale;
                        vyField *= scale;
                    }

                    vxLimiter.reset(vxField);
                    vyLimiter.reset(vyField);
                })
                .until(() -> {
                    // End when at angle goal and within ~3 cm of the target point
                    Pose2d p = drive.getPose();
                    var tags2 = VisionConstants.aprilTagLayout.getTags();
                    double minDist2 = Double.POSITIVE_INFINITY;
                    Pose2d nearestTagPose2 = null;
                    for (var tag : tags2) {
                        if (tag.pose.getZ() > 1.0) continue;
                        var tp2d = tag.pose.toPose2d();
                        double d = tp2d.getTranslation().getDistance(p.getTranslation());
                        if (d < minDist2) {
                            minDist2 = d;
                            nearestTagPose2 = tp2d;
                        }
                    }
                    if (nearestTagPose2 == null) return true; // nothing valid; bail out

                    Rotation2d tagYaw2 = nearestTagPose2.getRotation();
                    Translation2d tagTranslation2 = nearestTagPose2.getTranslation();
                    Translation2d standoff2 =
                            new Translation2d(ROBOT_CENTER_TO_FRONT + AUTO_ALIGN_CLEARANCE, 0.0).rotateBy(tagYaw2);
                    Translation2d lateralOffset2 = new Translation2d(0.0, lateralOffsetMeters).rotateBy(tagYaw2);
                    Translation2d target2 = tagTranslation2.plus(standoff2).plus(lateralOffset2);
                    double posErr = target2.getDistance(p.getTranslation());
                    return angleController.atGoal() && posErr < 0.03; // 3cm
                })
                .finallyDo(() -> drive.stop());
    }

    /** Backwards-compatible helper that aligns to the tag's right side by 0.2 m, matching previous behavior. */
    public static Command autoAlignToNearestTag(Drive drive, Vision vision) {
        return autoAlignToNearestTagWithLateralOffset(drive, vision, 0.2);
    }
}
