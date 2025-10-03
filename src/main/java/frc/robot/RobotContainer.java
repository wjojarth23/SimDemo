// Copyright 2021-2024 FRC 6328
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

package frc.robot;

import static edu.wpi.first.units.Units.*;
import static edu.wpi.first.units.Units.Degrees;
// (No static VisionConstants imports needed for Limelight sim wiring)

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.DriveCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.elevator.ElevatorSim;
import frc.robot.subsystems.vision.*;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.seasonspecific.reefscape2025.ReefscapeCoralOnFly;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a "declarative" paradigm, very
 * little robot logic should actually be handled in the {@link Robot} periodic methods (other than the scheduler calls).
 * Instead, the structure of the robot (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
    // Subsystems
    private final Drive drive;
    private final Vision vision;
    private ElevatorSim elevatorSim = null;
    // Elevator control (SIM): discrete setpoints and current index for POV stepping
    private final double[] elevatorSetpointsMeters = new double[] {0.60, 1.00, 1.50, 2.1};
    private int elevatorSetpointIndex = -1; // -1 indicates "below first" so first UP goes to index 0

    private SwerveDriveSimulation driveSimulation = null;
    // Publishes simulated 2D pose (Pose2d) to NetworkTables during SIM
    private StructPublisher<Pose2d> simPosePublisher = null;
    private DoubleArrayPublisher simPoseArrayPublisher = null; // [xMeters, yMeters, rotDegrees]

    // Controller
    private final CommandXboxController controller = new CommandXboxController(0);

    // Dashboard inputs
    private final LoggedDashboardChooser<Command> autoChooser;

    // Game state: whether robot currently holds a coral (SIM example feature)
    private boolean hasCoral = true; // initialized to true
    // Distance threshold to refill at human player station
    private static final double HP_REFILL_RADIUS_METERS = 2.0;
    // Must be stopped within this deadband to allow refill
    private static final double STOP_LIN_DEADBAND_MPS = 0.10; // m/s
    private static final double STOP_ANG_DEADBAND_RAD_PER_SEC = 0.20; // rad/s
    // Elevator must be all the way down (top height near the "lowest" position) to intake/refill
    private static final double ELEVATOR_DOWN_REQUIRED_TOP_M = 0.25; // matches our lowest button convenience
    private static final double ELEVATOR_DOWN_TOLERANCE_M = 0.05; // +/- tolerance

    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() {
        switch (Constants.currentMode) {
            case REAL:
                // Real robot, instantiate hardware IO implementations
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFXReal(TunerConstants.FrontLeft),
                        new ModuleIOTalonFXReal(TunerConstants.FrontRight),
                        new ModuleIOTalonFXReal(TunerConstants.BackLeft),
                        new ModuleIOTalonFXReal(TunerConstants.BackRight),
                        (pose) -> {});
                this.vision = new Vision(
                        drive,
                        new VisionIOLimelight(VisionConstants.camera0Name, drive::getRotation),
                        new VisionIOLimelight(VisionConstants.camera1Name, drive::getRotation));

                break;
            case SIM:
                // Sim robot, instantiate physics sim IO implementations

                driveSimulation = new SwerveDriveSimulation(Drive.mapleSimConfig, new Pose2d(3, 3, new Rotation2d()));
                SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);
                // Create a NetworkTables publisher for the simulated robot pose
                simPosePublisher = NetworkTableInstance.getDefault()
                        .getStructTopic("/Sim/RobotPose", Pose2d.struct)
                        .publish();
                simPoseArrayPublisher = NetworkTableInstance.getDefault()
                        .getDoubleArrayTopic("/Sim/RobotPoseArray")
                        .publish();
                drive = new Drive(
                        new GyroIOSim(driveSimulation.getGyroSimulation()),
                        new ModuleIOTalonFXSim(
                                TunerConstants.FrontLeft, driveSimulation.getModules()[0]),
                        new ModuleIOTalonFXSim(
                                TunerConstants.FrontRight, driveSimulation.getModules()[1]),
                        new ModuleIOTalonFXSim(
                                TunerConstants.BackLeft, driveSimulation.getModules()[2]),
                        new ModuleIOTalonFXSim(
                                TunerConstants.BackRight, driveSimulation.getModules()[3]),
                        driveSimulation::setSimulationWorldPose);
                vision = new Vision(
                        drive,
                        new VisionIOLimelightSim(driveSimulation::getSimulatedDriveTrainPose),
                        new VisionIOLimelightSim(driveSimulation::getSimulatedDriveTrainPose));

                // Elevator (pure visualization sim)
                elevatorSim = new ElevatorSim();

                break;

            default:
                // Replayed robot, disable IO implementations
                drive = new Drive(
                        new GyroIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        (pose) -> {});
                vision = new Vision(drive, new VisionIO() {}, new VisionIO() {});

                break;
        }

    // Register PathPlanner named commands before building chooser
    // Updated Place (no pre-raise; just spawn coral at current height then lower)
    NamedCommands.registerCommand("Place", buildPlaceCommand());
    // Discrete elevator level commands L1-L4
    NamedCommands.registerCommand("L1", buildLevelCommand(0));
    NamedCommands.registerCommand("L2", buildLevelCommand(1));
    NamedCommands.registerCommand("L3", buildLevelCommand(2));
    NamedCommands.registerCommand("L4", buildLevelCommand(3));
    // Alignment helper commands (same behavior as bumpers)
    NamedCommands.registerCommand("Left_Align", DriveCommands.autoAlignToNearestTagWithLateralOffset(drive, vision, -0.18));
    NamedCommands.registerCommand("Right_Align", DriveCommands.autoAlignToNearestTagWithLateralOffset(drive, vision, 0.18));

        // Set up auto routines
        // Default to the "4 Piece Auto" when entering autonomous
        autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser("4 Piece Auto"));

        // Set up SysId routines
        autoChooser.addOption("Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
        autoChooser.addOption("Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
        autoChooser.addOption(
                "Drive SysId (Quasistatic Forward)", drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
        autoChooser.addOption(
                "Drive SysId (Quasistatic Reverse)", drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
        autoChooser.addOption("Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
        autoChooser.addOption("Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

        // Configure the button bindings
        configureButtonBindings();
    }

    /**
     * Build the PathPlanner named command "Place": spawn/eject the coral at the CURRENT elevator height (no pre-raise)
     * and then lower the elevator. Intended for use in a parallel deadline group with a path BACK to the HP so that
     * placing and departure overlap.
     */
    private Command buildPlaceCommand() {
        return Commands.runOnce(() -> {
                    if (Constants.currentMode != Constants.Mode.SIM) return; // Only simulated gameplay logic here
                    if (!hasCoral) return;
                    try {
                        Pose2d pose = driveSimulation.getSimulatedDriveTrainPose();
                        SimulatedArena.getInstance().addGamePieceProjectile(new ReefscapeCoralOnFly(
                                pose.getTranslation(),
                                new Translation2d(-0.4, 0.0), // mirrored front offset
                                driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative(),
                                pose.getRotation(),
                                Meters.of(elevatorSim != null ? elevatorSim.getSimTopMeters() : 1.0),
                                MetersPerSecond.of(8.0), // same speed as manual Y button
                                Degrees.of(-35)));
                        hasCoral = false;
                        Logger.recordOutput("Gameplay/HasCoral", hasCoral);
                    } catch (Exception e) {
                        hasCoral = false;
                        Logger.recordOutput("Gameplay/HasCoral", hasCoral);
                    }
                })
                .finallyDo(() -> {
                    // Always lower after attempting to place
                    if (elevatorSim != null) {
                        elevatorSim.setDesiredTopMeters(ELEVATOR_DOWN_REQUIRED_TOP_M);
                        elevatorSetpointIndex = -1; // reset stepper
                    }
                })
                .withName("Place");
    }

    /**
     * Generic builder for elevator level commands (L1-L4). Index maps to elevatorSetpointsMeters order: 0=L1,1=L2,2=L3,3=L4.
     */
    private Command buildLevelCommand(int levelIndex) {
        return Commands.runOnce(() -> {
            if (elevatorSim != null) {
                int idx = Math.max(0, Math.min(levelIndex, elevatorSetpointsMeters.length - 1));
                elevatorSim.setDesiredTopMeters(elevatorSetpointsMeters[idx]);
                elevatorSetpointIndex = idx; // keep POV stepping coherent
            }
        }).withName("L" + (levelIndex + 1));
    }

    /**
     * Use this method to define your button->command mappings. Buttons can be created by instantiating a
     * {@link GenericHID} or one of its subclasses ({@link edu.wpi.first.wpilibj.Joystick} or {@link XboxController}),
     * and then passing it to a {@link edu.wpi.first.wpilibj2.command.button.JoystickButton}.
     */
    private void configureButtonBindings() {
        // Default command, normal field-relative drive
        drive.setDefaultCommand(DriveCommands.joystickDrive(
                drive, () -> -controller.getLeftY(), () -> -controller.getLeftX(), () -> -controller.getRightX()));

        // Lock to 0° when A button is held
        controller
                .a()
                .whileTrue(DriveCommands.joystickDriveAtAngle(
                        drive, () -> -controller.getLeftY(), () -> -controller.getLeftX(), () -> new Rotation2d()));

        // Switch to X pattern when X button is pressed
        controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

        // Auto-align to nearest AprilTag while holding right trigger/bumper style: keep existing right bumper binding
        controller.rightBumper().whileTrue(DriveCommands.autoAlignToNearestTagWithLateralOffset(drive, vision, 0.18));

        controller.leftBumper().whileTrue(DriveCommands.autoAlignToNearestTagWithLateralOffset(drive, vision, -0.18));

        // Reset gyro / odometry
        final Runnable resetGyro = Constants.currentMode == Constants.Mode.SIM
                ? () -> drive.setPose(
                        driveSimulation.getSimulatedDriveTrainPose()) // reset odometry to actual robot pose during
                // simulation
                : () -> drive.setPose(new Pose2d(drive.getPose().getTranslation(), new Rotation2d())); // zero gyro
        controller.start().onTrue(Commands.runOnce(resetGyro, drive).ignoringDisable(true));

        // Example Coral Placement + Elevator (SIM only)
        // TODO: delete/replace this example code for your own project
        if (Constants.currentMode == Constants.Mode.SIM) {
            // POV Up/Down: step elevator setpoint up/down through predefined positions
            if (elevatorSim != null) {
                // Step up one setpoint on POV Up press
                controller
                        .povUp()
                        .onTrue(Commands.runOnce(
                                () -> {
                                    elevatorSetpointIndex =
                                            Math.min(elevatorSetpointIndex + 1, elevatorSetpointsMeters.length - 1);
                                    elevatorSim.setDesiredTopMeters(elevatorSetpointsMeters[elevatorSetpointIndex]);
                                },
                                elevatorSim));

                // Step down one setpoint on POV Down press (quality-of-life addition)
                controller
                        .povDown()
                        .onTrue(Commands.runOnce(
                                () -> {
                                    elevatorSetpointIndex = Math.max(elevatorSetpointIndex - 1, -1);
                                    if (elevatorSetpointIndex >= 0) {
                                        elevatorSim.setDesiredTopMeters(elevatorSetpointsMeters[elevatorSetpointIndex]);
                                    }
                                },
                                elevatorSim));
            }
            // Y button: summon a Coral only if we currently have one; on summon, consume it (hasCoral=false)
            // Center at carriage top (same X/Y/Z), mirrored to front: 35° below horizontal in forward direction at 8
            // m/s.
            controller.y().onTrue(Commands.runOnce(() -> {
                if (!hasCoral) {
                    Logger.recordOutput("Gameplay/CoralSummonSkipped", true);
                    return; // do not summon if we don't have a coral
                }

                SimulatedArena.getInstance()
                        .addGamePieceProjectile(new ReefscapeCoralOnFly(
                                // Base XY = robot's current translation
                                driveSimulation.getSimulatedDriveTrainPose().getTranslation(),
                                // Carriage/outtake XY offset relative to robot center (keeps center at carriage top)
                                // Mirror to the front of the robot
                                new Translation2d(-0.4, 0.0),
                                // Use current chassis speeds (field-relative) for realism
                                driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative(),
                                // Fire along current heading (forward)
                                driveSimulation.getSimulatedDriveTrainPose().getRotation(),
                                // Z = carriage top height from the elevator sim (sim state, not just the goal)
                                Meters.of(elevatorSim.getSimTopMeters()),
                                // Exit speed 8 m/s
                                MetersPerSecond.of(8.0),
                                // 35° below horizontal
                                Degrees.of(-35)));

                hasCoral = false; // consume coral
                Logger.recordOutput("Gameplay/HasCoral", hasCoral);

                // After placing, auto-lower the elevator to the same position as B (lowest height)
                if (elevatorSim != null) {
                    elevatorSim.setDesiredTopMeters(ELEVATOR_DOWN_REQUIRED_TOP_M);
                    // Keep stepping behavior consistent with B button convenience
                    elevatorSetpointIndex = -1;
                }
            }));
            // B button: teleport elevator to lowest position (top of carriage = 0.25 m)
            if (elevatorSim != null) {
                controller
                        .b()
                        .onTrue(Commands.runOnce(
                                () -> {
                                    elevatorSim.setDesiredTopMeters(ELEVATOR_DOWN_REQUIRED_TOP_M);
                                    // Reset stepping so next POV Up goes to the first setpoint (0.60 m)
                                    elevatorSetpointIndex = -1;
                                },
                                elevatorSim));
            }
        }
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return autoChooser.get();
    }

    public void resetSimulationField() {
        if (Constants.currentMode != Constants.Mode.SIM) return;

        driveSimulation.setSimulationWorldPose(new Pose2d(3, 3, new Rotation2d()));
        SimulatedArena.getInstance().resetFieldForAuto();
    }

    public void updateSimulation() {
        if (Constants.currentMode != Constants.Mode.SIM) return;

        SimulatedArena.getInstance().simulationPeriodic();
        // Auto-refill coral if within 2 meters of a human player station
        updateCoralReloadState();
        // Publish pose to NetworkTables for external consumers (e.g., dashboards)
        if (simPosePublisher != null) {
            Pose2d pose = driveSimulation.getSimulatedDriveTrainPose();
            simPosePublisher.set(pose);
            if (simPoseArrayPublisher != null) {
                simPoseArrayPublisher.set(new double[] {
                    pose.getX(), pose.getY(), pose.getRotation().getDegrees()
                });
            }
        }
        Logger.recordOutput("FieldSimulation/RobotPosition", driveSimulation.getSimulatedDriveTrainPose());
        Logger.recordOutput(
                "FieldSimulation/Coral", SimulatedArena.getInstance().getGamePiecesArrayByType("Coral"));
        Logger.recordOutput(
                "FieldSimulation/Algae", SimulatedArena.getInstance().getGamePiecesArrayByType("Algae"));
    }

    /**
     * Updates the hasCoral state by checking distance to human player stations. If within HP_REFILL_RADIUS_METERS,
     * refill (set hasCoral=true). Uses AprilTag layout to heuristically pick two stations at the min/max field X.
     */
    private void updateCoralReloadState() {
        // Always log the current state for visibility
        Logger.recordOutput("Gameplay/HasCoral", hasCoral);

        // Only attempt refill if we currently don't have a coral
        if (hasCoral) return;

        // Determine current robot translation (SIM path uses driveSimulation pose; otherwise odometry pose)
        Translation2d robotXY;
        if (driveSimulation != null) {
            robotXY = driveSimulation.getSimulatedDriveTrainPose().getTranslation();
        } else {
            robotXY = drive.getPose().getTranslation();
        }

        // Get candidate human player station positions
        Translation2d[] hpStations = getHumanPlayerStationsFromTags();
        double minDist = Double.POSITIVE_INFINITY;
        for (Translation2d hp : hpStations) {
            if (hp == null) continue;
            minDist = Math.min(minDist, hp.getDistance(robotXY));
        }

        // Require robot to be stopped within small deadbands before allowing refill
        double linSpeed, angSpeed;
        if (driveSimulation != null) {
            ChassisSpeeds speeds = driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative();
            linSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
            angSpeed = Math.abs(speeds.omegaRadiansPerSecond);
        } else {
            ChassisSpeeds speeds = drive.getMeasuredChassisSpeeds();
            linSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
            angSpeed = Math.abs(speeds.omegaRadiansPerSecond);
        }

        boolean isStopped = linSpeed <= STOP_LIN_DEADBAND_MPS && angSpeed <= STOP_ANG_DEADBAND_RAD_PER_SEC;

        // Require elevator fully down to intake/refill
        boolean elevatorDown = true;
        if (elevatorSim != null) {
            double top = elevatorSim.getSimTopMeters();
            elevatorDown = top <= (ELEVATOR_DOWN_REQUIRED_TOP_M + ELEVATOR_DOWN_TOLERANCE_M);
        }

        if (minDist <= HP_REFILL_RADIUS_METERS && isStopped && elevatorDown) {
            hasCoral = true;
            Logger.recordOutput("Gameplay/HasCoral", hasCoral);
        }
    }

    /**
     * Heuristically returns two human player station positions by taking the AprilTags with the smallest and largest
     * field X positions. If tag layout is unavailable, falls back to approximate endpoints.
     */
    private Translation2d[] getHumanPlayerStationsFromTags() {
        try {
            var tags = VisionConstants.aprilTagLayout.getTags();
            if (tags == null || tags.isEmpty()) {
                return defaultHumanPlayerStationsFallback();
            }
            double minX = Double.POSITIVE_INFINITY;
            double maxX = Double.NEGATIVE_INFINITY;
            Translation2d minXPos = null;
            Translation2d maxXPos = null;
            for (var tag : tags) {
                var pos = tag.pose.toPose2d().getTranslation();
                double x = pos.getX();
                if (x < minX) {
                    minX = x;
                    minXPos = pos;
                }
                if (x > maxX) {
                    maxX = x;
                    maxXPos = pos;
                }
            }
            return new Translation2d[] {minXPos, maxXPos};
        } catch (Exception e) {
            return defaultHumanPlayerStationsFallback();
        }
    }

    private Translation2d[] defaultHumanPlayerStationsFallback() {
        // Rough, safe defaults: near both driver station ends of a typical FRC field
        return new Translation2d[] {new Translation2d(1.0, 1.5), new Translation2d(15.5, 1.5)};
    }
}
