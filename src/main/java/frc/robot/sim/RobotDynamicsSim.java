package frc.robot.sim;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.subsystems.elevator.ElevatorSim;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.littletonrobotics.junction.Logger;

/**
 * Lightweight physics-ish helper to estimate robot pitch/roll, overall center of gravity (CG) height/offset, tipping
 * margin, and elevator lateral sway during simulation.
 *
 * <p>This is intentionally approximate – it does NOT interact with the MapleSim drivetrain physics; it only provides
 * diagnostic/logging signals so drivers and developers can see when aggressive driving or elevator extension could
 * approach a tip. Nothing here affects drivetrain commands (yet). If desired, a safety limiter could later consume the
 * exposed tipping margin and scale commands.
 */
public class RobotDynamicsSim {
    // Robot geometry (support polygon approximated as rectangle centered at (0,0) in robot frame)
    private final double halfLength; // +X forward
    private final double halfWidth; // +Y left

    // Mass breakdown (kg)
    private final double drivebaseMassKg; // drivetrain + electronics, static relative to frame
    private final double baseVerticalsMassKg; // stationary elevator uprights (do not translate)
    private final double stageMassKg; // first moving stage (extends after threshold)
    private final double carriageMassKg; // carriage (always the portion that moves first)

    // Pre-compute totals
    private final double totalMassKg;

    // Elevator limits (top-of-carriage min/max) used for normalization only
    private final double elevatorMinTopMeters;
    private final double elevatorMaxTopMeters;

    // Sway model (simple damped spring lateral deflection at elevator top). We simulate one DOF each for X (forward)
    // and Y (lateral) using the same constants.
    private final double swayNaturalFreqRadPerSec = 6.0; // ω_n
    private final double swayDampingRatio = 0.35; // ζ underdamped for visible settling
    private final double swayAccelToDeflectionGain = 0.18; // base gain (scaled up with elevator height)

    private double swayX = 0.0; // meters (forward +)
    private double swayXVel = 0.0; // m/s
    private double swayY = 0.0; // meters (left +)
    private double swayYVel = 0.0; // m/s

    // Last robot-frame translational velocity for acceleration estimate
    private double lastVx = 0.0;
    private double lastVy = 0.0;
    private boolean first = true;

    // Low‑pass filtered accelerations for calmer pitch/roll (do not affect sway per user request)
    // Simple small-angle compliant model (no visibility threshold, no exponent):
    private double filtAx = 0.0; // filtered forward accel (m/s^2)
    private double filtAy = 0.0; // filtered left accel (m/s^2)
    private static final double accelFilterAlpha = 0.18; // light smoothing, retain responsiveness
    private static final double MAX_PITCH_ROLL_DEG = 8.0; // hard aesthetic cap (~8 deg)
    private static final double BASE_COMPLIANCE = 0.16; // fraction of static tipping ratio converted to angle
    private static final double EXTRA_COMPLIANCE_WHEN_RAISED = 0.06; // added when elevator fully up

    // Outputs
    private double estPitchRad = 0.0; // + pitch means front up
    private double estRollRad = 0.0; // + roll means left side up
    private double cgHeightMeters = 0.0; // vertical height of overall CG
    private double cgXOffset = 0.0; // horizontal projection of CG relative to robot origin (m, +X fwd)
    private double cgYOffset = 0.0; // +Y left
    private double tippingMargin = 1.0; // 1 = centered, 0 = at edge, <0 beyond
    private boolean tippingRisk = false;
    private boolean tipped = false;

    // Config
    private final double g = 9.806; // m/s^2
    private final double dt = 0.02; // assume 20ms sim loop

    public RobotDynamicsSim(
            double halfLength,
            double halfWidth,
            double drivebaseMassKg,
            double baseVerticalsMassKg,
            double stageMassKg,
            double carriageMassKg,
            double elevatorMinTopMeters,
            double elevatorMaxTopMeters) {
        this.halfLength = halfLength;
        this.halfWidth = halfWidth;
        this.drivebaseMassKg = drivebaseMassKg;
        this.baseVerticalsMassKg = baseVerticalsMassKg;
        this.stageMassKg = stageMassKg;
        this.carriageMassKg = carriageMassKg;
        this.totalMassKg = drivebaseMassKg + baseVerticalsMassKg + stageMassKg + carriageMassKg;
        this.elevatorMinTopMeters = elevatorMinTopMeters;
        this.elevatorMaxTopMeters = elevatorMaxTopMeters;
    }

    /** Call every simulationPeriodic. */
    public void update(double elevatorTopMeters, SwerveDriveSimulation driveSim) {
        Pose2d pose = driveSim.getSimulatedDriveTrainPose();
        ChassisSpeeds fieldRel = driveSim.getDriveTrainSimulatedChassisSpeedsFieldRelative();

        // Convert field-relative linear velocity to robot frame
        Rotation2d rot = pose.getRotation();
        double cos = rot.getCos();
        double sin = rot.getSin();
        double vx_r = cos * fieldRel.vxMetersPerSecond + sin * fieldRel.vyMetersPerSecond;
        double vy_r = -sin * fieldRel.vxMetersPerSecond + cos * fieldRel.vyMetersPerSecond;

        // Differentiate for acceleration (simple finite diff)
        double ax_r, ay_r;
        if (first) {
            ax_r = 0.0;
            ay_r = 0.0;
            first = false;
        } else {
            ax_r = (vx_r - lastVx) / dt;
            ay_r = (vy_r - lastVy) / dt;
        }
        lastVx = vx_r;
        lastVy = vy_r;

        // --- Precise-ish multi-component CG model ---
        // We replicate the geometry logic from ElevatorSim to recover stage & carriage positions from top height.
        double X = clamp(elevatorTopMeters, ElevatorSim.MIN_TOP_M, ElevatorSim.MAX_TOP_M);
        double v2BottomDist; // moving stage bottom height
        double cBottomDist; // carriage bottom height
        if (X <= ElevatorSim.V1_LENGTH_M + ElevatorSim.C_LENGTH_M) {
            v2BottomDist = 0.0; // stage not yet translating
            cBottomDist = X - ElevatorSim.C_LENGTH_M;
            if (cBottomDist < 0.0) cBottomDist = 0.0;
        } else {
            v2BottomDist = X - (ElevatorSim.V2_LENGTH_M + ElevatorSim.C_LENGTH_M);
            if (v2BottomDist < 0.0) v2BottomDist = 0.0;
            if (v2BottomDist > ElevatorSim.V1_LENGTH_M) v2BottomDist = ElevatorSim.V1_LENGTH_M; // cap
            cBottomDist = v2BottomDist + ElevatorSim.V2_LENGTH_M; // carriage rides the moving stage
        }

        double drivebaseCgH = 0.10; // drivebase CG height
        double baseVerticalsCgH = 0.5 * ElevatorSim.V1_LENGTH_M; // assume centered
        double stageCgH = v2BottomDist + 0.5 * ElevatorSim.V2_LENGTH_M; // rises once v2BottomDist > 0
        double carriageCgH = cBottomDist + 0.5 * ElevatorSim.C_LENGTH_M;

        cgHeightMeters = (drivebaseCgH * drivebaseMassKg
                        + baseVerticalsCgH * baseVerticalsMassKg
                        + stageCgH * stageMassKg
                        + carriageCgH * carriageMassKg)
                / totalMassKg;

        // Elevator extension fraction (for scaling sway coupling / tilt amplification if desired)
        double elevFrac = (X - elevatorMinTopMeters) / (elevatorMaxTopMeters - elevatorMinTopMeters);
        elevFrac = clamp(elevFrac, 0.0, 1.0);

        // --- Simplified compliant static tipping ratio model ---
        if (first) {
            filtAx = ax_r;
            filtAy = ay_r;
        } else {
            filtAx += accelFilterAlpha * (ax_r - filtAx);
            filtAy += accelFilterAlpha * (ay_r - filtAy);
        }

        // Static tipping acceleration thresholds (forward/back & lateral). a_tip = g * halfExtent / h_cg.
        double aTipForward = (cgHeightMeters > 1e-4) ? g * halfLength / cgHeightMeters : 1e9;
        double aTipLateral = (cgHeightMeters > 1e-4) ? g * halfWidth / cgHeightMeters : 1e9;

        // Ratios of current accel to tipping accel. Use sign so direction preserved.
        // Decelerating from forward motion (ax negative) => inertial force forward => front-down pitch (positive angle
        // front up?)
        // Define positive pitch as front up, so use ratioPitch = -filtAx / aTipForward.
        double ratioPitch = clamp(-filtAx / aTipForward, -2.0, 2.0);
        // Positive roll = left side up. Lateral accel to left (ay positive) causes inertial pseudo force to right ->
        // right side down -> left up negative? Choose convention: roll = -ay / aTipLateral.
        double ratioRoll = clamp(-filtAy / aTipLateral, -2.0, 2.0);

        // Compliance scaling (slightly larger when elevator raised to mimic leverage / suspension softening)
        double compliance = BASE_COMPLIANCE + EXTRA_COMPLIANCE_WHEN_RAISED * elevFrac;
        double maxAngleRad = Math.toRadians(MAX_PITCH_ROLL_DEG); // same for pitch & roll; aesthetic cap

        estPitchRad = clamp(ratioPitch * compliance, -maxAngleRad, maxAngleRad);
        estRollRad = clamp(ratioRoll * compliance, -maxAngleRad, maxAngleRad);

        // Horizontal CG shift small-angle approx (no tan, maintain linearity) plus sway contribution
        cgXOffset = cgHeightMeters * estPitchRad + swayX;
        cgYOffset = cgHeightMeters * estRollRad + swayY;

        // Update sway dynamics driven by accelerations (treat inertial accel as external force)
        double wn = swayNaturalFreqRadPerSec;
        double zeta = swayDampingRatio;
        double heightScale = 0.35 + 1.65 * elevFrac; // stronger coupling when high
        double targetAccelX = heightScale * swayAccelToDeflectionGain * ax_r;
        double targetAccelY = heightScale * swayAccelToDeflectionGain * ay_r;
        double swayXAcc = targetAccelX - 2.0 * zeta * wn * swayXVel - (wn * wn) * swayX;
        double swayYAcc = targetAccelY - 2.0 * zeta * wn * swayYVel - (wn * wn) * swayY;
        swayXVel += swayXAcc * dt;
        swayYVel += swayYAcc * dt;
        swayX += swayXVel * dt;
        swayY += swayYVel * dt;

        // Limit sway so it doesn't explode
        double maxSway = 0.30; // 30 cm hard cap
        swayX = clamp(swayX, -maxSway, maxSway);
        swayY = clamp(swayY, -maxSway, maxSway);

        // Tipping margin: distance from CG projection to nearest edge normalized
        double marginX = 1.0 - Math.abs(cgXOffset) / halfLength;
        double marginY = 1.0 - Math.abs(cgYOffset) / halfWidth;
        tippingMargin = Math.min(marginX, marginY); // worst axis
        tippingRisk = tippingMargin < 0.15; // within 15% of edge
        tipped = tippingMargin < -0.02; // exceeded by >2%

        logOutputs();
    }

    private void logOutputs() {
        Logger.recordOutput("DynamicsSim/PitchDeg", Math.toDegrees(estPitchRad));
        Logger.recordOutput("DynamicsSim/RollDeg", Math.toDegrees(estRollRad));
        Logger.recordOutput("DynamicsSim/CGHeightM", cgHeightMeters);
        Logger.recordOutput("DynamicsSim/CGOffsetX", cgXOffset);
        Logger.recordOutput("DynamicsSim/CGOffsetY", cgYOffset);
        Logger.recordOutput("DynamicsSim/TotalMassKg", totalMassKg);
        Logger.recordOutput("DynamicsSim/CGOffset", new Translation2d(cgXOffset, cgYOffset));
        Logger.recordOutput("DynamicsSim/SwayX", swayX);
        Logger.recordOutput("DynamicsSim/SwayY", swayY);
        Logger.recordOutput("DynamicsSim/TippingMargin", tippingMargin);
        Logger.recordOutput("DynamicsSim/TippingRisk", tippingRisk);
        Logger.recordOutput("DynamicsSim/Tipped", tipped);
    }

    public double getSwayX() {
        return swayX;
    }

    public double getSwayY() {
        return swayY;
    }

    public double getPitchRad() {
        return estPitchRad;
    }

    public double getRollRad() {
        return estRollRad;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
