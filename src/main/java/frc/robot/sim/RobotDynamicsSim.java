package frc.robot.sim;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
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

    // Mass breakdown (rough guesses, kg)
    private final double baseMassKg; // chassis + everything that does not move vertically
    private final double
            elevatorMovingMassKg; // portion that translates up (carriage + stages) – contributes to CG raise

    // Elevator parameters
    private final double elevatorMinTopMeters;
    private final double elevatorMaxTopMeters;
    private final double elevatorBaseHeightMeters; // height of elevator carriage bottom when top = min top (for CG)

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

    // Outputs
    private double estPitchRad = 0.0; // + pitch means front up
    private double estRollRad = 0.0; // + roll means left side up
    private double cgHeightMeters = 0.0;
    private double cgXOffset = 0.0; // horizontal projection of CG relative to robot origin (m)
    private double cgYOffset = 0.0;
    private double tippingMargin = 1.0; // 1 = centered, 0 = at edge, <0 beyond
    private boolean tippingRisk = false;
    private boolean tipped = false;

    // Config
    private final double g = 9.806; // m/s^2
    private final double dt = 0.02; // assume 20ms sim loop

    public RobotDynamicsSim(
            double halfLength,
            double halfWidth,
            double baseMassKg,
            double elevatorMovingMassKg,
            double elevatorMinTopMeters,
            double elevatorMaxTopMeters,
            double elevatorBaseHeightMeters) {
        this.halfLength = halfLength;
        this.halfWidth = halfWidth;
        this.baseMassKg = baseMassKg;
        this.elevatorMovingMassKg = elevatorMovingMassKg;
        this.elevatorMinTopMeters = elevatorMinTopMeters;
        this.elevatorMaxTopMeters = elevatorMaxTopMeters;
        this.elevatorBaseHeightMeters = elevatorBaseHeightMeters;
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

        // Elevator CG fraction (0..1)
        double elevFrac = 0.0;
        if (elevatorMaxTopMeters > elevatorMinTopMeters) {
            elevFrac = (elevatorTopMeters - elevatorMinTopMeters) / (elevatorMaxTopMeters - elevatorMinTopMeters);
            elevFrac = Math.max(0.0, Math.min(1.0, elevFrac));
        }

        // Base CG assumed at 0.20 m height (arbitrary) + moving portion distributes uniformly from base to top
        double baseCgHeight = 0.20; // chassis base cg
        double elevMovingRange = (elevatorTopMeters - elevatorBaseHeightMeters); // how far moving mass top has risen
        if (elevMovingRange < 0) elevMovingRange = 0; // guard
        // approximate moving mass CG height: base height + 50% of distance the top has traveled beyond base height
        double movingMassCgHeight = elevatorBaseHeightMeters + 0.5 * elevMovingRange;
        double totalMass = baseMassKg + elevatorMovingMassKg;
        cgHeightMeters = (baseCgHeight * baseMassKg + movingMassCgHeight * elevatorMovingMassKg) / totalMass;

        // Additional effective mass shift when elevator is high: pretend CG moves slightly forward/back on accel due to
        // flex
        double flexShiftScale = elevFrac * 0.04; // up to 4 cm shift component
        cgXOffset += flexShiftScale * (-fieldRel.vxMetersPerSecond); // heuristic small shift opposing velocity

        // Apparent gravity vector in robot frame (include linear acceleration – accelerating forward feels like tilt
        // back)
        // Effective gravity components (robot frame): g_eff = (-ax, -ay, -g)
        double gEx = -ax_r;
        double gEy = -ay_r;
        double gEz = -g;
        // Pitch (front up positive) comes from forward component vs downward
        // Base tilt from acceleration
        estPitchRad = Math.atan2(gEx, -gEz);
        estRollRad = Math.atan2(-gEy, -gEz);
        // Amplify perceived tilt as elevator raises (robot less stable) – up to +40%
        double tiltAmplify = 1.0 + 0.4 * elevFrac;
        estPitchRad *= tiltAmplify;
        estRollRad *= tiltAmplify;

        // Project CG due to tilt + elevator sway: horizontal shift ≈ (cgHeight * tan(angle)) + sway
        cgXOffset = cgHeightMeters * Math.tan(estPitchRad) + swayX;
        cgYOffset = cgHeightMeters * Math.tan(estRollRad) + swayY;

        // Update sway dynamics driven by lateral accelerations at top (treat inertial accel as external force)
        // For each axis: y'' + 2ζω y' + ω^2 y = gain * a_axis
        double wn = swayNaturalFreqRadPerSec;
        double z = swayDampingRatio;
        // Forward sway uses ax (robot forward accel), lateral sway uses ay
        double heightScale = 0.35 + 1.65 * elevFrac; // between 0.35 (down) and 2.0 (up)
        double targetAccelX = heightScale * swayAccelToDeflectionGain * ax_r;
        double targetAccelY = heightScale * swayAccelToDeflectionGain * ay_r;
        // Convert second-order to integration form: y'' = targetAccel - 2ζω y' - ω^2 y
        double swayXAcc = targetAccelX - 2.0 * z * wn * swayXVel - (wn * wn) * swayX;
        double swayYAcc = targetAccelY - 2.0 * z * wn * swayYVel - (wn * wn) * swayY;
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

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
