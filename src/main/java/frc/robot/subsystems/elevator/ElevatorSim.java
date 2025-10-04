package frc.robot.subsystems.elevator;

import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Extremely simple, non-physical elevator simulation using Mechanism2d.
 *
 * <p>Visualization: Three separate pieces like a real cascading 2-stage elevator: V1 (base), V2 (second stage), and C
 * (carriage). We add lateral "jiggle" by shifting the sliding stage roots.
 *
 * <p>Physics note for this sim: - We approximate CTRE Motion Magic with a trapezoidal profile (cruise V / accel A) and
 * a PD follower. - "Gravity" is modeled as a constant downward acceleration term that depends on which stages are
 * moving: first stage only (carriage, ~10 lb) vs both stages (carriage + V1, ~20 lb) once the elevator top exceeds 1.25
 * m. - Rendering uses the simulated (PD-tracked) height, not the command, so it no longer teleports.
 */
public class ElevatorSim extends SubsystemBase {
    public static final double V1_LENGTH_M = 1.0;
    public static final double V2_LENGTH_M = 1.0;
    public static final double C_LENGTH_M = 0.25;

    /**
     * Approximate forward mounting offset of the elevator structure relative to the drivetrain geometric center (m).
     *
     * <p>The Mechanism2d visualization places the elevator base root at x = {@code rootX = 0.8} in a canvas of width
     * 1.2 m. Treating the robot longitudinal center as the canvas midpoint (0.6 m), the forward offset is 0.8 - 0.6 =
     * 0.20 m. This is exposed so the dynamics simulation can model asymmetric tipping limits when the elevator mass is
     * forward of the chassis center.
     */
    public static final double FORWARD_MOUNT_OFFSET_M = 0.20;

    public static final double MIN_TOP_M = 0.0; // Minimum requested top of C (clamped)
    public static final double MAX_TOP_M = V1_LENGTH_M + V2_LENGTH_M + C_LENGTH_M; // 2.25 m

    private static final double BASE_LINE_WEIGHT = 4.0; // line thickness for V1/V2

    private final Mechanism2d mechanism;
    private final MechanismRoot2d baseRoot;

    // Restored multi-piece representation
    private final MechanismLigament2d v1;
    private final MechanismRoot2d v2Root;
    private final MechanismLigament2d v2;
    private final MechanismRoot2d cRoot;
    private final MechanismLigament2d c;

    // Fixed X position for all roots so we can update Y without querying X
    // Mirrored across the mechanism canvas to place elevator at the front of robot.
    private final double rootX = 0.8;

    // Lateral sway drives tilt (lean) while keeping stages colinear.
    private double swayLateralMeters = 0.0;

    @SuppressWarnings("unused")
    private double swayForwardMeters = 0.0; // forward/back not shown (front view)

    // We no longer tilt; keep for compatibility if needed
    private double mechanismAngleDeg = 90.0;

    // Commanded target (top-of-carriage height)
    private double desiredTopMeters = 0.0;

    // Simulated state (what the PD/MotionMagic is "achieving")
    private double simTopMeters = 0.0;
    private double simVelMps = 0.0;

    // MotionMagic-like profile
    // ORIGINAL (before 4x request): cruise 1.3 m/s, accel 3.2 m/s^2 (these were already bumped from 1.0 / 2.5)
    // User requested "4 times faster" -> scale both cruise velocity and accel by ~4 so total move time ~1/4.
    private static final double kCruiseVelMps = 5.2; // 1.3 * 4
    private static final double kMaxAccelMps2 = 12.8; // 3.2 * 4
    private final TrapezoidProfile.Constraints constraints =
            new TrapezoidProfile.Constraints(kCruiseVelMps, kMaxAccelMps2);
    private TrapezoidProfile.State profileSetpoint = new TrapezoidProfile.State(0.0, 0.0);

    // PD follower to track profile (units: output is acceleration in m/s^2)
    private static final double kP_pos = 18.0; // m -> m/s^2
    private static final double kD_vel = 6.0; // (m/s) -> m/s^2

    // Simple gravity model: downward acceleration term. We don't model mass directly; we bias acceleration.
    // Use a larger value when both stages are moving (heavier ~20 lb effective), lighter when only carriage (~10 lb).
    private static final double kG_light_mps2 = 1.2; // when X <= 1.25 m
    private static final double kG_heavy_mps2 = 2.4; // when X > 1.25 m

    // Output limits to keep things sane
    // Raise saturation limits proportionally so the higher profile numbers aren't immediately clipped.
    private static final double kMaxUpAccelMps2 = 24.0; // 6.0 * 4
    private static final double kMaxDownAccelMps2 = -24.0; // -6.0 * 4
    private static final double kMaxVelMps = 9.6; // 2.4 * 4 (still > cruise as a margin)

    public ElevatorSim() {
        // Width x Height of drawing space (meters-as-units for clarity). Give some margin above 2.25.
        mechanism = new Mechanism2d(1.2, 2.5);

        // Slight X offset so it renders clearly
        double x = rootX;

        // Original style parts
        baseRoot = mechanism.getRoot("Base", x, 0.0);
        v1 = baseRoot.append(new MechanismLigament2d("V1", V1_LENGTH_M, 90));
        v1.setLineWeight(BASE_LINE_WEIGHT);
        v1.setColor(new Color8Bit(180, 180, 180));
        v2Root = mechanism.getRoot("V2Root", x, 0.0);
        v2 = v2Root.append(new MechanismLigament2d("V2", V2_LENGTH_M, 90));
        v2.setLineWeight(BASE_LINE_WEIGHT);
        v2.setColor(new Color8Bit(155, 155, 155));
        cRoot = mechanism.getRoot("CRoot", x, 0.0);
        c = cRoot.append(new MechanismLigament2d("C", C_LENGTH_M, 90));
        c.setLineWeight(BASE_LINE_WEIGHT * 2.0);
        c.setColor(new Color8Bit(0, 0, 255));

        // Publish Mechanism2d to NetworkTables via SmartDashboard
        SmartDashboard.putData("ElevatorMech2d", mechanism);
        SmartDashboard.putString("Elevator/Orientation", "Mirrored: Front");
    }

    /**
     * Set the desired elevator top-of-carriage height (meters). This no longer teleports; it updates the MotionMagic
     * goal.
     */
    public void setDesiredTopMeters(double meters) {
        desiredTopMeters = clamp(meters, MIN_TOP_M, MAX_TOP_M);
    }

    public double getDesiredTopMeters() {
        return desiredTopMeters;
    }

    /** Returns the current simulated top-of-carriage height (meters). */
    public double getSimTopMeters() {
        return simTopMeters;
    }

    /** Apply simulated sway offsets (forward/back, lateral). Forward component currently unused in 2D drawing. */
    public void setSway(double forwardMeters, double lateralMeters) {
        swayForwardMeters = clamp(forwardMeters, -0.3, 0.3); // not rendered in 2D
        swayLateralMeters = clamp(lateralMeters, -0.3, 0.3);
        // Map max sway to limited tilt (±11 deg)
        double maxSway = 0.30;
        double maxTiltDeg = 11.0;
        mechanismAngleDeg = 90.0 + (swayLateralMeters / maxSway) * maxTiltDeg;
    }

    @Override
    public void periodic() {
        // Run MotionMagic-like profile + PD follower with gravity bias
        final double dt = 0.02; // nominal loop time

        // Update profile towards goal and compute profile feedforward acceleration
        TrapezoidProfile profile = new TrapezoidProfile(constraints);
        TrapezoidProfile.State goal = new TrapezoidProfile.State(desiredTopMeters, 0.0);
        double prevProfileVel = profileSetpoint.velocity;
        TrapezoidProfile.State nextProfile = profile.calculate(dt, profileSetpoint, goal);
        double ffAccel = clamp((nextProfile.velocity - prevProfileVel) / dt, -kMaxAccelMps2, kMaxAccelMps2);
        profileSetpoint = nextProfile;

        // Gravity bias depends on which stages are engaged (threshold at 1.25 m)
        final double heavyThreshold = V1_LENGTH_M + C_LENGTH_M; // 1.25 m
        final boolean heavy = simTopMeters > heavyThreshold;
        final double gBias = heavy ? kG_heavy_mps2 : kG_light_mps2;

        // PD to track setpoint, with feedforward acceleration from profile, minus gravity
        double posErr = profileSetpoint.position - simTopMeters;
        double velErr = profileSetpoint.velocity - simVelMps;
        double accelCmd = (kP_pos * posErr) + (kD_vel * velErr) + /*feedforward*/ 0.9 * ffAccel - gBias;

        // Saturate acceleration
        accelCmd = clamp(accelCmd, kMaxDownAccelMps2, kMaxUpAccelMps2);

        // Integrate
        simVelMps = clamp(simVelMps + accelCmd * dt, -kMaxVelMps, kMaxVelMps);
        simTopMeters = clamp(simTopMeters + simVelMps * dt, MIN_TOP_M, MAX_TOP_M);

        // If we hit limits, zero velocity to avoid integrating into the wall
        if (simTopMeters <= MIN_TOP_M + 1e-6 && simVelMps < 0) simVelMps = 0;
        if (simTopMeters >= MAX_TOP_M - 1e-6 && simVelMps > 0) simVelMps = 0;

        // Update visualization using simulated top-of-carriage height
        updateGeometry(simTopMeters);
    }

    private void updateGeometry(double X) {
        double v2BottomDist; // distance along tilted axis to V2 bottom
        double cBottomDist; // distance along axis to carriage bottom

        if (X <= V1_LENGTH_M + C_LENGTH_M) { // carriage within first stage
            v2BottomDist = 0.0;
            cBottomDist = X - C_LENGTH_M;
            if (cBottomDist < 0.0) cBottomDist = 0.0;
        } else {
            v2BottomDist = X - (V2_LENGTH_M + C_LENGTH_M);
            if (v2BottomDist < 0.0) v2BottomDist = 0.0;
            if (v2BottomDist > V1_LENGTH_M) v2BottomDist = V1_LENGTH_M;
            cBottomDist = v2BottomDist + V2_LENGTH_M;
        }

        double angleRad = Math.toRadians(mechanismAngleDeg);
        double dirX = Math.cos(angleRad);
        double dirY = Math.sin(angleRad);

        // Position roots along tilted axis (base stays fixed)
        baseRoot.setPosition(rootX, 0.0);
        v2Root.setPosition(rootX + dirX * v2BottomDist, dirY * v2BottomDist);
        cRoot.setPosition(rootX + dirX * cBottomDist, dirY * cBottomDist);

        // All ligaments share tilt angle
        v1.setAngle(mechanismAngleDeg);
        v2.setAngle(mechanismAngleDeg);
        c.setAngle(mechanismAngleDeg);

        // (Optional) publish helpful numbers
        SmartDashboard.putNumber("Elevator/DesiredTopMeters", desiredTopMeters);
        SmartDashboard.putNumber("Elevator/SimTopMeters", simTopMeters);
        SmartDashboard.putNumber("Elevator/ProfilePosition", profileSetpoint.position);
        SmartDashboard.putNumber("Elevator/ProfileVelocity", profileSetpoint.velocity);
        SmartDashboard.putNumber("Elevator/IsHeavyStage", (simTopMeters > (V1_LENGTH_M + C_LENGTH_M)) ? 1.0 : 0.0);
        SmartDashboard.putNumber("Elevator/V2BottomDist", v2BottomDist);
        SmartDashboard.putNumber("Elevator/CarriageBottomDist", cBottomDist);
        SmartDashboard.putNumber("Elevator/SwayLateralM", swayLateralMeters);
        SmartDashboard.putNumber("Elevator/TiltDeg", mechanismAngleDeg - 90.0);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
