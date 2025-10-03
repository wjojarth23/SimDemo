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
 * <p>Geometry (all lengths in meters): - V1 (Base Vertical): fixed, length 1.0, starts at robot base (y = 0) and
 * extends to y = 1.0 - V2: length 1.0, its bottom "node" slides along V1 from y = 0..1, so V2 top is at y = v2Bottom +
 * 1.0 (max 2.0) - C (Carriage): length 0.25, its bottom slides along V2 from y = v2Bottom..v2Bottom + 1.0 Desired
 * height X is the absolute height (from robot base) of the TOP of C.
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

    public static final double MIN_TOP_M = 0.0; // Minimum requested top of C (clamped)
    public static final double MAX_TOP_M = V1_LENGTH_M + V2_LENGTH_M + C_LENGTH_M; // 2.25 m

    private static final double BASE_LINE_WEIGHT = 4.0; // line thickness for V1/V2

    private final Mechanism2d mechanism;
    private final MechanismRoot2d baseRoot;

    @SuppressWarnings("unused")
    private final MechanismLigament2d v1;

    private final MechanismRoot2d v2Root;

    @SuppressWarnings("unused")
    private final MechanismLigament2d v2;

    private final MechanismRoot2d cRoot;

    @SuppressWarnings("unused")
    private final MechanismLigament2d c;

    // Fixed X position for all roots so we can update Y without querying X
    // Mirrored across the mechanism canvas to place elevator at the front of robot.
    private final double rootX = 0.8;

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
        mechanism = new Mechanism2d(1.0, 2.5);

        // Slight X offset so it renders clearly
        double x = rootX;

        // Base vertical (fixed) from y=0 to y=1.0
        baseRoot = mechanism.getRoot("Base", x, 0.0);
        v1 = baseRoot.append(new MechanismLigament2d("V1", V1_LENGTH_M, 90));
        v1.setLineWeight(BASE_LINE_WEIGHT);

        // V2: root position is the sliding bottom node along V1 (y in [0, 1])
        v2Root = mechanism.getRoot("V2Root", x, 0.0);
        v2 = v2Root.append(new MechanismLigament2d("V2", V2_LENGTH_M, 90));
        v2.setLineWeight(BASE_LINE_WEIGHT);

        // C (carriage): root position slides along V2 (absolute y)
        cRoot = mechanism.getRoot("CRoot", x, 0.0);
        c = cRoot.append(new MechanismLigament2d("C", C_LENGTH_M, 90));
        c.setLineWeight(BASE_LINE_WEIGHT * 2.0); // twice as thick as others
        c.setColor(new Color8Bit(0, 0, 255)); // blue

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
        // Cascading logic computed from current simulated top-of-carriage height X

        double v2BottomY; // absolute Y of V2 bottom
        double cBottomY; // absolute Y of C bottom

        if (X <= V1_LENGTH_M + C_LENGTH_M) { // 1.25 m -> only move C, V2 stays at base
            v2BottomY = 0.0;
            cBottomY = X - C_LENGTH_M; // place C so its top is X
            if (cBottomY < 0.0) cBottomY = 0.0; // don't draw below base
        } else {
            // C pinned at top of V2, then move V2
            v2BottomY = X - (V2_LENGTH_M + C_LENGTH_M); // X - 1.25, stays within [0, 1]
            if (v2BottomY < 0.0) v2BottomY = 0.0;
            if (v2BottomY > V1_LENGTH_M) v2BottomY = V1_LENGTH_M;
            cBottomY = v2BottomY + V2_LENGTH_M; // carriage bottom at V2 top
        }

        // Apply positions
        v2Root.setPosition(rootX, v2BottomY);
        cRoot.setPosition(rootX, cBottomY);

        // (Optional) publish helpful numbers
        SmartDashboard.putNumber("Elevator/DesiredTopMeters", desiredTopMeters);
        SmartDashboard.putNumber("Elevator/SimTopMeters", simTopMeters);
        SmartDashboard.putNumber("Elevator/ProfilePosition", profileSetpoint.position);
        SmartDashboard.putNumber("Elevator/ProfileVelocity", profileSetpoint.velocity);
        SmartDashboard.putNumber("Elevator/IsHeavyStage", (simTopMeters > (V1_LENGTH_M + C_LENGTH_M)) ? 1.0 : 0.0);
        SmartDashboard.putNumber("Elevator/V2BottomY", v2BottomY);
        SmartDashboard.putNumber("Elevator/CBottomY", cBottomY);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
