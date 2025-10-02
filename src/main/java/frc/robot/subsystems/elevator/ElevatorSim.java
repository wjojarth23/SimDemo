package frc.robot.subsystems.elevator;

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
 * height X is the absolute height (from robot base) of the TOP of C. Cascading behavior (instant teleport): - If X <=
 * 1.25, only C moves along V2 while V2 stays at the bottom of V1. - If X > 1.25, C is pinned at the top of V2 and V2
 * moves up V1: v2Bottom = X - 1.25.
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
    private final double rootX = 0.2;

    private double desiredTopMeters = 0.0;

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
    }

    /** Instantly sets the elevator top-of-carriage height in meters (teleport style). */
    public void setDesiredTopMeters(double meters) {
        desiredTopMeters = clamp(meters, MIN_TOP_M, MAX_TOP_M);
        updateGeometry();
    }

    public double getDesiredTopMeters() {
        return desiredTopMeters;
    }

    @Override
    public void periodic() {
        // Nothing time-based; still ensure visualization reflects latest command
        updateGeometry();
    }

    private void updateGeometry() {
        // Cascading logic
        final double X = desiredTopMeters;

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
        SmartDashboard.putNumber("Elevator/DesiredTopMeters", X);
        SmartDashboard.putNumber("Elevator/V2BottomY", v2BottomY);
        SmartDashboard.putNumber("Elevator/CBottomY", cBottomY);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
