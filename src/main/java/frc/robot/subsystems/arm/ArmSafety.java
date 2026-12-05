package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Rotations;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;

/** Applies the arm's position and manual-output limits independently of hardware. */
final class ArmSafety {
  private ArmSafety() {}

  static Angle clampTarget(Angle target) {
    double requested = target.in(Rotations);
    double lower = ArmConstants.MIN_ANGLE.in(Rotations);
    double upper = ArmConstants.MAX_ANGLE.in(Rotations);
    return Rotations.of(MathUtil.clamp(requested, lower, upper));
  }

  static double limitManualSpeed(double speed, double currentPositionRotations) {
    double output = MathUtil.clamp(speed, -1.0, 1.0);
    double lower = ArmConstants.MIN_ANGLE_SAFE.in(Rotations);
    double upper = ArmConstants.MAX_ANGLE_SAFE.in(Rotations);

    boolean leavingLowerBound = currentPositionRotations <= lower && output < 0.0;
    boolean leavingUpperBound = currentPositionRotations >= upper && output > 0.0;
    return leavingLowerBound || leavingUpperBound ? 0.0 : output;
  }
}
