package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Rotations;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase {

  private static final double PIVOT_TOLERANCE_ROTATIONS = 0.02;

  private final ArmIO io;
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
  private final ArmMech2d mech2d = new ArmMech2d();

  public Arm(ArmIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm", inputs);
    mech2d.changeArmAngle(Rotations.of(inputs.leftPivotPosition));
  }

  public void setPosition(Angle position) {
    if (position.lt(ArmConstants.MIN_ANGLE_SAFE)) {
      position = ArmConstants.MIN_ANGLE_SAFE;
    }
    if (position.gt(ArmConstants.MAX_ANGLE_SAFE)) {
      position = ArmConstants.MAX_ANGLE_SAFE;
    }
    io.setPosition(position);
  }

  public void setSpeed(double speed) {
    if (speed > 0 && getPivotPosition().gte(ArmConstants.MAX_ANGLE_SAFE)) {
      speed = 0;
    }
    if (speed < 0 && getPivotPosition().lte(ArmConstants.MIN_ANGLE_SAFE)) {
      speed = 0;
    }
    io.setPivotSpeed(MathUtil.clamp(speed, -1.0, 1.0));
  }

  public void stopPivot() {
    io.stopPivot();
  }

  public double getLeftPivotPosition() {
    return inputs.leftPivotPosition;
  }

  public double getRightPivotPosition() {
    return inputs.rightPivotPosition;
  }

  public Angle getPivotPosition() {
    return Rotations.of((inputs.leftPivotPosition + inputs.rightPivotPosition) / 2.0);
  }

  public boolean isAtPosition(Angle position) {
    double target = position.in(edu.wpi.first.units.Units.Rotations);

    boolean leftAtPosition =
        Math.abs(inputs.leftPivotPosition - target) <= PIVOT_TOLERANCE_ROTATIONS;

    boolean rightAtPosition =
        Math.abs(inputs.rightPivotPosition - target) <= PIVOT_TOLERANCE_ROTATIONS;

    return leftAtPosition && rightAtPosition;
  }

  public void grabGamePiece() {
    io.grabGamePiece();
  }

  public void releaseGamePiece() {
    io.releaseGamePiece();
  }

  public void holdGamePiece() {
    io.holdGamePiece();
  }

  public void stopGrabber() {
    io.stopGrabber();
  }

  public void stop() {
    io.stopArm();
  }
}
