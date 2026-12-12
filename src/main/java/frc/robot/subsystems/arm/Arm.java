package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

public class Arm extends SubsystemBase {

  private static final double PIVOT_TOLERANCE_ROTATIONS = 0.02;

  private final ArmIO io;
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();
  private final ArmMech2d mech2d = new ArmMech2d();

  private Optional<Angle> targetPivotAngle = Optional.empty();

  public Arm(ArmIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm", inputs);
    Logger.recordOutput("Arm/PivotAngleDegrees", getPivotPosition().in(Degrees));
    Logger.recordOutput(
        "Arm/TargetAngleDegrees",
        targetPivotAngle.isPresent() ? targetPivotAngle.get().in(Degrees) : Double.NaN);
    mech2d.changeArmAngle(Rotations.of(inputs.leftPivotPosition));
  }

  public void setPosition(Angle position) {
    targetPivotAngle = Optional.of(position);
    if (position.lt(ArmConstants.MIN_ANGLE_SAFE)) {
      position = ArmConstants.MIN_ANGLE_SAFE;
    }
    if (position.gt(ArmConstants.MAX_ANGLE_SAFE)) {
      position = ArmConstants.MAX_ANGLE_SAFE;
    }
    io.setPosition(position);
  }

  public void setSpeed(double speed) {
    targetPivotAngle = Optional.empty();
    if (speed > 0 && getPivotPosition().gte(ArmConstants.MAX_ANGLE_SAFE)) {
      speed = 0;
    }
    if (speed < 0 && getPivotPosition().lte(ArmConstants.MIN_ANGLE_SAFE)) {
      speed = 0;
    }
    io.setPivotSpeed(MathUtil.clamp(speed, -1.0, 1.0));
  }

  public void stopPivot() {
    targetPivotAngle = Optional.empty();
    io.stopPivot();
  }

  public double getLeftPivotPosition() {
    return inputs.leftPivotPosition;
  }

  public Angle getPivotPosition() {
    return Rotations.of(inputs.leftPivotPosition);
  }

  public boolean isAtPosition(Angle position) {
    double target = position.in(Rotations);

    boolean leftAtPosition =
        Math.abs(inputs.leftPivotPosition - target) <= PIVOT_TOLERANCE_ROTATIONS;

    return leftAtPosition;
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

  public void robotEnabled() {
    io.armBrakeMode();
  }

  public void robotDisabled() {
    io.armCoastMode();
  }

  public void stop() {
    targetPivotAngle = Optional.empty();
    io.stopArm();
  }
}
