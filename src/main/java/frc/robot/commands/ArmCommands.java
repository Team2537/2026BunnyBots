package frc.robot.commands;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmConstants;
import java.util.function.DoubleSupplier;

public class ArmCommands {
  private Arm arm;

  public ArmCommands(Arm arm) {
    this.arm = arm;
  }

  public Command setPositionCommand(Angle position) {
    return Commands.runEnd(() -> arm.setPosition(position), () -> arm.stopPivot(), arm);
  }

  public Command moveToL1Command() {
    return setPositionCommand(ArmConstants.L1_ANGLE).withName("ArmMoveToL1");
  }

  public Command moveToL2Command() {
    return setPositionCommand(ArmConstants.L2_ANGLE).withName("ArmMoveToL2");
  }

  public Command moveToL3Command() {
    return setPositionCommand(ArmConstants.L3_ANGLE).withName("ArmMoveToL3");
  }

  public Command moveToOvenCommand() {
    return setPositionCommand(ArmConstants.OVEN_ANGLE).withName("ArmMoveToOven");
  }

  public Command manualPivotCommand(DoubleSupplier joystickInput) {
    return Commands.runEnd(
            () -> arm.setSpeed(joystickInput.getAsDouble()), () -> arm.stopPivot(), arm)
        .withName("ArmManualPivot");
  }

  public Command grabGamePieceCommand() {
    return Commands.runEnd(() -> arm.grabGamePiece(), () -> arm.stopGrabber(), arm)
        .withName("ArmGrabGamePiece");
  }

  public Command releaseGamePieceCommand() {
    return Commands.runEnd(() -> arm.releaseGamePiece(), () -> arm.stopGrabber(), arm)
        .withName("ArmReleaseGamePiece");
  }

  public Command holdGamePieceCommand() {
    return Commands.runOnce(() -> arm.holdGamePiece(), arm).withName("ArmHoldGamePiece");
  }

  public Command stopCommand() {
    return Commands.runOnce(() -> arm.stop(), arm).withName("ArmStop");
  }
}
