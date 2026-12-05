package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Rotations;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class ArmSafetyTest {
  private static final double EPSILON = 1e-9;

  @Test
  void clampsPositionTargetsToTheHardLimits() {
    assertEquals(0.0, ArmSafety.clampTarget(Rotations.of(-0.2)).in(Rotations), EPSILON);
    assertEquals(0.5, ArmSafety.clampTarget(Rotations.of(0.8)).in(Rotations), EPSILON);
    assertEquals(0.2, ArmSafety.clampTarget(Rotations.of(0.2)).in(Rotations), EPSILON);
  }

  @Test
  void blocksManualMotionPastTheSafeLimitsButAllowsMotionBack() {
    assertEquals(0.0, ArmSafety.limitManualSpeed(0.8, 0.49), EPSILON);
    assertEquals(-0.8, ArmSafety.limitManualSpeed(-0.8, 0.49), EPSILON);

    assertEquals(0.8, ArmSafety.limitManualSpeed(0.8, 0.01), EPSILON);
    assertEquals(0.0, ArmSafety.limitManualSpeed(-0.8, 0.01), EPSILON);
  }

  @Test
  void retainsSpeedInsideTheSafeRange() {
    assertEquals(0.25, ArmSafety.limitManualSpeed(0.25, 0.2), EPSILON);
    assertEquals(-0.25, ArmSafety.limitManualSpeed(-0.25, 0.2), EPSILON);
  }
}
