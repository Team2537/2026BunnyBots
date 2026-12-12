package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Angle;
import frc.robot.util.DashboardUnit.DashboardAngle;
import frc.robot.util.DashboardUnit.DashboardVoltage;

public final class ArmConstants {
  private ArmConstants() {}

  public static final double ARM_MAX_VOLTS = 12.0;

  public static final int LEFT_PIVOT_MOTOR_ID = 21;
  // public static final int RIGHT_PIVOT_MOTOR_ID = 11;
  public static final int TOP_GRABBER_MOTOR_ID = 12;
  public static final int BOTTOM_GRABBER_MOTOR_ID = 13;

  public static final boolean LEFT_PIVOT_MOTOR_INVERTED = false;
  // public static final boolean RIGHT_PIVOT_MOTOR_INVERTED = true;
  public static final boolean TOP_GRABBER_MOTOR_INVERTED = false;
  public static final boolean BOTTOM_GRABBER_MOTOR_INVERTED = false;

  public static final double STATUS_UPDATE_HZ = 50.0;

  public static final double PIVOT_GEAR_RATIO = 120;
  public static final double PIVOT_MOMENT_OF_INERTIA = 0.025; // kg*m^2

  public static final double PIVOT_KP = 150;
  public static final double PIVOT_KI = 0.0;
  public static final double PIVOT_KD = 0.0;
  public static final double PIVOT_KG = 0.0;
  // These exist so we can keep the PID values to zero on the real robot before we know it's safe.
  // We can set them equal to each other after that.
  public static final double PIVOT_SIM_KP = 2.0; // = PIVOT_KP;
  public static final double PIVOT_SIM_KI = 0.0; // = PIVOT_KI;
  public static final double PIVOT_SIM_KD = 5.0; // = PIVOT_KD;
  public static final double PIVOT_SIM_KG = 0.0; // = PIVOT_KG;

  public static final double PIVOT_CRUISE_VELOCITY = 10.0;
  public static final double PIVOT_ACCELERATION = 1.0;
  // These exist so we can keep the values to zero on the real robot before we know it's safe.
  // We can set them equal to each other after that.
  public static final double PIVOT_SIM_CRUISE_VELOCITY = 5.0; // = PIVOT_CRUISE_VELOCITY;
  public static final double PIVOT_SIM_ACCELERATION = 5.0; // = PIVOT_ACCELERATION;

  public static final double PIVOT_STATOR_CURRENT_LIMIT_AMPS = 40.0;
  public static final double PIVOT_SUPPLY_CURRENT_LIMIT_AMPS = 30.0;

  public static final DashboardVoltage GRABBER_INTAKE_VOLTS =
      new DashboardVoltage("Arm/Grabber/GRABBER_INTAKE_VOLTS", Volts.of(3.0));
  public static final DashboardVoltage GRABBER_RELEASE_VOLTS =
      new DashboardVoltage("Arm/Grabber/GRABBER_RELEASE_VOLTS", Volts.of(-3.0));
  public static final DashboardVoltage GRABBER_HOLD_VOLTS =
      new DashboardVoltage("Arm/Grabber/GRABBER_HOLD_VOLTS", Volts.of(1.5));

  public static final double GRABBER_STATOR_CURRENT_LIMIT_AMPS = 35.0;
  public static final double GRABBER_SUPPLY_CURRENT_LIMIT_AMPS = 35.0;
  public static final double GRABBER_LOWER_STATOR_CURRENT_LIMIT_AMPS = 10.0;
  public static final double GRABBER_LOWER_SUPPLY_CURRENT_LIMIT_AMPS = 10.0;

  public static final double GRABBER_GEAR_RATIO = 12 / 20;
  public static final double GRABBER_MOMENT_OF_INERTIA = 0.01; // kg*m^2

  // Default angle
  public static final Angle START_ANGLE = Degrees.of(-60.0);

  // Goal angles
  public static final DashboardAngle L1_ANGLE =
      new DashboardAngle("Arm/GoalAngles/L1_ANGLE", Degrees.of(-10.0));
  public static final DashboardAngle L2_ANGLE =
      new DashboardAngle("Arm/GoalAngles/L2_ANGLE", Degrees.of(25.0));
  public static final DashboardAngle L3_ANGLE =
      new DashboardAngle("Arm/GoalAngles/L3_ANGLE", Degrees.of(67.0));
  public static final DashboardAngle OVEN_ANGLE =
      new DashboardAngle("Arm/GoalAngles/OVEN_ANGLE", Degrees.of(-30.0));
  public static final DashboardAngle HOPPER_ANGLE =
      new DashboardAngle("Arm/GoalAngles/HOPPER_ANGLE", Degrees.of(-50));

  // Angle limits
  public static final Angle MAX_ANGLE = Degrees.of(80);
  public static final Angle MIN_ANGLE = Degrees.of(-60);
  public static final Angle MAX_ANGLE_SAFE = MAX_ANGLE.minus(Degrees.of(10));
  public static final Angle MIN_ANGLE_SAFE = MIN_ANGLE.plus(Degrees.of(10));
}
