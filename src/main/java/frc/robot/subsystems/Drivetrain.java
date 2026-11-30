// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

/* Instead of registering sensors, subsystems, or actuators to a central registry for dashboards and LiveWindow, WPILib 2027 splits those responsibilities into two new libraries:
  Telemetry API. Replaces read-only dashboard publishing and Sendable data output (e.g., sensor readings, mechanism states, and Selectable for autonomous choosers).
  Tunables API. Replaces mutable dashboard values and LiveWindow-style live tuning (e.g., PID gains and setpoints)
 */
import org.wpilib.telemetry.Telemetry; //v2026 import org.wpilib.util.sendable.SendableRegistry;
import org.wpilib.tunable.Tunables; //allows setting of PID on the dashboard to test on the fly
import org.wpilib.tunable.TunableDouble;

// import libraries for physical parts that need to be driven within
// this subsystem and not independently
//v2026 import org.wpilib.BuiltInAccelerometer; currently not supported on XRP, but will be in 2027
import org.wpilib.hardware.rotation.Encoder; //rotation sensors for the wheels to measure distance traveled
import org.wpilib.math.kinematics.DifferentialDriveOdometry; //used to track the robot's position on the field
import org.wpilib.drive.DifferentialDrive; //used to control the left and right motors of the drivetrain
import org.wpilib.xrp.XRPGyro; // used to track the robot's rotation on the field
import org.wpilib.xrp.XRPMotor; // used to control the left and right motors of the drivetrain
import org.wpilib.xrp.XRPRangefinder; // used to measure distance to objects in front of the robot
import org.wpilib.math.controller.PIDController; // adding to enable testing of PID control of the drivetrain

// libaries supporting subsystem class and basic math needed 
// for odometry and gyro angle calculations
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Pose2d;
import static org.wpilib.units.Units.Inches;

public class Drivetrain extends SubsystemBase {
  // settings provided based on physical characteristics of the XRP and its drivetrain
  private static final double kGearRatio =
      (30.0 / 14.0) * (28.0 / 16.0) * (36.0 / 9.0) * (26.0 / 8.0); // 48.75:1
  private static final double kCountsPerMotorShaftRev = 12.0;
  private static final double kCountsPerRevolution = kCountsPerMotorShaftRev * kGearRatio; // 585.0
  private static final double kWheelDiameterMeters = 0.060; // v2026 private static final double kWheelDiameterInch = 2.3622; // 60 mm

  // The XRP has the left and right motors set to
  // channels 0 and 1 respectively
  private final XRPMotor m_leftMotor = new XRPMotor(0);
  private final XRPMotor m_rightMotor = new XRPMotor(1);

  // The XRP has onboard encoders that are hardcoded
  // to use DIO pins 4/5 and 6/7 for the left and right
  private final Encoder m_leftEncoder = new Encoder(4, 5);
  private final Encoder m_rightEncoder = new Encoder(6, 7);

  // Set up the differential drive controller. a differential drive controller 
  // takes two motors and allows you to control them as a single unit.
   private final DifferentialDrive m_diffDrive =
        new DifferentialDrive(m_leftMotor, m_rightMotor); //v2026: new DifferentialDrive(m_leftMotor::set, m_rightMotor::set);
  
  // Set up the XRPGyro and odometry for tracking the robot's position on the field. 
  // The XRPGyro is a simulated gyro that uses the XRP's onboard IMU to provide 
  // yaw, pitch, and roll angles. The odometry uses the gyro angle and the encoder 
  // distances to calculate the robot's position on the field.
  private final XRPGyro m_gyro = new XRPGyro();
  private final DifferentialDriveOdometry m_odometry;
  private final XRPRangefinder m_rangefinder = new XRPRangefinder();

// Live-tunable PID gains on the dashboard (Key, Default Value)
  private final TunableDouble m_turnKP = Tunables.addDouble("Drivetrain/TurnPID/kP", 0.02);
  private final TunableDouble m_turnKI = Tunables.addDouble("Drivetrain/TurnPID/kI", 0.0);
  private final TunableDouble m_turnKD = Tunables.addDouble("Drivetrain/TurnPID/kD", 0.001);

//resets the PID based on the values on the dashboard
  private final PIDController m_turnPID =
      new PIDController(m_turnKP.getAsDouble(), m_turnKI.getAsDouble(), m_turnKD.getAsDouble());

  ////command definition starts here
  //returns the what the distance sensor is telling us in meters
  public double getRangefinderDistanceMeters() {
    return m_rangefinder.getDistance();
  }

  //TODO: Set up the BuiltInAccelerometer
  //v2026: private final BuiltInAccelerometer m_accelerometer = new BuiltInAccelerometer();
  // XRP Romi Impact: Because the XRP and Romi previously piggybacked on the roboRIO's BuiltInAccelerometer
  // class via WebSockets to expose their onboard accelerometer data, deleting that class 
  // temporarily cut off standard Java/C++ access to the XRP's accelerometer.
  //  wait for the OnboardIMU mapping in a subsequent 2027 release 

  /** Creates a new Drivetrain. */
  public Drivetrain() {
    // We need to invert one side of the drivetrain so that positive voltages
    // result in both sides moving forward. Depending on how your robot's
    // gearbox is constructed, you might have to invert the left side instead.
      m_rightMotor.setInverted(true);

// ... motor and encoder setup ...
  //  assigns m_odometry before periodic() ever executes
  // WPILib 2027, XRPGyro methods (getAngle(), getAngleX(), getAngleY(), getAngleZ()) 
  // were updated to return Angle measure objects instead of raw double degrees.
  
    resetEncoders();
    // Use meters as unit for encoder distances
   double distancePerPulse = (Math.PI * kWheelDiameterMeters) / kCountsPerRevolution;
    m_leftEncoder.setDistancePerPulse(distancePerPulse);
    m_rightEncoder.setDistancePerPulse(distancePerPulse);
    resetEncoders();
    
    // initialize odometry with the current gyro angle and encoder distances in meters  
    m_odometry = new DifferentialDriveOdometry(
          new Rotation2d(m_gyro.getAngle()),
          getLeftDistanceMeters(),
          getRightDistanceMeters());

  
    /* Tells  SmartDashboard that m_leftMotor belonged inside the DifferentialDrive visual widget.
        v2026 SendableRegistry.addChild(m_diffDrive, m_leftMotor);
        If you still want to view motor outputs or drivetrain speeds on a dashboard like Elastic,
        log those values explicitly in periodic() using org.wpilib.telemetry.Telemetry 
        (for example, Telemetry.putNumber("Drivetrain/LeftSpeed", m_leftMotor.getThrottle())).
    */
    Telemetry.log("Drivetrain/LeftSpeed", m_leftMotor.getThrottle());
    Telemetry.log("Drivetrain/RightSpeed", m_rightMotor.getThrottle());
    Telemetry.log("Drivetrain/GyroAngle", m_gyro.getAngle());
    Telemetry.log("Drivetrain/LeftDistance", Inches.of(getLeftDistanceMeters())); //converting meters to inches for the dashboard
    Telemetry.log("Drivetrain/RightDistance", Inches.of(getRightDistanceMeters())); //converting meters to inches for the dashboard
    Telemetry.log("Drivetrain/RangefinderDistance", Inches.of(getRangefinderDistanceMeters())); //converting meters to inches for the dashboard
  }

  public void arcadeDrive(double xaxisSpeed, double zaxisRotate) {
    m_diffDrive.arcadeDrive(xaxisSpeed, zaxisRotate);
  }

  public void resetEncoders() {
    m_leftEncoder.reset();
    m_rightEncoder.reset();
  }

  public int getLeftEncoderCount() {
    return m_leftEncoder.get();
  }

  public int getRightEncoderCount() {
    return m_rightEncoder.get();
  }

  public double getLeftDistanceMeters() {
    return m_leftEncoder.getDistance();
  }

  public double getRightDistanceMeters() {
    return m_rightEncoder.getDistance();
  }

  public double getAverageDistanceMeters() {
    return (getLeftDistanceMeters() + getRightDistanceMeters()) / 2.0;
  }
// Place this inside the Drivetrain class (not inside periodic()):
  public Pose2d getPose() {
    return m_odometry.getPose();
  }

// v2026 removed all accelerometer functionality
//  WPILib 2027, BuiltInAccelerometer was replaced by the OnboardIMU class (org.wpilib.hardware.imu.OnboardIMU) for
//  Systemcore hardware
//  On Systemcore (FRC Robots): OnboardIMU provides access to Systemcore's built-in inertial measurement unit 
//     (both gyroscope and accelerometer data), initialized with a MountOrientation (kFlat, kLandscape, or kPortrait).
//  On XRP / Romi: While OnboardIMU is the architectural replacement, WPILib issue
//     #9456 notes that OnboardIMU does not yet bridge to the XRP/Romi simulation HAL in Alpha 8 (it returns zeros on XRP/Romi), 
//  leaving XRPGyro as the only active inertial sensor class on XRP for now.

/**
   * Current angle of the XRP around the Y-axis.
   *
   * @return The current angle of the XRP in degrees
   */
  public double getGyroAngleX() {
    return m_gyro.getAngleX();
  }
  /**
   * Current angle of the XRP around the Y-axis.
   *
   * @return The current angle of the XRP in degrees
   */
  public double getGyroAngleY() {
    return m_gyro.getAngleY();
  }

  /**
   * Current angle of the XRP around the Z-axis.
   *
   * @return The current angle of the XRP in degrees
   */
  public double getGyroAngleZ() {
    return m_gyro.getAngleZ();
  }

  /** Reset the gyro. */
  public void resetGyro() {
    m_gyro.reset();
  }

@Override
  public void periodic() {
  // Updates the robot's (X, Y, rotation) position every 20 ms
      m_turnPID.setPID(m_turnKP.getAsDouble(), m_turnKI.getAsDouble(), m_turnKD.getAsDouble());
      m_odometry.update(
          new Rotation2d(m_gyro.getAngle()),
          getLeftDistanceMeters(),
          getRightDistanceMeters());

  // Sends the updated Pose2d to Elastic / AdvantageScope
    Telemetry.log("Drivetrain/Pose", getPose());
  }
}
