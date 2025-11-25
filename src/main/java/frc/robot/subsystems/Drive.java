package frc.robot.subsystems;

import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.xrp.XRPMotor;

public class Drive {
    private final XRPMotor m_leftMotor;
    private final XRPMotor m_rightMotor;

    private final Encoder m_leftEncoder;
    private final Encoder m_rightEncoder;

    private static final double kGearRatio =
      (30.0 / 14.0) * (28.0 / 16.0) * (36.0 / 9.0) * (26.0 / 8.0); // 48.75:1
    private static final double kCountsPerMotorShaftRev = 12.0;
    private static final double kCountsPerRevolution = kCountsPerMotorShaftRev * kGearRatio; // 585.0
    private static final double kWheelDiameterInch = 2.3622; // 60 mm

    private final DifferentialDrive m_diffDrive;

    public Drive(int leftMotorPort, int rightMotorPort, int leftEncoderA, int leftEncoderB, int rightEncoderA, int rightEncoderB) {
        m_leftMotor = new XRPMotor(leftMotorPort);
        m_rightMotor = new XRPMotor(rightMotorPort);

        m_leftEncoder = new Encoder(leftEncoderA, leftEncoderB);
        m_rightEncoder = new Encoder(rightEncoderA, rightEncoderB);

        m_leftEncoder.setDistancePerPulse((Math.PI * kWheelDiameterInch) / kCountsPerRevolution);
        m_rightEncoder.setDistancePerPulse((Math.PI * kWheelDiameterInch) / kCountsPerRevolution);

        m_diffDrive = new DifferentialDrive(m_leftMotor::set, m_rightMotor::set);

        resetEncoders();
    }

    public void arcadeDrive(double speed, double rotation) {
        m_diffDrive.arcadeDrive(speed, rotation);
    }

    public double getDistanceTraveled() {
        double leftDistance = m_leftEncoder.getDistance();
        double rightDistance = m_rightEncoder.getDistance();
        double averageDistance = ((leftDistance+rightDistance) / 2); 
        return averageDistance;
    }

    public void resetEncoders() {
        m_leftEncoder.reset();
        m_rightEncoder.reset();
    }
}
