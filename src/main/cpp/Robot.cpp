#include <frc/TimedRobot.h>
#include <frc/XboxController.h>
#include <frc/drive/DifferentialDrive.h>

#include "ctre/phoenix6/TalonFX.hpp"
#include "ctre/phoenix6/controls/Follower.hpp"

class Robot : public frc::TimedRobot {
  // Left Side: m1 (ID 2) is leader, m2 (ID 3) is follower
  ctre::phoenix6::hardware::TalonFX m1{2};
  ctre::phoenix6::hardware::TalonFX m2{3};

  // Right Side: m3 (ID 4) is leader, m4 (ID 5) is follower
  ctre::phoenix6::hardware::TalonFX m3{4};
  ctre::phoenix6::hardware::TalonFX m4{5};

 
  frc::DifferentialDrive m_robotDrive{
      [&](double output) { m1.Set(output); },
      [&](double output) { m3.Set(output); }
  };

  frc::XboxController m_driverController{0};

 public:
  Robot() {
    wpi::SendableRegistry::AddChild(&m_robotDrive, &m1);
    wpi::SendableRegistry::AddChild(&m_robotDrive, &m2);
    wpi::SendableRegistry::AddChild(&m_robotDrive, &m3);
    wpi::SendableRegistry::AddChild(&m_robotDrive, &m4);

    // Invert the right leader (m3, CAN ID 4) so positive output drives forward
    ctre::phoenix6::configs::MotorOutputConfigs leftConfig{};
    leftConfig.Inverted = ctre::phoenix6::signals::InvertedValue::CounterClockwise_Positive;
    m1.GetConfigurator().Apply(leftConfig);

    ctre::phoenix6::configs::MotorOutputConfigs rightConfig{};
    rightConfig.Inverted = ctre::phoenix6::signals::InvertedValue::Clockwise_Positive;
    m3.GetConfigurator().Apply(rightConfig);

    // Set followers using the LEADER's CAN ID (2 and 4)
    m2.SetControl(ctre::phoenix6::controls::Follower(2, ctre::phoenix6::signals::MotorAlignmentValue::Aligned));
    m4.SetControl(ctre::phoenix6::controls::Follower(4, ctre::phoenix6::signals::MotorAlignmentValue::Aligned));
  }

  void TeleopInit() override {
    
    m2.SetControl(ctre::phoenix6::controls::Follower(2, ctre::phoenix6::signals::MotorAlignmentValue::Aligned));
    m4.SetControl(ctre::phoenix6::controls::Follower(4, ctre::phoenix6::signals::MotorAlignmentValue::Aligned));
  }

  void TeleopPeriodic() override {
    m_robotDrive.TankDrive(-m_driverController.GetLeftY(),
                           -m_driverController.GetRightY());
  }
};

#ifndef RUNNING_FRC_TESTS
int main() {
  return frc::StartRobot<Robot>();
}
#endif
