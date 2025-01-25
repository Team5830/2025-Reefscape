package frc.robot.subsystems;

import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class PDP extends SubsystemBase {
    PowerDistribution pdp;
    public PDP() {
        pdp = new PowerDistribution(1, ModuleType.kRev);
    }

    public double Voltage(){
        return pdp.getVoltage();
    }

    public double Temperature(){
        return pdp.getTemperature();
    }

    public double TotalCurrent(){
        return pdp.getTotalCurrent();
    }

    public double TotalPower(){
        return pdp.getTotalPower();
    }

    public double ChannelCurrent(int channel){
        return pdp.getCurrent(channel);
    }

    public void SwitchChannelOn(){
        pdp.setSwitchableChannel(true);
    }

    public void SwitchChannelOff(){
        pdp.setSwitchableChannel(false);
    }
    
      @Override
      public void periodic() {
        SmartDashboard.putNumber("PDP Current",TotalCurrent());
        SmartDashboard.putNumber("PDP Volts",Voltage());
        SmartDashboard.putNumber("PDP Temp.", Temperature());
      }
    
      @Override
      public void simulationPeriodic() {
        // This method will be called once per scheduler run during simulation
      }
}