package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.util.ElapsedTime;
public class Shooter { double until=-1; int n; boolean spin;
  public Shooter(RobotHardware h){}
  public void setPreset(int p){} public void setSpinning(boolean s){spin=s;}
  public void startShot(int count,boolean all){ n=count; until=ElapsedTime.NOW+0.6*count; World.trace.add(new double[]{-1,World.X,World.Y,World.H}); }
  public boolean isBusy(){ return ElapsedTime.NOW<until; } public void cancel(){ until=-1; }
  public double getRpm(){return 0;} public double getTargetRpm(){return 0;} public String getState(){return "";} public int getBallsFed(){return n;}
  public void update(){} public void setGateOpen(boolean o){}
}
