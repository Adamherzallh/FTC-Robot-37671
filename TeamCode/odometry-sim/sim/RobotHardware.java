package org.firstinspires.ftc.teamcode;
/** Sim stand-in: same drive math as the real RobotHardware.driveRobot, sensors from World. */
public class RobotHardware {
  public void clearCache(){}
  public double getRawYaw(){ return World.imuYaw(); }
  public int fwdPodTicks(){ return World.ticks(World.fwdAcc, RobotConstants.FWD_POD_SIGN); }
  public int sidePodTicks(){ return World.ticks(World.sideAcc, RobotConstants.SIDE_POD_SIGN); }
  public void driveRobot(double x,double y,double turn){
    double plf=x-y-turn, plb=x+y-turn, prf=x+y+turn, prb=x-y+turn;
    double max=Math.max(1.0,Math.max(Math.max(Math.abs(plf),Math.abs(plb)),Math.max(Math.abs(prf),Math.abs(prb))));
    World.pw[0]=plf/max; World.pw[1]=plb/max; World.pw[2]=prf/max; World.pw[3]=prb/max;
  }
  public void stopDrive(){ driveRobot(0,0,0); }
}
