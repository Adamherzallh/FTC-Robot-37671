package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.hardware.HardwareMap;
public class Robot { public final RobotHardware hw=new RobotHardware(); public final Localizer localizer; public final Shooter shooter;
  public Robot(HardwareMap m){ localizer=new Localizer(hw); shooter=new Shooter(hw); }
  public void update(){ World.step(World.DT); localizer.update(); Pose p=localizer.getPose();
    World.trace.add(new double[]{com.qualcomm.robotcore.util.ElapsedTime.NOW,World.X,World.Y,World.H,p.x,p.y,p.h}); }
  public void stopAll(){ hw.stopDrive(); }
}
