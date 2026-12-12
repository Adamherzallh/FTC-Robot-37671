package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import java.io.*; import java.util.*;
public class Sim {
  static double[] err(){ double mp=0,mh=0; for(double[] r:World.trace){ if(r[0]<0.1)continue; mp=Math.max(mp,Math.hypot(r[1]-r[4],r[2]-r[5])); mh=Math.max(mh,Math.abs(Pose.wrap(r[3]-r[6]))); } return new double[]{mp,Math.toDegrees(mh)}; }
  interface Cmd { double[] at(double t); } // returns x,y,turn robot-centric
  static String open(String name, double dur, Cmd c){
    World.reset(0,0,0); World.rnd=new Random(7);
    Robot r=new Robot(null); r.localizer.setPose(new Pose(0,0,0));
    double t=0; while(t<dur){ double[] u=c.at(t); r.hw.driveRobot(u[0],u[1],u[2]); r.update(); t+=World.DT; }
    r.hw.stopDrive(); for(int i=0;i<40;i++) r.update();
    Pose p=r.localizer.getPose(); double[] e=err();
    return String.format("%-28s truth (%7.1f,%7.1f,%6.1f deg)  odo (%7.1f,%7.1f,%6.1f deg)  max err %.2f in / %.2f deg", name, World.X,World.Y,Math.toDegrees(Pose.wrap(World.H)), p.x,p.y,Math.toDegrees(p.h), e[0],e[1]);
  }
  static void suite(String title){
    System.out.println("== "+title);
    System.out.println(open("forward 2 s", 2, t->new double[]{0.6,0,0}));
    System.out.println(open("strafe left 2 s", 2, t->new double[]{0,0.6,0}));
    System.out.println(open("spin in place 3 turns", 6, t->new double[]{0,0,0.5}));
    System.out.println(open("drive+turn arc", 5, t->new double[]{0.5,0,0.25}));
    System.out.println(open("strafe while spinning", 6, t->new double[]{0,0.5,0.35}));
    System.out.println(open("random 60 s driving", 60, t->new double[]{0.7*Math.sin(0.9*t), 0.6*Math.sin(0.53*t+1), 0.5*Math.sin(0.31*t+2)}));
  }
  static void auto(String name, LinearOpMode op, Alliance a, int spot, PrintWriter csv){
    Pose s=RobotConstants.startPose(a,spot); World.reset(s.x,s.y,s.h); World.rnd=new Random(3);
    com.qualcomm.robotcore.util.ElapsedTime.NOW=0; LinearOpMode.SPOT=spot;
    op.runOpMode();
    Pose sh=RobotConstants.shootPose(a,spot,0), pk=RobotConstants.parkPose(a);
    double[] shotAt=null; double wallMin=1e9;
    for(double[] r:World.trace){ if(r[0]<0){shotAt=r;continue;}
      if(r[0]>1.5) for(int i=0;i<4;i++){ double ang=r[3]+Math.PI/4+i*Math.PI/2, rr=9*Math.sqrt(2); double cx=r[1]+rr*Math.cos(ang), cy=r[2]+rr*Math.sin(ang); wallMin=Math.min(wallMin,72-Math.max(Math.abs(cx),Math.abs(cy))); }
      csv.printf(Locale.ROOT,"%s,%.3f,%.2f,%.2f,%.4f,%.2f,%.2f,%.4f%n",name,r[0],r[1],r[2],r[3],r[4],r[5],r[6]); }
    double[] e=err();
    String shot = shotAt==null? "NO SHOT" : String.format("shot at (%.1f,%.1f,%.0f deg) target (%.1f,%.1f,%.0f deg)",shotAt[1],shotAt[2],Math.toDegrees(Pose.wrap(shotAt[3])),sh.x,sh.y,Math.toDegrees(sh.h));
    System.out.printf("%-22s %s | park truth (%.1f,%.1f,%.0f deg) target (%.1f,%.1f,%.0f deg) | min wall gap %.1f in | odo max err %.2f in %.2f deg%n", name, shot, World.X,World.Y,Math.toDegrees(Pose.wrap(World.H)),pk.x,pk.y,Math.toDegrees(pk.h), wallMin, e[0],e[1]);
  }
  public static void main(String[] a) throws Exception {
    suite("Localizer, ideal (pods where the code says, no scale error)");
    World.POD_SCALE_ERR=0.02; suite("Pods read 2% short (uncalibrated wheel)"); World.POD_SCALE_ERR=0;
    World.YF+=10/25.4; World.XS-=10/25.4; suite("Pod offsets in code 10 mm wrong"); World.YF-=10/25.4; World.XS+=10/25.4;
    System.out.println("== Autos (real AutoBase/RedAuto/BlueAuto, shooting ON, 30 s)");
    try(PrintWriter csv=new PrintWriter(new FileWriter(a[0]))){
      csv.println("run,t,x,y,h,ox,oy,oh");
      for(int spot=0;spot<2;spot++){ auto("Red spot "+spot,new RedAuto(),Alliance.RED,spot,csv); auto("Blue spot "+spot,new BlueAuto(),Alliance.BLUE,spot,csv); }
    }
  }
}
