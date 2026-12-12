package org.firstinspires.ftc.teamcode;
import java.util.*;
/** Ground-truth physics for a mecanum robot with 2 dead-wheel pods + IMU. Robot frame +x fwd, +y left, CCW+. */
public class World {
  public static double X,Y,H, vx,vy,w;           // truth (field in, rad), robot-frame velocities
  public static double[] pw=new double[4];        // lf lb rf rb commanded power
  public static double fwdAcc, sideAcc;           // pod distance accumulators (in), pre-sign
  public static double H0;                        // IMU zero (resetYaw at init)
  public static double DT=0.015, VMAX=55, STRAFE_EFF=0.8, K=7.5+7.5, TAU=0.12;
  public static double IMU_NOISE_DEG=0.05, POD_SCALE_ERR=0.0; // true pod travel = reading*(1+err)
  public static boolean NOISE=true; public static Random rnd=new Random(1);
  // real pod positions (in) — the code's constants are used unless overridden to test mismatch
  public static double YF=RobotConstants.FWD_POD_Y_MM/25.4, XS=RobotConstants.SIDE_POD_X_MM/25.4;
  public static List<double[]> trace=new ArrayList<>();
  public static void reset(double x,double y,double h){X=x;Y=y;H=h;vx=vy=w=0;fwdAcc=sideAcc=0;H0=h;Arrays.fill(pw,0);trace.clear();}
  public static void step(double dt){
    double lf=pw[0],lb=pw[1],rf=pw[2],rb=pw[3];
    double tvx=(lf+lb+rf+rb)/4*VMAX, tvy=(-lf+lb+rf-rb)/4*VMAX*STRAFE_EFF, tw=(-lf-lb+rf+rb)/4*VMAX/K;
    double a=dt/(TAU+dt); vx+=(tvx-vx)*a; vy+=(tvy-vy)*a; w+=(tw-w)*a;
    double dth=w*dt, mid=H+dth/2, c=Math.cos(mid), s=Math.sin(mid);
    X+=(vx*c-vy*s)*dt; Y+=(vx*s+vy*c)*dt; H+=dth;
    fwdAcc += (vx - w*YF)*dt/(1+POD_SCALE_ERR);
    sideAcc+= (vy + w*XS)*dt/(1+POD_SCALE_ERR);
    ElapsedT.tick(dt);
  }
  public static int ticks(double inches,double sign){ return (int)Math.round(inches*sign*RobotConstants.POD_TICKS_PER_MM*25.4); }
  public static double imuYaw(){ return Pose.wrap(H-H0 + (NOISE? rnd.nextGaussian()*Math.toRadians(IMU_NOISE_DEG):0)); }
}
