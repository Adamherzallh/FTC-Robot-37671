package com.qualcomm.robotcore.eventloop.opmode;
import com.qualcomm.robotcore.hardware.*; import com.qualcomm.robotcore.util.ElapsedTime;
public abstract class LinearOpMode {
  public static double AUTO_LEN=30; public static int INIT_LOOPS=3; public static boolean PRESS_A=true; public static int SPOT=0;
  public HardwareMap hardwareMap=new HardwareMap(); public Gamepad gamepad1=new Gamepad(), gamepad2=new Gamepad();
  private int initCalls=0; private double startT=-1;
  public static class Tel { public void addData(String k,Object v){} public void addData(String k,String f,Object... a){} public void addLine(String s){} public void update(){} }
  public Tel telemetry=new Tel();
  public abstract void runOpMode();
  public boolean isStarted(){ initCalls++; gamepad1.a = PRESS_A && initCalls==1; gamepad1.dpad_right = SPOT==1 && initCalls==2; gamepad1.dpad_left = SPOT==0 && initCalls==2; boolean s=initCalls>INIT_LOOPS; if(s&&startT<0) startT=ElapsedTime.NOW; return s; }
  public boolean isStopRequested(){ return false; }
  public boolean opModeIsActive(){ return startT>=0 && ElapsedTime.NOW-startT<AUTO_LEN; }
  public void sleep(long ms){}
}
