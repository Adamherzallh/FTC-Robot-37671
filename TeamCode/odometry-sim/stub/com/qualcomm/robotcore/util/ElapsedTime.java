package com.qualcomm.robotcore.util;
public class ElapsedTime { public static double NOW=0; private double t0=NOW; public double seconds(){return NOW-t0;} public void reset(){t0=NOW;} }
