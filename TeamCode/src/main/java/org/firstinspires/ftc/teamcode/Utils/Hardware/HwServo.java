package org.firstinspires.ftc.teamcode.Utils.Hardware;

import com.qualcomm.robotcore.hardware.Servo;

public class HwServo {
    Servo servo;

    double lastPosition = 0.0;
    private static double INCREMENT = 0.01;

    public HwServo(Servo s) {servo = s;}
    public Servo servo() {return servo;}

    public void setRange(double min, double max) {servo.scaleRange(min, max);}
    public void setDirection(Servo.Direction d) {servo.setDirection(d);}
    public void setPosition(double p) {
        if (p >= 0 && p <= 1) {
            servo.setPosition(p);
            lastPosition = p;
        }
    }
    public void increment(int i) {setPosition(lastPosition + (i * INCREMENT));}

    public double getLastPosition() {return lastPosition;}
    public double getPosition() {return servo.getPosition();}
}
