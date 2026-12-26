package org.firstinspires.ftc.teamcode.Mechanisms.Shooter;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.Hardware.HwServo;
import org.firstinspires.ftc.teamcode.Utils.Utils;

public class Hood {
    HwServo servo;
    public HwServo servo() {return servo;}

    //servo ranges
    final double MIN_RANGE = 0.6;
    final double MAX_RANGE = 0.95;
    double min = MIN_RANGE;
    double max = MAX_RANGE;

    //idle position while not shooting
    final double IDLE = 0.8;

    //target position to know when hood is ready
    double target;

    //commands
    public Command cmdIdle;
    public Command cmdActive;

    public Hood(Servo s) {
        servo = new HwServo(s);
        servo.setRange(MIN_RANGE, MAX_RANGE);

        //commands
        cmdIdle = instant(this::idle);
        cmdActive = instant(this::active);
    }

    public void setTarget(double t) {
        target = t;
        setPosition(target);
    }
    public double getTarget() {return target;}

    private void setPosition(double p) {servo.setPosition(p);}

    public void setMin(double m) {
        min = m;
        servo.setRange(min, max);
    }
    public void setMax(double m) {
        max = m;
        servo.setRange(min, max);
    }

    public void idle() {setPosition(IDLE);}
    public void active() {setPosition(Utils.getHoodTarget());}

    //Commented out because the Servo will always think its at the right position
    //public boolean isReady() {return Math.abs(servo.getPosition() - target) < 0.05;}
}
