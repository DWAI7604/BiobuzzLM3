package org.firstinspires.ftc.teamcode.Mechanisms;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.Hardware.HwServo;
import org.firstinspires.ftc.teamcode.Utils.Utils;

public class Turret {
    HwServo servo1;
    HwServo servo2;
    public HwServo[] servos() {return new HwServo[] {servo1, servo2};}

    Turret servos;

    //servo ranges
    final double MIN_RANGE = 0.0;
    final double MAX_RANGE = 1.0;

    //turret physical variables
    final double MIN_ANGLE = -230;
    final double MAX_ANGLE = 230;
    final double RANGE = MAX_ANGLE - MIN_ANGLE;

    //for turret wrapping management
    double lastAngle;

    //commands
    public Command cmdIdle;
    public Command cmdActive;

    public Turret(Servo s1, Servo s2) {
        servo1 = new HwServo(s1);
        servo2 = new HwServo(s2);

        servo1.setRange(MIN_RANGE, MAX_RANGE);
        servo2.setRange(MIN_RANGE, MAX_RANGE);

        //commands
        cmdIdle = instant(this::idle);
        cmdActive = instant(this::active);
    }

    public void setPosition(double p) {
        servo1.setPosition(p);
        servo2.setPosition(p);
    }

    public double positionToAngle(double p) {return (p - 0.5) * RANGE;}
    public double getPosition() {return servo1.getPosition();}
    public double getAngle() {return lastAngle;}

    private double degOp(double a){
        return 360*Math.signum(-a) + a;
    }

    public void setAngle(double a) {
        a = -a;
        //If it is possible to use the extra 50 degrees
        boolean extendable = Math.abs(a) > Math.abs(180 - MAX_ANGLE);
        //If the requested position is closer on the current side
        double diffNorm = Math.abs(a - lastAngle);
        double diffOpp = Math.abs(degOp(a) - lastAngle);
        boolean efficient = diffOpp < diffNorm ;

        if (extendable &&efficient){
            setPosition((degOp(a) - MIN_ANGLE) / (MAX_ANGLE - MIN_ANGLE));
            lastAngle = degOp(a);
        }
        else {
            setPosition((a - MIN_ANGLE) / (MAX_ANGLE - MIN_ANGLE));
            lastAngle = a;
        }
    }

    public void idle() {setPosition(0.5);}
    public void active() {setAngle(Utils.getHiveAngle());}
}
