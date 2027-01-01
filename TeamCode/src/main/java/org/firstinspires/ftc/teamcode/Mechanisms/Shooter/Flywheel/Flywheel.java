package org.firstinspires.ftc.teamcode.Mechanisms.Shooter.Flywheel;

import static com.pedropathing.ivy.commands.Commands.branch;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.Utils.Hardware.HwMotor;
import org.firstinspires.ftc.teamcode.Utils.Utils;

public class Flywheel {
    HwMotor motor1;
    HwMotor motor2;
    public HwMotor[] motors() {return new HwMotor[] {motor1, motor2};}

    Controller controller;
    public Controller controller() {return controller;}

    public enum Mode {
        STOPPED,
        DEENERGISED,
        CONTROLLED,
        IDLE,
        ACTIVE,
        CHARGE
    }
    Mode mode = Mode.STOPPED;

    //idle velocity
    final double IDLE = 1500;

    double target = 0.0;
    double lastTarget = 0.0;

    //commands
    public Command cmdStop;
    public Command cmdDeenergise;
    public Command cmdIdle;
    public Command cmdActive;
    public Command cmdCharge;

    public Flywheel(DcMotorEx m1, DcMotorEx m2) {
        motor1 = new HwMotor(m1);
        motor2 = new HwMotor(m2);
        motor1.setDirection(DcMotorSimple.Direction.FORWARD);
        motor2.setDirection(DcMotorSimple.Direction.REVERSE);

        controller = new Controller(motor1, motor2);

        //commands
        cmdStop = instant(this::stop);
        cmdDeenergise = instant(this::deenergise);
        cmdIdle = instant(this::idle);
        cmdActive = instant(this::active);
        cmdCharge = instant(this::charge);
    }

    public void update() {
        controller.update();

        switch (mode) {
            case STOPPED:
                setTarget(0);
                motor1.stop();
                motor2.stop();
                break;

            case DEENERGISED:
                setTarget(0.0001);
                motor1.deenergise();
                motor2.deenergise();
                break;

            case CONTROLLED:
                setVelocity(controller.output);
                break;

            case IDLE:
                setTarget(IDLE);
                setVelocity(controller.output);
                break;

            case ACTIVE:
                setTarget(Utils.getFlywheelTarget());
                setVelocity(controller.output);
                break;

            case CHARGE:
                setTarget(2540);
                setVelocity(2540);
                break;
        }
    }
    private void setVelocity(double v) {
        motor1.setVelocity(v);
        motor2.setVelocity(v);
    }

    public void setTarget(double t) {
        target = t;
        if (Math.abs(t - lastTarget) > 8 || t == 0) { //if new target is different enough
            controller.setTarget(t); //then tell the controller to change
            lastTarget = t;
        }
    }
    public double getTarget() {return target;}
    public double getLastTarget() {return lastTarget;}
    private void setMode(Mode m) {mode = m;}

    public void stop() {setMode(Mode.STOPPED);}
    public void deenergise() {setMode(Mode.DEENERGISED);}
    public void control() {setMode(Mode.CONTROLLED);}
    public void idle() {setMode(Mode.IDLE);}
    public void active() {setMode(Mode.ACTIVE);}
    public void charge() {setMode(Mode.CHARGE);}

    public boolean isReady() {
        return Math.abs(getError()) < 25;
    }
    public double getError() {return controller.getFilteredVelocity() - target;}
    public double getOutput() {return controller.output;}
}
