package org.firstinspires.ftc.teamcode.Mechanisms.Intake;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.Utils.Hardware.HwMotor;



public class Intake {
    HwMotor motor;
    public HwMotor motor() {return motor;}

    PIDFController pidf;
    public PIDFController pidf() {return pidf;}

    public enum Mode {
        STOPPED,
        DEENERGISED,
        CONTROLLED,
        INTAKING,
        OUTTAKING
    }
    Mode mode = Mode.STOPPED;
    double target;

    final double IN = -2500;
    final double OUT = 2500;

    //commands
    public Command cmdStop;
    public Command cmdDeenergise;
    public Command cmdIn;
    public Command cmdOut;

    public Intake(DcMotorEx m) {
        motor = new HwMotor(m);
        motor.setEncoderMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setZeroPowerBehaviour(DcMotor.ZeroPowerBehavior.FLOAT);

        pidf = new PIDFController(1.3, 0.5, 0, 1.0);

        //commands
        cmdStop = instant(this::stop);
        cmdDeenergise = instant(this::deenergise);
        cmdIn = instant(this::in);
        cmdOut = instant(this::out);
    }

    public void update() { //called every loop, facilitates motion profile
        motor.updateFilter();
        pidf.calculate(motor().getFilteredVelocity());

        if (pidf.getSetPoint() != target) {
            pidf.setSetPoint(target);
            pidf.reset();
        }

        switch (mode) {
            case STOPPED -> motor.stop();
            case DEENERGISED -> motor.deenergise();
            default -> motor.setVelocity(pidf.calculate());
        }
    }

    public void setTarget(double t) {target = t;}
    public double getTarget() {return target;}

    private void setMode(Mode m) {mode = m;}

    public void stop() {setMode(Mode.STOPPED); target = 0.0;}
    public void deenergise() {setMode(Mode.DEENERGISED); target = 0.0001;}
    public void control() {setMode(Mode.CONTROLLED);}
    public void in() {setMode(Mode.INTAKING); target = IN;}
    public void out() {setMode(Mode.OUTTAKING); target = OUT;}

    public double getFilteredVelocity() {return motor.getFilteredVelocity();}
    public double getError() {return motor.getFilteredVelocity() - target;}
}
