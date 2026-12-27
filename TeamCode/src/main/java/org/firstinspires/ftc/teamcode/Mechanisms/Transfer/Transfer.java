package org.firstinspires.ftc.teamcode.Mechanisms.Transfer;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.Utils.Hardware.HwMotor;

public class Transfer {
    HwMotor motor;
    public HwMotor motor() {return motor;}

    PIDFController pidf;
    public PIDFController pidf() {return pidf;}

    public enum Mode {
        STOPPED,
        DEENERGISED,
        CONTROLLED,
        IDLE,
        ACTIVE,
        OUT
    }
    Mode mode;

    double IDLE = 1000;
    double ACTIVE = 1800;
    final double OUT = -2000;

    double target;

    //commands
    public Command cmdStop;
    public Command cmdDeenergise;
    public Command cmdIdle;
    public Command cmdActive;
    public Command cmdOut;

    public Transfer(DcMotorEx m) {
        motor = new HwMotor(m);
        motor.setEncoderMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehaviour(DcMotor.ZeroPowerBehavior.BRAKE);

        pidf = new PIDFController(0.9, 0, 0, 1.0);

        //commands
        cmdStop = instant(this::stop);
        cmdDeenergise = instant(this::deenergise);
        cmdIdle = instant(this::idle);
        cmdActive = instant(this::active);
        cmdOut = instant(this::out);
    }

    public void update() {
        motor.updateFilter();
        pidf.calculate(motor().getFilteredVelocity());

        switch (mode) {
            case STOPPED:
                motor.stop();
                break;

            case DEENERGISED:
                motor.deenergise();
                break;

            case CONTROLLED:
                pidf.setSetPoint(target);
                motor.setVelocity(pidf.calculate());
                break;

            case IDLE:
                pidf.setSetPoint(IDLE);
                motor.setVelocity(pidf.calculate());
                break;

            case ACTIVE:
                pidf.setSetPoint(ACTIVE);
                motor.setVelocity(pidf.calculate());
                break;

            case OUT:
                pidf.setSetPoint(OUT);
                motor.setVelocity(pidf.calculate());
                break;
        }
    }

    public void setTarget(double t) {target = t;}
    public double getTarget() {return target;}

    private void setMode(Mode m) {mode = m;}

    public void stop() {setMode(Mode.STOPPED);}
    public void deenergise() {setMode(Mode.DEENERGISED);}
    public void control() {setMode(Mode.CONTROLLED);}
    public void idle() {setMode(Mode.IDLE);}
    public void active() {setMode(Mode.ACTIVE);}
    public void out() {setMode(Mode.OUT);}

    public void setIdle(double v) {IDLE = v;}
    public void setActive(double v) {ACTIVE = v;}
    public double getIdle() {return IDLE;}
    public double getActive() {return ACTIVE;}

    public double getFilteredVelocity() {return motor.getFilteredVelocity();}
    public double getError() {return motor.getFilteredVelocity() - target;}
}
