package org.firstinspires.ftc.teamcode.Mechanisms.Shooter.Flywheel;

import com.pedropathing.controllers.filters.KalmanFilter;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.Utils.Hardware.HwMotor;

public class Controller {
    HwMotor motor1;
    HwMotor motor2;

    KalmanFilter kalman;
    PIDFController pidf;
    public PIDFController pidf() {return pidf;}

    //kalman vars
    final double MODEL_COVARIANCE = 6;
    final double DATA_COVARIANCE = 2;

    //pidf vars
    double kP = 1.9;
    double kI = 2.2;
    double kD = 0.2;
    double kF = 1.0;

    //bangbang
    final double BANGBANG_THRESHOLD = 200;

    double target;
    double filteredVelocity;
    public double output;

    public Controller(HwMotor m1, HwMotor m2) {
        motor1 = m1;
        motor2 = m2;
        motor1.setEncoderMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor2.setEncoderMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor1.setZeroPowerBehaviour(DcMotor.ZeroPowerBehavior.BRAKE);
        motor2.setZeroPowerBehaviour(DcMotor.ZeroPowerBehavior.BRAKE);

        kalman = new KalmanFilter(MODEL_COVARIANCE, DATA_COVARIANCE);
        pidf = new PIDFController(kP, kI, kD, kF);
    }

    public void setPIDF(double p, double i, double d, double f) {
        kP = p;
        kI = i;
        kD = d;
        kF = f;

        pidf.setPIDF(kP, kI, kD, kF);
    }
    public void setP(double p) {
        kP = p;
        pidf.setP(p);
    }
    public double getP() {return kP;}
    public void setI(double i) {
        kI = i;
        pidf.setI(i);
    }
    public double getI() {return kI;}
    public void setD(double d) {
        kD = d;
        pidf.setD(d);
    }
    public double getD() {return kD;}
    public void setF(double f) {
        kF = f;
        pidf.setF(f);
    }
    public double getF() {return kF;}

    public void setTarget(double t) {
        target = t;
        pidf.setSetPoint(t);
    }

    public void update() {
        //kalman
        kalman.update(getVelocity());
        filteredVelocity = kalman.state();

        //pidf/bangbang
        pidf.calculate(filteredVelocity);

        /*if (Math.abs(target - filteredVelocity) > BANGBANG_THRESHOLD)
            output = Math.signum(target - filteredVelocity) < 0 ? 0.0 : 2500.0;
        else
            output = pidf.calculate();*/
        output = pidf.calculate();
    }

    private double getVelocity() {return (motor1.getVelocity() + motor2.getVelocity()) / 2.0;}
    public double getFilteredVelocity() {return filteredVelocity;}

    public double[] getMotorsVelocity() {return new double[] {motor1.getVelocity(), motor2.getVelocity()};}
}
