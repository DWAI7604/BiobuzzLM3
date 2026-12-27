/*In the class this is used, make sure to initialise the following:
 * Encoder Mode
 * Zero Power Behaviour
 */

package org.firstinspires.ftc.teamcode.Utils.Hardware;

import com.pedropathing.controllers.filters.KalmanFilter;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class HwMotor {
    private DcMotorEx motor;
    public DcMotorEx motor() {return motor;}
    KalmanFilter filter;
    public KalmanFilter filter() {return filter;}

    public static double MODEL_COVARIANCE = 2;
    public static double DATA_COVARIANCE = 0.2;

    final double DEENERGISE = 0.0001;

    private double target = 0.0;
    private double error = 0.0;

    private double filteredVelocity;

    public HwMotor(DcMotorEx m) {
        motor = m;

        filter = new KalmanFilter(MODEL_COVARIANCE, DATA_COVARIANCE);
    }

    public void updateFilter() {
        filter.update(motor.getVelocity());
        filteredVelocity = filter.state();
        error = target - filteredVelocity;
    }

    public void setPower(double p) {
        if (p != target) {
            motor.setPower(p);
            target = p;
        }
    }
    public void setVelocity(double v) {
        if (v != target) {
            motor.setVelocity(v);
            target = v;
        }
    }

    public void deenergise() {setPower(DEENERGISE);}
    public void stop() {setPower(0);}

    public void setZeroPowerBehaviour(DcMotor.ZeroPowerBehavior behaviour) {motor.setZeroPowerBehavior(behaviour);}
    public void setEncoderMode(DcMotor.RunMode mode) {motor.setMode(mode);}
    public void setDirection(DcMotorSimple.Direction direction) {motor.setDirection(direction);}

    public double getTarget() {return target;}
    public double getError() {return error;}
    public double getVelocity() {return motor.getVelocity();}
    public double getPower() {return motor.getPower();}
    public double getFilteredVelocity() {return filteredVelocity;}
}
