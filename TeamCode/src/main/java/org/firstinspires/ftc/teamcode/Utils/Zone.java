package org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.math.Pose;

public class Zone {
    private double x1 = 0;
    private double y1 = 0;
    private double x2 = 0;
    private double y2 = 0;
    private double tps = 0;
    private double angle = 0;
    private double xAim = 0;
    private double yAim = 0;
    //coordinates 1 should always be less than 2
    public Zone(double x1, double y1, double x2, double y2,
                double tps, double angle, double xAim, double yAim){
        this.x1 = x1;
        this.y1 = y1;
        this.x2 = x2;
        this.y2 = y2;
        this.tps = tps;
        this.angle = angle;
        this.xAim = xAim;
        this.yAim = yAim;
    }

    public boolean inZone(Pose p){
        return ((p.x() > x1) && (p.y() > y1)) &&
                ((p.x() < x2) && (p.y() < y2));
    }

    public Zone mirror(){return new Zone(
            141.5 - getCoords()[0],
            141.5 - getCoords()[1],
            141.5 - getCoords()[2],
            141.5 - getCoords()[3],
            getTps(),
            getAngle(),
            getxAim(),
            getyAim()
    );}

    public double[] getCoords() {return new double[] {x1,y1,x2,y2};}
    public double getTps(){return tps;}
    public void setTps(double t)  {tps = t;}
    public double getAngle(){return angle;}
    public void setAngle(double a) {angle = a;}
    public double getxAim(){return xAim;}
    public void setxAim(double xAim) {this.xAim = xAim;}
    public void incxAim(double xim) {xAim+=xim;}
    public double getyAim(){return yAim;}
    public void setyAim(double yAim) {this.yAim = yAim;}
    public void incyAim(double yim) {yAim+=yim;}

}
