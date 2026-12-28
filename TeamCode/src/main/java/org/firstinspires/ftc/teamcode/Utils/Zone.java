package org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.math.Pose;

public class Zone {
    private final double x1;
    private final double y1;
    private final double x2;
    private final double y2;
    private final double tps;
    private final double angle;
    private final double xAim;
    private final double yAim;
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

    public double getTps(){return tps;}
    public double getAngle(){return angle;}
    public double getxOff(){return xAim;}
    public double getyOff(){return  yAim;}
}
