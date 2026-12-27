package org.firstinspires.ftc.teamcode.movement;

// HiveTargets is a stub until the real code is added to the repository.
public class HiveTargets {

    public static HiveTargets.Hive top(Alliance selectedAlliance) {
        return Hive.NONE;
    }

    public static HiveTargets.Hive bottom(Alliance selectedAlliance) {
        return Hive.NONE;
    }

    public static Hive nearest(Alliance selectedAlliance, double x, double y, Hive aimedHive) {
        return Hive.NONE;
    }

    public enum Alliance {
        RED, BLUE
    }

    public static enum Hive {
        NONE;

        public double x;
        public double y;
    }
}
