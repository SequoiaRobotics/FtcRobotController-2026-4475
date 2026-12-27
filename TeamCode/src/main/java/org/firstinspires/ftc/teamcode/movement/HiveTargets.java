package org.firstinspires.ftc.teamcode.movement;

public final class HiveTargets {
    public enum Alliance { RED, BLUE }

    public enum Hive {
        RED_BOTTOM(Alliance.RED, 58, 53),
        RED_TOP(Alliance.RED, 58, 91),
        BLUE_BOTTOM(Alliance.BLUE, 84, 53),
        BLUE_TOP(Alliance.BLUE, 84, 91);

        public final Alliance alliance;
        public final double x;
        public final double y;
        Hive(Alliance alliance, double x, double y) {
            this.alliance = alliance;
            this.x = x;
            this.y = y;
        }
    }

    private HiveTargets() { }
    public static Hive top(Alliance alliance) {
        return alliance == Alliance.RED ? Hive.RED_TOP : Hive.BLUE_TOP;
    }
    public static Hive bottom(Alliance alliance) {
        return alliance == Alliance.RED ? Hive.RED_BOTTOM : Hive.BLUE_BOTTOM;
    }
    public static Hive nearest(Alliance alliance, double x, double y, Hive previous) {
        Hive bottom = bottom(alliance);
        Hive top = top(alliance);
        double bottomDistance = Math.hypot(x - bottom.x, y - bottom.y);
        double topDistance = Math.hypot(x - top.x, y - top.y);
        // Preserve the previous allied target on an exact distance tie.
        if (bottomDistance == topDistance && previous != null && previous.alliance == alliance)
            return previous;
        return topDistance < bottomDistance ? top : bottom;
    }
}
