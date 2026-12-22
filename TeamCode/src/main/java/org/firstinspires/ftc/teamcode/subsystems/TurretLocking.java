package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class TurretLocking extends TurretStationary {
    public static final double TICKS_PER_TURRET_REV = 537.7 * 2.75;
    // Verify by turning the turret CCW by hand: reported angle must increase.
    public static final double ENCODER_SIGN = -1.0;
    public static final double MIN_ANGLE = -175.0;
    public static final double MAX_ANGLE = 175.0;
    public static final double MAX_POWER = 0.15;
    public static final double KP = 0.0; // TODO: Tune with turret rotation test
    public static final double KD = 0.0; // TODO: Tune with turret rotation test
    private static final double TOLERANCE = 1.0; // 1 degree of tolerance to target
    private static final double TURRET_FORWARD_OFFSET = 0.0; // TODO: Calibrate
    private static final double TURRET_LEFT_OFFSET = 0.0; // TODO: Calibrate

    // Valid only while hub encoder counts remain continuous. Never reset the encoder.
    private static boolean savedReferenceAvailable; // True if a zero-angle reference is available
    private static int savedZeroTicks; // The saved baseline for zero angle
    private final DcMotorEx rotateMotor;
    private int zeroTicks;
    private boolean referenced;
    private boolean enabled;
    private boolean tracking;
    private double targetX, targetY; // Target position in field coordinates
    private double targetAngle; // Relative angle from turret pivot to target
    private boolean targetLimited;
    private double kP = KP;
    private double kD = KD;
    private long previousTime;
    private double previousAngle;
    private double appliedPower;

    public TurretLocking(HardwareMap hardwareMap) {
        super(hardwareMap);
        rotateMotor = hardwareMap.get(DcMotorEx.class, "rotateMotor");
        rotateMotor.setPower(0);
        rotateMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        rotateMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rotateMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // Call only after physically aligning forward, with rotation disabled during INIT.
    public void confirmForwardZero() {
        disableRotation();
        zeroTicks = rotateMotor.getCurrentPosition();
        savedZeroTicks = zeroTicks;
        savedReferenceAvailable = true;
        referenced = true;
        targetAngle = 0;
        targetLimited = false;
    }

    // User must confirm there was no power cycle, encoder reset, or mechanical slip.
    public boolean confirmSavedReference() {
        disableRotation();
        referenced = false;
        if (!savedReferenceAvailable) return false;
        zeroTicks = savedZeroTicks;
        referenced = true;
        targetAngle = clamp(getCurrentAngle(), MIN_ANGLE, MAX_ANGLE);
        targetLimited = false;
        return true;
    }

    public boolean hasSavedReference() { return savedReferenceAvailable; }
    public boolean isReferenced() { return referenced; }
    public double getCurrentAngle() {
        if (!referenced) return Double.NaN;
        return ENCODER_SIGN * ((double) rotateMotor.getCurrentPosition() - zeroTicks)
                * 360.0 / TICKS_PER_TURRET_REV;
    }
    public int getEncoderTicks() { return rotateMotor.getCurrentPosition(); }
    public double getTargetAngle() { return targetAngle; }
    public boolean isTargetLimited() { return targetLimited; }
    public boolean isTracking() { return tracking; }
    public double getAppliedPower() { return appliedPower; }

    // Set turret PID gains from a tuning class
    // These must be routed into the actua final gains KD / KP
    public void setGains(double p, double d) {
        if (!Double.isFinite(p) || !Double.isFinite(d) || p < 0 || d < 0)
            throw new IllegalArgumentException("P and D must be finite and nonnegative");
        kP = p;
        kD = d;
        previousTime = 0;
    }

    // Set a target angle
    public void setTargetAngle(double degrees) {
        if (!Double.isFinite(degrees)) throw new IllegalArgumentException("Invalid angle");
        tracking = false;
        selectTarget(degrees);
        enabled = true;
    }

    private void selectTarget(double degrees) {
        double wrapped = ((degrees + 180) % 360 + 360) % 360 - 180;
        targetAngle = clamp(wrapped, MIN_ANGLE, MAX_ANGLE);
        targetLimited = targetAngle != wrapped;
    }

    // Set the field target (the stable hive)
    public void setFieldTarget(double x, double y) {
        if (!Double.isFinite(x) || !Double.isFinite(y))
            throw new IllegalArgumentException("Invalid field target");
        targetX = x;
        targetY = y;
        tracking = true;
        enabled = true;
    }

    public void update(Pose robotPose) {
        if (!referenced || !enabled) {
            writePower(0);
            previousTime = 0;
            return;
        }
        if (tracking) {
            if (robotPose == null) {
                disableRotation();
                return;
            }
            double heading = robotPose.heading();
            double pivotX = robotPose.x() + Math.cos(heading) * TURRET_FORWARD_OFFSET
                    - Math.sin(heading) * TURRET_LEFT_OFFSET;
            double pivotY = robotPose.y() + Math.sin(heading) * TURRET_FORWARD_OFFSET
                    + Math.cos(heading) * TURRET_LEFT_OFFSET;
            double dx = targetX - pivotX;
            double dy = targetY - pivotY;
            if (!Double.isFinite(dx) || !Double.isFinite(dy) || Math.hypot(dx, dy) < 0.001) {
                disableRotation();
                return;
            }
            selectTarget(Math.toDegrees(Math.atan2(dy, dx) - heading));
        }
        double angle = getCurrentAngle();
        long now = System.nanoTime();
        double dt = previousTime == 0 ? 0 : (now - previousTime) / 1e9;
        double velocity = dt > 0 && dt < 0.25 ? (angle - previousAngle) / dt : 0;
        previousTime = now;
        previousAngle = angle;
        // Direct error forces travel through zero instead of crossing a hard stop.
        double error = targetAngle - angle;
        double power = clamp(kP * error - kD * velocity, -MAX_POWER, MAX_POWER);
        if (Math.abs(error) <= TOLERANCE) power = 0;
        if ((angle >= MAX_ANGLE && power > 0) || (angle <= MIN_ANGLE && power < 0)) power = 0;
        writePower(power);
    }
    private void writePower(double ccwPower) {
        appliedPower = ccwPower * ENCODER_SIGN;
        rotateMotor.setPower(appliedPower);
    }
    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
    public void disableRotation() {
        enabled = false;
        tracking = false;
        previousTime = 0;
        writePower(0);
    }
    @Override
    public void stop() {
        try { disableRotation(); } finally { super.stop(); }
    }
}
