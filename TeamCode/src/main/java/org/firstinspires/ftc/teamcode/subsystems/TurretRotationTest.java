package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.TurretLocking;

@TeleOp(name = "Turret Rotation Test")
public class TurretRotationTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        TurretLocking turret = new TurretLocking(hardwareMap);
        double p = 0;
        double d = 0;
        double target = 0;
        boolean enabled = false;
        try {
            turret.closeBlocker();
            while (opModeInInit()) {
                if (gamepad1.squareWasPressed()) turret.confirmForwardZero();
                telemetry.addLine("Physically align turret forward, then Square to zero.");
                telemetry.addLine("Turn by hand: CCW must increase angle. Return near zero before START.");
                telemetry.addData("Referenced", turret.isReferenced());
                telemetry.addData("Ticks", turret.getEncoderTicks());
                telemetry.addData("Angle", turret.getCurrentAngle());
                telemetry.update();
                sleep(20);
            }
            waitForStart();
            if (isStopRequested() || !turret.isReferenced()) return;
            while (opModeIsActive()) {
                boolean gainsChanged = false;
                if (gamepad1.dpadUpWasPressed()) { p += 0.001; gainsChanged = true; }
                if (gamepad1.dpadDownWasPressed()) { p = Math.max(0, p - 0.001); gainsChanged = true; }
                if (gamepad1.triangleWasPressed()) { d += 0.0001; gainsChanged = true; }
                if (gamepad1.squareWasPressed()) { d = Math.max(0, d - 0.0001); gainsChanged = true; }
                if (gainsChanged) turret.setGains(p, d);
                if (gamepad1.dpadLeftWasPressed()) target = Math.min(30, target + 5);
                if (gamepad1.dpadRightWasPressed()) target = Math.max(-30, target - 5);
                if (gamepad1.crossWasPressed()) enabled = !enabled;
                if (gamepad1.circle) enabled = false;
                if (enabled) turret.setTargetAngle(target);
                else turret.disableRotation();
                turret.update(null);
                telemetry.addLine("Cross: enable toggle; Circle: stop rotation");
                telemetry.addLine("D-pad left/right: target +/-5 deg (test range +/-30)");
                telemetry.addLine("D-pad up/down: P +/-0.001; Triangle/Square: D +/-0.0001");
                telemetry.addData("Enabled", enabled);
                telemetry.addData("P", "%.4f", p);
                telemetry.addData("D", "%.5f", d);
                telemetry.addData("Target", target);
                telemetry.addData("Measured angle", turret.getCurrentAngle());
                telemetry.addData("Motor power", turret.getAppliedPower());
                telemetry.update();
                sleep(20);
            }
        } finally {
            turret.stop();
        }
    }
}
