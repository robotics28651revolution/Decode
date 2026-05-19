package org.firstinspires.ftc.teamcode.pedroPathing;


import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

public class IMUAutoAlign extends OpMode {
    private DcMotor LB;
    private DcMotor LF;
    private DcMotor RB;
    private DcMotor RF;
    private IMU imu_IMU;
    double rx;

    //PD control

    double kP = 0.04;
    double error = 0;
    double lasterror = 0;
    double goalX = 4;
    double angleTolerance = 0;
    double kD = 0.0001;
    double curTime = 0;
    double lastTime = 0;
    double yaw;
    double currentyaw=0;


    @Override
    public void init(){
        LB = hardwareMap.get(DcMotor.class, "LB");
        LF = hardwareMap.get(DcMotor.class, "LF");
        RB = hardwareMap.get(DcMotor.class, "RB");
        RF = hardwareMap.get(DcMotor.class, "RF");
        imu_IMU = hardwareMap.get(IMU.class, "imu");
        LB.setDirection(DcMotor.Direction.REVERSE);
        LF.setDirection(DcMotor.Direction.REVERSE);

    }
    public void start(){
        resetRuntime();
        curTime = getRuntime();

    }
    @Override
    public void loop(){

    }
    private void mecanumDriveControl2() {
        double x;
        double y;
        double modifyangle;
        double denominator;
        double modifyrange;
        double driveSpeed=1;

        if (Math.abs(gamepad1.left_stick_y) < 0.01 && Math.abs(gamepad1.left_stick_x) < 0.01) {
            x = 0;
            y = 0;
        }
        else {
            modifyangle = Math.atan2(-gamepad1.left_stick_y, gamepad1.left_stick_x) / Math.PI * 180;
            modifyangle = modifyangle + currentyaw;
            modifyrange = modifyangle - yaw;

            double magnitude = Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y);

            x = Math.cos(modifyrange / 180 * Math.PI) * driveSpeed * magnitude;
            y = Math.sin(modifyrange / 180 * Math.PI) * driveSpeed * magnitude;
        }
        denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        LF.setPower((y + x + rx) / denominator);
        LB.setPower((y - x + rx) / denominator);
        RF.setPower((y - x - rx) / denominator);
        RB.setPower((y + x - rx) / denominator);
    }

    private void IMU2() {
        YawPitchRollAngles orientation;

        orientation = imu_IMU.getRobotYawPitchRollAngles();
        yaw = orientation.getYaw(AngleUnit.DEGREES);
    }
    private  void rotate(){


    }


}

