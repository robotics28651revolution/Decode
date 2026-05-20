package org.firstinspires.ftc.teamcode.pedroPathing;


import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;



@TeleOp(name = "drivingheechan")
public class drivingheechan0321 extends LinearOpMode {



    private DcMotorEx shooter_down;
    private DcMotorEx shooter_up;
    private DcMotor intake;
    private DcMotor LB, LF, RB, RF;
    private DcMotor reload;
    private Servo barrier;
    private IMU imu_IMU;
    private boolean lastDU = false;
    private boolean lastDL = false;
    private boolean lastDR = false;

    private Follower follower;

    Pose scorePose1 = new Pose(77,20,Math.toRadians(247));
    Pose scorePose2 = new Pose(60,40,Math.toRadians(245));
    Pose scorePose3 = new Pose(80,50,Math.toRadians(245));
    Pose currentPose;
    PathChain goToScore;

    enum Mode{
        DRIVER_CONTROL,
        AUTO_MODE
    }
    Mode currentMode = Mode.DRIVER_CONTROL;


    int currentyaw;
    int intake_step;
    int shooter_step;
    int reload_step;
    int barrier_step;

    double rx;
    double yaw;
    double driveSpeed;


    double F = 13;
    double P = 100;



    @Override
    public void runOpMode() {
        shooter_down = hardwareMap.get(DcMotorEx.class, "shooter_down");
        shooter_up   = hardwareMap.get(DcMotorEx.class, "shooter_up");
        intake       = hardwareMap.get(DcMotor.class, "intake");
        LB = hardwareMap.get(DcMotor.class, "LB");
        LF = hardwareMap.get(DcMotor.class, "LF");
        RB = hardwareMap.get(DcMotor.class, "RB");
        RF = hardwareMap.get(DcMotor.class, "RF");
        reload = hardwareMap.get(DcMotor.class, "reload");
        barrier = hardwareMap.get(Servo.class, "barrier");
        imu_IMU = hardwareMap.get(IMU.class, "imu");

        PIDFCoefficients pidf = new PIDFCoefficients(P, 0, 0, F);
        shooter_up.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        shooter_down.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        barrier.setPosition(0.5);
        follower = org.firstinspires.ftc.teamcode.pedroPathing.Constants.createFollower(hardwareMap);
        //시작 위치 알았을 떄 다시 맞춰야됨
        follower.setStartingPose(new Pose(87,9,Math.toRadians(270)));

        set_variables();
        mode_setting();
        IMU_INIT();

        telemetry.addLine("INIT complete");
        telemetry.update();



        waitForStart();

        while (opModeIsActive()) {
            if(shooter_step==0 && gamepad2.aWasPressed()) {
                shooter_up.setVelocity(845);
                shooter_down.setVelocity(1045);
                shooter_step = 1;
            }
            if(shooter_step==1 && gamepad2.aWasPressed()) {

                shooter_up.setVelocity(0);
                shooter_down.setVelocity(0);
                shooter_step = 0;
            }
            if(shooter_step==0 && gamepad2.yWasPressed()) {
                shooter_up.setVelocity(800);
                shooter_down.setVelocity(1000);
                shooter_step = 1;
            }
            if(shooter_step==1 && gamepad2.yWasPressed()) {

                shooter_up.setVelocity(0);
                shooter_down.setVelocity(0);
                shooter_step = 0;
            }

            if(intake_step==0 && gamepad1.bWasPressed()){
                intake.setPower(-0.8);
                intake_step = 1;
            }
            if(intake_step==1 && gamepad1.bWasPressed()) {
                intake.setPower(0);
                intake_step = 0;
            }
            if(reload_step == 0 && gamepad2.xWasPressed()){
                reload.setPower(-0.5);
                reload_step = -1;
            }
            if(reload_step == -1 && gamepad2.xWasPressed()){
                reload.setPower(0);
                reload_step = 0;
            }

            if(reload_step == 0 && gamepad1.xWasPressed()){
                reload.setPower(0.7);
                reload_step = 1;
                intake.setPower(-1);
                intake_step = 1;
            }
            if(reload_step == 1 && gamepad1.xWasPressed()){
                reload.setPower(0);
                reload_step = 0;
                intake.setPower(0);
                intake_step = 0;
            }
            if(gamepad1.dpad_up) {
                imu_IMU.resetYaw();
                currentyaw=0;
            }
            if(gamepad1.dpad_right){
                driveSpeed=0.2;
            }
            if(gamepad1.dpad_left){
                driveSpeed=0.7;
            }

            if(shooter_step==0 && gamepad2.bWasPressed()) {
                shooter_up.setVelocity(840);
                shooter_down.setVelocity(1040);
                shooter_step = 1;
            }
            if(shooter_step==1 && gamepad2.bWasPressed()) {

                shooter_up.setVelocity(0);
                shooter_down.setVelocity(0);
                shooter_step = 0;
            }



            switch(currentMode){
                case DRIVER_CONTROL:
                    IMU2();
                    mecanumDriveControl2();

                    if(gamepad2.dpad_up && !lastDU){
                        follower.update();
                        Pose currentPose = follower.getPose();
                        goToScore = follower.pathBuilder()
                                .addPath(new BezierLine(currentPose,scorePose1))
                                .setLinearHeadingInterpolation(
                                        currentPose.getHeading(),
                                        scorePose1.getHeading()
                                )
                                .build();
                        follower.followPath(goToScore,true);
                        currentMode = Mode.AUTO_MODE;
                    }

                    if(gamepad2.dpad_left && !lastDL){
                        follower.update();
                        Pose currentPose = follower.getPose();
                        goToScore = follower.pathBuilder()
                                .addPath(new BezierLine(currentPose,scorePose2))
                                .setLinearHeadingInterpolation(
                                        currentPose.getHeading(),
                                        scorePose2.getHeading()
                                )
                                .build();
                        follower.followPath(goToScore);
                        currentMode = Mode.AUTO_MODE;
                    }

                    if(gamepad2.dpad_right && !lastDR){
                        follower.update();
                        Pose currentPose = follower.getPose();
                        goToScore = follower.pathBuilder()
                                .addPath(new BezierLine(currentPose,scorePose3))
                                .setLinearHeadingInterpolation(
                                        currentPose.getHeading(),
                                        scorePose3.getHeading()
                                )
                                .build();
                        follower.followPath(goToScore);
                        currentMode = Mode.AUTO_MODE;

                    }
                    break;

                case AUTO_MODE:
                    if(!follower.isBusy()){
                        follower.breakFollowing();
                        currentMode = Mode.DRIVER_CONTROL;
                    }
                    break;

            }
            lastDU = gamepad2.dpad_up;
            lastDL = gamepad2.dpad_left;
            lastDR = gamepad2.dpad_right;


            telemetry.addData("Yaw", yaw);
            telemetry.addData("X",follower.getPose().getX());
            telemetry.addData("Y",follower.getPose().getY());
            telemetry.addData("H",Math.toRadians(follower.getHeading()));
            telemetry.update();
        }
    }


    private void mode_setting() {
        LB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        LF.setDirection(DcMotor.Direction.REVERSE);
        LB.setDirection(DcMotor.Direction.REVERSE);

        shooter_down.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter_up.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void set_variables() {
        driveSpeed = 0.7;
        currentyaw = 0;
        intake_step = 0;
        shooter_step = 0;
        reload_step = 0;
        barrier_step = 0;
    }

    private void rotate() {
        if (gamepad1.right_trigger != 0) {
            rx = gamepad1.right_trigger * driveSpeed;
        } else if (gamepad1.left_trigger != 0) {
            rx = -gamepad1.left_trigger * driveSpeed;
        } else {
            rx = 0;
        }
    }

    private void IMU_INIT() {
        imu_IMU.initialize(
                new IMU.Parameters(
                        new RevHubOrientationOnRobot(
                                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                                RevHubOrientationOnRobot.UsbFacingDirection.UP
                        )
                )
        );
        imu_IMU.resetYaw();
    }

    private void IMU2() {
        YawPitchRollAngles orientation = imu_IMU.getRobotYawPitchRollAngles();
        yaw = orientation.getYaw(AngleUnit.DEGREES);
    }

    private void mecanumDriveControl2() {
        double x, y, modifyangle, modifyrange;

        if (Math.abs(gamepad1.left_stick_y) < 0.01 &&
                Math.abs(gamepad1.left_stick_x) < 0.01) {
            x = 0;
            y = 0;
        } else {
            modifyangle = Math.atan2(-gamepad1.left_stick_y,
                    gamepad1.left_stick_x) * 180 / Math.PI;
            modifyangle += currentyaw;
            modifyrange = modifyangle - yaw;

            x = Math.cos(Math.toRadians(modifyrange)) * driveSpeed;
            y = Math.sin(Math.toRadians(modifyrange)) * driveSpeed;
        }

        rotate();

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        LF.setPower((y + x + rx) / denominator);
        LB.setPower((y - x + rx) / denominator);
        RF.setPower((y - x - rx) / denominator);
        RB.setPower((y + x - rx) / denominator);

    }
}
