package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.PathChain;
//@TeleOp(name = "drivingh")
public class driving extends LinearOpMode {

    private Follower follower;
    private DcMotorEx shooter_down;
    private DcMotorEx shooter_up;
    private DcMotor intake;
    private DcMotor LB;
    private DcMotor LF;
    private DcMotor RB;
    private DcMotor RF;
    private DcMotor reload;
    private Servo barrier;
    private IMU imu_IMU;

    int currentyaw;
    int intake_step;
    int shooter_step;
    int reload_step;
    int barrier_step;
    double rx;
    double yaw;
    double driveSpeed;

    public double Up_Velocity = 1000;
    public double Down_Velocity = 1500;

    double F =  20;
    double P = 1000;

    private boolean lastDU = false;
    private boolean lastDL = false;
    private boolean lastDR = false;


    Pose scorePose1 = new Pose(87,20,245);
    Pose scorePose2 = new Pose(60,40,245);
    Pose scorePose3 = new Pose(80,50,245);
    Pose currentPose;
    PathChain goToScore;

    enum Mode{
        DRIVER_CONTROL,
        AUTO_MODE
    }
    driving.Mode currentMode = driving.Mode.DRIVER_CONTROL;



    @Override
    public void runOpMode() {
        shooter_down = hardwareMap.get(DcMotorEx.class, "shooter_down");
        shooter_up = hardwareMap.get(DcMotorEx.class, "shooter_up");
        intake = hardwareMap.get(DcMotor.class, "intake");
        LB = hardwareMap.get(DcMotor.class, "LB");
        LF = hardwareMap.get(DcMotor.class, "LF");
        RB = hardwareMap.get(DcMotor.class, "RB");
        RF = hardwareMap.get(DcMotor.class, "RF");
        reload = hardwareMap.get(DcMotor.class, "reload");
        barrier = hardwareMap.get(Servo.class, "barrier");
        imu_IMU = hardwareMap.get(IMU.class, "imu");

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P,0,0,F);
        shooter_up.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        shooter_down.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        telemetry.addLine("INIT complete");
        barrier.setPosition(0.5);

        follower = org.firstinspires.ftc.teamcode.pedroPathing.Constants.createFollower(hardwareMap);
        //시작 위치 알았을 떄 다시 맞춰야됨
        follower.setStartingPose(new Pose(87,9,-90));

        set_variables();
        mode_setting();
        IMU_INIT();
        // Put initialization blocks here.
        waitForStart();
        if (opModeIsActive()) {
            // Put run blocks here.
            while (opModeIsActive()) {
                // Put loop blocks here.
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

                follower.update();


                switch(currentMode){
                    case DRIVER_CONTROL:
                        IMU2();
                        mecanumDriveControl2();

                        if(gamepad2.dpad_up && !lastDU){
                            Pose currentPose = follower.getPose();
                            goToScore = follower.pathBuilder()
                                    .addPath(new BezierLine(currentPose,scorePose1))
                                    .setLinearHeadingInterpolation(
                                            currentPose.getHeading(),
                                            scorePose1.getHeading()
                                    )
                                    .build();
                            follower.followPath(goToScore);
                            currentMode = driving.Mode.AUTO_MODE;
                        }

                        if(gamepad2.dpad_left && !lastDL){
                            Pose currentPose = follower.getPose();
                            goToScore = follower.pathBuilder()
                                    .addPath(new BezierLine(currentPose,scorePose2))
                                    .setLinearHeadingInterpolation(
                                            currentPose.getHeading(),
                                            scorePose2.getHeading()
                                    )
                                    .build();
                            follower.followPath(goToScore);
                            currentMode = driving.Mode.AUTO_MODE;
                        }

                        if(gamepad2.dpad_right && !lastDR){
                            Pose currentPose = follower.getPose();
                            goToScore = follower.pathBuilder()
                                    .addPath(new BezierLine(currentPose,scorePose3))
                                    .setLinearHeadingInterpolation(
                                            currentPose.getHeading(),
                                            scorePose3.getHeading()
                                    )
                                    .build();
                            follower.followPath(goToScore);
                            currentMode = driving.Mode.AUTO_MODE;
                        }
                        break;

                    case AUTO_MODE:
                        if(!follower.isBusy()){
                            follower.breakFollowing();
                            currentMode = driving.Mode.DRIVER_CONTROL;
                        }
                        break;

                }
                lastDU = gamepad2.dpad_up;
                lastDL = gamepad2.dpad_left;
                lastDR = gamepad2.dpad_right;

                telemetry.update();
            }
        }
    }


    private void mode_setting() {
        LB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LF.setDirection(DcMotor.Direction.REVERSE);
        LB.setDirection(DcMotor.Direction.REVERSE);
        RB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter_down.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter_up.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter_up.setDirection(DcMotorSimple.Direction.REVERSE);
        reload.setDirection(DcMotorSimple.Direction.REVERSE);

    }

    private void set_variables() {
        int shooting;
        int HC;

        shooting = 0;
        HC = 0;
        driveSpeed = 1;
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
        // Initializes the IMU with non-default settings. To use this block,
        // plug one of the "new IMU.Parameters" blocks into the parameters socket.
        // Creates a Parameters object for use with an IMU in a REV Robotics Control Hub or
        // Expansion Hub, specifying the hub's orientation on the robot via the direction that
        // the REV Robotics logo is facing and the direction that the USB ports are facing.
        imu_IMU.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.LEFT, RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        imu_IMU.resetYaw();
        // Prompt user to press start button.
        telemetry.update();
    }




    private void mecanumDriveControl2() {
        double x;
        double y;
        double modifyangle;
        double denominator;
        double modifyrange;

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
        rotate();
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
}