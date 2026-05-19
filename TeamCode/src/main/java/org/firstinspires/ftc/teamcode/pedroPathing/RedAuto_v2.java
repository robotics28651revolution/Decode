package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;


@Autonomous(name = "Red Auto_v2", group = "Examples",preselectTeleOp = "driving_red")

public class RedAuto_v2 extends OpMode {




    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;
    private int pathState;

    private DcMotor intake;
    private DcMotorEx shooter_down;
    private DcMotorEx shooter_up;
    private DcMotor LB;
    private DcMotor LF;
    private DcMotor RB;
    private DcMotor RF;
    private DcMotor reload;

    private int UpVelocity = 840;
    private int DownVelocity = 1040;



    double F =  13;
    double P = 90;
    private IMU imu_IMU;
    double yaw;



    private final Pose startPose = new Pose(87, 9, Math.toRadians(-90)); // Start Pose of our robot.
    private final Pose scorePose = new Pose(87, 12, Math.toRadians(246.7)); // Scoring Pose of our robot. It is facing the goal at a 135 degree angle.
    private final Pose pickup1Pose = new Pose(130, 12, Math.toRadians(0)); // Highest (First Set) of Artifacts from the Spike Mark.

    private final Pose score1Pose = new Pose(87, 10, Math.toRadians(246.7));
    private final Pose pickup2Pose = new Pose(130, 35, Math.toRadians(0));

    private final Pose score2Pose = new Pose(87, 8, Math.toRadians(246.7));

    private final Pose opengatepose = new Pose(142, 40, Math.toRadians(-90));

    private final Pose pickup3Pose = new Pose(130, 60, Math.toRadians(0));
    private final Pose lastpose = new Pose(110, 20, Math.toRadians(0));




    private final Pose pickup1ControlPose1 = new Pose(100,21);
    private final Pose pickup1ControlPose2 = new Pose(113,20);
    private final Pose pickup2ControlPose1 = new Pose(87,25);
    private final Pose pickup2ControlPose2 = new Pose(65,43);
    private final Pose score1ControlPose1 = new Pose(65,60);

    private final Pose score2ControlPose1 = new Pose(80,30);

    private PathChain grabPickup1,grabPickup2,grabPickup3, scorePickup1,scorePickup2,scorePickup3,score1,opengate,lastdance;

    public void buildPaths() {

    /* Here is an example for Constant Interpolation
    scorePreload.setConstantInterpolation(startPose.getHeading()); */

        /* This is our grabPickup1 PathChain. We are using a single path with a BezierLine, which is a straight line. */
        grabPickup1 = follower.pathBuilder()
                .addPath(new BezierCurve(score1Pose, pickup1ControlPose1, pickup1ControlPose2, pickup1Pose))
                .setLinearHeadingInterpolation(score1Pose.getHeading(), pickup1Pose.getHeading())
                .build();

        /* This is our scorePickup1 PathChain. We are using a single path with a BezierLine, which is a straight line. */
        scorePickup1 = follower.pathBuilder()
                .addPath(new BezierLine(pickup1Pose, score1Pose))
                .setLinearHeadingInterpolation(pickup1Pose.getHeading(), score1Pose.getHeading())
                .build();

        score1 = follower.pathBuilder()
                .addPath(new BezierLine(startPose, scorePose))
                .setLinearHeadingInterpolation(startPose.getHeading(), scorePose.getHeading())
                .build();

        opengate = follower.pathBuilder()
                .addPath(new BezierLine(pickup1Pose, opengatepose))
                .setLinearHeadingInterpolation(pickup1Pose.getHeading(), opengatepose.getHeading())
                .build();

        grabPickup2 = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose, pickup2ControlPose1, pickup2ControlPose2, pickup2Pose))
                .setLinearHeadingInterpolation(scorePose.getHeading(), pickup2Pose.getHeading())
                .build();
        scorePickup2 = follower.pathBuilder()
                .addPath(new BezierLine(pickup2Pose, score1Pose))
                .setLinearHeadingInterpolation(pickup2Pose.getHeading(), score1Pose.getHeading())
                .build();
        lastdance = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, lastpose))
                .setLinearHeadingInterpolation(score2Pose.getHeading(), lastpose.getHeading())
                .build();
        scorePickup3 = follower.pathBuilder()
                .addPath(new BezierLine(pickup1Pose, score2Pose))
                .setLinearHeadingInterpolation(pickup1Pose.getHeading(), score2Pose.getHeading())
                .build();

    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                follower.followPath(score1);
                shooter_up.setVelocity(UpVelocity);
                shooter_down.setVelocity(DownVelocity);
                intake.setPower(-0.8);

                setPathState(1);
            case 1:
                if(pathTimer.getElapsedTimeSeconds() > 2.5  ){
                    intake.setPower(-0.8);
                    reload.setPower(0.9);
                    setPathState(2);
                }
                break;
            case 2:
                if(pathTimer.getElapsedTimeSeconds() > 1.5) {
                    follower.followPath(grabPickup2,true);
                    reload.setPower(0);
                    shooter_up.setVelocity(0);
                    shooter_down.setVelocity(0);
                    setPathState(4);
                }

            /* You could check for
            - Follower State: "if(!follower.isBusy()) {}"
            - Time: "if(pathTimer.getElapsedTimeSeconds() > 1) {}"
            - Robot Position: "if(follower.getPose().getX() > 36) {}"
            */
            case 3:
                /* This case checks the robot's position and will wait until the robot position is close (1 inch away) from the scorePose's position */
                if(pathTimer.getElapsedTimeSeconds() > 3) {
                    /* Score Preload */

                    /* Since this is a pathChain, we can have Pedro hold the end point while we are grabbing the sample */
                    follower.followPath(opengate,true);
                    setPathState(4);
                }
                break;



            case 4:
                /* This case checks the robot's position and will wait until the robot position is close (1 inch away) from the scorePose's position */
                if(pathTimer.getElapsedTimeSeconds() > 3 ) {
                    follower.followPath(scorePickup2,true);
                    shooter_up.setVelocity(UpVelocity);
                    shooter_down.setVelocity(DownVelocity);


                    /* Set the state to a Case we won't use or define, so it just stops running an new paths */
                    setPathState(5);
                }
                break;
            case 5:
                if(pathTimer.getElapsedTimeSeconds() > 3) {
                    intake.setPower(-0.8);
                    reload.setPower(0.9);
                    setPathState(6);
                }
                break;
            case 6:
                if(pathTimer.getElapsedTimeSeconds() > 1.9) {
                    follower.followPath(grabPickup1, true);
                    reload.setPower(0);
                    shooter_up.setVelocity(0);
                    shooter_down.setVelocity(0);
                    setPathState(7);
                }
                break;
            case 7:
                if(pathTimer.getElapsedTimeSeconds() > 2.7) {
                    follower.followPath(scorePickup1,true);
                    shooter_up.setVelocity(UpVelocity);
                    shooter_down.setVelocity(DownVelocity );


                    /* Set the state to a Case we won't use or define, so it just stops running an new paths */
                    setPathState(8);
                }
                break;
            case 8:
                if(pathTimer.getElapsedTimeSeconds() > 3) {
                    intake.setPower(-0.8);
                    reload.setPower(0.9);
                    setPathState(9);
                }
                break;

            case 9:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    follower.followPath(grabPickup1, true);
                    reload.setPower(0);
                    shooter_up.setVelocity(0);
                    shooter_down.setVelocity(0);
                    setPathState(10);
                }
                break;
            case 10:
                if(pathTimer.getElapsedTimeSeconds() > 2.5) {
                    follower.followPath(scorePickup3,true);
                    shooter_up.setVelocity(UpVelocity);
                    shooter_down.setVelocity(DownVelocity);


                    /* Set the state to a Case we won't use or define, so it just stops running an new paths */
                    setPathState(11);
                }
                break;
            case 11:
                if(pathTimer.getElapsedTimeSeconds() > 3) {
                    intake.setPower(-0.8);
                    reload.setPower(0.9);
                    setPathState(12);
                }
                break;
            case 12:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    follower.followPath(lastdance, true);
                    reload.setPower(0);
                    shooter_up.setVelocity(0);
                    shooter_down.setVelocity(0);
                    setPathState(13);
                }
                break;
            case 13:
                if(pathTimer.getElapsedTimeSeconds() > 3){
                    setPathState(-1);
                }
                break;



        }
    }

    /** These change the states of the paths and actions. It will also reset the timers of the individual switches **/
    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    /** This is the main loop of the OpMode, it will run repeatedly after clicking "Play". **/
    @Override
    public void loop() {

        // These loop the movements of the robot, these must be called continuously in order to work
        follower.update();
        autonomousPathUpdate();

        // Feedback to Driver Hub for debugging
        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("Current Velocity_up","%.2f", shooter_up.getVelocity());
        telemetry.addData("Current Velocity_down","%.2f", shooter_down.getVelocity());

        telemetry.update();
    }

    /** This method is called once at the init of the OpMode. **/
    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();


        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        shooter_down = hardwareMap.get(DcMotorEx.class, "shooter_down");
        shooter_up = hardwareMap.get(DcMotorEx.class, "shooter_up");
        intake = hardwareMap.get(DcMotor.class, "intake");
        LB = hardwareMap.get(DcMotor.class, "LB");
        LF = hardwareMap.get(DcMotor.class, "LF");
        RB = hardwareMap.get(DcMotor.class, "RB");
        RF = hardwareMap.get(DcMotor.class, "RF");
        reload = hardwareMap.get(DcMotor.class, "reload");

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P,0,0,F);
        shooter_up.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        shooter_down.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        LB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LF.setDirection(DcMotor.Direction.REVERSE);
        LB.setDirection(DcMotor.Direction.REVERSE);
        RB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter_down.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter_up.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter_up.setDirection(DcMotorSimple.Direction.FORWARD);
        reload.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);

        imu_IMU = hardwareMap.get(IMU.class, "imu");
        imu_IMU.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.LEFT, RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        imu_IMU.resetYaw();



    }

    /** This method is called continuously after Init while waiting for "play". **/
    @Override
    public void init_loop() {}

    /** This method is called once at the start of the OpMode.
     * It runs all the setup actions, including building paths and starting the path system **/
    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(0);


    }

    /** We do not use this because everything should automatically disable **/
    @Override
    public void stop() {
        YawPitchRollAngles orientation;

        orientation = imu_IMU.getRobotYawPitchRollAngles();
        RobotState.yaw = orientation.getYaw(AngleUnit.DEGREES)-90;
        RobotState.Auto=1;

    }
}

