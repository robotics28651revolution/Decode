package org.firstinspires.ftc.teamcode.pedroPathing;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

//TeleOp(name = "AprilTagAutoAlign")
public class AprilTagAutoAlign extends OpMode{
    private final AprilTagWebcam AprilTagWebcam = new AprilTagWebcam();

    private DcMotor LB;
    private DcMotor LF;
    private DcMotor RB;
    private DcMotor RF;

    //-------- PD controller----------
    double kP = 0.04;
    double error = 0;
    double lasterror = 0;
    double goalX = 4;
    double angleTolerance = 0;
    double kD = 0.0001;
    double curTime = 0;
    double lastTime = 0;

    double forward,strafe,rotate;
    double x,y,rx;
    double denominator;



    double[] stepSize = {1.0 ,0.1 ,0.001 ,0.0001};
    int stepIndex = 1;



    @Override
    public void init(){
        AprilTagWebcam.init(hardwareMap, telemetry);

        LB = hardwareMap.get(DcMotor.class, "LB");
        LF = hardwareMap.get(DcMotor.class, "LF");
        RB = hardwareMap.get(DcMotor.class, "RB");
        RF = hardwareMap.get(DcMotor.class, "RF");

        LB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LF.setDirection(DcMotor.Direction.REVERSE);
        LB.setDirection(DcMotor.Direction.REVERSE);
        RB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);





    }
    public void start(){
        resetRuntime();
        curTime = getRuntime();
    }

    @Override
    public  void loop(){
        y = -gamepad1.left_stick_y;
        x = gamepad1.left_stick_x;
        rx = gamepad1.right_stick_x;

        AprilTagWebcam.update();
        AprilTagDetection id24 = AprilTagWebcam.getTagByspecificID(24);

        if (gamepad1.left_trigger > 0.3) {
            if (id24 != null){
                error = goalX - id24.ftcPose.bearing;

                if (Math.abs(error) < angleTolerance){
                    rx = 0;
                }
                else {
                    double pTerm = error * kP;

                    curTime = getRuntime();
                    double dT = curTime - lastTime;
                    double dTerm = ((error - lasterror) / dT) * kD;

                    rx = Range.clip(pTerm + dTerm,-0.4,0.4);

                    lasterror = error;
                    lastTime = curTime;

                }


            }
            else{
                lastTime = getRuntime();
                lasterror = 0;


            }
        }
        else{
            lasterror = 0;
            lastTime = getRuntime();
        }
        denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        LF.setPower((y + x + rx) / denominator);
        LB.setPower((y - x + rx) / denominator);
        RF.setPower((y - x - rx) / denominator);
        RB.setPower((y + x - rx) / denominator);


        if (gamepad1.bWasPressed()){
            stepIndex = (stepIndex + 1) % stepSize.length;
        }
        if (gamepad1.dpadRightWasPressed()){
            kP += stepSize[stepIndex];
        }
        if (gamepad1.dpadLeftWasPressed()){
            kP -= stepSize[stepIndex];
        }

        if (gamepad1.dpadUpWasPressed()){
            kD += stepSize[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()){
            kD -= stepSize[stepIndex];
        }

        if (id24 != null) {
            if (gamepad1.left_trigger > 0.3) {
                telemetry.addLine("AUTO ALIGN");
            }

            AprilTagWebcam.displayDetectionTelemetry(id24);
            telemetry.addData("Error", error);
        } else {
            telemetry.addLine("MANUAL Rotate Mode");
        }

        telemetry.addLine("------------------------------");
        telemetry.addData("Tuning P", "%.4f (D-Pad L/R)", kP);
        telemetry.addData("Tuning D", "%.4f (D-Pad U/D)", kD);
        telemetry.addData("Step Size", "%.4f (B Button)", stepSize[stepIndex]);






    }
}
