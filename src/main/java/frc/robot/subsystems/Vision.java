// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;


import org.opencv.core.Mat;

import edu.wpi.first.apriltag.AprilTagDetection;
import edu.wpi.first.apriltag.AprilTagDetector;
import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.CvSink;
import edu.wpi.first.cscore.UsbCamera;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class Vision extends SubsystemBase {
  private final UsbCamera camera;
  //private final AprilTagDetector tagDetector = new AprilTagDetector();
  //private final CvSink cvSink;
  //private final Mat mat;
  
  public Vision() {
    camera = CameraServer.startAutomaticCapture(); 
    camera.setResolution(320, 240);
    camera.setFPS(15);

    //cvSink = CameraServer.getVideo();
    //tagDetector.addFamily("tag36h11");
    //mat = new Mat();
  }

  @Override
  public void periodic() {
    /*
    if (cvSink.grabFrame(mat) > 0) {
      System.out.println("Vision is grabbing a mat");
      AprilTagDetection[] detections = tagDetector.detect(mat);
      System.out.println("Detecting "+ detections.length + "tags. ");

      for (AprilTagDetection detection : detections) {
        System.out.println("TagID: " + detection.getId());
        System.out.println("  CenterX: " + detection.getCenterX());
        System.out.println("  CenterY: " + detection.getCenterY());
      }
    }
    */
  }
  
}
