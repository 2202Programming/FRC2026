package frc.robot2026;

import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.FeetPerSecond;
import static frc.lib2202.Constants.MperFT;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj2.command.button.CommandPS4Controller;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.lib2202.builder.IRobotSpec;
import frc.lib2202.builder.RobotContainer;
import frc.lib2202.builder.RobotLimits;
import frc.lib2202.builder.SubsystemConfig;
import frc.lib2202.subsystem.Odometry;
import frc.lib2202.subsystem.Odometry.OdometryWatcher;
import frc.lib2202.subsystem.OdometryInterface;
import frc.lib2202.subsystem.hid.HID_Subsystem;
import frc.lib2202.subsystem.swerve.config.ChassisConfig;
import frc.lib2202.subsystem.swerve.config.ModuleConfig;
import frc.lib2202.util.PIDFController;
import frc.robot2026.subsystems.Photonvision;
import frc.robot2026.subsystems.Shooter.Indexer;
import frc.robot2026.subsystems.Shooter.Shooter;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import static frc.lib2202.Constants.DEGperRAD;

public class RobotSpec_BotOnBoard_Zeta implements IRobotSpec {
  // $env:serialnum = "0312db1a"
  static Photonvision pv = null;
  final SubsystemConfig ssconfig = new SubsystemConfig("BotOnBoard-Zeta", "0312db1a")

      .add(HID_Subsystem.class, "DC", () -> {
        return new HID_Subsystem(0.3, 0.9, 0.05);

      })
      .add(Photonvision.class, "photonvision", () -> {
        // create config object with our cameras and their positions
        // Photonvision uses WPI coordinates: https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html
        // X to front, Y to left, Z up
        // Rotation is roll, pitch, yaw 
        // yaw is positive counterclockwise looking down on the robot
        Photonvision.Config pvConfig = new Photonvision.Config(
            // CAD: +x towards front, +y robot right, +z towards top
            // left camera (-11.477,-11.477, 17.198) (inches)
            // right camera (3.682, 7.839, 15.720)

            new String[] { "Camera_2", "Camera_3","Camera_4","Camera_5" },
            new Transform3d[] {
                new Transform3d(new Translation3d(-11.477 * 0.0254, 11.477 * 0.0254, 17.198 * 0.0254),
                    new Rotation3d( 0.0, 0.0, 90 / DEGperRAD )),
                new Transform3d(new Translation3d(3.682 * 0.0254, -7.839 * 0.0254, 15.720 * 0.0254),
                   new Rotation3d( 0.0, 0.00, -90 / DEGperRAD )),
                                   new Transform3d(new Translation3d(3.682 * 0.0254, -7.839 * 0.0254, 15.720 * 0.0254),
                   new Rotation3d( 0.0, 0.00, -180 / DEGperRAD )),
                                   new Transform3d(new Translation3d(3.682 * 0.0254, -7.839 * 0.0254, 15.720 * 0.0254),
                   new Rotation3d( 0.0, 0.00, -270 / DEGperRAD ))
            });
        // now setup our PV subsystem
        pv = new Photonvision(pvConfig);
        return pv;
      })
      ;
      // below are optional watchers for shuffeleboard data - disable if need too.

  // set this true at least once after robot hw stabilizes
  boolean burnFlash = false;
  boolean swerve = true;

  // Robot Speed Limits
  RobotLimits robotLimits = new RobotLimits(FeetPerSecond.of(15.0), DegreesPerSecond.of(180.0));

  // Chassis
  double kWheelCorrectionFactor = .957;
  double kSteeringGR = 21.428;
  double kDriveGR = 6.12;
  double kWheelDiameter = MperFT * 4.0 / 12.0; // [m]

  final ChassisConfig chassisConfig = new ChassisConfig(
      MperFT * (25.0 / 12.0) / 2.0, // x
      MperFT * (20.75 / 12.0) / 2.0, // y
      kWheelCorrectionFactor, // scale [] <= 1.0
      kWheelDiameter,
      kSteeringGR,
      kDriveGR,
      new PIDFController(0.085, 0.00055, 0.0, 0.21292), // drive
      new PIDFController(0.01, 0.0, 0.0, 0.0) // angle
  );

  public RobotSpec_BotOnBoard_Zeta() {
    // finish BetaBot's drivePIDF
    // add the specs to the ssconfig
    ssconfig.setRobotSpec(this);
  }

  // Required method that use the specs above

  @Override
  public RobotLimits getRobotLimits() {
    return robotLimits;
  }

  @Override
  public ChassisConfig getChassisConfig() {
    return chassisConfig;
  }

  @Override
  public ModuleConfig[] getModuleConfigs() {
    // bot on board, no modules
    ModuleConfig[] modules = null;
    return modules;
  }

  @Override
  public void setBindings() {
    HID_Subsystem dc = RobotContainer.getSubsystem("DC");
    if (dc.Driver() instanceof CommandPS4Controller) {
      // CommandPS4Controller operator = (CommandPS4Controller)dc.Driver();
    } else {
      @SuppressWarnings("unused")
      CommandXboxController driver = (CommandXboxController)dc.Driver();
      CommandXboxController operator = (CommandXboxController)dc.Operator();

      // TEST BINDING FOR NOW 
       Shooter shooter = RobotContainer.getSubsystemOrNull("Shooter");
      if (shooter!=null) {
        shooter.setTestBindings(driver);
      } 

      Indexer hopper = RobotContainer.getSubsystemOrNull(Indexer.class);
      if (hopper !=null) {
        hopper.setTestBindings(operator);  // uses triggers
      }
      // operator.a().whileTrue(new IntakePwrSpin(0.2));
    }
  }

  @Override
  public void setDefaultCommands() {
  }

}