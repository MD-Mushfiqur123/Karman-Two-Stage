import java.io.File;
import java.io.FileReader;
import com.google.inject.Guice;
import info.openrocket.core.aerodynamics.BarrowmanCalculator;
import info.openrocket.core.aerodynamics.FlightConditions;
import info.openrocket.core.database.motor.ThrustCurveMotorSetDatabase;
import info.openrocket.core.document.*;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.motor.RockSimMotorLoader;
import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.masscalc.MassCalculator;
import info.openrocket.core.motor.Motor;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.motor.MotorConfiguration;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.rocketcomponent.*;
import info.openrocket.core.startup.Application;
import info.openrocket.core.startup.CoreModule;
import info.openrocket.core.util.Coordinate;

public class DumpMass {
  public static void main(String[] a) throws Exception {
    CoreModule core = new CoreModule();
    Application.setInjector(Guice.createInjector(core, new PluginModule()));
    core.startLoader();
    ThrustCurveMotorSetDatabase db = Application.getInjector().getInstance(ThrustCurveMotorSetDatabase.class);
    RockSimMotorLoader ml = new RockSimMotorLoader();
    for (String rse : a[1].split(",")) for (ThrustCurveMotor.Builder b : ml.load(new FileReader(rse), rse)) db.addMotor(b.build());
    OpenRocketDocument doc = new GeneralRocketLoader(new File(a[0])).load();
    Rocket r = doc.getRocket();
    FlightConfiguration cfg = r.getSelectedConfiguration();
    for (RocketComponent c : r) {
      String extra = "";
      if (c instanceof MotorMount mm && mm.isMotorMount()) {
        MotorConfiguration mcfg = mm.getMotorConfig(cfg.getFlightConfigurationID());
        if (!mcfg.isEmpty()) extra = " [MOTOR " + mcfg.getMotor().getDesignation() + " prop="
          + String.format("%.1f", ((Motor) mcfg.getMotor()).getPropellantMass(1.0)) + " kg]";
      }
      System.out.println(String.format("COMP %-34s mass=%8.3f kg len=%.3f %s",
          c.getName(), c.getMass(), c.getLength(), extra));
    }
    Coordinate launch = MassCalculator.calculateLaunch(cfg).getCM();
    Coordinate burnout = MassCalculator.calculateBurnout(cfg).getCM();
    System.out.println(String.format("LAUNCH   mass=%6.1f kg  CG=%.3f m", launch.weight, launch.x));
    System.out.println(String.format("BURNOUT  mass=%6.1f kg  CG=%.3f m", burnout.weight, burnout.x));
    FlightConditions cond = new FlightConditions(cfg);
    cond.setMach(0.3);
    BarrowmanCalculator aero = new BarrowmanCalculator();
    WarningSet ws = new WarningSet();
    Coordinate cp = aero.getCP(cfg, cond, ws);
    System.out.println(String.format("CP(M0.3) =%.3f m -> liftoff margin=%.2f m (%.1f cal)",
        cp.x, cp.x - launch.x, (cp.x - launch.x) / 0.203));
    Coordinate cp2 = aero.getCP(cfg, cond, ws);
    System.out.println(String.format("CP(M0.3) vs burnout CG margin=%.2f m (%.1f cal)", cp.x - burnout.x, (cp.x - burnout.x) / 0.203));
  }
}
