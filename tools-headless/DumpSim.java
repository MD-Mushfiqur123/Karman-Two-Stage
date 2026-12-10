import java.io.File;
import java.io.FileReader;
import java.util.List;
import com.google.inject.Guice;
import info.openrocket.core.database.motor.ThrustCurveMotorSetDatabase;
import info.openrocket.core.document.*;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.motor.RockSimMotorLoader;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.startup.Application;
import info.openrocket.core.startup.CoreModule;
import info.openrocket.core.simulation.FlightDataBranch;
import info.openrocket.core.simulation.FlightEvent;

public class DumpSim {
  public static void main(String[] a) throws Exception {
    CoreModule core = new CoreModule();
    Application.setInjector(Guice.createInjector(core, new PluginModule()));
    core.startLoader();
    ThrustCurveMotorSetDatabase db = Application.getInjector().getInstance(ThrustCurveMotorSetDatabase.class);
    RockSimMotorLoader ml = new RockSimMotorLoader();
    for (String rse : a[1].split(",")) for (ThrustCurveMotor.Builder b : ml.load(new FileReader(rse), rse)) db.addMotor(b.build());
    OpenRocketDocument doc = new GeneralRocketLoader(new File(a[0])).load();
    for (Simulation sim : doc.getSimulations()) {
      try { sim.simulate(); } catch (Exception e) { System.out.println("EXC " + e); }
      System.out.println("STATUS: " + sim.getStatus());
      System.out.println("STATUSDESC: " + sim.getStatusDescription());

      System.out.println("WARNINGS: " + sim.getSimulatedWarnings());
      for (FlightDataBranch br : sim.getSimulatedData().getBranches()) {
        System.out.println("BRANCH: " + br.getName() + " len=" + br.getLength()
          + " maxAlt=" + String.format("%.0f", br.getMaximum(info.openrocket.core.simulation.FlightDataType.TYPE_ALTITUDE)));
      }
    }
  }
}
