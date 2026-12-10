import java.io.File;
import java.io.FileReader;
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
import info.openrocket.core.simulation.FlightDataType;
import info.openrocket.core.simulation.FlightEvent;
import java.util.List;

public class DumpFlight {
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
      for (FlightDataBranch br : sim.getSimulatedData().getBranches()) {
        System.out.println("=== BRANCH: " + br.getName());
        for (FlightEvent ev : br.getEvents()) {
          System.out.println(String.format("EVENT t=%7.2f type=%s", ev.getTime(), ev.getType()));
        }
        List<Double> t = br.get(FlightDataType.TYPE_TIME);
        List<Double> alt = br.get(FlightDataType.TYPE_ALTITUDE);
        List<Double> aoa = br.get(FlightDataType.TYPE_AOA);
        List<Double> mach = br.get(FlightDataType.TYPE_MACH_NUMBER);
        List<Double> cp = br.get(FlightDataType.TYPE_CP_LOCATION);
        List<Double> cg = br.get(FlightDataType.TYPE_CG_LOCATION);
        for (int i = 0; i < t.size(); i += (int) Math.max(1, t.size() / 40)) {
          System.out.println(String.format("t=%6.2f alt=%8.0f M=%5.2f AoA=%6.2f CP=%5.2f CG=%5.2f",
              t.get(i), alt.get(i), mach.get(i), Math.toDegrees(aoa.get(i)), cp.get(i), cg.get(i)));
        }
      }
    }
  }
}
