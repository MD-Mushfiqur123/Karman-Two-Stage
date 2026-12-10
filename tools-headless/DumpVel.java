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

public class DumpVel {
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
        List<Double> t = br.get(FlightDataType.TYPE_TIME);
        List<Double> alt = br.get(FlightDataType.TYPE_ALTITUDE);
        List<Double> vel = br.get(FlightDataType.TYPE_VELOCITY_TOTAL);
        List<Double> vy = br.get(FlightDataType.TYPE_VELOCITY_Z);
        List<Double> vxy = br.get(FlightDataType.TYPE_VELOCITY_XY);
        double apogeeT = -1;
        for (FlightEvent ev : br.getEvents())
          if (ev.getType() == FlightEvent.Type.APOGEE) apogeeT = ev.getTime();
        for (int i = 0; i < t.size(); i++) {
          if (i % 200 == 0)
            System.out.println(String.format("t=%7.2f alt=%9.0f v=%7.1f vy=%7.1f vxy=%7.1f", t.get(i), alt.get(i), vel.get(i), vy.get(i), vxy.get(i)));
        }
      }
    }
  }
}
