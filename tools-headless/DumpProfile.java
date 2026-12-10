import java.io.File;
import java.io.FileWriter;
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
import java.util.List;

public class DumpProfile {
  public static void main(String[] a) throws Exception {
    CoreModule core = new CoreModule();
    Application.setInjector(Guice.createInjector(core, new PluginModule()));
    core.startLoader();
    ThrustCurveMotorSetDatabase db = Application.getInjector().getInstance(ThrustCurveMotorSetDatabase.class);
    RockSimMotorLoader ml = new RockSimMotorLoader();
    for (String rse : a[1].split(",")) for (ThrustCurveMotor.Builder b : ml.load(new FileReader(rse), rse)) db.addMotor(b.build());
    OpenRocketDocument doc = new GeneralRocketLoader(new File(a[0])).load();
    FileWriter out = new FileWriter(a[2]);
    out.write("branch,t,alt,v,vy,vxy,mach,aoa_deg,mass,cg,cp,thrust\n");
    for (Simulation sim : doc.getSimulations()) {
      try { sim.simulate(); } catch (Exception e) { System.out.println("EXC " + e); }
      for (FlightDataBranch br : sim.getSimulatedData().getBranches()) {
        List<Double> t = br.get(FlightDataType.TYPE_TIME);
        List<Double> alt = br.get(FlightDataType.TYPE_ALTITUDE);
        List<Double> v = br.get(FlightDataType.TYPE_VELOCITY_TOTAL);
        List<Double> vz = br.get(FlightDataType.TYPE_VELOCITY_Z);
        List<Double> vxy = br.get(FlightDataType.TYPE_VELOCITY_XY);
        List<Double> mach = br.get(FlightDataType.TYPE_MACH_NUMBER);
        List<Double> aoa = br.get(FlightDataType.TYPE_AOA);
        List<Double> mass = br.get(FlightDataType.TYPE_MASS);
        List<Double> cg = br.get(FlightDataType.TYPE_CG_LOCATION);
        List<Double> cp = br.get(FlightDataType.TYPE_CP_LOCATION);
        List<Double> thr = br.get(FlightDataType.TYPE_THRUST_FORCE);
        for (int i = 0; i < t.size(); i++) {
          out.write(String.format("%s,%.3f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.3f,%.4f,%.4f,%.1f%n",
            br.getName(), t.get(i), alt.get(i), v.get(i), vz.get(i), vxy.get(i), mach.get(i),
            Math.toDegrees(aoa.get(i)), mass.get(i), cg.get(i), Double.isNaN(cp.get(i)) ? -1 : cp.get(i), thr.get(i)));
        }
      }
    }
    out.close();
    System.out.println("CSV written: " + a[2]);
  }
}
