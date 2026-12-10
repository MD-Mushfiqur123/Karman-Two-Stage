import java.io.File;
import java.io.FileReader;
import java.util.List;

import com.google.inject.Guice;

import info.openrocket.core.database.motor.ThrustCurveMotorSetDatabase;
import info.openrocket.core.document.OpenRocketDocument;
import info.openrocket.core.document.Simulation;
import info.openrocket.core.file.GeneralRocketLoader;
import info.openrocket.core.file.motor.RockSimMotorLoader;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.plugin.PluginModule;
import info.openrocket.core.startup.Application;
import info.openrocket.core.startup.CoreModule;

/**
 * Headless OpenRocket simulation driver.
 * Usage: RunHeadless <file.ork> <motor1.rse,motor2.rse>
 */
public class RunHeadless {

	public static void main(String[] args) throws Exception {
		String orkPath = args[0];
		String rseList = args.length > 1 ? args[1] : "";

		CoreModule coreModule = new CoreModule();
		Application.setInjector(Guice.createInjector(coreModule, new PluginModule()));
		coreModule.startLoader();

		// Register our custom motors (from .rse files) into the motor database.
		ThrustCurveMotorSetDatabase db = Application.getInjector()
				.getInstance(ThrustCurveMotorSetDatabase.class);
		RockSimMotorLoader motorLoader = new RockSimMotorLoader();
		if (!rseList.isEmpty()) {
			for (String rse : rseList.split(",")) {
				List<ThrustCurveMotor.Builder> builders =
						motorLoader.load(new FileReader(rse), new File(rse).getName());
				for (ThrustCurveMotor.Builder b : builders) {
					ThrustCurveMotor m = b.build();
					db.addMotor(m);
					System.out.println("[motor] registered " + m.getDesignation()
							+ " digest=" + m.getDigest()
							+ " impulse=" + String.format("%.1f", m.getTotalImpulseEstimate()) + " Ns");
				}
			}
		}

		GeneralRocketLoader loader = new GeneralRocketLoader(new File(orkPath));
		OpenRocketDocument doc = loader.load();
		System.out.println("[doc] loaded " + orkPath + " warnings=" + loader.getWarnings());

		for (Simulation sim : doc.getSimulations()) {
			System.out.println("[sim] running: " + sim.getName()
					+ " (config " + sim.getFlightConfigurationId() + ")");
			try {
				sim.simulate();
			} catch (Exception e) {
				System.out.println("[sim] EXCEPTION: " + e);
				e.printStackTrace(System.out);
				continue;
			}
			info.openrocket.core.simulation.FlightData fd = sim.getSimulatedData();
			System.out.println("RESULT " + sim.getName()
					+ " maxAltitude_m=" + String.format("%.1f", fd.getMaxAltitude())
					+ " maxVelocity_ms=" + String.format("%.1f", fd.getMaxVelocity())
					+ " maxMach=" + String.format("%.2f", fd.getMaxMachNumber())
					+ " maxAcceleration_ms2=" + String.format("%.1f", fd.getMaxAcceleration())
					+ " timeToApogee_s=" + String.format("%.1f", fd.getTimeToApogee())
					+ " flightTime_s=" + String.format("%.1f", fd.getFlightTime())
					+ " groundHit_ms=" + String.format("%.2f", fd.getGroundHitVelocity())
					+ " launchRod_ms=" + String.format("%.2f", fd.getLaunchRodVelocity()));
			System.out.println("[sim] status=" + sim.getStatus());
			System.out.println("[sim] warnings=" + sim.getSimulatedWarnings());
		}
	}
}
