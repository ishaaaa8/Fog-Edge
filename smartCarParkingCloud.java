package org.fog.test.perfeval;

import java.util.ArrayList;
import java.util.Calendar;
import java.util.LinkedList;
import java.util.List;

import org.cloudbus.cloudsim.Host;
import org.cloudbus.cloudsim.Log;
import org.cloudbus.cloudsim.Pe;
import org.cloudbus.cloudsim.Storage;
import org.cloudbus.cloudsim.core.CloudSim;
import org.cloudbus.cloudsim.power.PowerHost;
import org.cloudbus.cloudsim.provisioners.RamProvisionerSimple;
import org.cloudbus.cloudsim.sdn.overbooking.BwProvisionerOverbooking;
import org.cloudbus.cloudsim.sdn.overbooking.PeProvisionerOverbooking;
import org.fog.application.AppEdge;
import org.fog.application.AppLoop;
import org.fog.application.Application;
import org.fog.application.selectivity.FractionalSelectivity;
import org.fog.entities.Actuator;
import org.fog.entities.FogBroker;
import org.fog.entities.FogDevice;
import org.fog.entities.FogDeviceCharacteristics;
import org.fog.entities.Sensor;
import org.fog.entities.Tuple;
import org.fog.placement.Controller;
import org.fog.placement.ModuleMapping;
import org.fog.placement.ModulePlacementMapping;
import org.fog.policy.AppModuleAllocationPolicy;
import org.fog.scheduler.StreamOperatorScheduler;
import org.fog.utils.FogLinearPowerModel;
import org.fog.utils.FogUtils;
import org.fog.utils.TimeKeeper;
import org.fog.utils.distribution.DeterministicDistribution;

/**
 * cloud-only variant of smart car parking simulation.
 * All application modules (picture-capture, slot-detector) are placed in the "cloud" device.
 */
public class smartCarParkingCloud {
	static List<FogDevice> fogDevices = new ArrayList<FogDevice>();
	static List<Sensor> sensors = new ArrayList<Sensor>();
	static List<Actuator> actuators = new ArrayList<Actuator>();
	static int numOfAreas = 1;
	static int numOfCamerasPerArea1 = 2;
	static double CAM_TRANSMISSION_TIME = 5;

	public static void main(String[] args) {
		Log.printLine("Starting smart car parking system (CLOUD mode)...");
		try {
			// disable CloudSim logging (optional)
			Log.disable();

			int num_user = 1; // number of cloud users
			Calendar calendar = Calendar.getInstance();
			boolean trace_flag = false; // mean trace events
			CloudSim.init(num_user, calendar, trace_flag);

			String appId = "dcns_cloud"; // identifier of the application
			FogBroker broker = new FogBroker("broker");
			Application application = createApplication(appId, broker.getId());
			application.setUserId(broker.getId());

			// create topology (cloud, proxy, routers, cameras)
			createFogDevices(broker.getId(), appId);

			// set module mapping: put everything on cloud
			ModuleMapping moduleMapping = ModuleMapping.createModuleMapping();
			moduleMapping.addModuleToDevice("picture-capture", "cloud");
			moduleMapping.addModuleToDevice("slot-detector", "cloud");
			// If you have a UI module, map it to cloud too:
			// moduleMapping.addModuleToDevice("user_interface", "cloud");

			Controller controller = new Controller("master-controller", fogDevices, sensors, actuators);

			// since modules are mapped explicitly to cloud, use ModulePlacementMapping
			controller.submitApplication(application, new ModulePlacementMapping(fogDevices, application, moduleMapping));

			TimeKeeper.getInstance().setSimulationStartTime(Calendar.getInstance().getTimeInMillis());

			CloudSim.startSimulation();
			CloudSim.stopSimulation();

			Log.printLine("smartCarParkingCloud finished!");
		} catch (Exception e) {
			e.printStackTrace();
			Log.printLine("Unwanted errors happen");
		}
	}

	/**
	 * Creates the fog devices in the physical topology of the simulation.
	 */
	private static void createFogDevices(int userId, String appId) {
		// cloud with large resources
		FogDevice cloud = createFogDevice("cloud", 44800, 40000, 100, 10000, 0, 0.01, 16 * 103, 16 * 83.25);
		cloud.setParentId(-1);
		fogDevices.add(cloud);

		// proxy server
		FogDevice proxy = createFogDevice("proxy-server", 2800, 4000, 10000, 10000, 1, 0.0, 107.339, 83.4333);
		proxy.setParentId(cloud.getId());
		proxy.setUplinkLatency(100); // 100 ms to cloud
		fogDevices.add(proxy);

		// add areas (routers + cameras)
		for (int i = 0; i < numOfAreas; i++) {
			addArea(i + "", userId, appId, proxy.getId());
		}
	}

	private static FogDevice addArea(String id, int userId, String appId, int parentId) {
		FogDevice router = createFogDevice("a-" + id, 2800, 4000, 1000, 10000, 2, 0.0, 107.339, 83.4333);
		fogDevices.add(router);
		router.setUplinkLatency(2); // 2 ms to proxy
		for (int i = 0; i < numOfCamerasPerArea1; i++) {
			String mobileId = id + "-" + i;
			FogDevice camera = addCamera(mobileId, userId, appId, router.getId());
			camera.setUplinkLatency(2); // camera -> router
			fogDevices.add(camera);
		}
		router.setParentId(parentId);
		return router;
	}

	private static FogDevice addCamera(String id, int userId, String appId, int parentId) {
		FogDevice camera = createFogDevice("c-" + id, 500, 1000, 10000, 10000, 3, 0, 87.53, 82.44);
		camera.setParentId(parentId);

		// camera sensor transmits every CAM_TRANSMISSION_TIME seconds (deterministic)
		Sensor sensor = new Sensor("s-" + id, "CAMERA", userId, appId, new DeterministicDistribution(CAM_TRANSMISSION_TIME));
		sensors.add(sensor);

		// PTZ actuator (or could be a barrier/display)
		Actuator ptz = new Actuator("ptz-" + id, userId, appId, "PTZ_CONTROL");
		actuators.add(ptz);

		// set gateway relationships & latencies
		sensor.setGatewayDeviceId(camera.getId());
		sensor.setLatency(40.0); // note: keeping same as fog example (you can change to reflect real camera->device latency)
		ptz.setGatewayDeviceId(parentId); // actuator attached to router (parent)
		ptz.setLatency(1.0);

		return camera;
	}

	/**
	 * Creates a vanilla fog device
	 */
	private static FogDevice createFogDevice(String nodeName, long mips, int ram, long upBw, long downBw, int level,
			double ratePerMips, double busyPower, double idlePower) {

		List<Pe> peList = new ArrayList<Pe>();
		// Create PEs and add these into a list.
		peList.add(new Pe(0, new PeProvisionerOverbooking(mips)));

		int hostId = FogUtils.generateEntityId();
		long storage = 1000000; // host storage
		int bw = 10000;

		PowerHost host = new PowerHost(hostId, new RamProvisionerSimple(ram), new BwProvisionerOverbooking(bw), storage,
				peList, new StreamOperatorScheduler(peList), new FogLinearPowerModel(busyPower, idlePower));
		List<Host> hostList = new ArrayList<Host>();
		hostList.add(host);

		String arch = "x86";
		String os = "Linux";
		String vmm = "Xen";
		double time_zone = 10.0;
		double cost = 3.0;
		double costPerMem = 0.05;
		double costPerStorage = 0.001;
		double costPerBw = 0.0;
		LinkedList<Storage> storageList = new LinkedList<Storage>();

		FogDeviceCharacteristics characteristics = new FogDeviceCharacteristics(arch, os, vmm, host, time_zone, cost,
				costPerMem, costPerStorage, costPerBw);
		FogDevice fogdevice = null;
		try {
			fogdevice = new FogDevice(nodeName, characteristics, new AppModuleAllocationPolicy(hostList), storageList, 10,
					upBw, downBw, 0, ratePerMips);
		} catch (Exception e) {
			e.printStackTrace();
		}
		fogdevice.setLevel(level);
		return fogdevice;
	}

	/**
	 * Create the Intelligent Surveillance application (same as fog version)
	 */
	@SuppressWarnings({ "serial" })
	private static Application createApplication(String appId, int userId) {

		Application application = Application.createApplication(appId, userId);

		// modules (vertices)
		application.addAppModule("picture-capture", 10);
		application.addAppModule("slot-detector", 10);

		// edges
		application.addAppEdge("CAMERA", "picture-capture", 1000, 500, "CAMERA", Tuple.UP, AppEdge.SENSOR);
		application.addAppEdge("picture-capture", "slot-detector", 1000, 500, "slots", Tuple.UP, AppEdge.MODULE);
		application.addAppEdge("slot-detector", "PTZ_CONTROL", 100, 28, 100, "PTZ_PARAMS", Tuple.UP, AppEdge.ACTUATOR);

		// mapping of tuples
		application.addTupleMapping("picture-capture", "CAMERA", "slots", new FractionalSelectivity(1.0));
		application.addTupleMapping("slot-detector", "slots", "PTZ_PARAMS", new FractionalSelectivity(1.0));

		// app loop for latency measurement
		final AppLoop loop1 = new AppLoop(new ArrayList<String>() {
			{
				add("CAMERA");
				add("picture-capture");
				add("slot-detector");
				add("PTZ_CONTROL");
			}
		});
		List<AppLoop> loops = new ArrayList<AppLoop>() {
			{
				add(loop1);
			}
		};
		application.setLoops(loops);

		return application;
	}
}
