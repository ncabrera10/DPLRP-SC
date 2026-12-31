package msh;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

import core.JVRAEnv;
import core.Route;
import core.RouteAttribute;
import dataStructures.CustomerNode;
import dataStructures.DataHandler;
import dataStructures.Node;
import instanceGenerator.MainGenerator;
import parameters.GlobalParameters;
import parameters.GlobalParametersReader;

/**
 * Checks that the potential computed with {@link FutureRequests} is the same as with the arcs of the scenario,
 * and that only the requests that arrive after the time of the decision are used.
 */
public class FutureRequestsTest {

	private static final int SCENARIO = 900;
	private static final int ROUTES = 2000;

	public static void main(String[] args) throws Exception {
		GlobalParametersReader.initialize(args[0]);
		DataHandler instance = new DataHandler(args[1]);
		Random random = new Random(1);
		int failures = 0;
		int insertions = 0;
		for(double created_at : new double[]{0, 60, 200}) {
			new MainGenerator(instance, created_at, SCENARIO);
			DataHandler scenario = new DataHandler(args[1], SCENARIO);
			FutureRequests future = new FutureRequests(List.of(scenario.ondemand_nodes, scenario.ondemand_nodes), created_at);
			FutureRequests.Simulation simulation = future.createSimulation(scenario.nodes);
			for(int i = 0; i < ROUTES; i++) {
				double now = created_at + random.nextDouble()*(GlobalParameters.ROUTE_DURATION_LIMIT-created_at);
				List<CustomerNode> expected_requests = new ArrayList<CustomerNode>();
				for(CustomerNode request : scenario.ondemand_nodes) {
					if(request.tw_a > now) {
						expected_requests.add(request);
					}
				}
				RoutePotential potential = new RoutePotential(buildRoute(scenario.nodes, now, random), now);
				int expected = potential.countInsertions(expected_requests, scenario.arcs, true);
				int found = simulation.countInsertions(potential, now);
				insertions += expected;
				if(found != 2*expected) {
					failures++;
				}
			}
		}
		System.out.println((3*ROUTES-failures)+" of "+3*ROUTES+" routes with the same potential, "+insertions+" insertions in total");
		System.exit(failures == 0 && insertions > 0 ? 0 : 1);
	}

	/** A route through up to four requests known at the current time, with made-up times */
	private static Route buildRoute(Node[] nodes, double now, Random random) {
		List<Integer> known = new ArrayList<Integer>();
		for(Node node : nodes) {
			if(node.id != 0 && node.tw_a <= now) {
				known.add(node.id);
			}
		}
		Collections.shuffle(known, random);
		ArrayList<Integer> stops = new ArrayList<Integer>(known.subList(0, Math.min(known.size(), random.nextInt(5))));
		stops.add(0, 0);
		stops.add(0);
		ArrayList<Double> times = new ArrayList<Double>();
		double time = now;
		for(int i = 0; i < stops.size(); i++) {
			times.add(time);
			time += random.nextDouble()*60;
		}
		Route r = JVRAEnv.getRouteFactory().buildRoute();
		r.setAttribute(RouteAttribute.STOPS, stops);
		r.setAttribute(RouteAttribute.ARRIVAL_TIMES, times);
		r.setAttribute(RouteAttribute.PARKING_SPOTS, new ArrayList<Integer>(Collections.nCopies(stops.size(), -1)));
		return r;
	}

}
