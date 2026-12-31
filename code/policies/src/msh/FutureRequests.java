package msh;

import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import dataStructures.CustomerNode;
import dataStructures.DataHandler;
import dataStructures.Node;
import instanceGenerator.MainGenerator;
import parameters.GlobalParameters;
import util.GeographicCalculator;

/**
 * Scenarios of future requests kept in memory, to compute the potential of routes in many simulated decisions.
 * 
 * All the requests are in the same arrays, scenario after scenario and in order of arrival.
 */
public class FutureRequests {
	
	private static final GeographicCalculator CALCULATOR = new GeographicCalculator();
	
	private final double created_at;
	
	private final List<CustomerNode> requests = new ArrayList<CustomerNode>();
	
	/** Position of the first request of each scenario, and at the end the total number of requests */
	private final List<Integer> scenario_starts = new ArrayList<Integer>(List.of(0));
	
	/** Times of the depot and the requests known when the scenarios were created: they are the same in all the simulations */
	private final Map<Integer,TimesToRequests> known_times = new HashMap<Integer,TimesToRequests>();
	
	/**
	 * Samples the scenarios. Their numbers, which are also their seeds, are not used by the rollout or by the potential of
	 * the real decision: a simulated policy would otherwise know the future in which it is evaluated.
	 * 
	 * @param data
	 * @param elapsed_time
	 */
	public FutureRequests(DataHandler data, double elapsed_time) throws IOException {
		this.created_at = elapsed_time;
		int last_used = Math.max(GlobalParameters.ROLLOUT_NUMBER_SCENARIOS, GlobalParameters.POTENTIAL_NUMBER_SCENARIOS);
		for(int i = 1; i <= GlobalParameters.POTENTIAL_NUMBER_SCENARIOS; i++) {
			new MainGenerator(data, elapsed_time, last_used + i);
			addScenario(new DataHandler(data.getData_file(), last_used + i).ondemand_nodes);
		}
	}
	
	/**
	 * @param scenario_requests the requests of each scenario, in order of arrival
	 * @param elapsed_time only the requests after this time are kept
	 */
	FutureRequests(List<List<CustomerNode>> scenario_requests, double elapsed_time) {
		this.created_at = elapsed_time;
		for(List<CustomerNode> scenario : scenario_requests) {
			addScenario(scenario);
		}
	}
	
	private void addScenario(List<CustomerNode> scenario) {
		for(CustomerNode request : scenario) {
			if(request.tw_a > created_at) {
				requests.add(request);
			}
		}
		scenario_starts.add(requests.size());
	}
	
	public int getNumberScenarios() {
		return scenario_starts.size()-1;
	}
	
	/**
	 * @param nodes the depot and the requests of one simulation, by number
	 */
	public Simulation createSimulation(Node[] nodes) {
		return new Simulation(nodes);
	}
	
	/** The same times and limits as the driving arcs of {@link DataHandler} */
	private static double computeTime(Node tail, Node head, boolean to_depot) {
		double time = (60 * CALCULATOR.calc(tail.coor_x, tail.coor_y, head.coor_x, head.coor_y)) / GlobalParameters.DRIVING_SPEED;
		if(to_depot) {
			return tail.tw_a + time <= head.tw_b ? time : Double.POSITIVE_INFINITY;
		}
		time += GlobalParameters.PARKING_TIME_MIN;
		return tail.tw_a + tail.service + time <= head.tw_b ? time : Double.POSITIVE_INFINITY;
	}
	
	/** Driving times between one location and every future request, in both directions */
	private class TimesToRequests {
		
		private final double[] from_location = new double[requests.size()];
		private final double[] to_location = new double[requests.size()];
		
		private TimesToRequests(Node location) {
			for(int k = 0; k < from_location.length; k++) {
				from_location[k] = computeTime(location, requests.get(k), false);
				to_location[k] = computeTime(requests.get(k), location, location.id == 0);
			}
		}
	}
	
	/**
	 * Potential of the routes of one simulation
	 */
	public class Simulation {
		
		private final Node[] nodes;
		private final Map<Integer,TimesToRequests> simulated_times = new HashMap<Integer,TimesToRequests>();
		
		/** Arrival time used to choose the trips a request can join: zero if the arrival times are not respected */
		private final double[] arrivals = new double[requests.size()];
		private final double[] services = new double[requests.size()];
		private final double[] new_trips = new double[requests.size()];
		private final double[] costs = new double[requests.size()];
		
		private Simulation(Node[] nodes) {
			this.nodes = nodes;
			TimesToRequests depot = getTimes(0);
			for(int k = 0; k < arrivals.length; k++) {
				arrivals[k] = requests.get(k).tw_a;
				services[k] = requests.get(k).service;
				double new_trip = depot.from_location[k] + services[k] + depot.to_location[k];
				new_trips[k] = arrivals[k] + new_trip <= GlobalParameters.ROUTE_DURATION_LIMIT ? new_trip : Double.POSITIVE_INFINITY;
			}
		}
		
		private TimesToRequests getTimes(int node) {
			boolean is_known = nodes[node].tw_a <= created_at;
			return (is_known ? known_times : simulated_times).computeIfAbsent(node, id -> new TimesToRequests(nodes[id]));
		}
		
		/**
		 * @param potential
		 * @param current_time only the requests that arrive later are counted
		 * @return the requests that fit in the route, added over all the scenarios
		 */
		public int countInsertions(RoutePotential potential, double current_time) {
			
			int number_trips = potential.getNumberTrips();
			double[][] from_tail = new double[number_trips][];
			double[][] to_head = new double[number_trips][];
			double[] removed = new double[number_trips];
			double[] departures = new double[number_trips];
			for(int i = 0; i < number_trips; i++) {
				int tail = potential.getTrip(i)[0];
				int head = potential.getTrip(i)[1];
				from_tail[i] = getTimes(tail).from_location;
				to_head[i] = getTimes(head).to_location;
				removed[i] = tail == head ? Double.POSITIVE_INFINITY : computeTime(nodes[tail], nodes[head], head == 0);
				departures[i] = removed[i] < Double.POSITIVE_INFINITY ? potential.getDeparture(i) : Double.NEGATIVE_INFINITY;
			}
			
			int inserted = 0;
			for(int scenario = 0; scenario < getNumberScenarios(); scenario++) {
				int number_costs = 0;
				for(int k = scenario_starts.get(scenario+1)-1; k >= scenario_starts.get(scenario) && requests.get(k).tw_a > current_time; k--) {
					double best = new_trips[k];
					for(int i = 0; i < number_trips; i++) {
						if(departures[i] >= arrivals[k]) {
							best = Math.min(best, from_tail[i][k] + services[k] + to_head[i][k] - removed[i]);
						}
					}
					if(best < potential.getTimeLeft()) {
						costs[number_costs++] = best;
					}
				}
				inserted += RoutePotential.countCheapest(costs, number_costs, potential.getTimeLeft());
			}
			return inserted;
		}
	}
	
}
