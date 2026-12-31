package split;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

import core.ArrayDistanceMatrix;
import core.JVRAEnv;
import core.Route;
import core.RouteAttribute;
import core.Split;
import core.TSPSolution;
import core.VRPSolution;
import dataStructures.DataHandler;
import parameters.GlobalParameters;
import parameters.GlobalParametersReader;

/**
 * Tests of the three splits. Coordinates in km, so 1 km takes 3 minutes driving and 15 minutes walking. Parking takes 5 minutes.
 * The random tests compare the cost of every route (total time or distance driven) with the best one among all the ways to park and walk along the same sequence.
 */
public class SplitTest {

	private static final double PARKING = 5;
	private static final double DAY = 420;
	private static final double DAY_WALK = 5;
	private static final double WALK = 120;
	private static final double TOLERANCE = 0.001;
	private static final int RANDOM_TOURS = 1500;
	private static int failures = 0;
	private static int checks = 0;

	private final double[][] nodes;
	private final double[] services;
	private double best;
	private boolean best_by_time;

	private SplitTest(double[][] nodes, double[] services) {
		this.nodes = nodes;
		this.services = services;
	}

	public static void main(String[] args) throws Exception {
		GlobalParametersReader.initialize(args[0]);
		durationOfAWalk();
		DataHandler data = new DataHandler(args[1]);
		randomTours(data);
		System.out.println((checks-failures)+" of "+checks+" checks passed");
		System.exit(failures == 0 ? 0 : 1);
	}

	/** Tour: 0 depot, 1 at (10,0), 2 at (20,0), 3 at (21,0), 4 at (21,1). The walk 2-3-4-2 has 51.21 minutes walking */
	private static void durationOfAWalk() {
		check("119.9 min, parking at the first request", true, walk(68.6, 2, 2, 3));
		check("120.1 min, parking at the first request", false, walk(69.0, 2, 2, 3));
		check("119.9 min, second walk from the same stop", true, walk(68.6, 3, 3, 3));
		check("120.1 min, second walk from the same stop", false, walk(69.0, 3, 3, 3));
	}

	private static boolean walk(double on_foot, int l, int m, int p) {
		SplitTest t = new SplitTest(new double[][]{{0,0},{10,0},{20,0},{21,0},{21,1}}, new double[]{0, 40, 30, on_foot/2, on_foot/2});
		double service = on_foot + (p > m ? 30 : 0);
		return SubtourLimit.isRespected(tour(5), t.services(), l, m, p, 15*(2+Math.sqrt(2)), service);
	}

	private static TSPSolution tour(int size) {
		TSPSolution tour = new TSPSolution();
		for(int i = 0; i < size; i++) {
			tour.add(i);
		}
		return tour;
	}

	private static void randomTours(DataHandler data) {
		Random random = new Random(1);
		int[] on_foot = new int[1];
		for(int k = 0; k < RANDOM_TOURS; k++) {
			int size = 3 + random.nextInt(5);
			double[][] nodes = new double[size][2];
			double[] services = new double[size];
			double from_depot = 6*random.nextDouble();
			double spread = 1 + 4*random.nextDouble();
			for(int i = 1; i < size; i++) {
				nodes[i] = new double[]{from_depot + spread*random.nextDouble(), spread*random.nextDouble()};
				services[i] = 10 + 40*random.nextDouble();
			}
			SplitTest t = new SplitTest(nodes, services);
			data.setService_times(t.services());
			ArrayList<Integer> ids = new ArrayList<Integer>();
			for(int i = 0; i < size; i++) {
				ids.add(i);
			}
			t.compare("SplitPLRP "+k, new SplitPLRP(t.matrix(1), t.matrix(3), t.matrix(1), t.matrix(15), data), true, on_foot);
			t.compare("SplitPLRPAll "+k, new SplitPLRPAll(t.matrix(1), t.matrix(3), t.matrix(1), t.matrix(15), data), true, on_foot);
			t.compare("SplitConditional "+k, new SplitConditional(t.matrix(1), t.matrix(3), t.matrix(1), t.matrix(15), DAY, DAY_WALK, t.services(), ids, 0, 0, 1), true, on_foot);
		}
		System.out.println("Random routes with a walk: "+on_foot[0]);
	}

	private void compare(String name, Split split, boolean minimize_time, int[] on_foot) {
		TSPSolution tour = tour(nodes.length);
		tour.add(0);
		VRPSolution solution = (VRPSolution) split.split(tour);
		int longest = 0;
		for(Route route : solution.getRoutes()) {
			List<Integer> sequence = new ArrayList<Integer>(route.getRoute());
			longest = Math.max(longest, sequence.size()-2);
			if((double) route.getAttribute(RouteAttribute.DISTANCE) > 0) {
				on_foot[0]++;
			}
			check(name+" "+sequence, bestCost(sequence, minimize_time), (double) route.getAttribute(RouteAttribute.COST));
		}
		List<Integer> all = new ArrayList<Integer>();
		for(int i = 0; i < nodes.length; i++) {
			all.add(i);
		}
		all.add(0);
		if(bestCost(all, minimize_time) < Double.POSITIVE_INFINITY) {
			check(name+" uses one route", nodes.length-1, longest);
		}
	}

	/** 
	 * Lowest cost of visiting the sequence, over all the parking stops and walks that respect the limits. 
	 * The split always drives to the request of a route with one request, 
	 * and does not end a route by driving back to a request already served on foot.
	 */
	private double bestCost(List<Integer> sequence, boolean minimize_time) {
		if(sequence.size() == 3) {
			double distance = 2*distance(0, sequence.get(1));
			return minimize_time ? 3*distance + PARKING + services[sequence.get(1)] : distance;
		}
		best = Double.POSITIVE_INFINITY;
		best_by_time = minimize_time;
		extend(sequence, 0, 1, 0, 0, 0);
		return best;
	}

	private void extend(List<Integer> s, int parked, int next, double distance, double time, double walked) {
		if(time > DAY || walked > DAY_WALK) {
			return;
		}
		if(next == s.size()-1) {
			double back = distance(s.get(parked), 0);
			if(time + 3*back <= DAY) {
				best = Math.min(best, best_by_time ? time + 3*back : distance + back);
			}
			return;
		}
		for(int end = next+1; end < s.size(); end++) {
			for(int stop = parked; stop < end; stop++) {
				if(end == s.size()-1 && stop != parked && stop < next) {
					continue;
				}
				double drive = distance(s.get(parked), s.get(stop));
				double park = stop == parked ? 0 : PARKING;
				double walk = 0;
				double service = 0;
				double since_vehicle = 0;
				boolean feasible = true;
				int previous = s.get(stop);
				for(int i = next; i < end; i++) {
					int node = s.get(i);
					double arc = distance(previous, node);
					walk += arc;
					since_vehicle += 15*arc;
					service += services[node];
					if(i == stop) {
						feasible &= since_vehicle <= WALK;
						since_vehicle = 0;
					}else {
						since_vehicle += services[node];
					}
					previous = node;
				}
				walk += distance(previous, s.get(stop));
				since_vehicle += 15*distance(previous, s.get(stop));
				if(feasible && since_vehicle <= WALK) {
					extend(s, stop, end, distance+drive, time+3*drive+park+15*walk+service, walked+walk);
				}
			}
		}
	}

	private double distance(int i, int j) {
		return Math.hypot(nodes[i][0]-nodes[j][0], nodes[i][1]-nodes[j][1]);
	}

	private ArrayList<Double> services() {
		ArrayList<Double> list = new ArrayList<Double>();
		Arrays.stream(services).forEach(list::add);
		return list;
	}

	private ArrayDistanceMatrix matrix(double factor) {
		double[][] matrix = new double[nodes.length][nodes.length];
		for(int i = 0; i < nodes.length; i++) {
			for(int j = 0; j < nodes.length; j++) {
				matrix[i][j] = factor*distance(i, j);
			}
		}
		return new ArrayDistanceMatrix(matrix);
	}

	private static void check(String name, Object expected, Object actual) {
		checks++;
		boolean equal = expected instanceof Boolean ? expected.equals(actual) 
				: Math.abs(((Number) expected).doubleValue()-((Number) actual).doubleValue()) < TOLERANCE;
		if(!equal) {
			failures++;
			if(failures <= 15) {
				System.out.println("FAILED "+name+": expected "+expected+", got "+actual);
			}
		}
	}
}
