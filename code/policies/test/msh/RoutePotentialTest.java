package msh;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;

import core.JVRAEnv;
import core.Route;
import core.RouteAttribute;
import dataStructures.Arc;
import dataStructures.CustomerNode;
import parameters.GlobalParametersReader;

/**
 * Hand tests of {@link RoutePotential}. Coordinates in km, so 1 km takes 3 minutes driving.
 * Every service takes 20 minutes and parking takes 5. The day has 420 minutes.
 * 
 * The route goes from the depot (0,0) to A (10,0), B (10,10) and back.
 * Its stops are completed 55, 110 and 152.43 minutes after leaving. A request at (5,0) adds:
 * 25 minutes between the depot and A, 43.54 between A and B, 31.12 between B and the depot, and 55 in a new trip.
 */
public class RoutePotentialTest {

	private static final double ROUTE = 152.43;
	private static final double PASSED_A = 55;
	private static final double PASSED_B = 110;
	private static int failures = 0;
	private static int checks = 0;

	public static void main(String[] args) {
		GlobalParametersReader.initialize(args[0]);
		onlyThePartAhead();
		endedRoute();
		onlyDrivingArcs();
		cheapestFirst();
		arrivalTimes();
		System.out.println((checks-failures)+" of "+checks+" checks passed");
		System.exit(failures == 0 ? 0 : 1);
	}

	private static void onlyThePartAhead() {
		check("28 min left, route not started", 1, count(route(28), startOf(28), at(5, 0)));
		check("24 min left, route not started", 0, count(route(24), startOf(24), at(5, 0)));
		check("28 min left, A already visited", 0, count(actual(route(28), PASSED_A), startOf(28)+PASSED_A, at(5, 0)));
		check("32 min left, A already visited", 1, count(actual(route(32), PASSED_A), startOf(32)+PASSED_A, at(5, 0)));
		check("32 min left, last trip to the depot", 1, count(actual(route(32), PASSED_B), startOf(32)+PASSED_B, at(5, 0)));
		check("30 min left, last trip to the depot", 0, count(actual(route(30), PASSED_B), startOf(30)+PASSED_B, at(5, 0)));
	}

	private static void endedRoute() {
		check("54 min left since the return", 0, count(actual(route(54), ROUTE), 366, at(5, 0)));
		check("56 min left since the return", 1, count(actual(route(56), ROUTE), 364, at(5, 0)));
		check("returned long ago, now 54 min left", 0, count(actual(route(200), ROUTE), 366, at(5, 0)));
		check("returned long ago, now 56 min left", 1, count(actual(route(200), ROUTE), 364, at(5, 0)));
	}

	/** The worker parks at A and walks to (10,2). A request at (10,1) adds 28.15 minutes driving */
	private static void onlyDrivingArcs() {
		int[] stops = {0, 1, 3, 1, 0};
		int[] parking = {-1, -1, 1, -1, -1};
		check("27 min left, request next to a walk", 0, count(build(stops, parking, new double[]{243, 298, 348, 363, 393}), 243, at(10, 1)));
		check("29 min left, request next to a walk", 1, count(build(stops, parking, new double[]{241, 296, 346, 361, 391}), 241, at(10, 1)));
	}

	private static void cheapestFirst() {
		check("no requests", 0, count(route(200), startOf(200)));
		check("27 min left, 28.5 and 25 min", 1, count(route(27), startOf(27), at(5, 2.5), at(5, 0)));
		check("51 min left, twice 25 min", 2, count(route(51), startOf(51), at(5, 0), at(5, 0)));
		check("49 min left, twice 25 min", 1, count(route(49), startOf(49), at(5, 0), at(5, 0)));
	}

	/** With 28 minutes left, the route starts at minute 239.57 */
	private static void arrivalTimes() {
		check("arrives before the start", 1, count(route(28), 0, at(5, 0, 239)));
		check("arrives after the start", 0, count(route(28), 0, at(5, 0, 240)));
		check("arrives after the start, arrival times ignored", 1, count(false, route(28), 0, at(5, 0, 240)));
		check("arrives after leaving A, 32 min left", 1, count(route(32), 0, at(5, 0, startOf(32)+56)));
		check("arrives before leaving B", 1, count(route(32), 0, at(5, 0, startOf(32)+109)));
		check("arrives after leaving B", 0, count(route(32), 0, at(5, 0, startOf(32)+111)));
		check("new trip, no charge for waiting", 1, count(route(80), 0, at(5, 0, 364)));
		check("new trip would end after the day", 0, count(route(80), 0, at(5, 0, 366)));
		check("two new trips, no charge for waiting", 2, count(route(120), 0, at(5, 0, 360), at(5, 0, 300.1)));
	}

	private static double startOf(double time_left) {
		return 420-time_left-ROUTE;
	}

	private static Route route(double time_left) {
		double start = startOf(time_left);
		return build(new int[]{0, 1, 2, 0}, new int[]{-1, -1, -1, -1}, new double[]{start, start+PASSED_A, start+PASSED_B, start+ROUTE});
	}

	private static Route build(int[] stops, int[] parking, double[] times) {
		Route r = JVRAEnv.getRouteFactory().buildRoute();
		ArrayList<Integer> stop_list = new ArrayList<Integer>();
		ArrayList<Integer> parking_list = new ArrayList<Integer>();
		ArrayList<Double> time_list = new ArrayList<Double>();
		for(int i = 0; i < stops.length; i++) {
			stop_list.add(stops[i]);
			parking_list.add(parking[i]);
			time_list.add(times[i]);
		}
		r.setAttribute(RouteAttribute.STOPS, stop_list);
		r.setAttribute(RouteAttribute.PARKING_SPOTS, parking_list);
		r.setAttribute(RouteAttribute.ARRIVAL_TIMES, time_list);
		return r;
	}

	/** The worker is available this number of minutes after leaving */
	@SuppressWarnings("unchecked")
	private static Route actual(Route r, double minutes) {
		double start = ((List<Double>) r.getAttribute(RouteAttribute.ARRIVAL_TIMES)).get(0);
		r.setAttribute(RouteAttribute.ACTUAL_TIME, start+minutes);
		return r;
	}

	private static double[] at(double x, double y) {
		return at(x, y, 0);
	}

	private static double[] at(double x, double y, double arrival) {
		return new double[]{x, y, arrival};
	}

	/** @param requests x, y and arrival time of each one */
	private static int count(Route r, double current_time, double[]... requests) {
		return count(true, r, current_time, requests);
	}

	private static int count(boolean respect_arrivals, Route r, double current_time, double[]... requests) {
		double[][] known = {{0, 0}, {10, 0}, {10, 10}, {10, 2}};
		ArrayList<CustomerNode> nodes = new ArrayList<CustomerNode>();
		for(int i = 0; i < known.length; i++) {
			nodes.add(new CustomerNode(i, known[i][0], known[i][1], 0, 420, i == 0 ? 0 : 20, "", 1, 0, 0));
		}
		ArrayList<CustomerNode> future = new ArrayList<CustomerNode>();
		for(double[] q : requests) {
			future.add(new CustomerNode(nodes.size(), q[0], q[1], q[2], 420, 20, "", 1, 0, 0));
			nodes.add(future.get(future.size()-1));
		}
		HashMap<String,Arc> arcs = new HashMap<String,Arc>();
		for(CustomerNode tail : nodes) {
			for(CustomerNode head : nodes) {
				if(tail != head) {
					double km = Math.hypot(tail.coor_x-head.coor_x, tail.coor_y-head.coor_y);
					arcs.put(tail.id+"-"+head.id, new Arc(tail, head, km, km, 3*km+(head.id == 0 ? 0 : 5), 1));
				}
			}
		}
		return new RoutePotential(r, current_time).countInsertions(future, arcs, respect_arrivals);
	}

	private static void check(String name, int expected, int found) {
		checks++;
		if(expected != found) {
			failures++;
			System.out.println("FAILED  "+name+": expected "+expected+", found "+found);
		}
	}

}
