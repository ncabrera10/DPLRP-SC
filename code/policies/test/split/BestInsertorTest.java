package split;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import core.ArrayDistanceMatrix;
import core.JVRAEnv;
import core.Route;
import core.RouteAttribute;
import core.RoutePool;
import core.VRPSolution;
import parameters.GlobalParametersReader;

/**
 * Hand tests of {@link BestInsertor}. Coordinates in km, so 1 km takes 3 minutes driving and 15 minutes walking.
 * Every service takes 20 minutes unless stated, and parking takes 5.
 * 
 * Nodes: 0 depot, 1 and 2 parking stops A and B, 3 and 4 requests served on foot, 9 new request.
 */
public class BestInsertorTest {

	private static final int NEW = 9;
	private static final double DRIVE = 3;
	private static final double WALK = 15;
	private static final double PARKING = 5;
	private static final double TOLERANCE = 0.01;
	private static int failures = 0;
	private static int checks = 0;

	private double[][] nodes = new double[10][];
	private double[] services = new double[10];
	private double start_time = 0;
	private double start_walk = 0;
	private boolean start_walk_done = false;
	private boolean start_listed = true;
	private int[] stops;
	private int[] parking;
	private double[] times;
	private Route drive;
	private Route walk;

	private BestInsertorTest() {
		Arrays.fill(services, 20);
		services[0] = 0;
		at(0, 0, 0).at(1, 10, 0).at(2, 13, 0).at(3, 11, 0).at(4, 11, 1);
	}

	public static void main(String[] args) {
		GlobalParametersReader.initialize(args[0]);
		shorterOption();
		shortestOfTwoWalks();
		joinExistingWalk();
		limits();
		currentStop();
		workerWalking();
		visitHistory();
		noInsertion();
		poolKeepsBoth();
		firstRequestOfIdleWorker();
		visitingOrder();
		System.out.println((checks-failures)+" of "+checks+" checks passed");
		System.exit(failures == 0 ? 0 : 1);
	}

	private static BestInsertorTest onlyStopA() {
		return new BestInsertorTest().route(new int[]{0,1,0}, new int[]{-1,-1,-1});
	}

	/** The worker walks from A to 3, 4 and back: 51.2 minutes walking and 40 of service, 3.41 km */
	private static BestInsertorTest walkFromA() {
		return new BestInsertorTest().route(new int[]{0,1,3,4,1,0}, new int[]{-1,-1,1,1,-1,-1});
	}

	private static void shorterOption() {
		BestInsertorTest t = onlyStopA().at(NEW, 10, 0.1).insert();
		t.drives("walk shorter", 25.30, "(0-9);(9-1);(1-0);");
		t.walks("walk shorter", 23, "(0-1);(1_9);(9_1);(1-0);");
		t = onlyStopA().at(NEW, 10, 1).insert();
		t.drives("drive shorter", 28.15, "(0-9);(9-1);(1-0);");
		t.walks("drive shorter", 50, "(0-1);(1_9);(9_1);(1-0);");
	}

	private static void shortestOfTwoWalks() {
		BestInsertorTest t = new BestInsertorTest().route(new int[]{0,1,2,0}, new int[]{-1,-1,-1,-1});
		t.at(NEW, 11, 0).insert().walks("closer to A", 50, "(0-1);(1_9);(9_1);(1-2);(2-0);");
		t.at(NEW, 12, 0).insert().walks("closer to B", 50, "(0-1);(1-2);(2_9);(9_2);(2-0);");
	}

	private static void joinExistingWalk() {
		walkFromA().at(NEW, 10.5, 0).insert().walks("start of walk", 20, "(0-1);(1_9);(9_3);(3_4);(4_1);(1-0);");
		walkFromA().at(NEW, 11, 0.5).insert().walks("middle of walk", 20, "(0-1);(1_3);(3_9);(9_4);(4_1);(1-0);");
		walkFromA().at(NEW, 10.5, 0.5).insert().walks("end of walk", 20, "(0-1);(1_3);(3_4);(4_9);(9_1);(1-0);");
	}

	private static void limits() {
		String joined = "(0-1);(1_3);(3_9);(9_4);(4_1);(1-0);";
		walkFromA().at(NEW, 11, 0.5).service(NEW, 28.7).insert().walks("walk of 119.9 min", 28.7, joined);
		walkFromA().at(NEW, 11, 0.5).service(NEW, 28.9).insert().walks("walk of 120.1 min", 0, null);
		String single = "(0-1);(1_9);(9_1);(1-0);";
		onlyStopA().at(NEW, 12.49, 0).insert().walks("arc of 2.49 km", 94.7, single);
		onlyStopA().at(NEW, 12.51, 0).insert().walks("arc of 2.51 km", 0, null);
		onlyStopA().alreadyWalked(0.01).at(NEW, 12.49, 0).insert().walks("4.99 km in the day", 94.7, single);
		onlyStopA().alreadyWalked(0.03).at(NEW, 12.49, 0).insert().walks("5.01 km in the day", 0, null);
		onlyStopA().startingAt(284.9).at(NEW, 10, 1).insert().walks("walk, day of 419.9 min", 50, single);
		onlyStopA().startingAt(285.1).at(NEW, 10, 1).insert().walks("walk, day of 420.1 min", 0, null);
		onlyStopA().startingAt(306.8).at(NEW, 10, 1).insert().drives("drive, day of 419.95 min", 28.15, "(0-9);(9-1);(1-0);");
		onlyStopA().startingAt(306.9).at(NEW, 10, 1).insert().drives("drive, day of 420.05 min", 0, null);
	}

	private static void currentStop() {
		BestInsertorTest t = new BestInsertorTest().route(new int[]{1,0}, new int[]{-1,-1}).startingAt(55).at(NEW, 10, 1);
		t.insert().walks("start a walk at the current stop", 50, "(0_9);(9_1);(1-0);");
		t.start_walk_done = true;
		t.insert().walks("second walk at the current stop", 0, null);
		t.drives("drive after the walk", 28.15, "(0-9);(9-0);");
		t = new BestInsertorTest().route(new int[]{1,3,4,1,0}, new int[]{-1,1,1,-1,-1}).startingAt(55).at(NEW, 11, 0.5);
		t.insert().walks("walk not started yet", 20, "(0_3);(3_9);(9_4);(4_1);(1-0);");
	}

	private static void workerWalking() {
		BestInsertorTest t = walkFromA().at(NEW, 11, 0.5);
		t.start_walk_done = true;
		t.insertFrom(4).walks("walk in progress", 0, null);
		check("walk in progress: can still drive", t.drive != null);
		t = new BestInsertorTest().route(new int[]{0,1,3,4,1,2,0}, new int[]{-1,-1,1,1,-1,-1,-1}).at(NEW, 13, 0.5);
		t.start_walk_done = true;
		t.insertFrom(4).walks("later stop after the walk in progress", 35, "(0-2);(2_9);(9_2);(2-0);");
		t = walkFromA().service(NEW, 28.9).at(NEW, 10, 0.1);
		t.insert().walks("no second walk when the first is full", 0, null);
	}

	private static void visitHistory() {
		check("just parked", !BestInsertor.hasWalkedFrom(1, List.of(0,1), List.of(-1,-1)));
		check("returned from a walk", BestInsertor.hasWalkedFrom(1, List.of(0,1,3,4,1), List.of(-1,-1,1,1,-1)));
		check("parked again after a walk", !BestInsertor.hasWalkedFrom(2, List.of(0,1,3,4,1,2), List.of(-1,-1,1,1,-1,-1)));
		check("not left yet", !BestInsertor.hasWalkedFrom(0, List.of(0), List.of(-1)));
	}

	private static void noInsertion() {
		BestInsertorTest t = onlyStopA().startingAt(330).at(NEW, 10, 1).insert();
		t.drives("full day", 0, null);
		t.walks("full day", 0, null);
		t = onlyStopA().at(NEW, 10, 1).insertFrom(2);
		t.drives("route has ended", 0, null);
		t.walks("route has ended", 0, null);
	}

	private static void poolKeepsBoth() {
		BestInsertorTest t = onlyStopA().at(NEW, 10, 1).insert();
		RoutePool pool = new RoutePool();
		pool.add(t.drive);
		pool.add(t.walk);
		check("the pool keeps both routes", pool.size() == 2);
	}

	/** The distance recorded in the route of an idle worker must leave room for a later insertion on foot */
	private static void firstRequestOfIdleWorker() {
		for(double walked : new double[]{0, 4}) {
			BestInsertorTest t = onlyStopA();
			ArrayDistanceMatrix driving = new ArrayDistanceMatrix(new double[][]{{0, 30}, {30, 0}});
			ArrayList<Integer> requests = new ArrayList<Integer>(List.of(1));
			InsertorConditionalIdle idle = new InsertorConditionalIdle(driving, driving, driving, 420, 5-walked, listOf(t.services), requests, 0, 0, 5);
			Route r = ((VRPSolution) idle.insert(null)).getRoutes().get(0);
			check("idle worker that has walked "+walked+" km", Math.abs((double) r.getAttribute(RouteAttribute.DISTANCE) - walked) < TOLERANCE);
			t.at(NEW, 10, 1).alreadyWalked((double) r.getAttribute(RouteAttribute.DISTANCE)).insert();
			t.walks("after an idle start with "+walked+" km", 50, walked == 0 ? "(0-1);(1_9);(9_1);(1-0);" : null);
		}
	}

	private static void visitingOrder() {
		BestInsertorTest t = new BestInsertorTest().route(new int[]{0,1,2,0}, new int[]{-1,-1,-1,-1});
		t.at(NEW, 5, 0).insert();
		t.lists("before A", t.drive, 0, 9, 1, 2, 0);
		t.at(NEW, 11, 0).insert();
		t.lists("between A and B", t.drive, 0, 1, 9, 2, 0);
		t.lists("walk from A", t.walk, 0, 1, 9, 2, 0);
		t.at(NEW, 14, 0).insert();
		t.lists("walk from B", t.walk, 0, 1, 2, 9, 0);
		t = walkFromA().at(NEW, 11, 0.5).insert();
		t.lists("middle of a walk", t.walk, 0, 1, 3, 9, 4, 0);
		t = new BestInsertorTest().route(new int[]{0,1,3,4,1,2,0}, new int[]{-1,-1,1,1,-1,-1,-1}).at(NEW, 11.5, 0).insert();
		t.lists("drive after a walk", t.drive, 0, 1, 3, 4, 9, 2, 0);
		t = new BestInsertorTest().route(new int[]{1,2,0}, new int[]{-1,-1,-1}).startingAt(55).startNotListed().at(NEW, 11.5, 0).insert();
		t.lists("start location not in the list", t.drive, 0, 9, 2, 0);
	}

	private void lists(String name, Route r, Integer... requests) {
		check("order, "+name+": "+(r == null ? "no route" : r.getRoute()), r != null && r.getRoute().equals(List.of(requests)));
	}

	private BestInsertorTest startNotListed() {
		start_listed = false;
		return this;
	}

	private BestInsertorTest at(int node, double x, double y) {
		nodes[node] = new double[]{x, y};
		return this;
	}

	private BestInsertorTest service(int node, double minutes) {
		services[node] = minutes;
		return this;
	}

	private BestInsertorTest route(int[] stops, int[] parking) {
		this.stops = stops;
		this.parking = parking;
		return this;
	}

	private BestInsertorTest startingAt(double time) {
		start_time = time;
		return this;
	}

	private BestInsertorTest alreadyWalked(double km) {
		start_walk = km;
		return this;
	}

	private BestInsertorTest insert() {
		return insertFrom(0);
	}

	/** Inserts the new request when the worker can leave the stop in this position */
	private BestInsertorTest insertFrom(int position) {
		times = new double[stops.length];
		double[] walked = new double[stops.length];
		times[0] = start_time;
		walked[0] = start_walk;
		for(int i = 1; i < stops.length; i++) {
			boolean on_foot = parking[i-1] != -1 || parking[i] != -1;
			boolean returns = parking[i-1] != -1 && parking[i] == -1;
			double km = km(stops[i-1], stops[i]);
			times[i] = times[i-1] + (on_foot ? km*WALK : km*DRIVE + (stops[i] == 0 ? 0 : PARKING)) + (returns ? 0 : services[stops[i]]);
			walked[i] = walked[i-1] + (on_foot ? km : 0);
		}
		int last = stops.length-1;
		Route r = JVRAEnv.getRouteFactory().buildRoute();
		r.add(0);
		for(int i = 0; i < stops.length; i++) {
			if(stops[i] != 0 && !r.contains(stops[i]) && (i > 0 || start_listed)) {
				r.add(stops[i]);
			}
		}
		r.add(0);
		r.setAttribute(RouteAttribute.STOPS, listOf(stops));
		r.setAttribute(RouteAttribute.PARKING_SPOTS, listOf(parking));
		r.setAttribute(RouteAttribute.ARRIVAL_TIMES, listOf(times));
		r.setAttribute(RouteAttribute.DURATION, times[last]);
		r.setAttribute(RouteAttribute.DISTANCE, walked[last]);
		r.setAttribute(RouteAttribute.COST, 0.0);
		r.setAttribute(RouteAttribute.SERVICE_TIME, 0.0);
		BestInsertor insertor = new BestInsertor(matrix(1, false), matrix(DRIVE, false), matrix(1, true), matrix(WALK, true), times[position], walked[position], listOf(services), NEW, 0, stops[position], 5, start_walk_done);
		drive = null;
		walk = null;
		for(Route found : ((VRPSolution) insertor.insert(r)).getRoutes()) {
			recalculate(found);
			if(found.getAttribute(RouteAttribute.CREATED_BY).equals(BestInsertor.CREATED_BY_WALK)) {
				walk = found;
			}else {
				drive = found;
			}
		}
		return this;
	}

	/** Checks the duration and the walking distance of a route by following its arcs */
	private void recalculate(Route r) {
		double time = (double) r.getAttribute(RouteAttribute.START_TIME);
		double walked = (double) r.getAttribute(RouteAttribute.START_WALK_DISTANCE);
		int start = (int) r.getAttribute(RouteAttribute.START_NODE);
		int spot = -1;
		boolean first = true;
		for(String arc : ((String) r.getAttribute(RouteAttribute.CHAIN_FORMAT)).split(";")) {
			boolean on_foot = arc.contains("_");
			String[] ends = arc.replace("(", "").replace(")", "").split("[-_]");
			int tail = first ? start : Integer.parseInt(ends[0]);
			int head = Integer.parseInt(ends[1]);
			first = false;
			double km = km(tail, head);
			if(on_foot) {
				spot = spot == -1 ? tail : spot;
				time += km*WALK + (head == spot ? 0 : services[head]);
				walked += km;
				spot = head == spot ? -1 : spot;
			}else {
				time += km*DRIVE + (head == 0 ? 0 : PARKING + services[head]);
			}
		}
		check("duration follows the arcs "+r.getAttribute(RouteAttribute.CHAIN_FORMAT), Math.abs(time - (double) r.getAttribute(RouteAttribute.DURATION)) < TOLERANCE);
		check("walking distance follows the arcs "+r.getAttribute(RouteAttribute.CHAIN_FORMAT), Math.abs(walked - (double) r.getAttribute(RouteAttribute.DISTANCE)) < TOLERANCE);
	}

	private double km(int i, int j) {
		return Math.hypot(nodes[i][0]-nodes[j][0], nodes[i][1]-nodes[j][1]);
	}

	private ArrayDistanceMatrix matrix(double factor, boolean on_foot) {
		int n = stops.length+1;
		double[][] values = new double[n][n];
		for(int i = 0; i < n; i++) {
			for(int j = 0; j < n; j++) {
				double km = km(i < n-1 ? stops[i] : NEW, j < n-1 ? stops[j] : NEW);
				values[i][j] = on_foot && km > 2.5 ? Double.POSITIVE_INFINITY : km*factor;
			}
		}
		return new ArrayDistanceMatrix(values);
	}

	private String chain(int option) {
		return (String) (option == 0 ? drive : walk).getAttribute(RouteAttribute.CHAIN_FORMAT);
	}

	private void drives(String name, double added_time, String chain) {
		compare(name+" (drive)", drive, added_time, chain, 0);
	}

	private void walks(String name, double added_time, String chain) {
		compare(name+" (walk)", walk, added_time, chain, 1);
	}

	/** A null chain means that there must be no route */
	private void compare(String name, Route r, double added_time, String chain, int option) {
		if(chain == null) {
			check(name+": no route", r == null);
			return;
		}
		if(r == null) {
			check(name+": route missing", false);
			return;
		}
		double added = (double) r.getAttribute(RouteAttribute.DURATION) - times[times.length-1];
		check(name+": "+chain(option)+" adds "+added, chain.equals(chain(option)) && Math.abs(added-added_time) < TOLERANCE);
	}

	private static void check(String name, boolean passed) {
		checks++;
		if(!passed) {
			failures++;
			System.out.println("FAILED  "+name);
		}
	}

	private static ArrayList<Integer> listOf(int[] values) {
		ArrayList<Integer> list = new ArrayList<Integer>();
		for(int value : values) {
			list.add(value);
		}
		return list;
	}

	private static ArrayList<Double> listOf(double[] values) {
		ArrayList<Double> list = new ArrayList<Double>();
		for(double value : values) {
			list.add(value);
		}
		return list;
	}

}
