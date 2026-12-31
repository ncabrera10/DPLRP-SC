package columnGeneration;

import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.Hashtable;
import java.util.Locale;
import java.util.Map;
import java.util.Random;

import com.gurobi.gurobi.GRB;
import com.gurobi.gurobi.GRBEnv;
import com.gurobi.gurobi.GRBLinExpr;
import com.gurobi.gurobi.GRBModel;
import com.gurobi.gurobi.GRBVar;

import branchAndPriceAndCut.BPCSolver;
import branchAndPriceAndCut.BranchAndPrice;
import dataStructures.CustomerNode;
import dataStructures.DataHandler;
import dataStructures.GraphManager;
import dataStructures.Node;
import parameters.GlobalParameters;
import parameters.GlobalParametersReader;
import pricingProblem.PricingProblem_Handler;

/**
 * Compares the bound with a brute-force search on small random instances with walking.
 * "pricing": the best route of the pricing, for random duals, against all the routes.
 * "bound": the value of the column generation against a linear program with all the routes.
 * "integer": the value of the branch and price against an integer program with all the routes.
 * Usage: BoundTest configuration (pricing|bound|integer) first_seed number [REQUESTS=number] [OPTION=value ...]
 */
public class BoundTest {

	private static int NUMBER_REQUESTS = 6;
	private static final double TOLERANCE = 1e-3; // The pricing prunes with a tolerance of 1e-4, more than once

	/** Best brute-force route for each set of requests (as bits). The value of a route only depends on its set. */
	private static Map<Integer, String> routes;
	private static boolean integer, weights;
	private static int with_wait, with_two_walks, best_with_walk, with_branching, below_relaxation;

	public static void main(String[] args) throws Exception {
		GlobalParametersReader.initialize(args[0]);
		boolean whole_bound = !args[1].equals("pricing");
		integer = args[1].equals("integer");
		int first = Integer.parseInt(args[2]);
		int number = Integer.parseInt(args[3]);
		for(int i = 4; i < args.length; i++) {
			String[] option = args[i].split("=");
			if(option[0].equals("WEIGHTS")) {
				weights = Boolean.parseBoolean(option[1]);
				continue;
			}
			if(option[0].equals("REQUESTS")) {
				NUMBER_REQUESTS = Integer.parseInt(option[1]);
				continue;
			}
			GlobalParameters.class.getField(option[0]).setBoolean(null, Boolean.parseBoolean(option[1]));
		}
		int failed = 0;
		for(int seed = first; seed < first + number; seed++) {
			Random random = new Random(1000003L * seed);
			createInstance(seed, random);
			routes = new HashMap<Integer, String>();
			search(0, 0, 0, 0, -1, false, 0, "", false, false);
			String error = whole_bound ? compareBound(random) : comparePricing(random);
			if(error != null) {
				failed++;
				if(failed <= 3) {
					System.out.println("  seed "+seed+": "+error);
				}
			}
		}
		System.out.println(args[1]+" seeds "+first+" to "+(first+number-1)+": "+(number-failed)+" of "+number+" pass"
				+" (best routes that need a walk: "+best_with_walk+", waiting on a walk: "+with_wait+", two walks from one stop: "+with_two_walks+")");
		if(integer) {
			System.out.println("  nodes by decision: "+BranchAndPrice.nodesByDecision+", instances with branching: "+with_branching+", exact value below the linear relaxation: "+below_relaxation);
		}
		System.exit(failed == 0 ? 0 : 1);
	}

	/** Requests in one or two small groups, so that walking is useful, with limits that are often tight. */
	private static void createInstance(int seed, Random random) throws IOException {
		GlobalParameters.ROUTE_DURATION_LIMIT = 10 * (10 + random.nextInt(15));
		GlobalParameters.BOUND_LOWER_TIME_PULSE = 10 * random.nextInt(10); // How far the bounds of the pricing go back
		GlobalParameters.SUBTOUR_TIME_LIMIT = 20 + random.nextInt(60);
		GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT = 0.3 + random.nextDouble();
		GlobalParameters.PARKING_TIME_MIN = 5 + 5 * random.nextInt(5);
		GlobalParameters.NUMBER_WORKERS = 1 + random.nextInt(2);
		String name = "Instance_"+seed+"_0_0_TEST_"+NUMBER_REQUESTS+"_2.txt";
		new File(GlobalParameters.INSTANCE_FOLDER).mkdirs();
		PrintWriter file = new PrintWriter(GlobalParameters.INSTANCE_FOLDER+name);
		file.println("id;longitude;latitude;request_node;service_time_min;cluster;type;arrival_time");
		file.println("1;16.40;48.20;0;0;0;Depot;0");
		double[][] groups = new double[2][2];
		for(double[] group : groups) {
			group[0] = 16.40 + 0.08 * (random.nextDouble() - 0.5);
			group[1] = 48.20 + 0.05 * (random.nextDouble() - 0.5);
		}
		for(int i = 0; i < NUMBER_REQUESTS; i++) {
			double[] group = groups[random.nextInt(2)];
			boolean scheduled = i < 2;
			file.println(String.format(Locale.US, "%d;%.7f;%.7f;0;%.2f;0;%s;%.2f", i + 2, group[0] + 0.004 * random.nextDouble(),
					group[1] + 0.003 * random.nextDouble(), 5 + 25 * random.nextDouble(), scheduled ? "Scheduled" : "OnDemand",
					scheduled ? 0 : 0.7 * GlobalParameters.ROUTE_DURATION_LIMIT * random.nextDouble()));
		}
		file.close();
		DataHandler.total_reward = 0;
		DataHandler.number_scheduled = 0;
		DataHandler.number_ondemand = 0;
		DataHandler.number_nodes = 0;
		new DataHandler(name);
		if(weights) {
			// Requests with different values, so that the exact value is more often below the linear relaxation
			DataHandler.total_reward = 0;
			for(CustomerNode node : GraphManager.customer_nodes) {
				if(node.type.equals("OnDemand")) {
					node.reward = 1 + random.nextInt(9);
					DataHandler.total_reward += node.reward;
				}
			}
		}
	}

	/**
	 * Tries every route. The worker is at a request (or at the depot, 0) with its service finished.
	 * @param time current time
	 * @param walked walking distance of the route
	 * @param walk duration of the current walk
	 * @param stop parking stop of the current walk, -1 if the worker is at the car
	 * @param used true if the worker already walked from this stop
	 */
	private static void search(int at, double time, double walked, double walk, int stop, boolean used, int served, String route, boolean waited, boolean twice) {
		if(stop == -1 && served != 0) {
			double end = time + minutes(at, 0, GlobalParameters.DRIVING_SPEED);
			if(end <= GlobalParameters.ROUTE_DURATION_LIMIT) {
				String complete = route+"("+at+"-"+GraphManager.end_depot.id+")"+(waited ? "w" : "")+(twice ? "t" : "");
				String known = routes.get(served);
				// Keeps the simplest route of each set: without waiting on a walk and with one walk per stop if possible
				if(known == null || complexity(complete) < complexity(known)) {
					routes.put(served, complete);
				}
			}
		}
		for(Node next : GraphManager.customer_nodes) {
			if((served & (1 << next.id)) != 0) {
				continue;
			}
			if(stop == -1) {
				double start = Math.max(next.tw_a, time + minutes(at, next.id, GlobalParameters.DRIVING_SPEED) + GlobalParameters.PARKING_TIME_MIN);
				if(start + next.service <= GlobalParameters.ROUTE_DURATION_LIMIT) {
					search(next.id, start + next.service, walked, 0, -1, false, served | (1 << next.id), route+"("+at+"-"+next.id+");", waited, twice);
				}
			}
			if(at != 0) {
				double km = kilometers(at, next.id);
				double arrival = time + minutes(at, next.id, GlobalParameters.WALKING_SPEED);
				double start = Math.max(next.tw_a, arrival);
				double duration = (stop == -1 ? 0 : walk) + (arrival - time) + next.service;
				if(km <= GlobalParameters.MAX_WD_B2P && walked + km <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT
						&& duration <= GlobalParameters.SUBTOUR_TIME_LIMIT && start + next.service <= GlobalParameters.ROUTE_DURATION_LIMIT) {
					search(next.id, start + next.service, walked + km, duration, stop == -1 ? at : stop, true, served | (1 << next.id),
							route+"("+at+"_"+next.id+");", waited || start > arrival, twice || (stop == -1 && used));
				}
			}
		}
		if(stop != -1) {
			double km = kilometers(at, stop);
			double back = minutes(at, stop, GlobalParameters.WALKING_SPEED);
			if(km <= GlobalParameters.MAX_WD_B2P && walked + km <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT && walk + back <= GlobalParameters.SUBTOUR_TIME_LIMIT) {
				search(stop, time + back, walked + km, 0, -1, true, served, route+"("+at+"_"+stop+");", waited, twice);
			}
		}
	}

	private static int complexity(String route) {
		return (route.contains("_") ? 1 : 0) + (route.contains("w") ? 2 : 0) + (route.contains("t") ? 2 : 0);
	}

	private static double kilometers(int from, int to) {
		Node a = GraphManager.nodes[from], b = GraphManager.nodes[to];
		return new util.GeographicCalculator().calc(a.coor_x, a.coor_y, b.coor_x, b.coor_y);
	}

	private static double minutes(int from, int to, double speed) {
		return 60 * kilometers(from, to) / speed;
	}

	private static String clean(String route) {
		return route.replaceAll("[wt]", "");
	}

	private static String comparePricing(Random random) throws Exception {
		CG.isForbidden = new int[NUMBER_REQUESTS + 2][NUMBER_REQUESTS + 2][2];
		Hashtable<Integer, Double> duals = new Hashtable<Integer, Double>();
		for(CustomerNode node : GraphManager.customer_nodes) {
			duals.put(node.id, node.type.equals("Scheduled") ? 2 * random.nextDouble() - 0.3 : -1.3 * random.nextDouble());
		}
		Master.setDuals_serveCustomersConstr(duals);
		Master.setDuals_maximumWorkConstr(-0.5 * random.nextDouble());
		Field cuts = Master.class.getDeclaredField("duals_subset");
		cuts.setAccessible(true);
		cuts.set(null, new Hashtable<Integer, Double>());

		double best = 0;
		String best_route = null;
		for(Map.Entry<Integer, String> entry : routes.entrySet()) {
			String rule = RouteRules.brokenRule(clean(entry.getValue()));
			if(rule != null) {
				return "RouteRules does not allow "+entry.getValue()+": "+rule;
			}
			double value = value(entry.getKey(), duals);
			if(value < best) {
				best = value;
				best_route = entry.getValue();
			}
		}
		if(best_route != null && best_route.contains("_")) {
			best_with_walk++;
			with_wait += best_route.contains("w") ? 1 : 0;
			with_two_walks += best_route.contains("t") ? 1 : 0;
		}

		// The constructor runs the whole pricing. With walking, it only searches with walks if driving finds no route: the test asks for it.
		PricingProblem_Handler pricing = new PricingProblem_Handler();
		PricingProblem_Handler.setNumPaths(0);
		GraphManager.end_depot.reset();
		pricing.runPulseWithLoops();

		double found = Double.POSITIVE_INFINITY;
		for(int i = 0; i < GraphManager.end_depot.poolPath.size(); i++) {
			String route = GraphManager.end_depot.poolPath.get(i);
			String rule = RouteRules.brokenRule(route);
			if(rule != null) {
				return "the pricing found "+route+": "+rule;
			}
			int served = 0;
			for(String step : route.replaceAll("[()]", "").split(";")) {
				int head = Integer.parseInt(step.split("[-_]")[1]);
				served |= head > NUMBER_REQUESTS ? 0 : 1 << head;
			}
			double reported = GraphManager.end_depot.routesPoolRC.get(i) + Master.getDuals_maximumWorkConstr();
			if(Math.abs(reported - value(served, duals)) > 1e-6) {
				return "wrong reduced cost for "+route+": "+reported+" instead of "+value(served, duals);
			}
			found = Math.min(found, reported);
		}
		if(found == Double.POSITIVE_INFINITY) {
			return best < Master.getDuals_maximumWorkConstr() - TOLERANCE ? "nothing found, but "+best_route+" has value "+best : null;
		}
		return Math.abs(found - best) > TOLERANCE ? "found "+found+", best "+best+" with "+best_route : null;
	}

	/** Value of a route before the dual of the workers: minus the on-demand requests, minus the duals. */
	private static double value(int served, Hashtable<Integer, Double> duals) {
		double value = 0;
		for(CustomerNode node : GraphManager.customer_nodes) {
			if((served & (1 << node.id)) != 0) {
				value -= node.reward + duals.get(node.id);
			}
		}
		return value;
	}

	private static String compareBound(Random random) throws Exception {
		GRBEnv env = new GRBEnv(true);
		env.set(GRB.IntParam.OutputFlag, 0);
		env.start();
		GRBModel model = new GRBModel(env);
		GRBLinExpr workers = new GRBLinExpr();
		Map<Integer, GRBLinExpr> served_by = new HashMap<Integer, GRBLinExpr>();
		for(CustomerNode node : GraphManager.customer_nodes) {
			served_by.put(node.id, new GRBLinExpr());
		}
		for(int served : routes.keySet()) {
			double requests = 0;
			for(CustomerNode node : GraphManager.customer_nodes) {
				requests += (served & (1 << node.id)) != 0 ? node.reward : 0;
			}
			GRBVar var = model.addVar(0, integer ? 1 : GRB.INFINITY, -requests, integer ? GRB.BINARY : GRB.CONTINUOUS, null);
			workers.addTerm(1, var);
			for(CustomerNode node : GraphManager.customer_nodes) {
				if((served & (1 << node.id)) != 0) {
					served_by.get(node.id).addTerm(1, var);
				}
			}
		}
		for(CustomerNode node : GraphManager.customer_nodes) {
			model.addConstr(served_by.get(node.id), node.type.equals("Scheduled") ? GRB.EQUAL : GRB.LESS_EQUAL, 1, null);
		}
		model.addConstr(workers, GRB.LESS_EQUAL, GlobalParameters.NUMBER_WORKERS, null);
		model.optimize();
		boolean feasible = model.get(GRB.IntAttr.Status) == GRB.Status.OPTIMAL;
		double expected = feasible ? model.get(GRB.DoubleAttr.ObjVal) : 0;
		if(feasible) {
			for(GRBVar var : model.getVars()) {
				String route = routes.values().toArray(new String[0])[var.index()];
				if(var.get(GRB.DoubleAttr.X) > 1e-6 && route.contains("_")) {
					best_with_walk++;
					with_wait += route.contains("w") ? 1 : 0;
					with_two_walks += route.contains("t") ? 1 : 0;
				}
			}
		}
		if(feasible && GlobalParameters.PRINT_IN_CONSOLE) {
			for(GRBVar var : model.getVars()) {
				if(var.get(GRB.DoubleAttr.X) > 1e-6) {
					System.out.println("BRUTE FORCE "+routes.values().toArray(new String[0])[var.index()]+" value "+var.get(GRB.DoubleAttr.Obj));
				}
			}
		}
		model.dispose();
		env.dispose();
		if(!feasible) {
			return null; // The scheduled requests do not fit: the bound uses artificial columns
		}
		// The master problem reads the number of workers only once, and a normal run solves only one instance
		Field workers_limit = Master.class.getDeclaredField("boundsNumberOfWorkers_UB");
		workers_limit.setAccessible(true);
		workers_limit.set(null, GlobalParameters.NUMBER_WORKERS);
		CG.lowerBound_rootNode = 0;
		CG.stillAtTheRootNode = true;
		GlobalParameters.USE_SUBSET_ROW_INEQ = false;
		new File(GlobalParameters.RESULT_FOLDER+"CG").mkdirs();
		if(integer) {
			new File(GlobalParameters.RESULT_FOLDER+"BPC").mkdirs();
			int nodes = BranchAndPrice.nodesByDecision.values().stream().mapToInt(Integer::intValue).sum();
			BPCSolver solver = new BPCSolver(new CG());
			if(BranchAndPrice.nodesByDecision.values().stream().mapToInt(Integer::intValue).sum() > nodes + 1) {
				with_branching++;
			}
			if(expected > Math.ceil(solver.getRelaxation() - TOLERANCE) + 0.5) {
				below_relaxation++;
			}
			return !solver.isFinished() ? "not finished" : !solver.checkBestSolution().equals("ok") ? "best solution: "+solver.checkBestSolution()
					: Math.abs(solver.getLowerBound() - expected) > TOLERANCE ? "branch and price "+solver.getLowerBound()+", all routes "+expected : null;
		}
		double found = new CGSolver(new CG()).getLowerBound();
		return Math.abs(found - expected) > TOLERANCE ? "bound "+found+", all routes "+expected : null;
	}
}
