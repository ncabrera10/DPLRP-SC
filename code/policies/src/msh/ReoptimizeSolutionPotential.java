package msh;

import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.Hashtable;
import java.util.IdentityHashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.function.UnaryOperator;

import core.Route;
import core.RouteAttribute;
import core.RoutePool;
import core.Solution;
import core.VRPSolution;
import dataStructures.Arc;
import dataStructures.CustomerNode;
import dataStructures.DataHandler;
import parameters.GlobalParameters;
import com.gurobi.gurobi.GRB;
import com.gurobi.gurobi.GRBEnv;
import com.gurobi.gurobi.GRBException;
import com.gurobi.gurobi.GRBLinExpr;
import com.gurobi.gurobi.GRBModel;
import instanceGenerator.MainGenerator;

/**
 * This class implements an assembler that maximizes the expected potential of the routing plan.
 * 
 * It is used to re optimize the current routing plan.
 * 
 * It considers the still unserved tasks (but accepted) + the new on demand task.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class ReoptimizeSolutionPotential extends AssemblyFunction{

	/**
	 * Gurobi environment
	 */
	protected GRBEnv env;
	
	/**
	 * Number of tasks
	 */
	protected int nRequests;
	protected boolean hasTerminals;

	/**
	 * Vectors that contain information regarding the current status of the tasks:
	 */
	protected int[] is_accepted;
	protected int[] is_served;
	protected int[] is_revealed;
	protected int[] is_rejected;
	
	/**
	 * Vectors that contain information regarding the current status of the workers:
	 */
	protected int[] workers_departed_from_depot;
	protected int[] workers_returned_to_depot;
	protected int[] workers_at_the_depot;
	
	/**
	 * Number of idle workers
	 */
	protected int idle_workers;
	
	/**
	 * Current routing plan. It also corresponds to the solution if the task is rejected:
	 */
	protected VRPSolution initialSolution;
	
	/**
	 * Event ID:
	 */
	protected int event_id;
	
	protected double elapsed_time;
	
	/**
	 * Computes the stops, arrival times and parking spots of a new route
	 */
	private final UnaryOperator<Route> route_metrics;
	
	/**
	 * The part of each route that is still ahead
	 */
	private final Map<Route,RoutePotential> route_potentials = new IdentityHashMap<Route,RoutePotential>();
	
	/**
	 * Scenarios already in memory. If null, new scenarios are generated
	 */
	private FutureRequests.Simulation future_requests = null;
	
	/**
	 * Reference to the data handler
	 */
	protected DataHandler data;

	public ReoptimizeSolutionPotential(GRBEnv env, VRPSolution initialSolution,DataHandler data,double elapsed_time,int nRequests,boolean hasTerminals,int[] was_accepted, int[] was_served, int[] was_revealed, int[] was_rejected, int idle_workers, int[]workers_departed_from_depot,int[]workers_returned_to_depot, int[]workers_at_the_depot,int event_id,UnaryOperator<Route> route_metrics){
		this.route_metrics = route_metrics;
		this.env = env;
		this.nRequests=nRequests;
		this.hasTerminals=hasTerminals;
		this.is_accepted = was_accepted;
		this.is_served = was_served;
		this.is_revealed = was_revealed;
		this.is_rejected = was_rejected;
		this.idle_workers = idle_workers;
		this.workers_departed_from_depot = workers_departed_from_depot;
		this.workers_returned_to_depot = workers_returned_to_depot;
		this.workers_at_the_depot = workers_at_the_depot;
		this.initialSolution = initialSolution;
		this.event_id = event_id;
		this.initial_solution = new ArrayList<Route>();
		 
		 for(Route route : initialSolution.getRoutes()) {
			 this.initial_solution.add(route);
		 }
		 this.data = data;
		 this.elapsed_time = elapsed_time;
	}

	/**
	 * Uses scenarios that are already in memory instead of generating new ones
	 */
	public void setFutureRequests(FutureRequests.Simulation future_requests) {
		this.future_requests = future_requests;
	}

	/**
	 * This method solves the set partitioning based model using as an input
	 * the pool of routes built during the assembly phase.
	 * 
	 */
	public Solution assembleSolution(Solution bound, ArrayList<RoutePool> pools) {
		
		// Step 1: Create some scenarios
		
			int num_scenarios = GlobalParameters.POTENTIAL_NUMBER_SCENARIOS;
			for(int i = 1; i <= num_scenarios && future_requests == null; i++) {
				
				new MainGenerator(data,elapsed_time, i);
				
			}
		
		// Procedure to remove duplicates and to create a route pool for each worker (Routes that are found by multiple pools).
		
			// Initialize the pools:
		
				HashMap<Integer,RoutePool> worker_pools = new HashMap<Integer,RoutePool>();
				for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
					
					worker_pools.put(worker, new RoutePool());
				
				}
			
			// Fill the pools:
				
				// Populate this new pool:
				
				for(RoutePool pool : pools) {
					
					Iterator<Route> iterator = pool.iterator();
						
					while(iterator.hasNext()) {
						
						Route r = iterator.next();
						if((double)r.getAttribute(RouteAttribute.DURATION) <= GlobalParameters.ROUTE_DURATION_LIMIT) {
							worker_pools.get(r.getAttribute(RouteAttribute.WORKER_ID)).add(r);
						}
					
					}
						
					
				}
				
			// Add the routes in the initial solution to the pool of routes:
				
				for(Route route : initialSolution.getRoutes()) {
					int worker = (int)route.getAttribute(RouteAttribute.WORKER_ID);
					worker_pools.get(worker).add(route);
					if(GlobalParameters.PRINT_IN_CONSOLE) {
						System.out.println("\t\t\tInitial solution route: "+route+" Worker ID: "+worker+" Reward: "+route.getAttribute(RouteAttribute.REWARD));
							
					}
				}
			
				
		// Print the pool of paths (if selected by the user)
			
			if(GlobalParameters.PRINT_POOLS_TO_FILE) {
				String path = "./output/"+ "Pool"+ ".txt";
				try {
					PrintWriter pw = new PrintWriter(new File(path));
					
					for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
						
						RoutePool pool = worker_pools.get(worker);
						pw.println("-----------------");
						Iterator<Route> iterator = pool.iterator();
							
						while(iterator.hasNext()) {
								
							Route r = iterator.next();
							pw.println(r.toString()+" - "+r.getAttribute(RouteAttribute.COST)+" - "+r.getAttribute(RouteAttribute.DURATION)+" - "+r.getAttribute(RouteAttribute.REWARD));
						}
					}
					
					
					
					pw.close();
				}catch(Exception e) {
					System.out.println("Error printing the pools");
				}
				
			}
			
			// Set the potential of every route to zero, as routes kept in the plan store the one of the previous decision:
			
				for(RoutePool pool : worker_pools.values()) {
					Iterator<Route> iterator = pool.iterator();
					while(iterator.hasNext()) {
						iterator.next().setAttribute(RouteAttribute.POTENTIAL, 0.0);
					}
				}
			
			// Step 3: For each route and for each scenario, compute the expected number of requests we can insert:
			
				if(future_requests != null) {
					for(RoutePool pool : worker_pools.values()) {
						addPotentials(pool);
					}
				}
				for(int scenario = 1; scenario <= num_scenarios && future_requests == null; scenario++) {
					
					for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
						
						RoutePool pool = worker_pools.get(worker);
						try {
							this.computeExpectedInsertion(scenario, pool);
						}catch(Exception e) {
							System.out.println("Error computing expected insertion gains");
							e.printStackTrace();
							System.exit(0);
						}
					}
				}
		
		// Gurobi model:
		
		 if(!GlobalParameters.POTENTIAL_OBJECTIVE.equals("SUM") && !GlobalParameters.POTENTIAL_OBJECTIVE.equals("MIN")) {
			 System.out.println("Problem: POTENTIAL_OBJECTIVE must be SUM or MIN");
			 System.exit(0);
		 }
		 boolean maximize_sum = GlobalParameters.POTENTIAL_OBJECTIVE.equals("SUM");
		
		 try {
 
			 if(GlobalParameters.PRINT_IN_CONSOLE) {
				 System.out.println("\t\t\tBuilding the set partitioning model...");
			 }
			 
			// Creates the model:
			    
				GRBModel model = new GRBModel(env);
				model.set(GRB.IntParam.OutputFlag,0);
					
			 //Create covering/partitioning constraints and objective function

			 	GRBLinExpr[] partitioning_accepted_ctr = new GRBLinExpr[nRequests];
			 	GRBLinExpr[] partitioning_new_ctr = new GRBLinExpr[nRequests];
			 	GRBLinExpr[] maxPathsWorker_ctr = new GRBLinExpr[GlobalParameters.NUMBER_WORKERS];
			 	GRBLinExpr[] balance_ctr = new GRBLinExpr[GlobalParameters.NUMBER_WORKERS];
			 	
				GRBLinExpr objectiveExpr = new GRBLinExpr();
				
			// Initializes the constraints:
				
				for(int i = 1;i<nRequests; i++) {
					if(is_served[i] == 0 && is_revealed[i] == 1 && is_rejected[i] == 0 && is_accepted[i] == 1) { // Is an accepted but not served task
						partitioning_accepted_ctr[i] = new GRBLinExpr();
					}
					if(is_served[i] == 0 && is_revealed[i] == 1 && is_rejected[i] == 0 && is_accepted[i] == 0) { // Is new
						partitioning_new_ctr[i] = new GRBLinExpr();
					}
					
				}

				for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
					
					 maxPathsWorker_ctr[worker] = new GRBLinExpr();
					 balance_ctr[worker] = new GRBLinExpr();
					 
				}
				
				
			// Initialize the variables X:
				
				int start,end;
	
				// Iterate over the pools of routes:
				
				for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
					
					RoutePool pool = worker_pools.get(worker);
					Iterator<Route> iterator = pool.iterator();
					while(iterator.hasNext()) {
					
						// Recover the route:
						
						Route r = iterator.next();
						
						// Creates the variable y: 
						
						model.addVar(0, 1,0.0,GRB.BINARY, "y_"+pool.getHashCode().compute(r)+"_"+worker);
						
					}
				
				}
				
			// Add the variable to balance the workload:
				
				if(!maximize_sum) {
					model.addVar(0, 150, 1.0, GRB.CONTINUOUS, "z");
				}
				
			// Updates the model:	
			
				model.update();
			
			//Add terms to the covering/partitioning constraints and objective function
				
				
				for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
					
					RoutePool pool = worker_pools.get(worker);
					Iterator<Route> iterator = pool.iterator();
					while(iterator.hasNext()) {
					
						// Recover the route:
						
						Route r = iterator.next();
				
						// Updates the objective function:
						
						if(maximize_sum) {
							objectiveExpr.addTerm(((double)r.getAttribute(RouteAttribute.POTENTIAL))/num_scenarios, model.getVarByName("y_"+pool.getHashCode().compute(r)+"_"+worker));
						}
						
						// Capture the route:
						
						ArrayList<Integer> route = (ArrayList<Integer>) r.getRoute();
					
						// Update the start and end:
						
							if(hasTerminals){
								start=1;
								end=route.size()-1;
							}else{
								start=0;
								end=route.size();
							}
							
						// Update set partitioning constraints:
							
							for(int i=start;i<end;i++){
								int node = route.get(i);
								if(is_served[node] == 0 && is_revealed[node] == 1 && is_rejected[node] == 0 && is_accepted[node] == 1) {
									partitioning_accepted_ctr[node].addTerm(1,model.getVarByName("y_"+pool.getHashCode().compute(r)+"_"+worker));
								}
								if(is_served[node] == 0 && is_revealed[node] == 1 && is_rejected[node] == 0 && is_accepted[node] == 0) {
									partitioning_new_ctr[node].addTerm(1,model.getVarByName("y_"+pool.getHashCode().compute(r)+"_"+worker));
								}
							}
							
						// Update the maximum number of paths per worker constraints:
							
							maxPathsWorker_ctr[worker].addTerm(1, model.getVarByName("y_"+pool.getHashCode().compute(r)+"_"+worker));
						
						// Update the balance constraints:
							
							if(!maximize_sum) balance_ctr[worker].addTerm(-((double)r.getAttribute(RouteAttribute.POTENTIAL))/num_scenarios, model.getVarByName("y_"+pool.getHashCode().compute(r)+"_"+worker));
							
					}
					
					// Update the balance constraints:
					
					if(!maximize_sum) balance_ctr[worker].addTerm(1, model.getVarByName("z"));
					
					
				}
				
			// Update the objective function
				
				if(!maximize_sum) {
					objectiveExpr.addTerm(1.0,model.getVarByName("z"));
				}

			//Add remaining constraints to the model
			
			for(int i = 1;i<nRequests; i++) {
				if(is_served[i] == 0 && is_revealed[i] == 1 && is_rejected[i] == 0 && is_accepted[i] == 1) { // Is an accepted but not served task	
					model.addConstr(partitioning_accepted_ctr[i],GRB.EQUAL,1,"ServeCustomer_"+i);
				}
				if(is_served[i] == 0 && is_revealed[i] == 1 && is_rejected[i] == 0 && is_accepted[i] == 0) { // Is a new task
					model.addConstr(partitioning_new_ctr[i],GRB.EQUAL,1,"ServeCustomer_"+i);
				}
			}
			
			for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
				
				if(!GlobalParameters.MULTI_TRIP_ALLOWED) {
					if(workers_departed_from_depot[worker] == 1 && workers_returned_to_depot[worker] == 0) {
						model.addConstr(maxPathsWorker_ctr[worker],GRB.EQUAL,1,"MaxNumberOfPathsPerWorker_"+worker);
					}
					if(workers_departed_from_depot[worker] == 1 && workers_returned_to_depot[worker] == 1) {
						model.addConstr(maxPathsWorker_ctr[worker],GRB.EQUAL,0,"MaxNumberOfPathsPerWorker_"+worker);
					}
					if(workers_departed_from_depot[worker] == 0 && workers_returned_to_depot[worker] == 0) {
						model.addConstr(maxPathsWorker_ctr[worker],GRB.LESS_EQUAL,1,"MaxNumberOfPathsPerWorker_"+worker);
					}
				}else { //These lines of code allow for assigning routes to iddle workers.
					if(workers_at_the_depot[worker] == 1) {
						model.addConstr(maxPathsWorker_ctr[worker],GRB.LESS_EQUAL,1,"MaxNumberOfPathsPerWorker_"+worker);
					}else {
						model.addConstr(maxPathsWorker_ctr[worker],GRB.EQUAL,1,"MaxNumberOfPathsPerWorker_"+worker);
					}
				}
				
				if(!maximize_sum) model.addConstr(balance_ctr[worker], GRB.LESS_EQUAL, 0, "BalanceConstraintsWorker_"+worker);
				
			}
			
			// Establish the sign:
			
			model.setObjective(objectiveExpr, GRB.MAXIMIZE);
			
			// Update the model:
			
			model.update();
			
			
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("\t\t\tFinished building the set partitioning re-opt model...");
				System.out.println("\t\t\tAbout to start solving the set partitioning model...");
			}
			 
			// Set time limit and # of threads:
			 
			 model.set(GRB.IntParam.Threads, GlobalParameters.THREADS);
			 SolverTimeLimit.setTimeLimit(model);
				 
			 
			//Solve model:
			 
					
			model.optimize();
			
			if(!SolverTimeLimit.foundSolution(model)) { //Infeasible, or no solution within the time limit
				
				
				 if(GlobalParameters.PRINT_IN_CONSOLE) {
					 System.out.println("\t\t\tModel is infeasible: task will be rejected");
					 System.out.println("\t\t\tFinished building the set partitioning re-opt model...");
				 }
				 
				//Store the solution:
				 
				 // Mark the task as rejected:
				 
				 	this.task_was_accepted = false;
				 
				 // Objective function value:
				 
				 	objectiveFunction = -1;
				 
				 // Routes and loads:
				 
					 solution = new ArrayList<Route>();
					 
					 for(Route route : initialSolution.getRoutes()) {
						 solution.add(route);
					 }
					 
					 
				// Add the task as rejected:
					 
					 accepted = new ArrayList<Integer>();
					 rejected = new ArrayList<Integer>();
					 for(int i = 1;i<nRequests; i++) {

							if(is_served[i] == 0 && is_revealed[i] == 1 && is_rejected[i] == 0 && is_accepted[i] == 0) { // Is a new task
								
									rejected.add(i);
								
							
							}
						}
				
			}else {
				
				 if(GlobalParameters.PRINT_IN_CONSOLE) {
					 System.out.println("\t\t\tFinished building the set partitioning re-opt model...");
				 }
				 
				//Store the solution:
				 
				 // Objective function value:
				 
				 objectiveFunction = model.get(GRB.DoubleAttr.ObjVal);
				 
				 // Routes and loads:
				 
					 solution = new ArrayList<Route>();
					 
				// Iterate overall the routes:

					 if(GlobalParameters.PRINT_IN_CONSOLE) {
						 System.out.println("\t\t\tSolution to the ReOptProblem: "+model.get(GRB.DoubleAttr.ObjVal)); 
					 }
					for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
						 
						 RoutePool pool = worker_pools.get(worker);
						 Iterator<Route> iterator = pool.iterator();
							
							while(iterator.hasNext()) {
							
								Route r = iterator.next();
								if(model.getVarByName("y_"+pool.getHashCode().compute(r)+"_"+worker).get(GRB.DoubleAttr.X) > 0.5){
									solution.add(r);
									 if(GlobalParameters.PRINT_IN_CONSOLE) {
										 System.out.println("\t\t\t\tRoute: "+r+" Worker ID: "+worker+" Reward: "+r.getAttribute(RouteAttribute.REWARD)+" Starting at: "+r.getAttribute(RouteAttribute.START_NODE)+" with duration "+r.getAttribute(RouteAttribute.DURATION)+" Creator: "+r.getAttribute(RouteAttribute.CREATED_BY)+" - Cost: "+r.getAttribute(RouteAttribute.COST)+" - "+r.getAttribute(RouteAttribute.START_WALK_DISTANCE)+" - "+r.getAttribute(RouteAttribute.DISTANCE)+" - "+r.getAttribute(RouteAttribute.CHAIN));
									 }
								}
							}
						 
					 }
					 
				// Check which tasks were accepted and which ones were rejected:
					 
					 accepted = new ArrayList<Integer>();
					 rejected = new ArrayList<Integer>();
					 int counter = 0;
					 for(int i = 1;i<nRequests; i++) {

							if(is_served[i] == 0 && is_revealed[i] == 1 && is_rejected[i] == 0 && is_accepted[i] == 0) { // Is a new task
								if(model.getConstrByName("ServeCustomer_"+i).get(GRB.DoubleAttr.Slack) < 0.5) { // The task was accepted!
									accepted.add(i);
									counter++;
								}else {
									rejected.add(i);
								}
							
							}
						}
					 
					 if(counter > 0) {
						 this.task_was_accepted = true;
					 }else {
						 this.task_was_accepted = false;
					 }
				
			}
			model.dispose();
			
			
 
		} catch (GRBException e) {
			e.printStackTrace();
			System.out.println("Problem while solving the re-opt model");
			System.exit(0);
		}
		 
		
		return null;
	}
	
	/**
	 * Adds the potential of the routes in all the scenarios in memory
	 */
	private void addPotentials(RoutePool pool) {
		Iterator<Route> iterator = pool.iterator();
		while(iterator.hasNext()) {
			Route r = iterator.next();
			int insertions = future_requests.countInsertions(getRoutePotential(r), elapsed_time);
			addPotential(r, insertions + GlobalParameters.POTENTIAL_NUMBER_SCENARIOS*countRequestsAhead(r));
		}
	}
	
	private RoutePotential getRoutePotential(Route r) {
		return route_potentials.computeIfAbsent(r, route -> {
			boolean is_new_route = route.getAttribute(RouteAttribute.STOPS) == null;
			return new RoutePotential(is_new_route ? route_metrics.apply(route) : route, elapsed_time);
		});
	}
	
	/**
	 * @return the number of requests that the route still has to serve
	 */
	private int countRequestsAhead(Route r) {
		int requests_ahead = 0;
		for(int i = 1; i < r.size()-1; i++) {
			if(is_served[r.get(i)] == 0) {
				requests_ahead++;
			}
		}
		return requests_ahead;
	}
	
	private static void addPotential(Route r, int value) {
		r.setAttribute(RouteAttribute.POTENTIAL, (double) r.getAttribute(RouteAttribute.POTENTIAL) + value);
	}
	
	/**
	 * This method computes the potential of each route in the current scenario selected by the user.
	 * How many tasks of the scenario can be inserted in the route.
	 * 
	 * @param scenario
	 * @param pool_f
	 * @throws IOException
	 */
	public void computeExpectedInsertion(int scenario, RoutePool pool_f) throws IOException {
		
		// Create a new data handler that contains all the events that already happen and X new ones:
		
		DataHandler data_new = new DataHandler(data.getData_file(), scenario);
	
		// Iterate over the pool of routes:
		
		Iterator<Route> iterator = pool_f.iterator();
		
		while(iterator.hasNext()) {
				
			// Capture the route:
			
			Route r = iterator.next();
			
			List<CustomerNode> future_requests = new ArrayList<CustomerNode>();
			for(CustomerNode request : data_new.ondemand_nodes) {
				if(request.tw_a > elapsed_time) {
					future_requests.add(request);
				}
			}
			addPotential(r, getRoutePotential(r).countInsertions(future_requests, data_new.arcs, true) + countRequestsAhead(r));
		}
		
	}
}
