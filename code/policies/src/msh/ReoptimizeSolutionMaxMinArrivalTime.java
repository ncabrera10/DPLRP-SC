package msh;

import java.io.File;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.Iterator;

import core.Route;
import core.RouteAttribute;
import core.RoutePool;
import core.Solution;
import core.VRPSolution;
import parameters.GlobalParameters;
import com.gurobi.gurobi.GRB;
import com.gurobi.gurobi.GRBEnv;
import com.gurobi.gurobi.GRBException;
import com.gurobi.gurobi.GRBLinExpr;
import com.gurobi.gurobi.GRBModel;

/**
 * This class implements an assembler that maximizes the minimum arrival time to the depot.
 * 
 * It is used to re optimize the current routing plan.
 * 
 * It considers the still unserved tasks (but accepted) + the new on demand task.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class ReoptimizeSolutionMaxMinArrivalTime extends AssemblyFunction{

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

	public ReoptimizeSolutionMaxMinArrivalTime(GRBEnv env, VRPSolution initialSolution,int nRequests,boolean hasTerminals,int[] was_accepted, int[] was_served, int[] was_revealed, int[] was_rejected, int idle_workers, int[]workers_departed_from_depot,int[]workers_returned_to_depot,int[]workers_at_the_depot, int event_id){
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
	}

	/**
	 * This method solves the set partitioning based model using as an input
	 * the pool of routes built during the assembly phase.
	 * 
	 */
	public Solution assembleSolution(Solution bound, ArrayList<RoutePool> pools) {
		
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
		
		
		// Gurobi model:
		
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
				GRBLinExpr objectiveExpr = new GRBLinExpr();
				GRBLinExpr[] maxmin_ctr = new GRBLinExpr[GlobalParameters.NUMBER_WORKERS];
				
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
					 maxmin_ctr[worker] = new GRBLinExpr();
					
					 // Creates the variable x: 1: if we use the worker, 0 otherwise
						
						model.addVar(0, 1, 0.0,GRB.BINARY, "x_"+worker);
						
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
						
						model.addVar(0, 1, 0.0,GRB.BINARY, "y_"+pool.getHashCode().compute(r)+"_"+worker);
						
					}
				
				}
				
			// Add the variable z:
				
				model.addVar(0, GlobalParameters.ROUTE_DURATION_LIMIT, 1.0, GRB.CONTINUOUS, "z");
				
			// Update the model:
				
				model.update();
			
			// Modify the objective function: maximize z
				
				objectiveExpr.addTerm(1.0, model.getVarByName("z"));
				
			//Add terms to the covering/partitioning constraints and objective function
				
				
				for(int worker = 0 ; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
					
					RoutePool pool = worker_pools.get(worker);
					Iterator<Route> iterator = pool.iterator();
					while(iterator.hasNext()) {
					
						// Recover the route:
						
						Route r = iterator.next();
				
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
							maxmin_ctr[worker].addTerm((double)r.getAttribute(RouteAttribute.DURATION), model.getVarByName("y_"+pool.getHashCode().compute(r)+"_"+worker));
							
					}
					
					maxmin_ctr[worker].addTerm(-1, model.getVarByName("z"));
					
					// Modify the objective function: maximize z + \sum_workers (x_w * route_duration_limit)
					
					objectiveExpr.addTerm(GlobalParameters.ROUTE_DURATION_LIMIT, model.getVarByName("x_"+worker));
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
						model.addConstr(maxmin_ctr[worker], GRB.GREATER_EQUAL, 0, "MaxMinWorker_"+worker);
					}
					if(workers_departed_from_depot[worker] == 1 && workers_returned_to_depot[worker] == 1) {
						model.addConstr(maxPathsWorker_ctr[worker],GRB.EQUAL,0,"MaxNumberOfPathsPerWorker_"+worker);
					}
					if(workers_departed_from_depot[worker] == 0 && workers_returned_to_depot[worker] == 0) {
						
						maxPathsWorker_ctr[worker].addTerm(-1, model.getVarByName("x_"+worker));
						maxmin_ctr[worker].addTerm(-GlobalParameters.ROUTE_DURATION_LIMIT, model.getVarByName("x_"+worker));
						
						model.addConstr(maxmin_ctr[worker], GRB.GREATER_EQUAL, -GlobalParameters.ROUTE_DURATION_LIMIT, "MaxMinWorker_"+worker);
						model.addConstr(maxPathsWorker_ctr[worker],GRB.LESS_EQUAL,0,"MaxNumberOfPathsPerWorker_"+worker);
					}
				}else {
					if(workers_at_the_depot[worker] == 1) {
						maxPathsWorker_ctr[worker].addTerm(-1, model.getVarByName("x_"+worker));
						maxmin_ctr[worker].addTerm(-GlobalParameters.ROUTE_DURATION_LIMIT, model.getVarByName("x_"+worker));
						
						model.addConstr(maxmin_ctr[worker], GRB.GREATER_EQUAL, -GlobalParameters.ROUTE_DURATION_LIMIT, "MaxMinWorker_"+worker);
						model.addConstr(maxPathsWorker_ctr[worker],GRB.LESS_EQUAL,0,"MaxNumberOfPathsPerWorker_"+worker);
				
					}else {
						model.addConstr(maxPathsWorker_ctr[worker],GRB.EQUAL,1,"MaxNumberOfPathsPerWorker_"+worker);
						model.addConstr(maxmin_ctr[worker], GRB.GREATER_EQUAL, 0, "MaxMinWorker_"+worker);
					}
				}
				
			}
			
			
			// Establish the sign:
			
			model.setObjective(objectiveExpr, GRB.MAXIMIZE);
			
			// Update the model:
			
			model.update();
			
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				 System.out.println("\t\t\tPrinting in the output folder the set partitioning model...");
				 model.write("./output/ReOptModel_"+".lp");	
			 }
		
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
										 System.out.println("\t\t\t\tRoute: "+r+" Worker ID: "+worker+" Reward: "+r.getAttribute(RouteAttribute.REWARD)+" Starting at: "+r.getAttribute(RouteAttribute.START_NODE)+" with duration "+r.getAttribute(RouteAttribute.DURATION)+" Creator: "+r.getAttribute(RouteAttribute.CREATED_BY)+" - Cost: "+r.getAttribute(RouteAttribute.COST)+" - "+r.getAttribute(RouteAttribute.START_WALK_DISTANCE)+" - "+r.getAttribute(RouteAttribute.DISTANCE)+" - "+r.getAttribute(RouteAttribute.CHAIN)+" - "+model.getVarByName("y_"+pool.getHashCode().compute(r)+"_"+worker).get(GRB.DoubleAttr.X));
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
								if(model.getConstrByName("ServeCustomer_"+i).get(GRB.DoubleAttr.Slack) < 0.5) { // The task was acccepted!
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
			
			
 
		} catch (GRBException e) {
			e.printStackTrace();
			System.out.println("Problem while solving the re-opt model");
			System.exit(0);
		}
		 
		
		return null;
	}
	
}
