package simulation;

import core.VRPSolution;
import dataStructures.DataHandler;
import com.gurobi.gurobi.GRB;
import com.gurobi.gurobi.GRBEnv;
import com.gurobi.gurobi.GRBLinExpr;
import com.gurobi.gurobi.GRBModel;
import msh.SolverTimeLimit;
import parameters.GlobalParameters;

import java.util.ArrayList;
import java.util.HashMap;

import core.ArrayDistanceMatrix;
import core.Route;
import core.RouteAttribute;

/**
 * This class implements the multi knapsack approximation model
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class MultiKnapsackApproximationImproved {

	/**
	 * Gurobi environment
	 */
	protected GRBEnv env;
	
	/**
	 * Number of tasks
	 */
	protected int nRequests;
	
	/**
	 * Number of routes in the current routing plan
	 */
	protected int nRoutes;
	
	/**
	 * Vectors that contain information regarding the current status of the tasks:
	 */
	protected int[] is_accepted;
	protected int[] is_served;
	protected int[] is_revealed;
	protected int[] is_rejected;
	
	/**
	 * The distance matrix
	 */
	private final HashMap<Integer,ArrayDistanceMatrix> driving_distances;
	private final HashMap<Integer,ArrayDistanceMatrix> driving_times;
	
	/**
	 * Current routing plan. It also corresponds to the solution:
	 */
	protected VRPSolution initialSolution;
	
	/**
	 * Reference to the data handler
	 */
	protected DataHandler data;
	
	/**
	 * Stores the position in the distances matrices of each node
	 */
	private int[] position;
	
	/**
	 * Budget for each of the routes in the routing plan.
	 */
	private ArrayList<Double> budgets;
	
	/**
	 * Insertion costs of a task in a route
	 */
	private HashMap<String,Double> insertion_costs;
	
	/**
	 * Gains (in time) when removing a task of a route
	 */
	private HashMap<String,Double> removal_gains;
	
	
	// Key values:
	
	public double objectiveFunction;
	
	public double elapsed_time;
	
	/**
	 * This method builds a new multi knapsack approximation model
	 * @param env
	 * @param routing_plan
	 * @param data
	 * @param driving_distances
	 * @param d_times
	 * @param was_accepted
	 * @param was_served
	 * @param was_revealed
	 * @param was_rejected
	 */
	public MultiKnapsackApproximationImproved(GRBEnv env, VRPSolution routing_plan,DataHandler data,HashMap<Integer,ArrayDistanceMatrix> d_distances, HashMap<Integer,ArrayDistanceMatrix> d_times,int[] was_accepted, int[] was_served, int[] was_revealed, int[] was_rejected, double actual_time) {
		
		// Initializes key values:
		
			this.env = env;
			this.driving_distances = d_distances;
			this.driving_times = d_times;
			this.is_accepted = was_accepted;
			this.is_served = was_served;
			this.is_revealed = was_revealed;
			this.is_rejected = was_rejected;
			this.initialSolution = routing_plan;
			this.nRequests = data.number_scheduled+data.number_ondemand+1;
			this.data = data;
			this.elapsed_time = actual_time;
			
			budgets = new ArrayList<Double>();
			
		// Prints the current routeS:
			
			//for(Route route : routing_plan.getRoutes()) {
			//	System.out.println(route);
			//}
		
		// Compute the positions of the matrix of each node:
			
			int counter = 1;
			position = new int[this.nRequests];
			
			for(int i = 1; i < nRequests; i++) {
				
				// If the requests corresponds to an on-demand task that is "new":
				
					if(this.is_revealed[i] == 1 && this.is_rejected[i] == 0 && this.is_served[i] == 0) {
						
						this.position[i] = counter;
						counter++;
						
					}
					
			}
			//System.out.println(Arrays.toString(this.position));
			
		// Initialize the insertion costs:
			
			this.insertion_costs = new HashMap<String,Double>();
			this.removal_gains = new HashMap<String,Double>();
			
		// Compute insertion costs: For each combination of a request and a route.
		
			computeInsertionCosts();
		
		// Build and solve the multi knapsack model:
			
			buildModel();
		
	}
	
	/**
	 * This method computes the cost of inserting a requests in a route (cheapest insertion).
	 */
	public void computeInsertionCosts() {
		
		// Iterate over every route:
		
		int worker = 0;
		nRoutes = 0;
		for(Route route : initialSolution.getRoutes()) {
			
			nRoutes++;
			budgets.add(GlobalParameters.ROUTE_DURATION_LIMIT - (Double)route.getAttribute(RouteAttribute.DURATION));
			
			@SuppressWarnings("unchecked")
			ArrayList<Double> arrival_times = (ArrayList<Double>)route.getAttribute(RouteAttribute.ARRIVAL_TIMES);
			@SuppressWarnings("unchecked")
			ArrayList<Integer> parking_spots = (ArrayList<Integer>)route.getAttribute(RouteAttribute.PARKING_SPOTS);
			@SuppressWarnings("unchecked")
			ArrayList<Integer> stops = (ArrayList<Integer>)route.getAttribute(RouteAttribute.STOPS);
			
			// Iterate over every on-demand request:
			
				for(int i = 1; i < nRequests; i++) {
					
					insertion_costs.put(worker+"-"+i, Double.POSITIVE_INFINITY);
					
					// If the requests corresponds to an on-demand task that has not been rejected or served:
					
						if(this.is_rejected[i] == 0 && this.is_served[i] == 0) {
							
							//System.out.println(i+" - "+data.nodes[i].tw_a+" - "+data.nodes[i].tw_b+" - "+data.nodes[i].service);
							
							// Iterate over each position in the route: (check if we can insert the request in the current position).
							
							for(int j = 0; j + 1 < stops.size(); j++) {
								
								// Feasibility in terms of the time windows:
								
								if(arrival_times.get(j) >= data.nodes[i].tw_a) {
									
									
									// Check that if the vehicle is available:
									
									if(parking_spots.get(j) == -1 && parking_spots.get(j+1) == -1) {
										
										
										double inc_time = driving_times.get(worker).getDistance(this.position[stops.get(j)], this.position[i]) + driving_times.get(worker).getDistance(this.position[i], this.position[stops.get(j+1)]) - driving_times.get(worker).getDistance(this.position[stops.get(j)], this.position[stops.get(j+1)]);
										inc_time += data.getService_times().get(i) + GlobalParameters.PARKING_TIME_MIN;
										//System.out.println("\t "+stops.get(j)+" - "+arrival_times.get(j)+" - "+inc_time+" - "+data.getService_times().get(i)+" - "+this.position[stops.get(j)]+" - "+this.position[i]+" - "+this.position[stops.get(j+1)]);
										
										// Check if this insertion is better:
										
										if(insertion_costs.get(worker+"-"+i) > inc_time) {
											insertion_costs.put(worker+"-"+i,inc_time);
										}
									}
									
									
								}
								
							}
							
							// Evaluate the possibility of departing again from the depot to visit that customer:
							
							int j = stops.size()-1;
							
								// Possibility 1: the task was revealed before:
							
								if(arrival_times.get(j) >= data.nodes[i].tw_a) {
									
									double inc_time = driving_times.get(worker).getDistance(this.position[stops.get(j)], this.position[i]) + driving_times.get(worker).getDistance(this.position[i],this.position[stops.get(j)]);
									inc_time += data.getService_times().get(i) + GlobalParameters.PARKING_TIME_MIN;
									
									// Check if this insertion is better:
									
									if(insertion_costs.get(worker+"-"+i) > inc_time) {
										insertion_costs.put(worker+"-"+i,inc_time);
									}
									
								}
							
								// Possibility 2: the task is revealed later:
							
								if(arrival_times.get(j) < data.nodes[i].tw_a) {
							
									double inc_time = driving_times.get(worker).getDistance(this.position[stops.get(j)], this.position[i]) + driving_times.get(worker).getDistance(this.position[i],this.position[stops.get(j)]);
									inc_time += data.getService_times().get(i) + GlobalParameters.PARKING_TIME_MIN;
									
									inc_time += data.nodes[i].tw_a - arrival_times.get(j);
											
									// Check if this insertion is better:
									
									if(insertion_costs.get(worker+"-"+i) > inc_time) {
										insertion_costs.put(worker+"-"+i,inc_time);
									}
									
								}
							
						}
					
					
					
				}
				
		   // Compute removal gains of the nodes in the route:
				
				// Iterate over each position in the route:
				
				for(int j = 1; j + 1 < stops.size(); j++) {
					
					
					if(parking_spots.get(j) == -1 && parking_spots.get(j+1) == -1) {
						
						int i = stops.get(j);
						
						double removal_gain =  driving_times.get(worker).getDistance(this.position[stops.get(j-1)], this.position[stops.get(j)]) + driving_times.get(worker).getDistance(this.position[stops.get(j)],this.position[stops.get(j+1)]) - driving_times.get(worker).getDistance(this.position[stops.get(j-1)], this.position[stops.get(j)]) + driving_times.get(worker).getDistance(this.position[stops.get(j-1)],this.position[stops.get(j+1)]) ;
						removal_gain += data.getService_times().get(i) + GlobalParameters.PARKING_TIME_MIN;
						
						removal_gains.put(worker+"-"+i, removal_gain);
						
					}
					
				}
	
			
			worker++;
		}
		
		// For the idle workers:

		for(int w = worker; w < GlobalParameters.NUMBER_WORKERS; w++) {
			
			nRoutes++;
			budgets.add(GlobalParameters.ROUTE_DURATION_LIMIT - elapsed_time);
			
			// Iterate over every on-demand request:
			
			for(int i = 1; i < nRequests; i++) {
				
				insertion_costs.put(worker+"-"+i, Double.POSITIVE_INFINITY);
				
				// If the requests corresponds to an on-demand task that has not been served/rejected yet:
				
					if(this.is_rejected[i] == 0 && this.is_served[i] == 0) {
						
						if(data.nodes[i].tw_a >= elapsed_time) {
								
							
							double inc_time = driving_times.get(worker).getDistance(0, this.position[i]) + driving_times.get(worker).getDistance(this.position[i], 0);
							inc_time += data.getService_times().get(i) + GlobalParameters.PARKING_TIME_MIN;
							
							// Check if this insertion is better:
							
							if(insertion_costs.get(worker+"-"+i) > inc_time) {
								insertion_costs.put(worker+"-"+i,inc_time);
							}
							
						}
						
					}
			}
			
			worker++;
		}
			
		
	}
	
	/**
	 * This method builds the multi-knapsack approximation model:
	 */
	public void buildModel() {
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			 System.out.println("\t\t\tBuilding the set partitioning model...");
		}
		 
		
		try {
			
			
			// Creates the model:
		    
				GRBModel model = new GRBModel(env);
				model.set(GRB.IntParam.OutputFlag,0);
			
				//Create covering/partitioning constraints and objective function

				GRBLinExpr[] partitioning_ctr = new GRBLinExpr[nRequests];
				GRBLinExpr[] budget_ctr = new GRBLinExpr[nRoutes];
				GRBLinExpr[] InsertIfRemoved_ctr = new GRBLinExpr[nRequests];
				GRBLinExpr objectiveExpr = new GRBLinExpr();
				
				// Initializes the constraints:
					
					// Partitioning constraints:
				
						for(int i = 1;i<nRequests; i++) {
							if(this.is_accepted[i] == 0 && this.is_revealed[i] == 1 && this.is_rejected[i] == 0 && this.is_served[i] == 0) { // Is a new task
								partitioning_ctr[i] = new GRBLinExpr();
							}
							if(this.is_accepted[i] == 1 && this.is_revealed[i] == 1 && this.is_rejected[i] == 0 && this.is_served[i] == 0) { // Is an old task that was neither rejected or served.
								InsertIfRemoved_ctr[i] = new GRBLinExpr();
							}
						}
					
					// Budget constraints (knapsack size):
					
						for(int r = 0;r<nRoutes;r++) {
							
							budget_ctr[r] = new GRBLinExpr();
							
						}
						
			// Initializes the variables:
						
				for(int i = 1;i<nRequests; i++) {
					
					if(this.is_accepted[i] == 0 && this.is_revealed[i] == 1 && this.is_rejected[i] == 0 && this.is_served[i] == 0) { // Is a new task
						
						for(int r = 0;r<nRoutes;r++) {
							
							if(insertion_costs.containsKey(r+"-"+i)) {
								
								if(insertion_costs.get(r+"-"+i) < Double.POSITIVE_INFINITY) {
								
									//model.addVar(0, 1, 1.0,GRB.BINARY, "z_"+r+"-"+i); // Binary
									model.addVar(0, 1, 1.0,GRB.CONTINUOUS, "z_"+r+"-"+i); //Continuous 
									
								}
							}
							
						}
					
					}
					
					if(this.is_accepted[i] == 1 && this.is_revealed[i] == 1 && this.is_rejected[i] == 0 && this.is_served[i] == 0) { // Is an old task that we accepted but have not fulfilled
						
						for(int r = 0;r<nRoutes;r++) {
							
							if(insertion_costs.containsKey(r+"-"+i)) {
								
								if(insertion_costs.get(r+"-"+i) < Double.POSITIVE_INFINITY) {
								
									model.addVar(0, 1, 0.0,GRB.CONTINUOUS, "x_"+r+"-"+i); //Continuous 
									
								}
							}
							
							if(removal_gains.containsKey(r+"-"+i)) {
								
								if(removal_gains.get(r+"-"+i) < Double.POSITIVE_INFINITY) {
								
									model.addVar(0, 1, 0.0,GRB.CONTINUOUS, "y_"+r+"-"+i); //Continuous 
									
								}
							}
							
						}
					
					}
				}
				
			// Update the model:
				
				model.update();	
				
			// Add the terms to the constraints:
				
				
				for(int i = 1;i<nRequests; i++) {
					
					if(this.is_accepted[i] == 0 && this.is_revealed[i] == 1 && this.is_rejected[i] == 0 && this.is_served[i] == 0) { // Is a new task
						
						for(int r = 0;r<nRoutes;r++) {
							
							if(insertion_costs.containsKey(r+"-"+i)) {
						
								if(insertion_costs.get(r+"-"+i) < Double.POSITIVE_INFINITY) {
									
									// Objective function:
									
									objectiveExpr.addTerm(1, model.getVarByName("z_"+r+"-"+i));
									
									// Partitioning constraints:
									
									partitioning_ctr[i].addTerm(1, model.getVarByName("z_"+r+"-"+i));
									
									// Knapsack constraints:
									
									budget_ctr[r].addTerm(insertion_costs.get(r+"-"+i), model.getVarByName("z_"+r+"-"+i));
									
									
								}
								
							}
							
						}
					}
					
					if(this.is_accepted[i] == 1 && this.is_revealed[i] == 1 && this.is_rejected[i] == 0 && this.is_served[i] == 0) { // Is a new task
						
						for(int r = 0;r<nRoutes;r++) {
							
							if(insertion_costs.containsKey(r+"-"+i)) {
						
								if(insertion_costs.get(r+"-"+i) < Double.POSITIVE_INFINITY) {
									

									// Knapsack constraints:
									
									budget_ctr[r].addTerm(insertion_costs.get(r+"-"+i), model.getVarByName("x_"+r+"-"+i));
									InsertIfRemoved_ctr[i].addTerm(1.0, model.getVarByName("x_"+r+"-"+i));
									
								}
								
							}
							
							if(removal_gains.containsKey(r+"-"+i)) {
								
								if(removal_gains.get(r+"-"+i) < Double.POSITIVE_INFINITY) {
									

									// Knapsack constraints:
									
									budget_ctr[r].addTerm(-removal_gains.get(r+"-"+i), model.getVarByName("y_"+r+"-"+i));
									InsertIfRemoved_ctr[i].addTerm(-1.0, model.getVarByName("y_"+r+"-"+i));
									
									
								}
								
							}
							
						}
					}
					
				}
				
				
			// Add the constraints to the model:
				
				// Partitioning constraints:
				
				for(int i = 1;i<nRequests; i++) {
					
					if(this.is_accepted[i] == 0 && this.is_revealed[i] == 1 && this.is_rejected[i] == 0 && this.is_served[i] == 0) { // Is a new task
						
						model.addConstr(partitioning_ctr[i],GRB.LESS_EQUAL,1,"PartitioningConstraints_"+i);
					}

					if(this.is_accepted[i] == 1 && this.is_revealed[i] == 1 && this.is_rejected[i] == 0 && this.is_served[i] == 0) { // Is a new task
						
						model.addConstr(InsertIfRemoved_ctr[i],GRB.EQUAL,0,"InsertIfRemovedConstraints_"+i);
					}
					
				}
			
				// Budget constraints (knapsack size):
				
					for(int r = 0;r<nRoutes;r++) {
						
						model.addConstr(budget_ctr[r],GRB.LESS_EQUAL,this.budgets.get(r),"KnapsackConstraints_"+r);
						
					}
					
			// Establish the sign:
					
				model.setObjective(objectiveExpr, GRB.MAXIMIZE);
					
			// Update the model:
					
				model.update();
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					 System.out.println("\t\t\tFinished building the multi knapsack model...");
					 System.out.println("\t\t\tAbout to start solving the multi knapsack model...");
				 }
				
			// Set time limit and # of threads:
				 
				SolverTimeLimit.setTimeLimit(model);
				model.set(GRB.IntParam.Threads, GlobalParameters.THREADS);
				 
				/**
				 if(GlobalParameters.PRINT_IN_CONSOLE) {
					 System.out.println("\t\t\tPrinting in the output folder the set partitioning model...");
					 model.write("./output/ReOptModel_"+".lp");	
				 }
				 */
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					 System.out.println("\t\t\tPrinting in the output folder the multi knapsack model...");
					 model.write("./output/MultiKnapsack_"+".lp");	
				 }
				//model.write("./output/MultiKnapsack_"+".lp");
				//System.exit(0);
				 
			//Solve model:
				 
				model.optimize();
				
			// Store the objective function:
				
				 objectiveFunction = model.get(GRB.DoubleAttr.ObjVal);
				
			// If required print the solution of this problem:
				 
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					
					System.out.println("\t\t\t\t Objective function: "+objectiveFunction);
					for(int i = 1;i<nRequests; i++) {
						
						if(this.is_accepted[i] == 0 && this.is_revealed[i] == 1 && this.is_rejected[i] == 0 && this.is_served[i] == 0) { // Is a new task
							
							for(int r = 0;r<nRoutes;r++) {
								
								if(insertion_costs.containsKey(r+"-"+i)) {
									
									if(insertion_costs.get(r+"-"+i) < Double.POSITIVE_INFINITY) {
										
										if(model.getVarByName("z_"+r+"-"+i).get(GRB.DoubleAttr.X) > 0.01) {
											
											System.out.println("\t\t\t\t Selected "+r+" - "+i+" - "+model.getVarByName("z_"+r+"-"+i).get(GRB.DoubleAttr.X));
										}
										
									}
									
								}
							}
						}
					}
					
				}
				
		}catch(Exception e) {
			
			System.out.println("Problem with the multi knapsack model");
			e.printStackTrace();
			System.exit(0);
			
		}
		
		
		
	}

	public HashMap<Integer,ArrayDistanceMatrix> getDriving_distances() {
		return driving_distances;
	}
	
}
