package msh;

import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Hashtable;
import java.util.IdentityHashMap;
import java.util.Iterator;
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
 * This class implements an assembler that maximizes the expected potential. 
 * 
 * It is used to assembly the initial routing plan at the start of the planning horizon.
 * 
 * It considers scheduled tasks and on-demand tasks generated on sampled scenarios.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class InitialSolutionPotentialBasedAssembler extends AssemblyFunction{
	
	/**
	 * Gurobi environment
	 */
	protected GRBEnv env;
	
	/**
	 * Number of scheduled tasks
	 */
	protected int nRequests;
	
	/**
	 * Indicates if the routes have terminals. where should we start the route?
	 */
	protected boolean hasTerminals;
	
	/**
	 * Reference to the data handler
	 */
	protected DataHandler data;
	
	/**
	 * Computes the stops, arrival times and parking spots of a route
	 */
	private final UnaryOperator<Route> route_metrics;
	
	private final Map<Route,RoutePotential> route_potentials = new IdentityHashMap<Route,RoutePotential>();
	
	/**
	 * Creates a new assembler
	 * @param env
	 * @param nRequests
	 * @param hasTerminals
	 */

	public InitialSolutionPotentialBasedAssembler(GRBEnv env, int nRequests,boolean hasTerminals,DataHandler data,UnaryOperator<Route> route_metrics){
		this.route_metrics = route_metrics;
		this.env = env;
		this.nRequests=nRequests;
		this.hasTerminals=hasTerminals;
		this.data = data;
	}

	/**
	 * This method assemblies a solution using the pools built during the sampling phase
	 */
	
	public Solution assembleSolution(Solution bound, ArrayList<RoutePool> pools) {
		
		// Step 1: Create some scenarios
		
		int num_scenarios = GlobalParameters.POTENTIAL_NUMBER_SCENARIOS;
		for(int i = 1; i <= num_scenarios; i++) {
			
			new MainGenerator(data,0.0, i);
			
		}
		
		// Step 2: Procedure to remove duplicates (Routes that are found by multiple pools).
		
			// Create a pool:
			
				RoutePool pool_f = new RoutePool();
	
			// Populate this new pool:
			
				for(RoutePool pool : pools) {
					
					Iterator<Route> iterator = pool.iterator();
						
					while(iterator.hasNext()) {
						
						Route r = iterator.next();
						pool_f.add(r);
						
					}
						
					
				}
				
		// Step 3: For each route and for each scenario, compute the expected number of requests we can insert:
				
			for(int scenario = 1; scenario <= num_scenarios; scenario++) {
				
				try {
				this.computeExpectedInsertion(scenario, pool_f);
				}catch(Exception e) {
					System.out.println("Error computing expected insertion gains");
					e.printStackTrace();
					System.exit(0);
				}
			}
		
		// Print the pool of paths (if selected by the user)
			
			if(GlobalParameters.PRINT_POOLS_TO_FILE) {
				String path = "./output/"+ "Pool"+ ".txt";
				try {
					PrintWriter pw = new PrintWriter(new File(path));
					pw.println("-----------------");
					Iterator<Route> iterator = pool_f.iterator();
						
					while(iterator.hasNext()) {
							
						Route r = iterator.next();
						pw.println(r.toString()+" - "+r.getAttribute(RouteAttribute.COST)+" - "+r.getAttribute(RouteAttribute.DURATION));
					}
					
					pw.close();
				}catch(Exception e) {
					System.out.println("Error printing the pools");
				}
				
			}
		
		
		// Gurobi model:
		
		 try {
 
			 if(GlobalParameters.PRINT_IN_CONSOLE) {
				 System.out.println("\t\tBuilding the potential based model...");
			 }
			 
			// Create the model:
				
			 	GRBModel model = new GRBModel(env);
				model.set(GRB.IntParam.OutputFlag,0);

			 //Create covering/partitioning constraints and objective function

			 	GRBLinExpr[] partitioning_ctr = new GRBLinExpr[nRequests];
			 	GRBLinExpr maxNumberWorkers_ctr = new GRBLinExpr();
				GRBLinExpr objectiveExpr = new GRBLinExpr();
				
			// Initializes the constraints:
				
				for(int i = 0;i<nRequests; i++) {
					partitioning_ctr[i] = new GRBLinExpr();
				}
				maxNumberWorkers_ctr = new GRBLinExpr();
				
				
			int start,end;

			// SE routes:
			
			Iterator<Route> iterator = pool_f.iterator();
			while(iterator.hasNext()) {
			
				// Recover the route:
				
				Route r = iterator.next();
				
				// Creates the variable y: 
				
				
				model.addVar(0, 1, ((double)r.getAttribute(RouteAttribute.POTENTIAL)/num_scenarios),GRB.BINARY, "y_"+pool_f.getHashCode().compute(r));
				
			}
			
			// Updates the model:
			
				model.update();
			
			//Add terms to the covering/partitioning constraints and objective function
				
				iterator = pool_f.iterator();
				while(iterator.hasNext()) {
				
					// Recover the route:
					
						Route r = iterator.next();
					
					// Updates the objective function:
						
						objectiveExpr.addTerm(((double)r.getAttribute(RouteAttribute.POTENTIAL)/num_scenarios), model.getVarByName("y_"+pool_f.getHashCode().compute(r)));
						
					// Initialize the variables:
						
						model.getVarByName("y_"+pool_f.getHashCode().compute(r)).set(GRB.DoubleAttr.Start, 0.0); //We set them all to 0 (initially)
						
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
							partitioning_ctr[route.get(i)-1].addTerm(1,model.getVarByName("y_"+pool_f.getHashCode().compute(r)));
						}
						
						maxNumberWorkers_ctr.addTerm(1, model.getVarByName("y_"+pool_f.getHashCode().compute(r)));
	
	
				}
			
			
			//Add remaining constraints to the model
			
				for(int i = 0;i<nRequests; i++) {
					model.addConstr(partitioning_ctr[i],GRB.EQUAL,1,"ServeCustomer_"+i);
				}
				model.addConstr(maxNumberWorkers_ctr,GRB.LESS_EQUAL,GlobalParameters.NUMBER_WORKERS,"MaxNumberOfWorkers");
				
			// Establish the sign:
			
				model.setObjective(objectiveExpr, GRB.MAXIMIZE); //MAXIMIZE THE POTENTIAL
			
			// Update the model:
			
				model.update();
			
			// WARM START:
			
				VRPSolution initialSolution = (VRPSolution) bound;
				for(Route route : initialSolution.getRoutes()) {
					int routeCode = pool_f.getHashCode().compute(route);
					model.getVarByName("y_"+routeCode).set(GRB.DoubleAttr.Start, 1.0);
				}
				
			//Hide the output 
			
			 if(GlobalParameters.PRINT_IN_CONSOLE) {
				 System.out.println("\t\tPrinting in the output folder the potential based model...");
				 model.write("./output/PotentialBasedModel"+".lp");	
			 }
			
			 if(GlobalParameters.PRINT_IN_CONSOLE) {
				 System.out.println("\t\tFinished building the potential based model...");
				 System.out.println("\t\tAbout to start solving the potential based model...");
			 }
			 
			// Set time limit and # of threads:
				 
				 model.set(GRB.DoubleParam.TimeLimit,GlobalParameters.MSH_ASSEMBLY_TIME_LIMIT);
				 model.set(GRB.IntParam.Threads, GlobalParameters.THREADS);
				 
			 
			//Solve model:
			 
				 model.optimize();
			
				 if(GlobalParameters.PRINT_IN_CONSOLE) {
					 System.out.println("\t\tFinished building the potential based model...");
				 }
			 
			//Store the solution:
			 
				 // Objective function value:
				 
				 objectiveFunction = model.get(GRB.DoubleAttr.ObjVal);
				 
				 // Routes and loads:
				 
					 solution = new ArrayList<Route>();
					 
				// Iterate overall the routes:
	
					 iterator = pool_f.iterator();
						
						while(iterator.hasNext()) {
						
							Route r = iterator.next();
							if(model.getVarByName("y_"+pool_f.getHashCode().compute(r)).get(GRB.DoubleAttr.X) > 0.5){
								solution.add(r);
							}
						}
				 
 
		} catch (GRBException e) {
			e.printStackTrace();
			System.out.println("Problem is infeasible with this number of workers: "+GlobalParameters.NUMBER_WORKERS);
			System.exit(0);
		}
		 
		
		return null;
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
			
			RoutePotential potential = route_potentials.computeIfAbsent(r, route -> new RoutePotential(route_metrics.apply(route), 0));
			int inserted = potential.countInsertions(data_new.ondemand_nodes, data_new.arcs, true);
			r.setAttribute(RouteAttribute.POTENTIAL, (double) r.getAttribute(RouteAttribute.POTENTIAL) + inserted);
		}
		
		
	}
	
}
