package msh;

import java.io.File;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Iterator;

import core.Route;
import core.RouteAttribute;
import core.RoutePool;
import core.Solution;
import parameters.GlobalParameters;
import com.gurobi.gurobi.GRB;
import com.gurobi.gurobi.GRBEnv;
import com.gurobi.gurobi.GRBException;
import com.gurobi.gurobi.GRBLinExpr;
import com.gurobi.gurobi.GRBModel;

/**
 * This class implements an assembler that maximizes the minimum arrival time to the depot.
 * 
 * It is used to assembly the initial routing plan at the start of the planning horizon.
 * 
 * It only considers the scheduled tasks.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class InitialSolutionMaxMinArrivalTime extends AssemblyFunction{

	/**
	 * Gurobi environment
	 */
	protected GRBEnv env;
	
	// Number of scheduled tasks:
	protected int nRequests;
	
	// When should we start to consider a route?
	protected boolean hasTerminals;

	/**
	 * This methods builds a new assembler
	 * @param env
	 * @param nRequests
	 * @param hasTerminals
	 */
	public InitialSolutionMaxMinArrivalTime(GRBEnv env, int nRequests,boolean hasTerminals){
		this.env = env;
		this.nRequests=nRequests;
		this.hasTerminals=hasTerminals;
	}

	/**
	 * This method solves the set partitioning based model using as an input
	 * the pool of routes built during the sampling phase
	 * 
	 */
	public Solution assembleSolution(Solution bound, ArrayList<RoutePool> pools) {
		
		// Procedure to remove duplicates (Routes that are found by multiple pools).
		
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
				 System.out.println("\t\tBuilding the set partitioning model...");
			 }
			 
			// Create the model:
				
			 	GRBModel model = new GRBModel(env);
				model.set(GRB.IntParam.OutputFlag,0);

			 //Create covering/partitioning constraints and objective function

			 	GRBLinExpr[] partitioning_ctr = new GRBLinExpr[nRequests];
			 	GRBLinExpr[] maxPathsWorker_ctr = new GRBLinExpr[GlobalParameters.NUMBER_WORKERS];
				GRBLinExpr objectiveExpr = new GRBLinExpr();
				GRBLinExpr[] maxmin_ctr = new GRBLinExpr[GlobalParameters.NUMBER_WORKERS];
				
			// Initializes the constraints:
				
				for(int i = 0;i<nRequests; i++) {
					partitioning_ctr[i] = new GRBLinExpr();
				}
				for(int i = 0;i<GlobalParameters.NUMBER_WORKERS; i++) {
					maxmin_ctr[i] = new GRBLinExpr();
					maxPathsWorker_ctr[i] = new GRBLinExpr();
					
					// Creates the variable x: 1: if we use the worker, 0 otherwise
					
					model.addVar(0, 1, 0.0,GRB.BINARY, "x_"+i);
					
				}
				
				
			int start,end;

			for(int worker = 0; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
				
				// SE routes:
				Iterator<Route> iterator = pool_f.iterator();
				while(iterator.hasNext()) {
				
					// Recover the route:
					
					Route r = iterator.next();
					
					// Creates the variable y: 
					
					
					model.addVar(0, 1, 0.0,GRB.BINARY, "y_"+pool_f.getHashCode().compute(r)+"_"+worker);
						
					
				}
				
			}
			
			// Add the variable z:
			
			model.addVar(0, GlobalParameters.ROUTE_DURATION_LIMIT, 1.0, GRB.CONTINUOUS, "z");
			
			// Update the model:
			
			model.update();
			
			// Modify the objective function: maximize z
			
			objectiveExpr.addTerm(1.0, model.getVarByName("z"));
			
			//Add terms to the covering/partitioning constraints and objective function
				
			for(int worker = 0; worker < GlobalParameters.NUMBER_WORKERS; worker++) {
				
				Iterator<Route> iterator = pool_f.iterator();
				
				while(iterator.hasNext()) {
				
					// Recover the route:
					
						Route r = iterator.next();
					
					// WARM START:
						
						model.getVarByName("y_"+pool_f.getHashCode().compute(r)+"_"+worker).set(GRB.DoubleAttr.Start, 0.0); //We set them all to 0 (initially)
						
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
							partitioning_ctr[route.get(i)-1].addTerm(1,model.getVarByName("y_"+pool_f.getHashCode().compute(r)+"_"+worker));
						}
						
						maxPathsWorker_ctr[worker].addTerm(1, model.getVarByName("y_"+pool_f.getHashCode().compute(r)+"_"+worker));
						
						maxmin_ctr[worker].addTerm((double)r.getAttribute(RouteAttribute.DURATION), model.getVarByName("y_"+pool_f.getHashCode().compute(r)+"_"+worker));

				
				}
				
				maxmin_ctr[worker].addTerm(-1, model.getVarByName("z"));
				maxmin_ctr[worker].addTerm(-GlobalParameters.ROUTE_DURATION_LIMIT, model.getVarByName("x_"+worker));
				maxPathsWorker_ctr[worker].addTerm(-1, model.getVarByName("x_"+worker));
				
				// Modify the objective function: maximize z + \sum_workers (x_w * route_duration_limit)
				
				objectiveExpr.addTerm(GlobalParameters.ROUTE_DURATION_LIMIT, model.getVarByName("x_"+worker));
			}
			
			//Add remaining constraints to the model
			
			for(int i = 0;i<nRequests; i++) {
				model.addConstr(partitioning_ctr[i],GRB.EQUAL,1,"ServeCustomer_"+i);
			}
			for(int i = 0;i<GlobalParameters.NUMBER_WORKERS; i++) {
				model.addConstr(maxmin_ctr[i],GRB.GREATER_EQUAL,-GlobalParameters.ROUTE_DURATION_LIMIT,"MaxMinWorker_"+i);
				model.addConstr(maxPathsWorker_ctr[i],GRB.LESS_EQUAL,0,"MaxPathsPerWorker_"+i);	
			}
			
			// Establish the sign:
			
			model.setObjective(objectiveExpr, GRB.MAXIMIZE);
			
			// Update the model:
			
			model.update();
			
		
			 if(GlobalParameters.PRINT_IN_CONSOLE) {
				 System.out.println("\t\tFinished building the set partitioning model...");
				 System.out.println("\t\tAbout to start solving the set partitioning model...");
			 }
			 
			// Set time limit and # of threads:
				 
				 model.set(GRB.DoubleParam.TimeLimit,GlobalParameters.MSH_ASSEMBLY_TIME_LIMIT);
				 model.set(GRB.IntParam.Threads, GlobalParameters.THREADS);
				 
			 
			//Solve model:
			 
			model.optimize();
			
			 if(GlobalParameters.PRINT_IN_CONSOLE) {
				 System.out.println("\t\tFinished solving the set partitioning model...");
			 }
			 
			//Store the solution:
			 
			 // Objective function value:
			 
			 objectiveFunction = model.get(GRB.DoubleAttr.ObjVal);
			 if(GlobalParameters.PRINT_IN_CONSOLE) {
				 System.out.println("\t\tThe objective function was: "+objectiveFunction);
			 }
			 // Routes and loads:
			 
				 solution = new ArrayList<Route>();
				 
			// Iterate overall the routes:
				 
				 for(int worker = 0; worker < GlobalParameters.NUMBER_WORKERS;worker++) {
					 Iterator<Route> iterator = pool_f.iterator();
						
						while(iterator.hasNext()) {
						
							Route r = iterator.next();
							if(model.getVarByName("y_"+pool_f.getHashCode().compute(r)+"_"+worker).get(GRB.DoubleAttr.X) > 0.5){
								solution.add(r);
							}
						} 
				 }
				 
				 
 
		} catch (GRBException e) {
			e.printStackTrace();
			System.out.println("Problem is infeasible with this number of workers");
			System.exit(0);
		}
		 
		
		return null;
	}
	
}
