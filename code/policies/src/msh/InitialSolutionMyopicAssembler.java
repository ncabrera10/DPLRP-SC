package msh;

import java.io.File;
import java.io.PrintWriter;
import java.util.ArrayList;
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
 * This class implements an assembler that minimizes the total cost or the total driving distance.
 * 
 * It is used to assembly the initial routing plan at the start of the planning horizon.
 * 
 * It only considers the scheduled tasks.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class InitialSolutionMyopicAssembler extends AssemblyFunction{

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
	 * Creates a new assembler
	 * @param env
	 * @param nRequests
	 * @param hasTerminals
	 */

	public InitialSolutionMyopicAssembler(GRBEnv env, int nRequests,boolean hasTerminals){
		this.env = env;
		this.nRequests=nRequests;
		this.hasTerminals=hasTerminals;
	}

	/**
	 * This method assemblies a solution using the pools built during the sampling phase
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
				
			
				model.addVar(0, 1, (double)r.getAttribute(RouteAttribute.COST),GRB.BINARY, "y_"+pool_f.getHashCode().compute(r));
				
			}
			
			// Updates the model:
			
				model.update();
			
			//Add terms to the covering/partitioning constraints and objective function
				
				iterator = pool_f.iterator();
				while(iterator.hasNext()) {
				
					// Recover the route:
					
						Route r = iterator.next();
					
					// Updates the objective function:
						
						
						objectiveExpr.addTerm(((double)r.getAttribute(RouteAttribute.COST)), model.getVarByName("y_"+pool_f.getHashCode().compute(r)));
						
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
			
				model.setObjective(objectiveExpr, GRB.MINIMIZE);
			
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
				 System.out.println("\t\tPrinting in the output folder the set partitioning model...");
				 model.write("./output/SetPartitioningModel"+".lp");	
			 }
			 model.write("./output/SetPartitioningModel"+".lp");	
			 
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
					 System.out.println("\t\tFinished building the set partitioning model...");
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
			System.out.println("Problem is infeasible with this number of workers");
			System.exit(0);
		}
		 
		
		return null;
	}
	
}
