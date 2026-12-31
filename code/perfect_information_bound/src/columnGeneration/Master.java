package columnGeneration;



import java.io.IOException;
import java.util.ArrayList;
import branchAndPriceAndCut.DisallowOutsourcing;
import java.util.Set;
import java.util.HashSet;
import java.util.Hashtable;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.branchingDecisions.BranchingDecision;
import org.jorlib.frameworks.columnGeneration.io.TimeLimitExceededException;
import org.jorlib.frameworks.columnGeneration.master.AbstractMaster;
import org.jorlib.frameworks.columnGeneration.master.OptimizationSense;
import org.jorlib.frameworks.columnGeneration.master.cutGeneration.CutHandler;
import org.jorlib.frameworks.columnGeneration.util.OrderedBiMap;

import branchAndPriceAndCut.ImposeLowerBoundNumberPerProfile;
import branchAndPriceAndCut.ImposeUpperBoundNumberPerProfile;
import core.ArrayDistanceMatrix;
import core.InsertionHeuristic;
import core.NNHeuristic;
import core.OrderFirstSplitSecondHeuristic;
import core.Route;
import core.RouteAttribute;
import core.RoutePool;
import core.Split;
import dataStructures.DataHandler;
import dataStructures.GraphManager;
import dataStructures.Node;
import distanceMatrices.DepotToScheduledDrivingDistanceMatrix;
import distanceMatrices.DepotToScheduledDrivingTimesMatrix;
import distanceMatrices.DepotToScheduledWalkingDistancesMatrix;
import distanceMatrices.DepotToScheduledWalkingTimesMatrix;
import com.gurobi.gurobi.GRB;
import com.gurobi.gurobi.GRBColumn;
import com.gurobi.gurobi.GRBConstr;
import com.gurobi.gurobi.GRBEnv;
import com.gurobi.gurobi.GRBException;
import com.gurobi.gurobi.GRBLinExpr;
import com.gurobi.gurobi.GRBModel;
import com.gurobi.gurobi.GRBVar;
import msh.AssemblyFunction;
import msh.GurobiSetPartitioningSolver;
import msh.MSH;
import msh.OrderFirstSplitSecondSampling;
import parameters.GlobalParameters;
import pricingProblem.PricingProblem;
import split.SplitPLRP;

/**
 * This is an implementation of the master problem. 
 * 
 * @author nicolas.cabrera-malik
 *
 */
public final class Master extends AbstractMaster<CG, RoutePattern, PricingProblem, CGMasterData> {

	//Gurobi objects, constraints and dual variables:
	
	/**
	 * Gurobi environment and model
	 */
	private GRBEnv env;
	private GRBModel model;
	
	// CONSTRAINTS:
	
	/**
	 * Constraints that ensure that each sutomer is visited at least once
	 */

	private Hashtable<Integer,GRBConstr> serveCustomersConstr; 
	
	/**
	 * Constraints that guarantee the maximum number of workers for each profile is respected
	 */

	private GRBConstr[] maximumWorkConstr; 
	
	/**
	 * Minimum number of workers. Only exists after branching on the number of workers (null otherwise).
	 * CPLEX had one constraint with both limits; Gurobi needs two.
	 */

	private GRBConstr minimumWorkConstr;
	

	// DUAL VARIABLES:
	
	/**
	 * Hashtable for storing the dual variables for customer constraints: real values
	 */
	
	private static Hashtable<Integer,Double> duals_serveCustomersConstr;
	
	/**
	 * Dual variable for the maximum of workers constraints
	 */
	
	private static Double duals_maximumWorkConstr;

	//INEQUALITIES:
	
	/**
	 * Subset row inequalities dual variables: real values
	 */
		
	private static Hashtable<Integer,Double> duals_subset;
		
	
	// BOUNDS on the number of workers we can or we have to use, and the outsource variables
	
	private static int boundsNumberOfWorkers_LB = 0;
	
	private static int boundsNumberOfWorkers_UB = GlobalParameters.NUMBER_WORKERS;
	
	// ABOUT THE PATHS GENERATED SO FAR:
	
	/**
	 * List of paths created by now
	 */
	private static ArrayList<RoutePattern> paths;
	
	/** Routes in paths, so that a route is not added again at each node of the branch and price */
	private static Set<String> pathsKnown = new HashSet<String>();
	
	/** Branch and price: on-demand requests that must be served in the current node */
	private static Set<Integer> mustServe = new HashSet<Integer>();
	
	/** Branch and price with the corrections: the artificial routes do not use a worker */
	public static boolean realArtificialRoutes = false;
	
	/** Forgets the branching decisions of a previous instance. Call it before creating the master problem. */
	public static void resetBranching() {
		mustServe.clear();
		boundsNumberOfWorkers_LB = 0;
		boundsNumberOfWorkers_UB = GlobalParameters.NUMBER_WORKERS;
		CG.forbiddenArcs.clear();
		CG.fixedArcs.clear();
		CG.removedArcs.clear();
	}
	
	public static boolean mustBeServed(Node customer) {
		return customer.type.equals("Scheduled") || mustServe.contains(customer.id);
	}
	
	/**
	 * Stores the id of the last path
	 */
	private static int pathN;
	
	//For the tabu search:
	
	/**
	 * ArrayList to keep track of the method that created a certain column
	 */
	
	public static ArrayList<Integer> generator;
	
	/**
	 * Boolean variable: is set to false once the tabu search is not able to find new promising paths
	 */
	public static boolean use_tabu = true;
		
	/**
	 * ID's of the paths that are part of the current basis
	 */
	public static ArrayList<Integer>basisIndexes;
	
	/**
	 * ID's of the paths that are NOT part of the current basis 
	 */

	public static ArrayList<Integer>ceroRCIndexes;
	
	// MAIN METHODS:
	
	
	/** Constructor: receives our data model and a reference to our pricing problem**/
	
	public Master(CG modelData, PricingProblem pricingProblem, CutHandler<CG,CGMasterData> cutHandler) {
		super(modelData, pricingProblem, cutHandler,OptimizationSense.MINIMIZE);
	}

	/**
	 * This method initializes the master problem
	 * @param num
	 * @param ser
	 */
	public void initializeMaster() {
		
		// About the paths:
		
		pathN = 0;
		paths = new ArrayList<RoutePattern>();
		pathsKnown.clear();

		CG.number_pricing_solvedToOptimality = 0;
		basisIndexes = new ArrayList<Integer>();
		ceroRCIndexes = new ArrayList<Integer>();
		generator = new ArrayList<Integer>();

		// About the branching:
		
		CG.isForbidden = new int[GraphManager.number_customers+2][GraphManager.number_customers+2][2];
		for(int i = 0;i<=GraphManager.number_customers+1;i++) {
			for(int j = 0;j<=GraphManager.number_customers+1;j++) {
				CG.isForbidden[i][j][0] = 0;
				CG.isForbidden[i][j][1] = 0;
			}
		}
		
		
		
	}
	
	/**
	 * Create an initial solution for the CG. 
	 * We will start with back-and-forth routes to each customer without regards of the skills, tw, etc..
	 * @param pricingProblem pricing problem
	 * @return Initial solution
	 */
	public List<RoutePattern> getInitialSolution(PricingProblem pricingProblem){
		
		// Initialize the initial solution arraylist of paths:
		
		List<RoutePattern> initSolution = new ArrayList<>();
		
		// Iterate through each customer: 
		
		for(Node node : GraphManager.customer_nodes) {
			
			// Create the pattern of customers visited: (a_i) 
			
			int[] pattern = new int[GraphManager.number_customers];
			for(int i = 0;i < GraphManager.number_customers;i++) {
				pattern[i] = 0;
			}
			pattern[node.id - 1] = 1;
			
			// Reward of the pattern: 
			
			double reward = node.type.equals("OnDemand") ? -node.reward:0;
			double cost = GlobalParameters.FIXED_COST * 10;
			
			
			// Route array:
			
			ArrayList<Integer>route = new ArrayList<Integer>();
			route.add(0);
			route.add(node.id);
			route.add(0);
			
			// Create the route pattern (artificial): This one will never leave the pool during the BP procedure.
			
			RoutePattern column = new RoutePattern("Artificial",pricingProblem,realArtificialRoutes,pattern,"("+node.id+"-"+node.id+")",route,cost,-1,-1,-1,-1,0,100);
			
			// We add the path to the pool:
			
			//paths.add(column);
			pathN++;
			initSolution.add(column);
			generator.add(-1);
			
			// Create the route pattern: This one is not artificial. 
			String single = "("+GraphManager.end_depot.id+"-"+node.id+");("+node.id+"-"+GraphManager.end_depot.id+")";
			if(GraphManager.arcs.containsKey(GraphManager.start_depot.id+"-"+node.id) && isAllowed(single)) {
				cost = 2 * GraphManager.arcs.get(GraphManager.start_depot.id+"-"+node.id).getCost();
				RoutePattern column2 = new RoutePattern("Initialization",pricingProblem,false,pattern,single,route,cost,-1,-1,-1,-1,0,reward);
				
				// We add the path to the pool:
				
				pathN++;
				initSolution.add(column2);
				generator.add(-1);
			
			}
			

		}
		
		
		// Try to generate routes visiting the scheduled customers using the MSH!.
		
		try {
			List<RoutePattern> additionalColumns = callTheMSH(pricingProblem);
			for(RoutePattern column : additionalColumns) {
				initSolution.add(column);
			}
		}catch(Exception e) {
			e.printStackTrace();
			System.out.println("Problem with the MSH !");
			System.exit(0);
		}
				
		//Store the number of columns created on the initialization step
		
		CG.numColumns_iniStep = CG.numColumns;
		
		// Return the initial solution:
		
		return initSolution;
	}
	
	
	/**
	 * Checks if an initial route can be used: a route that breaks a rule makes the bound weaker.
	 */
	private static boolean isAllowed(String route) {
		return RouteRules.brokenRule(route) == null;
	}
	
	public List<RoutePattern> callTheMSH(PricingProblem pricingProblem) throws IOException {
		
		// Initialize the initial solution arraylist of paths:
		
			List<RoutePattern> newPaths = new ArrayList<>();
				
		// Main logic for the MSH !	
		
		
			// 2. Distance matrices:
			
			// Depot to customers driving distance matrix
			
				ArrayDistanceMatrix driving_distances = null;
				driving_distances = new DepotToScheduledDrivingDistanceMatrix();
				
			// Depot to customers driving distance matrix
				
				ArrayDistanceMatrix walking_distances = null;
				walking_distances = new DepotToScheduledWalkingDistancesMatrix();
	
			// Depot to customers driving times matrix
				
				ArrayDistanceMatrix driving_times = null;
				driving_times = new DepotToScheduledDrivingTimesMatrix();
				
			// Depot to customers walking times matrix
				
				ArrayDistanceMatrix walking_times = null;
				walking_times = new DepotToScheduledWalkingTimesMatrix();
			
					
			// 3. Initializes an array to store all the route pools. We will have one pool for each satellite/tspHeuristic
						
				ArrayList<RoutePool> pools = new ArrayList<RoutePool>();			
					
			// 4. Creates an assembler:
				
				AssemblyFunction assembler = null;
				assembler = new GurobiSetPartitioningSolver(DataHandler.number_customers,true);//GUROBI
	
			// 5. Initializes the MSH object with the assembler and the # of threads:
				
				MSH msh = new MSH(assembler,GlobalParameters.THREADS);	
				
			// 6. Initializes the split algorithm: 
				
				Split split = new SplitPLRP(driving_distances,driving_times,walking_distances,walking_times);	
				
			// 7. Number of iterations for each TSP heuristc:
				
				int num_iterations = (int) Math.ceil(GlobalParameters.MSH_NUM_ITERATIONS/8);
				if(num_iterations < 1) {
					num_iterations = 1;
				}
				
			// 8. Set-up of the sampling functions: 
				
				// With a high level of randomization:
					
					this.addSamplingFunctionsHighSE(driving_distances,pools,msh,split,num_iterations);
					
						
				// With a low level of randomization:
					
					this.addSamplingFunctionsLowSE(driving_distances,pools,msh,split,num_iterations);
							
			//11. Stops the clock for the initialization time:
	
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("End of the initialization step...");
				}
				
			//12. Sets the pools:
				
				msh.setPools(pools);
				
			//13. Sampling phase of MSH:
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("Start of the sampling step...");
				}
				
				// Sampling phase:
				
				msh.run_sampling();
		
				
				if(GlobalParameters.PRINT_IN_CONSOLE) {
					System.out.println("End of the sampling step...");
				}
				
			//14. Take all the columns created by the MSH, and add them as new routes to the CG/BPC procedure:
				
				for(RoutePool pool : pools) {
					
					Iterator<Route> iterator = pool.iterator();
					
					while(iterator.hasNext()) {
						
						Route r = iterator.next();
					
						//Create a new RoutePattern and add it to the pool:
						
						int[] pattern = new int[DataHandler.number_customers];
						ArrayList<Integer> arrayL = new ArrayList<Integer>();
						
						for(Integer pos : r.getRoute()) {
							if(pos > 0) {
								pattern[pos-1] = 1;
							}
							arrayL.add(pos);
						}
						
						String chain_format = "";
						double cost = (double)r.getAttribute(RouteAttribute.COST)-GlobalParameters.FIXED_COST;
						String chain = (String)r.getAttribute(RouteAttribute.CHAIN);
						chain = chain.replace(" 0 ", " "+(DataHandler.number_customers+1)+" ");
						chain = chain.replace("CD", ""+(DataHandler.number_customers+1));
						chain = chain.replace(" ", "");
						String[] parts = chain.split("[||]");
						
						for(int pos = 0; pos < parts.length; pos++) {
							
							if(parts[pos].length() > 0) {
								
								// Only driving:
								
									if(parts[pos].contains("->") && !parts[pos].contains("---")) {
									
										parts[pos] = parts[pos].replace("->", ";");
										String[] arcParts = parts[pos].split("[;]");
										for(int arc = 0; arc < arcParts.length-1; arc++) {
											if(!arcParts[arc].equals(arcParts[arc+1])) {
												chain_format+="("+arcParts[arc]+"-"+arcParts[arc+1]+");";
											}
										}
										
									}
								
								// Only walking:
								
									if(!parts[pos].contains("->") && parts[pos].contains("---")) {
									
										parts[pos] = parts[pos].replace("---", ";");
										String[] arcParts = parts[pos].split("[;]");
										for(int arc = 0; arc < arcParts.length-1; arc++) {
											chain_format+="("+arcParts[arc]+"_"+arcParts[arc+1]+");";
										}
										
									}
								
								// Mix between driving and walking:
								
									if(parts[pos].contains("->") && parts[pos].contains("---")) {
										
										parts[pos] = parts[pos].replace("---", ";");
										parts[pos] = parts[pos].replace("->", ":");
										
										int posInString = 0;
										String tail = "";
										String head = "";
										int mode = -1;
										int lastPos = -1;
										while(posInString < parts[pos].length()) {
											if(mode == -1) {
												if(parts[pos].charAt(posInString) == ':') {
													mode = 1;
													lastPos = posInString;
												}
												if(parts[pos].charAt(posInString) == ';') {
													mode = 2;
													lastPos = posInString;
												}
											}else {
												if(parts[pos].charAt(posInString) == ':') {
													if(!tail.equals(head)) {
														if(mode == 1) {
															chain_format+="("+tail+"-"+head+");";
														}else {
															chain_format+="("+tail+"_"+head+");";
														}
													}
													posInString = lastPos;
													mode = -1;
													tail = "";
													head = "";
												}
												if(parts[pos].charAt(posInString) == ';') {
													if(!tail.equals(head)) {
														if(mode == 1) {
															chain_format+="("+tail+"-"+head+");";
														}else {
															chain_format+="("+tail+"_"+head+");";
														}
													}
													posInString = lastPos;
													mode = -1;
													tail = "";
													head = "";
												}
											}
											
											if(mode == -1 && !(parts[pos].charAt(posInString) == ':') && !(parts[pos].charAt(posInString) == ';')) {
												tail += parts[pos].charAt(posInString);
											}else {
												if(!(parts[pos].charAt(posInString) == ':') && !(parts[pos].charAt(posInString) == ';')) {
													head += parts[pos].charAt(posInString);
												}
											}
											
											
											
											posInString++;
										}
										if(!tail.equals(head)) {
											if(mode == 1) {
												chain_format+="("+tail+"-"+head+");";
											}else {
												chain_format+="("+tail+"_"+head+");";
											}
										}
										
										
									}
								
							}
						
						}
						
						if(!isAllowed(chain_format)) {
							continue;
						}
						RoutePattern route = new RoutePattern("MSH", pricingProblem, false, pattern, chain_format, arrayL, cost, -1,-1,-1,-1,0,0);
						newPaths.add(route);
						
					//RoutePattern("Initialization",pricingProblem,false,pattern,"("+GraphManager.end_depot.id+"-"+node.id+");("+node.id+"-"+GraphManager.end_depot.id+")",route,reward,-1,-1,-1,-1,0);
						

					
					}
					
				}
		
		// Return the list:
			
			return newPaths;
	}
	
	/**
	 * Build the Gurobi problem. It builds the MP which is usually a linear program.
	 */
	@SuppressWarnings("deprecation")
	@Override
	protected CGMasterData buildModel() {
		try {
			
			// Create the Gurobi model, without output:
			 
				env = new GRBEnv(true);
				env.set(GRB.IntParam.OutputFlag, 0);
				env.start();
				model = new GRBModel(env);
			
			// Set number of threads that may be used by Gurobi:
			
				model.set(GRB.IntParam.Threads, GlobalParameters.THREADS); 
			
			// Primal simplex: the last basis stays feasible when columns are added, and runs can be repeated.
			// The default may run several methods at the same time and return different duals each time.
			
				model.set(GRB.IntParam.Method, GRB.METHOD_PRIMAL);
			
			// Define the objective (the coefficients are added with the columns):
			
				model.set(GRB.IntAttr.ModelSense, GRB.MINIMIZE);

			// Define constraints (visit all customers at least once):

				serveCustomersConstr = new Hashtable<Integer,GRBConstr>();
				
				for(Node customer : GraphManager.customer_nodes) {
					
					if(customer.type.equals("Scheduled")) {
						
						serveCustomersConstr.put(customer.id,model.addConstr(new GRBLinExpr(), GRB.EQUAL, 1, "ServeCustomer_"+customer.id));
						
					}
					
					if(customer.type.equals("OnDemand")) {
						
						serveCustomersConstr.put(customer.id,model.addConstr(new GRBLinExpr(), mustBeServed(customer) ? GRB.EQUAL : GRB.LESS_EQUAL, 1, "ServeCustomer_"+customer.id));
						
					}
					
				}
				
			// Define constraints (maximum number of workers):
				
				maximumWorkConstr = new GRBConstr[1];
						
				maximumWorkConstr[0] = model.addConstr(new GRBLinExpr(), GRB.LESS_EQUAL, boundsNumberOfWorkers_UB, "MaximumNumberOfWorkers");
				
				minimumWorkConstr = null;
				if(boundsNumberOfWorkers_LB > 0) {
					minimumWorkConstr = model.addConstr(new GRBLinExpr(), GRB.GREATER_EQUAL, boundsNumberOfWorkers_LB, "MinimumNumberOfWorkers");
				}
				
			// New columns can only refer to the constraints after an update:
				
				model.update();
	
			

		} catch (GRBException e) {
			e.printStackTrace();
		}

		//Define a container for the variables:
		
			Map<PricingProblem,OrderedBiMap<RoutePattern, GRBVar>> varMap=new LinkedHashMap<>();
			varMap.put(pricingProblems.get(0),new OrderedBiMap<>());

		//Return a new data object which will hold data from the Master Problem. Since we are not working with inequalities in this example,
		//we can simply return the default.
			
		return new CGMasterData(model,varMap);
	}

	/**
	 * Solve the Gurobi problem and return whether it was solved to optimality
	 */
	@SuppressWarnings("deprecation")
	@Override
	protected boolean solveMasterProblem(long timeLimit) throws TimeLimitExceededException {
		try {
			//Set time limit:
			
				double timeRemaining=Math.max(1,(timeLimit-System.currentTimeMillis())/1000.0);	
				model.set(GRB.DoubleParam.TimeLimit, timeRemaining); //set time limit in seconds
				
			//Potentially export the model:
				
				if(config.EXPORT_MODEL) model.write("./output/master_"+this.getIterationCount()+".lp");
				
			// Start the clock:
				
				double start_time = System.currentTimeMillis();
				
			//Solve the model:
				
				model.optimize();
				int status = model.get(GRB.IntAttr.Status);
				if(status != GRB.Status.OPTIMAL){
					if(status == GRB.Status.TIME_LIMIT) //Aborted due to time limit
						throw new TimeLimitExceededException();
					else {
						model.write("./output/master_"+this.getIterationCount()+".lp");
						throw new RuntimeException("Master problem solve failed! Status: "+ status);
					}
				}else{
					
					// Update the time on the master problem:
					
					CG.time_on_master += (System.currentTimeMillis()-start_time)/1000;
					
					// Capture the objective function:
					
					masterData.objectiveValue= model.get(GRB.DoubleAttr.ObjVal);
					
					//Capture the basic and non-basic variables:
					
					RoutePattern[] routePatterns=masterData.getVarMap().getKeysAsArray(new RoutePattern[masterData.getNrColumns()]);
					GRBVar[] vars=masterData.getVarMap().getValuesAsArray(new GRBVar[masterData.getNrColumns()]);
					double[] values= model.get(GRB.DoubleAttr.X, vars);
					basisIndexes = new ArrayList<Integer>();
					ceroRCIndexes = new ArrayList<Integer>();
					
					if(GlobalParameters.PRINT_IN_CONSOLE) {
						System.out.println("Current solution: ");
					}
					//Iterate over each column and add it to the solution if it has a non-zero value
					for(int i=0; i<routePatterns.length; i++){
						routePatterns[i].value=values[i];
						if(values[i]>=config.PRECISION){
							if(GlobalParameters.PRINT_IN_CONSOLE) {
								System.out.println(routePatterns[i].id+" - "+routePatterns[i].value+" - "+routePatterns[i].route+" - "+routePatterns[i].reward);
							}
						
							basisIndexes.add(i);
						}else {
							ceroRCIndexes.add(i);
						}
					}
					
				}
				
		} catch (GRBException e) {
				e.printStackTrace();
		}

		return true;
	}

	/**
	 * Store the dual information required by the pricing problems into the pricing problem object.
	 * This method is invoked after the MP has been solved. 
	 * The dual information required to solve the Pricing Porblem has to be passed.
	 */
	@Override
	public void initializePricingProblem(PricingProblem pricingProblem){
		try {
			
			// Customer constraints duals:
			
			duals_serveCustomersConstr = new Hashtable<Integer,Double>();
			for(Node customer : GraphManager.customer_nodes) {
				duals_serveCustomersConstr.put(customer.id, serveCustomersConstr.get(customer.id).get(GRB.DoubleAttr.Pi));
			}
			
			// Workers profiles constraints duals:
			
			duals_maximumWorkConstr = getDualNumberOfWorkers();
			

			pricingProblem.initPricingProblem(null);
		} catch (Exception e) {
			e.printStackTrace();
		}
	}
	
	/**
	 * Dual of the number of workers: the sum of the duals of its maximum and, if it exists, its minimum.
	 * Every route has a coefficient of 1 in both constraints.
	 */
	private double getDualNumberOfWorkers() throws GRBException {
		double dual = maximumWorkConstr[0].get(GRB.DoubleAttr.Pi);
		if(minimumWorkConstr != null) {
			dual += minimumWorkConstr.get(GRB.DoubleAttr.Pi);
		}
		return dual;
	}
	
	/**
	 * This method stores the dual variables of the current iteration
	 */
	public void replaceActualDuals() {
		try {
			
			// Customer constraints duals:
			
				duals_serveCustomersConstr = new Hashtable<Integer,Double>();
				for(Node customer : GraphManager.customer_nodes) {
					duals_serveCustomersConstr.put(customer.id, serveCustomersConstr.get(customer.id).get(GRB.DoubleAttr.Pi));
				}
						
			// Maximum number of workers constraints duals:
						
				duals_maximumWorkConstr = getDualNumberOfWorkers();
				//System.out.println("DualWorkers: "+duals_maximumWorkConstr);
				
			//Subset row inequalities
			
				duals_subset = new Hashtable<Integer,Double>();
				for(SubsetRowInequality subsetRowInequality:masterData.subsetRowInequalities.keySet()) {
					duals_subset.put(subsetRowInequality.id,masterData.subsetRowInequalities.get(subsetRowInequality).get(GRB.DoubleAttr.Pi));
				}
			
		} catch (Exception e) {
			e.printStackTrace();
		}
		
	}
	
	
	/**
	 * Function which adds a new column to the Gurobi problem.
	 * This method is invoked when a Pricing Problem generated a new column.
	 * That column most be added to the MP.
	 */
	@Override
	public void addColumn(RoutePattern column) {
		try {

			GRBColumn grbColumn = new GRBColumn();
				
			//Register column with customer demand constraints:
				
				for(Node customer : GraphManager.customer_nodes) {
					
					grbColumn.addTerm(column.yieldVector[customer.id-1], serveCustomersConstr.get(customer.id));
					
				}
				
				
			//Register column with available number of workers constraints:
					
				if(!column.isArtif) {
					grbColumn.addTerm(1, maximumWorkConstr[0]);
					if(minimumWorkConstr != null) {
						grbColumn.addTerm(1, minimumWorkConstr);
					}
				}
				
			// Register column with the subset row inequalities:
				
				for(SubsetRowInequality subsetRowInequality:masterData.subsetRowInequalities.keySet()) {
					int cuenta = 0;
					if(!subsetRowInequality.containsRoute(column.id)) {
						for(int i:subsetRowInequality.cutSet) {
							if(column.yieldVector[i-1] > 0) {
								cuenta++;
							}
						}
						if(cuenta >= 2) {
							subsetRowInequality.routes.add(column);
							subsetRowInequality.coefficients.add(cuenta);
							subsetRowInequality.routes_ids.add(column.id);
						}
					}
					if(cuenta >= 2) {
						grbColumn.addTerm(1, masterData.subsetRowInequalities.get(subsetRowInequality));
						
					}
				}
			
			//Create the variable and store it
				
				GRBVar var= model.addVar(0, GRB.INFINITY, column.reward, GRB.CONTINUOUS, grbColumn, "z_"+","+column.id);
				masterData.addColumn(column, var);
				
			// Add the path to the pool:
				

				if(pathsKnown.add(column.route)) {
					paths.add(column);
				}
		} catch (GRBException e) {
			e.printStackTrace();
		}
	}

	/**
	 * Return the solution, i.e columns with non-zero values in the Gurobi problem
	 */
	@Override
	public List<RoutePattern> getSolution() {
		List<RoutePattern> solution = new ArrayList<>();
		try {
			RoutePattern[] routePatterns = masterData.getVarMap().getKeysAsArray(new RoutePattern[masterData.getNrColumns()]);
			GRBVar[] vars = masterData.getVarMap().getValuesAsArray(new GRBVar[masterData.getNrColumns()]);
			double[] values = model.get(GRB.DoubleAttr.X, vars);
			
			//Iterate over each column and add it to the solution if it has a non-zero value
			for(int i=0; i<routePatterns.length; i++){
				routePatterns[i].value=values[i];
				if(values[i]>=config.PRECISION){
					solution.add(routePatterns[i]);
					basisIndexes.add(i);
				}else {
					ceroRCIndexes.add(i);
				}
			}
		} catch (GRBException e) {
			e.printStackTrace();
		}
		return solution;
	}

	/**
	 * Return the solution, i.e columns with non-zero values in the Gurobi problem
	 */
	public List<RoutePattern> getAllColumns() {
		List<RoutePattern> solution=new ArrayList<>();
		try {
			RoutePattern[] routePatterns=masterData.getVarMap().getKeysAsArray(new RoutePattern[masterData.getNrColumns()]);
			GRBVar[] vars=masterData.getVarMap().getValuesAsArray(new GRBVar[masterData.getNrColumns()]);
			double[] values= model.get(GRB.DoubleAttr.X, vars);

			//Iterate over each column and add it to the solution if it has a non-zero value
			for(int i=0; i<routePatterns.length; i++){
				routePatterns[i].value=values[i];
				solution.add(routePatterns[i]);
			}
		} catch (GRBException e) {
			e.printStackTrace();
		}
		return solution;
	}
	/**
	 * Close the Gurobi problem
	 */
	@Override
	public void close() {
		try {
			model.dispose();
			env.dispose();
		} catch (GRBException e) {
			throw new RuntimeException("Could not close the master problem", e);
		}
	}
	
	@Override
	public void branchingDecisionPerformed(@SuppressWarnings("rawtypes") BranchingDecision bd) {
		if(bd instanceof DisallowOutsourcing) {
			mustServe.add(((DisallowOutsourcing) bd).node.id);
		}
		this.close();
		if(bd instanceof ImposeLowerBoundNumberPerProfile) {
			ImposeLowerBoundNumberPerProfile branchDecision = (ImposeLowerBoundNumberPerProfile) bd;
			branchDecision.storePrevious(boundsNumberOfWorkers_LB);
			boundsNumberOfWorkers_LB = branchDecision.value;
		}
		if(bd instanceof ImposeUpperBoundNumberPerProfile) {
			ImposeUpperBoundNumberPerProfile branchDecision = (ImposeUpperBoundNumberPerProfile) bd;
			branchDecision.storePrevious(boundsNumberOfWorkers_UB);
			boundsNumberOfWorkers_UB = branchDecision.value;
		}
		
		masterData = this.buildModel();
		cutHandler.setMasterData(masterData); //Inform the cutHandler about the new master model
	}


	@Override
	public void branchingDecisionReversed(@SuppressWarnings("rawtypes") BranchingDecision bd) {
		if(bd instanceof DisallowOutsourcing) {
			mustServe.remove(((DisallowOutsourcing) bd).node.id);
		}
		
		if(bd instanceof ImposeLowerBoundNumberPerProfile) {
			ImposeLowerBoundNumberPerProfile branchDecision = (ImposeLowerBoundNumberPerProfile) bd;
			boundsNumberOfWorkers_LB = branchDecision.prevValue;
		}
		if(bd instanceof ImposeUpperBoundNumberPerProfile) {
			ImposeUpperBoundNumberPerProfile branchDecision = (ImposeUpperBoundNumberPerProfile) bd;
			boundsNumberOfWorkers_UB = branchDecision.prevValue;
		}
		
	}
	
	/**
	 * Checks whether there are any violated inequalities, thereby invoking the cut handler
	 * @return true if violated inqualities have been found (and added to the master problem)
	 */
	@Override
	public boolean hasNewCuts() {
		ArrayList<RoutePattern> solution=new ArrayList<>();
		try {
			RoutePattern[] routePatterns=masterData.getVarMap().getKeysAsArray(new RoutePattern[masterData.getNrColumns()]);
			GRBVar[] vars=masterData.getVarMap().getValuesAsArray(new GRBVar[masterData.getNrColumns()]);
			double[] values= model.get(GRB.DoubleAttr.X, vars);

			//Iterate over each column and add it to the solution if it has a non-zero value
			for(int i=0; i<routePatterns.length; i++){
				routePatterns[i].value=values[i];
				if(values[i]>=config.PRECISION){
					solution.add(routePatterns[i]);
				}
			}
			
		} catch (GRBException e) {
			e.printStackTrace();
		}
		masterData.currentSolution = solution;
		return super.hasNewCuts();
	}

	/**
	 * Print the solution if desired
	 */
	@Override
	public void printSolution() {
		System.out.println("Master solution:");
		for(RoutePattern cp : this.getSolution())
			System.out.println(cp);
	}

	/**
	 * Export the model to a file
	 */
	@Override
	public void exportModel(String fileName){
		try {
			model.write(config.EXPORT_MASTER_DIR + fileName);
		} catch (GRBException e) {
			e.printStackTrace();
		}
	}


	public static ArrayList<RoutePattern> getPaths() {
		return paths;
	}

	public static void setPaths(ArrayList<RoutePattern> paths) {
		Master.paths = paths;
	}

	public static int getPathN() {
		return pathN;
	}

	public static void setPathN(int pathN) {
		Master.pathN = pathN;
	}

	/**
	 * @return the duals_subset
	 */
	public static Hashtable<Integer, Double> getDuals_subset() {
		return duals_subset;
	}

	/**
	 * @return the duals_serveCustomersConstr
	 */
	public static Hashtable<Integer, Double> getDuals_serveCustomersConstr() {
		return duals_serveCustomersConstr;
	}

	/**
	 * @param duals_serveCustomersConstr the duals_serveCustomersConstr to set
	 */
	public static void setDuals_serveCustomersConstr(Hashtable<Integer, Double> duals_serveCustomersConstr) {
		Master.duals_serveCustomersConstr = duals_serveCustomersConstr;
	}

	/**
	 * @return the duals_maximumWorkConstr
	 */
	public static double getDuals_maximumWorkConstr() {
		return duals_maximumWorkConstr;
	}

	/**
	 * @param duals_maximumWorkConstr the duals_maximumWorkConstr to set
	 */
	public static void setDuals_maximumWorkConstr(double duals_maximumWorkConstr) {
		Master.duals_maximumWorkConstr = duals_maximumWorkConstr;
	}
	
	
	
	/**
	 * This methods adds the sampling functions with a high level of randomization selected by the user
	 * @param data
	 * @param distances_satellite_customers
	 * @param pools
	 * @param msh
	 * @param splits
	 * @param num_iterations
	 * @return
	 */
	public void addSamplingFunctionsHighSE(ArrayDistanceMatrix distances,ArrayList<RoutePool> pools,MSH msh, Split split,int num_iterations) {

		// Sets the seed for the generation of random numbers:
		
			Random random_nn = new Random(GlobalParameters.SEED+90+1000);
			Random random_ni = new Random(GlobalParameters.SEED+100+1000);
			Random random_fi = new Random(GlobalParameters.SEED+110+1000);
			Random random_bi = new Random(GlobalParameters.SEED+120+1000);
			
		// Initializes the tsp heuristics:
		
				// RNN:
				
				NNHeuristic nn = new NNHeuristic(distances);
				nn.setRandomized(true);
				nn.setRandomGen(random_nn);
				nn.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH_RN);
				nn.setInitNode(0);
				
				
			// RNI:
				
				InsertionHeuristic ni = new InsertionHeuristic(distances,"NEAREST_INSERTION");
				ni.setRandomized(true);
				ni.setRandomGen(random_ni);
				ni.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH);
				ni.setInitNode(0);
				
				
			// RNI:
				
				InsertionHeuristic fi = new InsertionHeuristic(distances,"FARTHEST_INSERTION");
				fi.setRandomized(true);
				fi.setRandomGen(random_fi);
				fi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH);
				fi.setInitNode(0);
			
				
			// BI:
				
				InsertionHeuristic bi = new InsertionHeuristic(distances,"BEST_INSERTION");
				bi.setRandomized(true);
				bi.setRandomGen(random_bi);
				bi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_HIGH);
				bi.setInitNode(0);
				
				
		// Set up heuristics:
				
			OrderFirstSplitSecondHeuristic nn_h = new OrderFirstSplitSecondHeuristic(nn, split);	
			OrderFirstSplitSecondHeuristic ni_h = new OrderFirstSplitSecondHeuristic(ni, split);
			OrderFirstSplitSecondHeuristic fi_h = new OrderFirstSplitSecondHeuristic(fi, split);
			OrderFirstSplitSecondHeuristic bi_h = new OrderFirstSplitSecondHeuristic(bi, split);
			
			
		// Creates sampling functions:
				
				
			OrderFirstSplitSecondSampling f_nn = new OrderFirstSplitSecondSampling(nn_h,num_iterations,("rnn_high"));
			OrderFirstSplitSecondSampling f_ni = new OrderFirstSplitSecondSampling(ni_h,num_iterations,("rni_high"));
			OrderFirstSplitSecondSampling f_fi = new OrderFirstSplitSecondSampling(fi_h,num_iterations,("rfi_high"));
			OrderFirstSplitSecondSampling f_bi = new OrderFirstSplitSecondSampling(bi_h,num_iterations,("rbi_high"));
			
		// Creates the route pools:
				
			RoutePool pool_nn = new RoutePool();
			RoutePool pool_ni = new RoutePool();
			RoutePool pool_fi = new RoutePool();
			RoutePool pool_bi = new RoutePool();
				
		// Adds the pools:
			
			pools.add(pool_nn);
			pools.add(pool_ni);
			pools.add(pool_fi);
			pools.add(pool_bi);
			
		// Sets the route pools for each heuristic:
			
			f_nn.setRoutePool(pool_nn);
			f_ni.setRoutePool(pool_ni);
			f_fi.setRoutePool(pool_fi);
			f_bi.setRoutePool(pool_bi);
				
			
		// Adds the sampling function:
				
			msh.addSamplingFunction(f_nn);
			msh.addSamplingFunction(f_ni);
			msh.addSamplingFunction(f_fi);
			msh.addSamplingFunction(f_bi);
			
		

	}
	
	/**
	 * This methods adds the sampling functions with a low level of randomization selected by the user
	 * @param data
	 * @param distances_satellite_customers
	 * @param pools
	 * @param msh
	 * @param splits
	 * @param num_iterations
	 * @return
	 */
	public void addSamplingFunctionsLowSE(ArrayDistanceMatrix distances,ArrayList<RoutePool> pools,MSH msh, Split split ,int num_iterations) {

		// Sets the seed for the generation of random numbers:
		
			Random random_nn = new Random(GlobalParameters.SEED+130+1000);
			Random random_ni = new Random(GlobalParameters.SEED+140+1000);
			Random random_fi = new Random(GlobalParameters.SEED+150+1000);
			Random random_bi = new Random(GlobalParameters.SEED+160+1000);
			
		// Initializes the tsp heuristics:
		
				// RNN:
				
				NNHeuristic nn = new NNHeuristic(distances);
				nn.setRandomized(true);
				nn.setRandomGen(random_nn);
				nn.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
				nn.setInitNode(0);
				
				
			// RNI:
				
				InsertionHeuristic ni = new InsertionHeuristic(distances,"NEAREST_INSERTION");
				ni.setRandomized(true);
				ni.setRandomGen(random_ni);
				ni.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
				ni.setInitNode(0);
				
				
			// RNI:
				
				InsertionHeuristic fi = new InsertionHeuristic(distances,"FARTHEST_INSERTION");
				fi.setRandomized(true);
				fi.setRandomGen(random_fi);
				fi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
				fi.setInitNode(0);
			
				
			// BI:
				
				InsertionHeuristic bi = new InsertionHeuristic(distances,"BEST_INSERTION");
				bi.setRandomized(true);
				bi.setRandomGen(random_bi);
				bi.setRandomizationFactor(GlobalParameters.MSH_RANDOM_FACTOR_LOW);
				bi.setInitNode(0);
				
				
		// Set up heuristics:
				
			OrderFirstSplitSecondHeuristic nn_h = new OrderFirstSplitSecondHeuristic(nn, split);	
			OrderFirstSplitSecondHeuristic ni_h = new OrderFirstSplitSecondHeuristic(ni, split);
			OrderFirstSplitSecondHeuristic fi_h = new OrderFirstSplitSecondHeuristic(fi, split);
			OrderFirstSplitSecondHeuristic bi_h = new OrderFirstSplitSecondHeuristic(bi, split);
			
			
		// Creates sampling functions:
				
				
			OrderFirstSplitSecondSampling f_nn = new OrderFirstSplitSecondSampling(nn_h,num_iterations,("rnn_high"));
			OrderFirstSplitSecondSampling f_ni = new OrderFirstSplitSecondSampling(ni_h,num_iterations,("rni_high"));
			OrderFirstSplitSecondSampling f_fi = new OrderFirstSplitSecondSampling(fi_h,num_iterations,("rfi_high"));
			OrderFirstSplitSecondSampling f_bi = new OrderFirstSplitSecondSampling(bi_h,num_iterations,("rbi_high"));
			
		// Creates the route pools:
				
			RoutePool pool_nn = new RoutePool();
			RoutePool pool_ni = new RoutePool();
			RoutePool pool_fi = new RoutePool();
			RoutePool pool_bi = new RoutePool();
				
		// Adds the pools:
			
			pools.add(pool_nn);
			pools.add(pool_ni);
			pools.add(pool_fi);
			pools.add(pool_bi);
			
		// Sets the route pools for each heuristic:
			
			f_nn.setRoutePool(pool_nn);
			f_ni.setRoutePool(pool_ni);
			f_fi.setRoutePool(pool_fi);
			f_bi.setRoutePool(pool_bi);
				
			
		// Adds the sampling function:
				
			msh.addSamplingFunction(f_nn);
			msh.addSamplingFunction(f_ni);
			msh.addSamplingFunction(f_fi);
			msh.addSamplingFunction(f_bi);
			

	}
	
}
