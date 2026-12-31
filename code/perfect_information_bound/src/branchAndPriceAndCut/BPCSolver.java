package branchAndPriceAndCut;


import java.io.File;
import java.io.FileNotFoundException;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Hashtable;
import java.util.List;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.AbstractBranchCreator;
import org.jorlib.frameworks.columnGeneration.master.cutGeneration.CutHandler;
//import org.jorlib.frameworks.columnGeneration.colgenMain.ColGen;
//import org.jorlib.frameworks.columnGeneration.io.SimpleBAPLogger;
//import org.jorlib.frameworks.columnGeneration.io.SimpleCGLogger;
//import org.jorlib.frameworks.columnGeneration.io.SimpleDebugger;
//import org.jorlib.frameworks.columnGeneration.io.SimpleDebugger;
//import org.jorlib.frameworks.columnGeneration.io.TimeLimitExceededException;
import org.jorlib.frameworks.columnGeneration.pricing.AbstractPricingProblemSolver;

import columnGeneration.Master;
import columnGeneration.CG;
import dataStructures.DataHandler;
import dataStructures.GraphManager;
import dataStructures.Node;
import columnGeneration.CGMasterData;
import columnGeneration.RoutePattern;
import columnGeneration.RouteRules;
import columnGeneration.SubsetRowInequalityGenerator;
import com.gurobi.gurobi.GRB;
import com.gurobi.gurobi.GRBColumn;
import com.gurobi.gurobi.GRBConstr;
import com.gurobi.gurobi.GRBEnv;
import com.gurobi.gurobi.GRBException;
import com.gurobi.gurobi.GRBLinExpr;
import com.gurobi.gurobi.GRBModel;
import com.gurobi.gurobi.GRBVar;
import parameters.GlobalParameters;
import pricingProblem.PricingProblem;
import pricingProblem.PricingProblem_Solver;

/**
 * Simple solver class which solves the CG Problem through Branch-price-and-cut.
 * 
 */
public final class BPCSolver {

	/**
	 * The main data storage:
	 */
	private final CG dataModel;

	/**
	 * Upper bound on the objective function
	 */
	private double upperBound;
	
	/** True if the search ended: the bound is then the exact maximum. False after a time limit or an error. */
	private boolean finished = false;
	
	/** Value of the best integer solution */
	private double bestSolution = Double.MAX_VALUE;
	
	/** Bound of the first node: the linear relaxation. Not a number if the first node did not end. */
	private double relaxation = Double.NaN;
	
	public double getRelaxation() {
		return relaxation;
	}
	
	private List<RoutePattern> routes = new ArrayList<RoutePattern>();
	
	public List<RoutePattern> getRoutes() {
		return routes;
	}
	
	/**
	 * Checks the best integer solution from its routes only: the rules of each route, the number of workers,
	 * the scheduled requests, and the number of on-demand requests. Returns "ok" or the first problem.
	 */
	public String checkBestSolution() {
		if(routes.size() > GlobalParameters.NUMBER_WORKERS) {
			return "too many routes: "+routes.size();
		}
		int[] visits = new int[GraphManager.number_customers+1];
		for(RoutePattern route : routes) {
			String rule = RouteRules.brokenRule(route.route);
			if(rule != null) {
				return route.route+": "+rule;
			}
			java.util.Set<Integer> served = new java.util.HashSet<Integer>();
			for(String step : route.route.replaceAll("[()]", "").split(";")) {
				int head = Integer.parseInt(step.split("[-_]")[1]);
				if(head >= 1 && head <= GraphManager.number_customers) {
					served.add(head);
				}
			}
			for(int id : served) {
				visits[id]++;
			}
		}
		double value = 0;
		for(Node customer : GraphManager.customer_nodes) {
			boolean scheduled = customer.type.equals("Scheduled");
			if(visits[customer.id] > 1 || (scheduled && visits[customer.id] == 0)) {
				return "request "+customer.id+" served "+visits[customer.id]+" times";
			}
			value += scheduled ? 0 : visits[customer.id] * customer.reward;
		}
		return Math.abs(value + bestSolution) > 0.001 ? "value "+value+" instead of "+(-bestSolution) : "ok";
	}
	
	public boolean isFinished() {
		return finished;
	}
	
	public double getBestSolution() {
		return bestSolution;
	}
	
	/**
	 * Lower bound on the objective function
	 */
	private double lowerBound;
	
	/**
	 * Number of paths found
	 */
	private int numberOfPaths;
	
	/**
	 * Number of column generations done
	 */
	private int numberOfIterations;
	
	/**
	 * Number of nodes processed
	 */
	private int numberOfProcessedNodes;
	
	/**
	 * Number of columns created 
	 */
	private int numberOfColumnsCreated;
	
	/**
	 * Creates a CG solver
	 * @param dataModel
	 */
	public BPCSolver(CG dataModel){
		
		//Initializes the data model
		
		this.dataModel = dataModel;
		
		//Create a cutHandler, then create a Subtour AbstractInequality Generator and add it to the handler
		
		CutHandler<CG,CGMasterData> cutHandler = new CutHandler<>();
		SubsetRowInequalityGenerator cutGen = new SubsetRowInequalityGenerator(dataModel);
		cutHandler.addCutGenerator(cutGen);
							
		//Create the pricing problem
	
		PricingProblem pricingProblem = new PricingProblem(dataModel, "PA");
		List<PricingProblem> pricingProblems = new ArrayList<>();
		pricingProblems.add(pricingProblem);
		
		//Create the master problem
		
		Master.resetBranching();
		Master master=new Master(dataModel, pricingProblem,cutHandler);
		master.initializeMaster();
		
		//Define which solvers to use
		
		List<Class<? extends AbstractPricingProblemSolver<CG, RoutePattern, PricingProblem>>> solvers= Collections.singletonList(PricingProblem_Solver.class);

		//Define an upper bound (stronger is better). In this case we simply sum the demands, i.e. cut each final from its own raw (Rather poor initial solution).
		
		double upperBound=Double.MAX_VALUE;

		//Create a set of initial columns.
		
		Master.realArtificialRoutes = true;
		List<RoutePattern> initSolution=master.getInitialSolution(pricingProblem);
		Master.realArtificialRoutes = false;
		
		double lowerBound = -1*DataHandler.total_reward;
		
		//Define Branch creators
		//List<? extends AbstractBranchCreator<CG,RoutePattern,PricingProblem>> branchCreators= Arrays.asList(new BranchOnArcFlow(dataModel, pricingProblems),new BranchOnOutsourceVariables(dataModel,pricingProblems),new BranchOnNumberOfWorkers(dataModel,pricingProblems));
		//List<? extends AbstractBranchCreator<CG,RoutePattern,PricingProblem>> branchCreators= Arrays.asList(new BranchOnNumberOfWorkers(dataModel,pricingProblems),new BranchOnArcFlow(dataModel, pricingProblems),new BranchOnOutsourceVariables(dataModel,pricingProblems));
		
		List<? extends AbstractBranchCreator<CG,RoutePattern,PricingProblem>> branchCreators=null;
		branchCreators= Arrays.asList(new BranchOnArcFlow(dataModel, pricingProblems),new BranchOnNumberOfWorkers(dataModel,pricingProblems),new BranchOnOutsourceVariables(dataModel,pricingProblems));
		
		
		
		if(GlobalParameters.BRANCH_ON_SERVICE_FIRST) {
			branchCreators= Arrays.asList(new BranchOnOutsourceVariables(dataModel,pricingProblems),new BranchOnArcFlow(dataModel, pricingProblems),new BranchOnNumberOfWorkers(dataModel,pricingProblems));
		}
		
		//Create a branch and price instance 
		BranchAndPrice bap = new BranchAndPrice(dataModel,master,pricingProblems,solvers,branchCreators,upperBound,lowerBound,initSolution);
		
		//Create the listener for the integer heuristic
		IntegerHeuristic integerHeuristic = new IntegerHeuristic(bap);
		bap.addBranchAndPriceEventListener(integerHeuristic);
		bap.setIntegerHeuristic(integerHeuristic);
		
		/**
		 * The ColGen class manages the entire procedure by invoking the MP and PP iteratively. 
		 */

		//OPTIONAL: add a debugger
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			@SuppressWarnings("unused")
			SimpleDebugger debugger=new SimpleDebugger(bap,true);
			//OPTIONAL: add a logger
			@SuppressWarnings("unused")
			SimpleBAPLogger logger=new SimpleBAPLogger(bap, new File("./output/Logfile-"+DataHandler.getData_file()+".log"));

		}
		
		try {
			bap.runBranchAndPrice(System.currentTimeMillis()+GlobalParameters.BAP_TIME_LIMIT_SEC*1000);
			if(!bap.isOptimal()) {
				integerHeuristic.runAfterTimeLimit();
			}
			//Store some relevant info:

			this.setLowerBound(bap.getLowerBoundOnObjective());
			this.finished = bap.isOptimal();
			this.routes = bap.getSolution();
			this.relaxation = bap.isRootNodeSolved() ? bap.getBoundRootNode() : Double.NaN;
			this.bestSolution = bap.getObjective();
			this.setNumberOfIterations(bap.getTotalNrIterations());
			this.setNumberOfPaths(initSolution.size());
			this.setNumberOfColumnsCreated(bap.getTotalGeneratedColumns());
			this.setNumberOfProcessedNodes(bap.getNumberOfProcessedNodes());
			if(this.getLowerBound() < 0.1 && CG.lowerBound_rootNode > 0) {
				this.setLowerBound(CG.lowerBound_rootNode);
			}
			//Print solution:
			if(GlobalParameters.PRINT_IN_CONSOLE) {
				System.out.println("================ Solution ================");
				//List<RoutePattern> solution=bap.getSolution();
				System.out.println("BAP Upper bound: "+bap.getUpperBoundOnObjective());
				System.out.println("BAP Lower bound: "+bap.getLowerBoundOnObjective());
				System.out.println("Number of iterations: "+bap.getTotalNrIterations());
				System.out.println("Time spent on master: "+bap.getMasterSolveTime()+" time spent on pricing: "+bap.getPricingSolveTime());
				if(bap.hasSolution()) {
					System.out.println("Solution is optimal: "+bap.isOptimal());
					System.out.println("Columns (only non-zero columns are returned):");
					//for(RoutePattern column : solution) {
						//if(column.value > 0) {
							//System.out.println(column);
						//}
					//}
				}	
			}
			try {
				printFinalIntegerSolution(bap.getSolution());
			} catch (GRBException e) {
				e.printStackTrace();
			}
			//Clean up:
			bap.close(); //This closes both the master and pricing problems
			cutHandler.close();
		} catch (NullPointerException e){
			System.out.println("Null pointer exception ");
			e.printStackTrace();
			if(this.getLowerBound() < 0.1 && CG.lowerBound_rootNode > 0) {
				this.setLowerBound(CG.lowerBound_rootNode);
			}
			bap.close(); //This closes both the master and pricing problems
			cutHandler.close();
		}catch (RuntimeException e){
			System.out.println("Run time exception ");
			e.printStackTrace();
			if(this.getLowerBound() < 0.1 && CG.lowerBound_rootNode > 0) {
				this.setLowerBound(CG.lowerBound_rootNode);
			}
			try {
				printFinalIntegerSolution(bap.getSolution());
			} catch (GRBException e2) {
				e2.printStackTrace();
			}
			bap.close(); //This closes both the master and pricing problems
			cutHandler.close();
		}catch (OutOfMemoryError e){
			e.printStackTrace();
			System.out.println("Out of memory");
			if(this.getLowerBound() < 0.1 && CG.lowerBound_rootNode > 0) {
				this.setLowerBound(CG.lowerBound_rootNode);
			}
			try {
				printFinalIntegerSolution(bap.getSolution());
			} catch (GRBException e2) {
				e2.printStackTrace();
			}
			bap.close(); //This closes both the master and pricing problems
			cutHandler.close();
		}
		
		
		
		
	}

	/**
	 * The main method (in case we want to run it from here..)
	 * @param args
	 */

	public static void main(String[] args){
		CG cs=new CG();
		new BPCSolver(cs);
	}


	/**
	 * Returns the data model
	 * @return
	 */
	public CG getDataModel() {
		return dataModel;
	}

	/**
	 * @return the upperBound
	 */
	public double getUpperBound() {
		return upperBound;
	}

	/**
	 * @param upperBound the upperBound to set
	 */
	public void setUpperBound(double upperBound) {
		this.upperBound = upperBound;
	}

	/**
	 * @return the lowerBound
	 */
	public double getLowerBound() {
		return lowerBound;
	}

	/**
	 * @param lowerBound the lowerBound to set
	 */
	public void setLowerBound(double lowerBound) {
		this.lowerBound = lowerBound;
	}

	/**
	 * @return the numberOfPaths
	 */
	public int getNumberOfPaths() {
		return numberOfPaths;
	}

	/**
	 * @param numberOfPaths the numberOfPaths to set
	 */
	public void setNumberOfPaths(int numberOfPaths) {
		this.numberOfPaths = numberOfPaths;
	}

	/**
	 * @return the numberOfIterations
	 */
	public int getNumberOfIterations() {
		return numberOfIterations;
	}

	/**
	 * @param numberOfIterations the numberOfIterations to set
	 */
	public void setNumberOfIterations(int numberOfIterations) {
		this.numberOfIterations = numberOfIterations;
	}
	
	
	
	/**
	 * @return the numberOfProcessedNodes
	 */
	public int getNumberOfProcessedNodes() {
		return numberOfProcessedNodes;
	}

	/**
	 * @param numberOfProcessedNodes the numberOfProcessedNodes to set
	 */
	public void setNumberOfProcessedNodes(int numberOfProcessedNodes) {
		this.numberOfProcessedNodes = numberOfProcessedNodes;
	}

	/**
	 * @return the numberOfColumnsCreated
	 */
	public int getNumberOfColumnsCreated() {
		return numberOfColumnsCreated;
	}

	/**
	 * @param numberOfColumnsCreated the numberOfColumnsCreated to set
	 */
	public void setNumberOfColumnsCreated(int numberOfColumnsCreated) {
		this.numberOfColumnsCreated = numberOfColumnsCreated;
	}

	/**
	 * This method prints a txt file with the final solution that can be used on the shiny website.
	 * @param columns
	 * @throws GRBException
	 */
	@SuppressWarnings("deprecation")
	public void printFinalIntegerSolution(List<RoutePattern> columns) throws GRBException {
		

		//1. Solve the master problem with the final pool of columns, imposing the integrality conditions.
		
		
				//1.1 Create an empty model:
				
					GRBEnv env = new GRBEnv(true);
					env.set(GRB.IntParam.OutputFlag, 0); //Disable Gurobi output
					env.start();
					GRBModel model = new GRBModel(env);
					model.set(GRB.IntParam.Threads, GlobalParameters.THREADS); //Number of threads that Gurobi may use
					
					//Define the objective
					model.set(GRB.IntAttr.ModelSense, GRB.MINIMIZE);
			
					// Define constraints (visit all customers at least once):
					
					Hashtable<Integer,GRBConstr> serveCustomersConstr = new Hashtable<Integer,GRBConstr>();
					
					for(Node customer : GraphManager.customer_nodes) {
						
						if(customer.type.equals("Scheduled")) {
							
							serveCustomersConstr.put(customer.id,model.addConstr(new GRBLinExpr(), GRB.EQUAL, 1, "ServeCustomer_"+customer.id));
							
						}
						
						if(customer.type.equals("OnDemand")) {
							
							serveCustomersConstr.put(customer.id,model.addConstr(new GRBLinExpr(), GRB.LESS_EQUAL, 1, "ServeCustomer_"+customer.id));
							
						}
					}
					
				// Define constraints (maximum number of workers for each unique profile):
					
					GRBConstr[] maximumWorkConstr = new GRBConstr[1];
					
					maximumWorkConstr[0] = model.addConstr(new GRBLinExpr(), GRB.LESS_EQUAL, GlobalParameters.NUMBER_WORKERS, "MaximumNumberOfWorkers");
					
					model.update(); //New columns can only refer to the constraints after an update

				// Add all the columns:
					
					GRBVar[] vars = new GRBVar[columns.size()];
					int counter = 0;
					for(RoutePattern column : columns) {
						
						GRBColumn grbColumn = new GRBColumn();

						//Register column with customer demand constraints:
						
						for(Node customer : GraphManager.customer_nodes) {
							
							grbColumn.addTerm(column.yieldVector[customer.id-1], serveCustomersConstr.get(customer.id));
						}
						
						//Register column with available number per profile constraints:
							
						grbColumn.addTerm(1, maximumWorkConstr[0]);
						
			
						
						//Create the variable and store it
						GRBVar var= model.addVar(0, 1, column.reward, GRB.BINARY, grbColumn, "z_"+","+counter);
						vars[counter] = var;
						counter++;
					}
					
					

		//1.3 Solve the model and print the solution:
			
					String directoryName = GlobalParameters.RESULT_FOLDER+"BPC/"+DataHandler.getData_file();
					directoryName = directoryName.replace(".txt", "");
					//directoryName += "_"+GlobalParameters.NUMBER_WORKERS+"_"+GlobalParameters.SEED;
					// Checks if the folder exists:
				    
				    File directory = new File(directoryName);
				    if (! directory.exists()){
				        directory.mkdir();
				    }
							
					String ruta =  directoryName+"/ActualRoutes.txt";
					
						
					PrintWriter pw;
					
					try {
						pw = new PrintWriter(new File(ruta));
						
						if(GlobalParameters.PRINT_IN_CONSOLE) {
							System.out.println("================ Integer Solution ================");
							
						}
						double totReward = 0.0;
						double totCost = 0.0;
						model.optimize();
						if(model.get(GRB.IntAttr.SolCount) > 0) {
							
							for(int i=0;i<counter;i++) {
								
								RoutePattern column = columns.get(i);
								// We print all the paths for the BAP:
								String currentRoute = column.route;
								String[] parts = currentRoute.split(";");
								int count = 0;
								//if(!column.isArtif) {
								//	pw.println(i+"\t"+currentRoute+"\t"+column.cost);
								//}
								
								// If the path is on the final solution:
								if(vars[i].get(GRB.DoubleAttr.X) > 0.5) {
									
									totReward += column.reward;
									totCost += column.cost;
					
									
									// Regular stuff:
									
									CG.number_of_routes++;
									CG.avg_number_of_customers_per_route += column.route_array.size()-2;
									CG.avg_distance_per_route += column.walking_distance;
									CG.avg_loops_per_route += column.walking_loops;
									if(column.walking_distance > CG.max_distance_per_route) {
										CG.max_distance_per_route = column.walking_distance;
									}
									if(GlobalParameters.PRINT_IN_CONSOLE) {
										column.value = vars[i].get(GRB.DoubleAttr.X);
										System.out.println(column);
										column.value = 0.0;
									}

									count = -1;
									for(int j=0;j<parts.length;j++) {
										String currentArc = parts[j];
										currentArc = currentArc.replaceAll("[()]", "");
										if(currentArc.contains("-")) {
											String[] currentNodes = currentArc.split("-");
											if(Integer.parseInt(currentNodes[0]) == GraphManager.end_depot.id) {
												currentNodes[0] = ""+(GraphManager.start_depot.id);
											}
											if(Integer.parseInt(currentNodes[1]) ==  GraphManager.end_depot.id) {
												currentNodes[1] = ""+(GraphManager.start_depot.id);
											}
											pw.println((Integer.parseInt(currentNodes[0])+1)+";"+(Integer.parseInt(currentNodes[1])+1)+";1;"+i);
											if(count == 0) {
												pw.println((GraphManager.start_depot.id+1)+";"+(currentNodes[0]+1)+";1;"+i);
												count++;
											}
										}else {
											String[] currentNodes = currentArc.split("_");
											if(Integer.parseInt(currentNodes[0]) == GraphManager.end_depot.id) {
												currentNodes[0] = ""+(GraphManager.start_depot.id);
											}
											if(Integer.parseInt(currentNodes[1]) ==  GraphManager.end_depot.id) {
												currentNodes[1] = ""+(GraphManager.start_depot.id);
											}
											pw.println((Integer.parseInt(currentNodes[0])+1)+";"+(Integer.parseInt(currentNodes[1])+1)+";2;"+i);
											if(count == 0) {
												pw.println((GraphManager.start_depot.id+1)+";"+(currentNodes[0]+1)+";1;"+i);
												count++;
											}
										}
									}
								}

							}
						}
						upperBound = totReward;
						if(GlobalParameters.PRINT_IN_CONSOLE) {
							System.out.println("Final upper bound: "+totReward);
							System.out.println("Final cost: "+totCost);
							
						}
						
							
							
						
						pw.close();
						
				
			} catch (FileNotFoundException e) {
				e.printStackTrace();
			}
			
			
			model.dispose();
			env.dispose();
	}
}
