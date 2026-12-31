package columnGeneration;



import java.io.File;
import java.io.FileNotFoundException;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Hashtable;
import java.util.List;
import org.jorlib.frameworks.columnGeneration.colgenMain.ColGen;
import org.jorlib.frameworks.columnGeneration.io.SimpleCGLogger;
import org.jorlib.frameworks.columnGeneration.io.SimpleDebugger;
import org.jorlib.frameworks.columnGeneration.io.TimeLimitExceededException;
import org.jorlib.frameworks.columnGeneration.master.cutGeneration.CutHandler;
import org.jorlib.frameworks.columnGeneration.pricing.AbstractPricingProblemSolver;


import dataStructures.DataHandler;
import dataStructures.GraphManager;
import dataStructures.Node;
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
 * Simple solver class which solves the CG Problem through Column Generation.
 * 
 */
public final class CGSolver {

	/**
	 * The main data storage:
	 */
	private final CG dataModel;

	/**
	 * Upper bound for the CG
	 */
	private double upperBound;
	
	/**
	 * Lower bound for the CG
	 */
	private double lowerBound;

	/**
	 * Number of CG iterations
	 */
	private int numberOfIterations;
	
	/**
	 * Creates a CG solver
	 * @param dataModel
	 */
	public CGSolver(CG dataModel){
		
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
		
		Master master=new Master(dataModel, pricingProblem,cutHandler);
		master.initializeMaster();
		
		//Define which solvers to use
		
		List<Class<? extends AbstractPricingProblemSolver<CG, RoutePattern, PricingProblem>>> solvers= Collections.singletonList(PricingProblem_Solver.class);

		//Define an upper bound (stronger is better). In this case we simply sum the demands, i.e. cut each final from its own raw (Rather poor initial solution).
		
		double upperBound = Double.POSITIVE_INFINITY;

		//Create a set of initial columns.
		
		List<RoutePattern> initSolution=master.getInitialSolution(pricingProblem);
		
		//Lower bound on column generation solution (stronger is better): calculate least amount of finals needed to fulfil the order (ceil(\sum_j d_j*w_j /L)
		
		double lowerBound = -1*DataHandler.total_reward;
				
		//Create a column generation instance
		
		ColGen<CG, RoutePattern, PricingProblem> cg = new ColumnGenerationDirector(dataModel, master, pricingProblem, solvers, initSolution, upperBound, lowerBound,pricingProblems);
		
		/**
		 * The ColGen class manages the entire procedure by invoking the MP and PP iteratively. 
		 */

		//OPTIONAL: add a debugger
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			@SuppressWarnings("unused")
			SimpleDebugger debugger=new SimpleDebugger(cg);
			
			//OPTIONAL: add a logger
			@SuppressWarnings("unused")
			SimpleCGLogger logger=new SimpleCGLogger(cg, new File("./output/CG.log"));

		}
		
		
		//Solve the problem through column generation
		try {
			cg.solve(System.currentTimeMillis()+10000000L);
			
			//Store some relevant info:
			
			//this.setUpperBound(cg.getBound());
			this.setLowerBound(cg.getObjective());
			if(this.getLowerBound() < 0.1 && CG.lowerBound_rootNode > 0) {
				this.setLowerBound(CG.lowerBound_rootNode);
			}
			this.setNumberOfIterations(cg.getNumberOfIterations());
			
		} catch (TimeLimitExceededException e) {
			this.setLowerBound(cg.getObjective());
			if(this.getLowerBound() < 0.1 && CG.lowerBound_rootNode > 0) {
				this.setLowerBound(CG.lowerBound_rootNode);
			}
			e.printStackTrace();
		}
		//Print solution:
		
		if(GlobalParameters.PRINT_IN_CONSOLE) {
			System.out.println("================ CG metrics ================");
			List<RoutePattern> solution=cg.getSolution();
			System.out.println("CG terminated with objective: "+cg.getObjective());
			System.out.println("Number of iterations: "+cg.getNumberOfIterations());
			System.out.println("Time spent on master: "+cg.getMasterSolveTime()+" time spent on pricing: "+cg.getPricingSolveTime());
			System.out.println("================ Root node solution ================");
			for(RoutePattern column : solution)
				System.out.println(column);
			
		}
		try {
			printFinalIntegerSolution(master.getAllColumns());
		} catch (GRBException e) {
			e.printStackTrace();
		}
		
		//Clean up:
		cg.close(); //This closes both the master and pricing problems
	}

	/**
	 * The main method (in case we want to run it from here..)
	 * @param args
	 */

	public static void main(String[] args){
		CG cs=new CG();
		new CGSolver(cs);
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
	 * This method prints a txt file with the final solution that can be used on the shiny website.
	 * @param columns
	 * @throws GRBException
	 */
	@SuppressWarnings("deprecation")
	public void printFinalIntegerSolution(List<RoutePattern> columns) throws GRBException {
		
		// Create the Gurobi model:
		 
			GRBEnv env = new GRBEnv(true);
			env.set(GRB.IntParam.OutputFlag, 0); //Disable Gurobi output
			env.start();
			GRBModel model = new GRBModel(env);
	
		// Set number of threads that may be used by Gurobi:
		
			model.set(GRB.IntParam.Threads, GlobalParameters.THREADS); //Number of threads that Gurobi may use
		
		// Define the objective:
		
			model.set(GRB.IntAttr.ModelSense, GRB.MINIMIZE);
	
		// Define constraints (visit all customers at least once):
	
			Hashtable<Integer,GRBConstr> serveCustomersConstr = new Hashtable<Integer,GRBConstr>();
			
			for(Node customer : GraphManager.customer_nodes) {
				
				if(customer.type.equals("OnDemand")) {
					serveCustomersConstr.put(customer.id,model.addConstr(new GRBLinExpr(), GRB.LESS_EQUAL, 1, "ServeCustomer_"+customer.id));
					
				}else {
					serveCustomersConstr.put(customer.id,model.addConstr(new GRBLinExpr(), GRB.EQUAL, 1, "ServeCustomer_"+customer.id));
					
				}
				
			}
			
		// Define constraints (maximum number of workers for each unique profile):
			
			GRBConstr[] maximumWorkConstr = new GRBConstr[1];
			
			maximumWorkConstr[0] = model.addConstr(new GRBLinExpr(), GRB.LESS_EQUAL, GlobalParameters.NUMBER_WORKERS, "MaximumNumWorkers");
			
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
				
				//Register column with available number of workers constraints:

				grbColumn.addTerm(1, maximumWorkConstr[0]);
		
				
				//Create the variable and store it
				GRBVar var= model.addVar(0, 1, column.reward, GRB.BINARY, grbColumn, "z_"+","+counter);
				vars[counter] = var;
				counter++;
			}
			
			String directoryName = GlobalParameters.RESULT_FOLDER+"CG/"+DataHandler.getData_file();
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
				int[] number_routes_visit = new int[DataHandler.number_customers+2];
				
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
							for(int customer = 0;customer < column.route_array.size();customer++) {
								number_routes_visit[column.route_array.get(customer)]++;
							}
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
					System.out.println("Total cost: "+totCost);
					
					for(int i = 1;i < DataHandler.number_customers+1; i++) {
						
						if(number_routes_visit[i] == 0) {
							System.out.println("Task "+(i+1)+" not served");
						}
						
					}
				}
				
				pw.close();
				
			} catch (FileNotFoundException e) {
				e.printStackTrace();
			}
			
			
			model.dispose();
			env.dispose();
		
		}
	
		
	
}
