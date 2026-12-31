package branchAndPriceAndCut;

import java.util.ArrayList;
import java.util.Hashtable;
import java.util.List;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.BAPListener;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.BranchEvent;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.FinishEvent;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.FinishProcessingNodeEvent;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.NodeIsFractionalEvent;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.NodeIsInfeasibleEvent;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.NodeIsIntegerEvent;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.ProcessingNextNodeEvent;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.PruneNodeEvent;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.StartEvent;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.EventHandling.TimeLimitExceededEvent;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.BAPNode;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import columnGeneration.CG;
import columnGeneration.Master;
import columnGeneration.RoutePattern;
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

/**
 * Integer heuristic: When the root node is solved, it tries to generate an integer solution
 * with the current pool of columns
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class IntegerHeuristic implements BAPListener {

	/**
	 * Logger to print key info
	 */
	 protected final Logger logger = LoggerFactory.getLogger(IntegerHeuristic.class);

	 /**
	  * Branch and price object
	  */
	 private final BranchAndPrice bap;
	 
	 /**
	  * Indicates if the heuristic was successful
	  */
	 private int sizePoolIntegerEvaluation = 0;
	 
	 /**
	  * Creates an integer heuristic object
	  * @param bap
	  */
	public IntegerHeuristic(BranchAndPrice bap) {
		this.bap = bap;
	}
	
	 @SuppressWarnings("deprecation")
	 private void computeHeuristicSolution(List<RoutePattern> columns) throws GRBException {
	        
		 //Compute the solution
		 	
		 	GRBEnv env = new GRBEnv(true);
		 	env.set(GRB.IntParam.OutputFlag, 0); //Disable Gurobi output
		 	env.start();
		 	GRBModel model = new GRBModel(env);
		 	try {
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
				
				
				
				// Solve model:
				
				model.set(GRB.DoubleParam.TimeLimit, 10); //set time limit in seconds
				
				List<RoutePattern> sol = new ArrayList<RoutePattern>();
				try {
					model.optimize();
					if (model.get(GRB.IntAttr.SolCount) > 0) {
				    	
						// Capture the solution:
						
				    	for(int i=0;i<counter;i++) {
							if(vars[i].get(GRB.DoubleAttr.X) > 0.5) {
								RoutePattern column = columns.get(i);
								sol.add(column);
							}
				    	}

				    	// Check if we were able to compute a better solution:
				    	
				        if (model.get(GRB.DoubleAttr.ObjVal) < bap.getObjective()){
				        	if(GlobalParameters.PRINT_IN_CONSOLE) {
				        		  logger.debug("IntegerObjective;"+model.get(GRB.DoubleAttr.ObjVal));
				        	}
				          
				            bap.updateIncumbent(model.get(GRB.DoubleAttr.ObjVal), sol);
				        }else {
				        	if(GlobalParameters.PRINT_IN_CONSOLE) {
				        	 logger.debug("CurrentIntegerObjective;"+model.get(GRB.DoubleAttr.ObjVal));
				        	}
				        }
				    }
				}
				catch(Exception e) {
					System.out.println("Problem with the integer heuristic");
				}
			} finally {
				model.dispose();
				env.dispose();
			}
	    }
	
	
	
	@Override
	public void branchCreated(BranchEvent arg0) {
	
	}

	@Override
	public void finishBAP(FinishEvent arg0) {
	
	}

	 /**
	  * Looks for a better integer solution after a node. The routes of the node are always tried: when only the order
	  * of the walks from a stop is fractional, they contain an integer solution with the same value and no arc is left
	  * to branch on. All the routes are tried only when there are enough new ones.
	  */
	 public void runAfterNode(BAPNode<CG, RoutePattern> node) {
		 if(BranchAndPrice.roundedBound(node.getBound()) >= bap.getObjective() - 0.001) {
			 return; // Nothing better below this node
		 }
		 try {
			 computeHeuristicSolution(withoutArtificial(node.getSolution()));
			 int size = Master.getPaths().size();
			 if(node.nodeID == 0 || size - sizePoolIntegerEvaluation >= 200) {
				 computeHeuristicSolution(withoutArtificial(Master.getPaths()));
				 sizePoolIntegerEvaluation = size;
			 }
		 } catch (GRBException e) {
			 throw new RuntimeException("Integer model issues", e);
		 }
	 }

	 /**
	  * After a time limit: the best plan with all the routes found, also those of the node that did not end.
	  */
	 public void runAfterTimeLimit() {
		 try {
			 computeHeuristicSolution(withoutArtificial(Master.getPaths()));
		 } catch (GRBException e) {
			 throw new RuntimeException("Integer model issues", e);
		 }
	 }

	 private static List<RoutePattern> withoutArtificial(List<RoutePattern> columns) {
		 List<RoutePattern> real = new ArrayList<RoutePattern>();
		 for(RoutePattern column : columns) {
			 if(!column.isArtif) {
				 real.add(column);
			 }
		 }
		 return real;
	 }

	 public void finishedColumnGenerationForNode(FinishProcessingNodeEvent finishProcessingNodeEvent) {
		 // The heuristic runs in runAfterNode
	    }

	@Override
	public void nodeIsFractional(NodeIsFractionalEvent arg0) {
		
	}

	@Override
	public void nodeIsInfeasible(NodeIsInfeasibleEvent arg0) {
	
	}

	@Override
	public void nodeIsInteger(NodeIsIntegerEvent arg0) {
		
	}

	@Override
	public void processNextNode(ProcessingNextNodeEvent arg0) {
	
	}

	@Override
	public void pruneNode(PruneNodeEvent arg0) {
	
	}

	@Override
	public void startBAP(StartEvent arg0) {
	
	}

	@Override
	public void timeLimitExceeded(TimeLimitExceededEvent arg0) {
	
	}

	public int getSizePoolIntegerEvaluation() {
		return sizePoolIntegerEvaluation;
	}

	public void setSizePoolIntegerEvaluation(int sizePoolIntegerEvaluation) {
		this.sizePoolIntegerEvaluation = sizePoolIntegerEvaluation;
	}

}
