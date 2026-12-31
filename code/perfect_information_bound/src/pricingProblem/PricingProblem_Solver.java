package pricingProblem;

import java.util.ArrayList;
import java.util.List;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.branchingDecisions.BranchingDecision;
import org.jorlib.frameworks.columnGeneration.io.TimeLimitExceededException;
import org.jorlib.frameworks.columnGeneration.pricing.AbstractPricingProblemSolver;

import branchAndPriceAndCut.FixArc;
import branchAndPriceAndCut.ForbidArcs;
import branchAndPriceAndCut.ImposeOutsourcing;
import branchAndPriceAndCut.RemoveArc;
import columnGeneration.CG;
import dataStructures.GraphManager;
import columnGeneration.Master;
import columnGeneration.RoutePattern;

/**
 * This class provides a solver for the CG pricing problem.
 * The pricing problem is an Elementary shortest path with resource constraints, replenishment and park-and-loop
 * 
 */

/**
 * The AbstractPricingProblem serves as a container to hold the dual information coming from the MP. 
 * It defines a Pricing Problem which can be solved by some algorithm. 
 * In our case, the Pricing Problem class maintains the dual values.
 */

public final class PricingProblem_Solver extends AbstractPricingProblemSolver<CG, RoutePattern, PricingProblem> {

	/**
	 * Stores the objective function of the pricing problem (with the st dual variables)
	 */
	public static double objectiveFunction;
	
	/**
	 * Was it solved to optimality or not? (we stop the pulse soon sometimes..)
	 */
	public static boolean solvedToOptimality;
	
	/**
	 * Creates a pricing problem solver
	 * @param dataModel
	 * @param pricingProblem
	 */
	public PricingProblem_Solver(CG dataModel, PricingProblem pricingProblem) {
		super(dataModel, pricingProblem);
		this.name="PulseAlgorithm"; //Set a name for the solver
		this.buildModel();
	}

	/**
	 * Runs the pulse
	 */
	private void buildModel(){
		
		//Empty..
	}

	
	/**
	 * This method produces zero or more columns. 
	 */
	@Override
	protected List<RoutePattern> generateNewColumns() throws TimeLimitExceededException {
		
		// Initializes the list of patterns:
		
		List<RoutePattern> newPatterns=new ArrayList<>();
		
		// Start the clock:
		
		double start_time = System.currentTimeMillis();
		
		// Tries to solve the pricing problem: 
		
		try {
			
			if(newPatterns.size() == 0) {
				
				// Updates the counter for the number of times we have used the pulse:
				
				CG.number_pricing_byPulse++;
				
				// Updates the binary variable: Let's not use the tabu search any more.
				
				Master.use_tabu = false;

				//1. Creates and runs the auxiliary problem:
				
				new PricingProblem_Handler();

				// Compute the list of paths
					
				newPatterns = createListOfElementaryPatterns();
				CG.number_columns_pulse += newPatterns.size();
				
				//Assume it was feasible unless we prove otherwise.
				
				this.pricingProblemInfeasible=false;
				
				//3. If solved to optimality.
				
				if(PricingProblem_Handler.isWasSolvedToOptimality()) {
					this.pricingProblemInfeasible=false;
					PricingProblem_Solver.solvedToOptimality = true;
					PricingProblem_Solver.objectiveFunction = PricingProblem_Handler.getPrimalBound();	
					this.objective = PricingProblem_Handler.getPrimalBound();	
					CG.number_pricing_solvedToOptimality++;
				}else {
					PricingProblem_Solver.solvedToOptimality = false;
				}
				
				//If the number of paths was zero, the problem was indeed infeasible!
				
				if(newPatterns.size() == 0) {
					pricingProblemInfeasible=true;
					this.objective=Double.MAX_VALUE;
				}
			}
			
		}
		catch(Exception e) {
			e.printStackTrace();
			System.out.println("Problem running the pulse");
			System.exit(0);
		}
	
		CG.time_on_pricing += (System.currentTimeMillis() - start_time)/1000;
		return newPatterns;
	}
	
	public List<RoutePattern> createListOfElementaryPatterns(){
		
		List<RoutePattern> newPatterns=new ArrayList<>();
		
		//4. Adds all the paths:
		
		for(int i=0;i<GraphManager.end_depot.pool.size();i++) {
			
			//Create the actual pattern:
			
			int[] pattern=new int[GraphManager.number_customers];
			for(int j=0;j<GraphManager.number_customers;j++) {
				pattern[j] = 0;
			}
			
			
			String col = GraphManager.end_depot.pool.get(i);
			
			String[] chains = col.split("[|]");
			
			//String profile_col = chains[0];
			String nodes_col = chains[1];
			
			//Capture the cost and the reduced cost:
			
			double cost = GraphManager.end_depot.routesPoolC.get(i);
			double rco = GraphManager.end_depot.routesPoolRC.get(i);
			double tim = GraphManager.end_depot.routesPoolTime.get(i);
			double wait_tim = GraphManager.end_depot.routesPoolWaitingTime.get(i);
			double walk_dis = GraphManager.end_depot.routesPoolWalkingDist.get(i);
			int num_loops = GraphManager.end_depot.routesNumWalkLoops.get(i);
			double benefits = GraphManager.end_depot.routesPoolNumOnDemand.get(i);
			
			//Put a 1 in the vector if the customer is there.

			ArrayList<Integer> dummyPath = new ArrayList<>();
			
			nodes_col = nodes_col.substring(1,nodes_col.length()-1);
			String[] colSplit = nodes_col.split(", ");
			
			dummyPath.add(GraphManager.end_depot.id);
			for (int j = 1 ; j < colSplit.length-1; j++) {
				int node = Integer.parseInt(colSplit[j]);
				dummyPath.add(node);
				if(node>0) {
					pattern[node-1] = 1;
				}
			}
			dummyPath.add(GraphManager.end_depot.id);
			
			//Creates the pattern
				
			RoutePattern column=new RoutePattern("NewPatternPulse", pricingProblem,false, pattern,GraphManager.end_depot.poolPath.get(i),dummyPath,cost,tim,walk_dis,rco,wait_tim,num_loops,benefits);
				
			//Adds the pattern to the list
				
			newPatterns.add(column);
			Master.generator.add(1);
			
		}
		
		return newPatterns;
	}

	
	
	/**
	 * When the Pricing Problem is solved, the set objective function gets invoked first. 
	 */
	@Override
	protected void setObjective() {
		//In this case is empty
	}

	@Override
	public void close() {
		// TODO Auto-generated method stub
		
	}

	@Override
	public void branchingDecisionPerformed(@SuppressWarnings("rawtypes") BranchingDecision bd) {
		if(bd instanceof ForbidArcs) {
			((ForbidArcs) bd).apply(1);
		}

		if(bd instanceof ImposeOutsourcing) {
			ImposeOutsourcing imposeOutsourcingDecision = (ImposeOutsourcing) bd;
			if(imposeOutsourcingDecision.pricingProblem == this.pricingProblem) {
				int numW = imposeOutsourcingDecision.heads_walk.size();
				for(int i = 0;i<numW;i++) {
					CG.isForbidden[imposeOutsourcingDecision.tails_walk.get(i)][imposeOutsourcingDecision.heads_walk.get(i)][1]++;
				}
				int numD = imposeOutsourcingDecision.heads_drive.size();
				for(int i = 0;i<numD;i++) {
					CG.isForbidden[imposeOutsourcingDecision.tails_drive.get(i)][imposeOutsourcingDecision.heads_drive.get(i)][0]++;
				}
			}
		}
		if(bd instanceof FixArc) {
			FixArc fixArcDecision = (FixArc) bd;
			if(fixArcDecision.pricingProblem == this.pricingProblem) {
				CG.forbiddenArcs.put(fixArcDecision.keyArc, 1);
				CG.fixedArcs.put(fixArcDecision.keyArc, 1);
				int numW = fixArcDecision.heads_walk.size();
				for(int i = 0;i<numW;i++) {
					CG.isForbidden[fixArcDecision.tails_walk.get(i)][fixArcDecision.heads_walk.get(i)][1]++;
				}
				int numD = fixArcDecision.heads_drive.size();
				for(int i = 0;i<numD;i++) {
					CG.isForbidden[fixArcDecision.tails_drive.get(i)][fixArcDecision.heads_drive.get(i)][0]++;
				}
			}
		}
		else if(bd instanceof RemoveArc) {
			RemoveArc removeArcDecision = (RemoveArc) bd;
			if(removeArcDecision.pricingProblem == this.pricingProblem) {
				CG.removedArcs.put(removeArcDecision.keyArc, 1);
				int numW = removeArcDecision.heads_walk.size();
				for(int i = 0;i<numW;i++) {
					CG.isForbidden[removeArcDecision.tails_walk.get(i)][removeArcDecision.heads_walk.get(i)][1]++;
				}
				int numD = removeArcDecision.heads_drive.size();
				for(int i = 0;i<numD;i++) {
					CG.isForbidden[removeArcDecision.tails_drive.get(i)][removeArcDecision.heads_drive.get(i)][0]++;
				}
			}
		}
		
	}

	@Override
	public void branchingDecisionReversed(@SuppressWarnings("rawtypes") BranchingDecision bd) {
		if(bd instanceof ForbidArcs) {
			((ForbidArcs) bd).apply(-1);
		}
		
		if(bd instanceof ImposeOutsourcing) {
			ImposeOutsourcing imposeOutsourcingDecision = (ImposeOutsourcing) bd;
			if(imposeOutsourcingDecision.pricingProblem == this.pricingProblem) {
				int numW = imposeOutsourcingDecision.heads_walk.size();
				for(int i = 0;i<numW;i++) {
					CG.isForbidden[imposeOutsourcingDecision.tails_walk.get(i)][imposeOutsourcingDecision.heads_walk.get(i)][1]--;
				}
				int numD = imposeOutsourcingDecision.heads_drive.size();
				for(int i = 0;i<numD;i++) {
					CG.isForbidden[imposeOutsourcingDecision.tails_drive.get(i)][imposeOutsourcingDecision.heads_drive.get(i)][0]--;
				}
			}
		}
		if(bd instanceof FixArc) {
			FixArc fixArcDecision = (FixArc) bd;
			if(fixArcDecision.pricingProblem == this.pricingProblem) {
				CG.forbiddenArcs.remove(fixArcDecision.keyArc);
				CG.fixedArcs.remove(fixArcDecision.keyArc);
				int numW = fixArcDecision.heads_walk.size();
				for(int i = 0;i<numW;i++) {
					CG.isForbidden[fixArcDecision.tails_walk.get(i)][fixArcDecision.heads_walk.get(i)][1]--;
				}
				int numD = fixArcDecision.heads_drive.size();
				for(int i = 0;i<numD;i++) {
					CG.isForbidden[fixArcDecision.tails_drive.get(i)][fixArcDecision.heads_drive.get(i)][0]--;
				}
			}
		}else if(bd instanceof RemoveArc) {
			RemoveArc removeArcDecision = (RemoveArc) bd;
			if(removeArcDecision.pricingProblem == this.pricingProblem) {
				CG.removedArcs.remove(removeArcDecision.keyArc);
				int numW = removeArcDecision.heads_walk.size();
				for(int i = 0;i<numW;i++) {
					CG.isForbidden[removeArcDecision.tails_walk.get(i)][removeArcDecision.heads_walk.get(i)][1]--;
				}
				int numD = removeArcDecision.heads_drive.size();
				for(int i = 0;i<numD;i++) {
					CG.isForbidden[removeArcDecision.tails_drive.get(i)][removeArcDecision.heads_drive.get(i)][0]--;
				}

			}
		}
		
	}
	

	
}
