package branchAndPriceAndCut;

import java.util.Arrays;
import java.util.List;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.AbstractBranchCreator;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.BAPNode;
//import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;

import columnGeneration.RoutePattern;
import pricingProblem.PricingProblem;
import columnGeneration.CG;


/**
 * This class implements the branching decisions
 * Basically:
 * 1. It checks if the total # times a worker is used is fractional
 * @author nicolas.cabrera-malik
 *
 */

public final class BranchOnNumberOfWorkers extends  AbstractBranchCreator<CG,RoutePattern,PricingProblem>{

	/**
	 * The pricing problem
	 */
	private PricingProblem pricingProblem=null;
	
	private double total_flow;
	
	/**
	 * This method creates an instance of the branch on arc object
	 * @param modelData
	 * @param pricingProblems
	 */
	public BranchOnNumberOfWorkers(CG modelData, List<PricingProblem> pricingProblems) {
		
		super(modelData,pricingProblems);
	}

	/**
	 * This method determines on which arc we are going to branch
	 * @param solution Fractional column generation solution
	 * @return true if a fractional arc exists
	 */
	@Override
	protected boolean canPerformBranching(List<RoutePattern> solution) {
		
		//Step 0: Reset values
		
		pricingProblem = null;

		
	// Step 2: Check if we should branch on the total flow for a given worker:
		

			total_flow = 0;
				
			// Calculate the total flow for every worker
			
				for(int i = 0;i < solution.size();i++) {
							
					// Retrieve the current path:
							
						RoutePattern currentPath = solution.get(i);
					
					// Iterate over the workers in the path:
			
						total_flow += currentPath.value;

				}
				
				// Create a list with the workers with fractional values:
				
		
					if(util.Maths.isFractional(total_flow)) {
						pricingProblem = pricingProblems.get(0);
						return(true);
					}

					
				
		
	
		return(false);
		
	}

	/**
	 * Create the branches:
	 * 
	 * Branch 1: arc must be used 
	 * Branch 2: arc must not used
	 * 
	 * @param parentNode Fractional node on which we branch
	 * @return List of child nodes
	 */
	@Override
	protected List<BAPNode<CG, RoutePattern>> getBranches(BAPNode<CG, RoutePattern> parentNode) {
		
		// We are not longer at the root node:
		
			CG.stillAtTheRootNode = false;
		
		// Create the branches:
			
				// Branch 1: The worker has to be used less. Variable <= floor(flow). The only way is to add the constraint to the MP!.
					
					ImposeUpperBoundNumberPerProfile branchingDecision1 = new ImposeUpperBoundNumberPerProfile(pricingProblem,(int) Math.floor(total_flow));
					BAPNode<CG,RoutePattern> node1 = this.createBranch(parentNode, branchingDecision1, parentNode.getInitialColumns(), parentNode.getInequalities());
					
					
				// Branch 2: The worker has to be used more. Variable >= ceil(flow). The only way is to add the constraint to the MP!.
					
					ImposeLowerBoundNumberPerProfile branchingDecision2 = new ImposeLowerBoundNumberPerProfile(pricingProblem,(int) Math.ceil(total_flow));
					BAPNode<CG,RoutePattern> node2 = this.createBranch(parentNode, branchingDecision2, parentNode.getInitialColumns(), parentNode.getInequalities());
					
					
		return(Arrays.asList(node1,node2));
				
	}
	
}
