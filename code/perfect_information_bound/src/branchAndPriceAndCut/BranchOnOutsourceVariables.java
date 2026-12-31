package branchAndPriceAndCut;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.AbstractBranchCreator;
import org.jorlib.frameworks.columnGeneration.branchAndPrice.BAPNode;
//import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;

import columnGeneration.RoutePattern;
import dataStructures.CustomerNode;
import dataStructures.GraphManager;
import pricingProblem.PricingProblem;
import columnGeneration.CG;
import columnGeneration.Master;
import parameters.GlobalParameters;


/**
 * This class implements the branching decisions for outsourcing variables
 * Basically:
 * 1. If outsourcing is possible, checks if any of the outsourced nodes is fractional
 * @author nicolas.cabrera-malik
 *
 */

public final class BranchOnOutsourceVariables extends  AbstractBranchCreator<CG,RoutePattern,PricingProblem>{

	/**
	 * Customer node in which we will branch due to outsourcing
	 */
	
	private CustomerNode node = null;
	
	/**
	 * The pricing problem
	 */
	private PricingProblem pricingProblem=null;
	
	/**
	 * This method creates an instance of the branch on arc object
	 * @param modelData
	 * @param pricingProblems
	 */
	public BranchOnOutsourceVariables(CG modelData, List<PricingProblem> pricingProblems) {
		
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
		node = null;
		
		// Step 1: Check if we should branch on outsourcing variables:
		
		
			for(CustomerNode customer : GraphManager.customer_nodes) {
				customer.total_flow_to_node = 0;
			}
			
			// Calculate the total flow to every customer node:
			
			for(int i = 0;i < solution.size();i++) {
				
				if(solution.get(i).isArtif) {
					continue;
				}
				
				// Retrieve the current path:
				
				RoutePattern currentPath = solution.get(i);
				
				// Iterate over the visited customerS:
				
				for(Integer customer_id : currentPath.route_array) {
					
					if(customer_id > 0 && customer_id < GraphManager.end_depot.id) {
						GraphManager.customer_nodes.get(customer_id-1).total_flow_to_node += currentPath.value;
						
					}
					
				}
				
			}
			
			// Create a list with the customers:
			
			ArrayList<CustomerNode> customer_ordered = new ArrayList<CustomerNode>();
			for(CustomerNode node : GraphManager.customer_nodes) {
				if(util.Maths.isFractional(node.total_flow_to_node) && !Master.mustBeServed(node)) {
					customer_ordered.add(node);
				}
				
			}
			
			// Order the list based on the difference with 0.5
			
			customer_ordered.sort(new Comparator<CustomerNode>() {

				@Override
				public int compare(CustomerNode o1, CustomerNode o2) {
					if(o1.total_flow_to_node == o2.total_flow_to_node) {
						return 0;
					}
					// The most fractional first
					return Double.compare(Math.abs(o1.total_flow_to_node-0.5), Math.abs(o2.total_flow_to_node-0.5));
				}
				
			});
			
			// Check if we can branch based on the outsourcing variables:
			
			if(customer_ordered.size() > 0) {
				
				//Select the pricing problem:
				
				pricingProblem = pricingProblems.get(0);
				node = customer_ordered.get(0);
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
			
			// Branching on outsourcing variables:

				// Branch 1: The customer node cannot be outsourced. Variable <= 0. The only way is to add the constraint to the MP!.
					
					DisallowOutsourcing branchingDecision1 = new DisallowOutsourcing(pricingProblem,0,node);
					BAPNode<CG,RoutePattern> node1 = this.createBranch(parentNode, branchingDecision1, parentNode.getInitialColumns(), parentNode.getInequalities());
					
					
				// Branch 2: The customer node will be outsourced. Variable >= 1. We can remove all the arcs going there, and all the routes that visit the node.
				
					ImposeOutsourcing branchingDecision2 = new ImposeOutsourcing(pricingProblem,1,node);
					BAPNode<CG,RoutePattern> node2 = this.createBranch(parentNode, branchingDecision2, parentNode.getInitialColumns(), parentNode.getInequalities());
					
					return(Arrays.asList(node1,node2));


	}
	
}
