package branchAndPriceAndCut;

import java.util.ArrayList;
import java.util.List;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.branchingDecisions.BranchingDecision;
import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;

import columnGeneration.RoutePattern;
import dataStructures.Arc;
import pricingProblem.PricingProblem;
import columnGeneration.CG;


/**
 * This class implements the remove arc branching decision.
 * It contains methods that:
 * 1. Check if a column is compatible with the decision
 * 2. Store the forbidden walking and driving arcs
 * @author nicolas.cabrera-malik
 *
 */
public final class RemoveArc implements BranchingDecision<CG,RoutePattern>{
	
	
	/**
	 * Pricing problem
	 */
	public final PricingProblem pricingProblem;
	
	/**
	 * Arc on which we branch
	 */
	public final Arc arc;
	
	/**
	 * Transportation mode in which we branch
	 */
	public final String transpMode;
	
	/**
	 * List of inequalities we currently have
	 */
	
	public final List<AbstractInequality> subsetRowCuts;
	
	/**
	 * Key of the arc
	 */
	
	public final String keyArc;
	
	/**
	 * Tails of the forbidden arcs of this branch (Walking)
	 */
	public ArrayList<Integer> tails_walk;
	
	/**
	 * Tails of the forbidden arcs of this branch (Driving)
	 */
	public ArrayList<Integer> tails_drive;
	
	/**
	 * Heads of the forbidden arcs of this branch (Walking)
	 */
	public ArrayList<Integer> heads_walk;
	
	/**
	 * Heads of the forbidden arcs of this branch (Driving)
	 */
	public ArrayList<Integer> heads_drive;
	
	/**
	 * Id of the head node
	 */
	public int head_id;
	
	/**
	 * Id of the tail node
	 */
	public int tail_id;
	
	
	
	/**
	 * Creates a remove arc branch
	 * @param pricingProblem
	 * @param arc
	 */
	public RemoveArc(PricingProblem pricingProblem,Arc arc,String transpMode,List<AbstractInequality> list) {
		
		//Initializes the hashtables:
		
		tails_walk = new ArrayList<Integer>();
		heads_walk = new ArrayList<Integer>();
		tails_drive = new ArrayList<Integer>();
		heads_drive = new ArrayList<Integer>();
		
		//Initializes the main variables for this branch:
		
		this.pricingProblem = pricingProblem;
		this.arc = arc;
		this.transpMode = transpMode;
		this.tail_id = arc.getTail().id;
		this.head_id = arc.getHead().id;
		this.subsetRowCuts = list;
		
		//Stores the key of the arc and removes the arc:
		
		if(this.transpMode.equals("driving")) {
			
			//Stores the arc key
			
			this.keyArc = arc.getTail().id+"-"+arc.getHead().id;
			
			//Forbid the arc:
			
			tails_drive.add(tail_id);
			heads_drive.add(head_id);
			
						
		}else {
			
			//Stores the arc key
			
			this.keyArc = arc.getTail().id+"_"+arc.getHead().id;
			
			//Forbid the arc:
			
			tails_walk.add(tail_id);
			heads_walk.add(head_id);
			
						
		}
		
	}

	/**
	 * Determine whether the given column remains feasible for the child node
	 * @param column column
	 * @return true if the column is compliant with the branching decision
	 */
	@Override
	public boolean columnIsCompatibleWithBranchingDecision(RoutePattern column) {
		boolean isCompatible = true;
	
		//If the column is artificial, we always return true:
		
		if(column.isArtif) {
			return(true);
		}
		
		//We check if the column contains the key arc:
		
		if(column.route.contains(this.keyArc)) {
			return(false);
		}
		
		// Iterate through the lists of forbidden arcs:
		
		int numW = tails_walk.size();
		for(int i=0;i<numW;i++) {
			if(column.route.contains("("+tails_walk.get(i)+"_"+heads_walk.get(i)+")")){
				return(false);
			}
		}
				
		int numD = tails_drive.size();
		for(int i=0;i<numD;i++) {
			if(column.route.contains("("+tails_drive.get(i)+"-"+heads_drive.get(i)+")")){
				return(false);
			}
		}

		return isCompatible;
	}

	@Override
	public boolean inEqualityIsCompatibleWithBranchingDecision(AbstractInequality arg0) {
		return true;
	}
	
	 @Override
	    public String toString(){
	        return "Remove: "+keyArc+" for pricingProblem: "+pricingProblem;
	    }

}
