package branchAndPriceAndCut;

import java.util.ArrayList;
import java.util.List;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.branchingDecisions.BranchingDecision;
import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;

import columnGeneration.CG;
import columnGeneration.RoutePattern;
import dataStructures.Arc;
import dataStructures.GraphManager;
import pricingProblem.PricingProblem;

/**
 * This class represents a fix arc branching decision
 * @author nicolas.cabrera-malik
 *
 */
public final class FixArc implements BranchingDecision<CG,RoutePattern>{
	
	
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
	 * 
	 * @param pricingProblem
	 * @param arc
	 */
	public FixArc(PricingProblem pricingProblem,Arc arc,String transpMode,List<AbstractInequality> list) {
		
		//Initialize the lists of arcs and the main parameters:
		
		tails_walk = new ArrayList<Integer>();
		heads_walk = new ArrayList<Integer>();
		tails_drive = new ArrayList<Integer>();
		heads_drive = new ArrayList<Integer>();
		this.pricingProblem = pricingProblem;
		this.arc = arc;
		this.transpMode = transpMode;
		this.tail_id = arc.getTail().id;
		this.head_id = arc.getHead().id;
		this.subsetRowCuts = list;
		
		//Three possibilities: Is an arc that starts at the depot, is a driving or is a walking arc.
		
		//1. an arc that starts at the depot:
		
		if(tail_id == 0) { //If the arc starts at the depot
			
			// Driving arc:
			
			if(this.transpMode.equals("driving")) {
				
				// Store the key of the arc:
				
				this.keyArc = tail_id+"-"+head_id;

				//Forbid arcs driving from others to j
				
				for(int k = 1;k <= GraphManager.number_customers;k++) {
					tails_drive.add(k);
					heads_drive.add(head_id);
				}
				
			}else { // Walking arc:
				
				// Store the key of the arc:
				
				this.keyArc = tail_id+"_"+head_id;
				
				//Forbid arcs walking from others to j
				
				for(int k = 1;k <= GraphManager.number_customers;k++) {
					tails_walk.add(k);
					heads_walk.add(head_id);
				}
				
				//Forbid arcs driving from others to j
				
				for(int k = 1;k <= GraphManager.number_customers;k++) {
					tails_drive.add(k);
					heads_drive.add(head_id);
				}
				
			}
			
		}else if(head_id == GraphManager.end_depot.id) { //If the arc ends at the depot (it can only be driving)
			
			// Store the key of the arc:
			
			this.keyArc = tail_id+"-"+head_id;

			//Forbid arcs driving from i to others
			
			for(int k = 1;k <= GraphManager.number_customers;k++) {
				tails_drive.add(tail_id);
				heads_drive.add(k);
			}
			
		}
		//2. If the arc is a driving arc i to j:
		
		else if(this.transpMode.equals("driving")) {
			
			// Store the key of the arc:
			
			this.keyArc = tail_id+"-"+head_id;
			
			//Forbid the walking arc from i to j:

			tails_walk.add(tail_id);
			heads_walk.add(head_id);
			
			//Forbid the walking arc from j to i:

			tails_walk.add(head_id);
			heads_walk.add(tail_id);
			
			//Forbid arcs driving from i to others and from others to j
			
			for(int k = 0;k <= GraphManager.number_customers+1;k++) {
				if(k != head_id && tail_id != k) {
					tails_drive.add(tail_id);
					heads_drive.add(k);
					tails_drive.add(k);
					heads_drive.add(head_id);
				}
			}

			
			// The arc driving on the opposite direction: We cannot use it ! it will create a loop..
			
			tails_drive.add(head_id);
			heads_drive.add(tail_id);
			
		}
		//3: Is a walking arc from i to j
		else {
			
			// Store the key of the arc:
			
			this.keyArc = tail_id+"_"+head_id;
			
			//Forbid the driving arc from i to j:
			
			tails_drive.add(tail_id);
			heads_drive.add(head_id);
			
			//Forbid the driving arc from j to i:
				
			tails_drive.add(head_id);
			heads_drive.add(tail_id);
			
			//Forbid arcs walking from i to others and from others to j
			
			for(int k = 0;k <= GraphManager.number_customers+1;k++) {
				if(k != head_id && tail_id != k) {
					tails_walk.add(tail_id);
					heads_walk.add(k);
					tails_walk.add(k);
					heads_walk.add(head_id);
				}
			}
			
			
		}
		
	}

	/**
	 * Determine whether the given column remains feasible for the child node
	 * @param column column
	 * @return true if the column is compliant with the branching decision
	 */
	@Override
	public boolean columnIsCompatibleWithBranchingDecision(RoutePattern column) {
		
		// Initialize a boolean indicator:
		
		boolean isCompatible = true;
		String sep = "-";
		if(this.transpMode.equals("driving")) { //We check the opposite arc
			sep = "_";
		}
		
		//If the column is artificial we accept it no matter what:
		
		if(column.isArtif) {
			return(true);
		}
		
		//Same ij arc with diff transportation mode:
		
		if(column.route.contains("("+tail_id+sep+head_id+")")) {
			isCompatible = false;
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
        return "Fix: "+keyArc+" for pricingProblem: "+pricingProblem;
    }
	

}
