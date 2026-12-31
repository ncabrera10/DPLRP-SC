package branchAndPriceAndCut;

import java.util.ArrayList;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.branchingDecisions.BranchingDecision;
import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;

import columnGeneration.RoutePattern;
import columnGeneration.CG;
import dataStructures.CustomerNode;
import dataStructures.GraphManager;
import pricingProblem.PricingProblem;

/**
 * This class represents the branching decision of imposing outsourcing to a customer.
 * Thus, when this decision is made, all routes visiting the customer must be forbidden.
 * @author nicolas.cabrera-malik
 *
 */
public class ImposeOutsourcing implements BranchingDecision<CG,RoutePattern>{

	/**
	 * Pricing problem
	 */
	public final PricingProblem pricingProblem;
	public final int value;
	public final CustomerNode node;
    public int prevValue;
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
	
    public ImposeOutsourcing(PricingProblem pricingProblem, int lbOV, CustomerNode node) {
    	this.pricingProblem = pricingProblem;
    	this.value = lbOV;
    	this.node = node;
    	tails_walk = new ArrayList<Integer>();
		heads_walk = new ArrayList<Integer>();
		tails_drive = new ArrayList<Integer>();
		heads_drive = new ArrayList<Integer>();
		
		for(int k = 0;k <= GraphManager.number_customers+1;k++) {
			if(k != node.id) {
				tails_drive.add(node.id);
				heads_drive.add(k);
				tails_drive.add(k);
				heads_drive.add(node.id);
				tails_walk.add(node.id);
				heads_walk.add(k);
				tails_walk.add(k);
				heads_walk.add(node.id);
			}
		}
		
		
    }
	
	@Override
	public boolean columnIsCompatibleWithBranchingDecision(RoutePattern column) {
		
		//If the column is artificial we accept it no matter what:
		
		if(column.isArtif) {
			return(true);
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
		
		// The column is accepted if we reach this point:
		
		return true;
	}

	@Override
	public boolean inEqualityIsCompatibleWithBranchingDecision(AbstractInequality arg0) {
		// no inequalities yet that may be incompatible with certain branching decisions
		return true;
	}

	@Override
    public String toString(){
        return "ImposeOutsourcing: "+node.id+" is "+this.value+" for pricingProblem: "+pricingProblem;
    }
	
	public void storePrevious(int v){
        prevValue = v;
    }
	
}
