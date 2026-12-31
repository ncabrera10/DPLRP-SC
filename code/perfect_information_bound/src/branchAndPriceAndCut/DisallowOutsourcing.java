package branchAndPriceAndCut;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.branchingDecisions.BranchingDecision;
import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;

import columnGeneration.RoutePattern;
import columnGeneration.CG;
import dataStructures.CustomerNode;
import pricingProblem.PricingProblem;

/**
 * This class represents the branching decision of removing the possibility of outsourcing a customer.
 * Thus, when this decision is made, the variable y_i is fixed to 0.
 * @author nicolas.cabrera-malik
 *
 */
public class DisallowOutsourcing implements BranchingDecision<CG,RoutePattern>{

	/**
	 * Pricing problem
	 */
	public final PricingProblem pricingProblem;
	public final int value;
	public final CustomerNode node;
    public int prevValue;
	
    
    public DisallowOutsourcing(PricingProblem pricingProblem, int lbOV, CustomerNode node) {
    	this.pricingProblem = pricingProblem;
    	this.value = lbOV;
    	this.node = node;
    }
	
	@Override
	public boolean columnIsCompatibleWithBranchingDecision(RoutePattern arg0) {
		// Always compatible
		return true;
	}

	@Override
	public boolean inEqualityIsCompatibleWithBranchingDecision(AbstractInequality arg0) {
		// no inequalities yet that may be incompatible with certain branching decisions
		return true;
	}

	@Override
    public String toString(){
        return "DisallowOutsourcing: "+node.id+" is "+this.value+" for pricingProblem: "+pricingProblem;
    }
	
	public void storePrevious(int v){
        prevValue = v;
    }
	
}
