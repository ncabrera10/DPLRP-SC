package branchAndPriceAndCut;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.branchingDecisions.BranchingDecision;
import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;

import columnGeneration.RoutePattern;
import columnGeneration.CG;
import pricingProblem.PricingProblem;

/**
 * This class represents the branching decision on setting an upperbound on the number of workers per a certain profile
 * @author nicolas.cabrera-malik
 *
 */
public class ImposeUpperBoundNumberPerProfile implements BranchingDecision<CG,RoutePattern>{

	/**
	 * Pricing problem
	 */
	public final PricingProblem pricingProblem;
	public final int value;
    public int prevValue;
	
    
    public ImposeUpperBoundNumberPerProfile(PricingProblem pricingProblem, int lbOV) {
    	this.pricingProblem = pricingProblem;
    	this.value = lbOV;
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
        return "UpperBoundNumberWorker: is "+this.value+" for pricingProblem: "+pricingProblem;
    }
	
	public void storePrevious(int v){
        prevValue = v;
    }
	
}
