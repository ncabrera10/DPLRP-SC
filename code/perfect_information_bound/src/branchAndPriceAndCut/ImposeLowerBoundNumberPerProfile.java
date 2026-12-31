package branchAndPriceAndCut;

import org.jorlib.frameworks.columnGeneration.branchAndPrice.branchingDecisions.BranchingDecision;
import org.jorlib.frameworks.columnGeneration.master.cutGeneration.AbstractInequality;

import columnGeneration.RoutePattern;
import columnGeneration.CG;
import pricingProblem.PricingProblem;

/**
 * This class represents the branching decision of imposing a lower bound on the number of workers for a certain profile
 * @author nicolas.cabrera-malik
 *
 */
public class ImposeLowerBoundNumberPerProfile implements BranchingDecision<CG,RoutePattern>{

	/**
	 * Pricing problem
	 */
	public final PricingProblem pricingProblem;
	public final int value;
    public int prevValue;
	
	
    public ImposeLowerBoundNumberPerProfile(PricingProblem pricingProblem, int lbOV) {
    	this.pricingProblem = pricingProblem;
    	this.value = lbOV;
	
    }
	
	@Override
	public boolean columnIsCompatibleWithBranchingDecision(RoutePattern column) {
		return true;
	}

	@Override
	public boolean inEqualityIsCompatibleWithBranchingDecision(AbstractInequality arg0) {
		// no inequalities yet that may be incompatible with certain branching decisions
		return true;
	}

	@Override
    public String toString(){
        return "LowerBoundOnNumberWorkers is "+this.value+" for pricingProblem: "+pricingProblem;
    }
	
	public void storePrevious(int v){
        prevValue = v;
    }
	
}
