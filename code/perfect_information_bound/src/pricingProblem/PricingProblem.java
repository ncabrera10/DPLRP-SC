package pricingProblem;

import org.jorlib.frameworks.columnGeneration.pricing.AbstractPricingProblem;

import columnGeneration.CG;

/**
 * Definition of the pricing problem. Since there's only 1 pricing problem in the PLRP
 * we can simply extend the pricing problem included in the framework with no further modifications.
 * 
 */

public final class PricingProblem extends AbstractPricingProblem<CG> {

	/**
	 * This method creates a new pricing problem
	 * @param modelData
	 * @param name
	 */
	public PricingProblem(CG modelData, String name) {
		super(modelData, name);
	}
	
	
}
